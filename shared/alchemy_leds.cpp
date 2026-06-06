#pragma GCC optimize("Os")
#include "alchemy_leds.h"
#include "stm32h7xx_hal.h"
#include <cstring>

// ──────────────────────────────────────────────────────────────────────────────
// V2 LED driver — TIM6 update → DMA1_Stream7 → GPIOD->BSRR.
//
// PD11 has no TIM PWM channel on the STM32H7, so the V1 TIM3_CH4-to-CCR
// PWM approach doesn't port. We encode each WS2812 bit as 3 sub-cells at
// 2.4 MHz (417 ns each), with each sub-cell written by DMA as a 32-bit
// BSRR word:
//
//      cell 0      cell 1       cell 2
//    ┌────────┬──────────────┬────────┐
//    │  HIGH  │ HIGH(1)/LOW(0)│  LOW  │
//    └────────┴──────────────┴────────┘
//
//   "0" pulse = 417 ns  (spec T0H 200–500 ns ✓)
//   "1" pulse = 833 ns  (spec T1H 580–1000 ns ✓)
//
// Bit period = 3 × 417 ns = 1.25 µs (800 kHz wire rate).
//
// Daisy Seed clock tree (libDaisy 480 MHz config):
//   SYSCLK=480 → HCLK÷2=240 → APB1÷2=120 → TIMx_kernel=2×120=240 MHz
//   ARR = 240/2.4 − 1 = 99 → 2.4 MHz update rate.
//
// SCB_DisableDCache() is called in main(), so the cell buffer in RAM_D2
// (0x30008000+) is accessed through cache-bypass paths — no manual flush
// needed.
// ──────────────────────────────────────────────────────────────────────────────

// Bit encoding
static constexpr uint32_t kSubCellHz      = 2400000u; // 3 × 800 kHz
static constexpr uint32_t kBitsPerLed     = 24u;
static constexpr uint32_t kSubCellsPerBit = 3u;

// Reset latch: 720 cells × 417 ns ≈ 300 µs (WS2812B min: 280 µs).
static constexpr uint16_t kLatchCells = 720u;

// LED frame
static constexpr uint16_t kNumLeds   = 102;
static constexpr uint32_t kDmaBufLen = kNumLeds * kBitsPerLed * kSubCellsPerBit
                                       + kLatchCells;  // 8064

// Ring chain-start indices — identical between V1 and V2 (see
// alchemy_lab_v2_layout.h chain map).
static constexpr uint8_t  kRingStart[6] = {69, 86, 52, 35, 17, 0};
static constexpr uint8_t  kLedsPerRing  = 16;
static constexpr uint8_t  kNumRings     = 6;
static constexpr uint32_t kRevMs        = 2000;

// Warm-white at ~5 % brightness, WS2812 GRB order
static constexpr uint8_t kColG = 5, kColR = 10, kColB = 2;

// PD11 BSRR encodings
static constexpr uint32_t kBsrrHigh = (1u << 11);
static constexpr uint32_t kBsrrLow  = (1u << 11) << 16;
static constexpr uint32_t kBsrrNoOp = 0u;

// ──────────────────────────────────────────────────────────────────────────────
// State
// ──────────────────────────────────────────────────────────────────────────────

static uint8_t s_frame[kNumLeds * 3];

// 32 KB cell buffer in RAM_D2 (256 KB region at 0x30008000). DMA1 reaches it
// directly via the AHB bus. Cache-line-aligned for future-proofing even though
// D-cache is disabled in the bootloader.
static uint32_t s_dma_buf[kDmaBufLen]
    __attribute__((aligned(32), section(".d2_bss")));

static DMA_HandleTypeDef s_hdma;
static volatile bool     s_busy;

// ──────────────────────────────────────────────────────────────────────────────
// Internal helpers
// ──────────────────────────────────────────────────────────────────────────────

static void OnDmaComplete(DMA_HandleTypeDef*) {
    // Stop TIM6's DMA requests so the next Update event doesn't fire a stale
    // transfer into the now-disabled stream.
    TIM6->DIER &= ~TIM_DIER_UDE;
    TIM6->CR1  &= ~TIM_CR1_CEN;
    // Final cell already drove the pin low; reassert for safety.
    GPIOD->BSRR = kBsrrLow;
    s_busy = false;
}

static void BuildDmaBuf() {
    uint32_t* dst = s_dma_buf;
    for (uint16_t led = 0; led < kNumLeds; ++led) {
        for (int b = 0; b < 3; ++b) {
            uint8_t val = s_frame[led * 3 + b];
            for (int bit = 7; bit >= 0; --bit) {
                const bool one = (val >> bit) & 1u;
                *dst++ = kBsrrHigh;
                *dst++ = one ? kBsrrNoOp : kBsrrLow;
                *dst++ = kBsrrLow;
            }
        }
    }
    for (uint16_t i = 0; i < kLatchCells; ++i)
        *dst++ = kBsrrNoOp;  // pin stays low from last data cell
}

// TIM6 lives on the APB1 timer kernel — same domain as V1's TIM3.
static uint32_t TimerKernelHz() {
    const uint32_t pclk1   = HAL_RCC_GetPCLK1Freq();
    const uint32_t d2ppre1 = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE1)
                              >> RCC_D2CFGR_D2PPRE1_Pos;
    const uint32_t mult    = (d2ppre1 < 4u) ? 1u : 2u;
    const uint32_t hz      = pclk1 * mult;
    return hz ? hz : 240000000u;  // fall back to expected Daisy default
}

// ──────────────────────────────────────────────────────────────────────────────
// Public API
// ──────────────────────────────────────────────────────────────────────────────

namespace alchemy {

DMA_HandleTypeDef& LedGetHdma() { return s_hdma; }

void LedInit() {
    memset(s_frame, 0, sizeof(s_frame));
    s_busy = false;

    // ── Clocks ────────────────────────────────────────────────────────────────
    __HAL_RCC_TIM6_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    // ── PD11 plain push-pull output ──────────────────────────────────────────
    GPIO_InitTypeDef gpio{};
    gpio.Pin   = GPIO_PIN_11;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOD, &gpio);
    // Idle low so the chain stays in reset until the first frame.
    GPIOD->BSRR = kBsrrLow;

    // ── TIM6 via direct registers — avoids pulling in the HAL TIM module ─────
    // TIM6 is a basic timer (no CC channels); Update event drives DMA.
    const uint32_t period =
        (TimerKernelHz() + (kSubCellHz / 2u)) / kSubCellHz;
    TIM6->CR1  = 0;
    TIM6->PSC  = 0;
    TIM6->ARR  = period - 1u;
    TIM6->DIER = 0;             // DMA disabled until first Show()
    TIM6->EGR  = TIM_EGR_UG;    // Apply PSC/ARR immediately

    // ── DMA1_Stream7 → DMAMUX TIM6_UP ────────────────────────────────────────
    s_hdma.Instance                 = DMA1_Stream7;
    s_hdma.Init.Request             = DMA_REQUEST_TIM6_UP;
    s_hdma.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    s_hdma.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_hdma.Init.MemInc              = DMA_MINC_ENABLE;
    s_hdma.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    s_hdma.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    s_hdma.Init.Mode                = DMA_NORMAL;
    s_hdma.Init.Priority            = DMA_PRIORITY_HIGH;
    s_hdma.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&s_hdma);

    s_hdma.XferCpltCallback  = OnDmaComplete;
    s_hdma.XferErrorCallback = OnDmaComplete;  // treat error as end-of-frame

    HAL_NVIC_SetPriority(DMA1_Stream7_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream7_IRQn);
}

void LedUpdate(uint32_t t_ms) {
    if (s_busy) return;

    memset(s_frame, 0, sizeof(s_frame));

    for (uint8_t ring = 0; ring < kNumRings; ++ring) {
        uint32_t phase_ms = (t_ms + ring * (kRevMs / kNumRings)) % kRevMs;
        uint8_t  led_off  = static_cast<uint8_t>((phase_ms * kLedsPerRing) / kRevMs);
        uint16_t chain    = kRingStart[ring] + led_off;
        s_frame[chain * 3 + 0] = kColG;
        s_frame[chain * 3 + 1] = kColR;
        s_frame[chain * 3 + 2] = kColB;
    }

    BuildDmaBuf();

    // Reset TIM6 to a known phase before each transmit. Without this, the
    // counter's residual count delays the first BSRR write by an arbitrary
    // fraction of a sub-cell, producing a truncated first WS2812 bit and a
    // flickery LED 0.
    TIM6->CR1 = 0;
    TIM6->CNT = 0;

    s_busy = true;
    if (HAL_DMA_Start_IT(&s_hdma,
                         reinterpret_cast<uint32_t>(s_dma_buf),
                         reinterpret_cast<uint32_t>(&GPIOD->BSRR),
                         kDmaBufLen) != HAL_OK) {
        s_busy = false;
        return;
    }

    TIM6->DIER |= TIM_DIER_UDE;
    TIM6->CR1  |= TIM_CR1_CEN;
}

} // namespace alchemy

// DMA1_Stream7 is unused by libDaisy — safe to define here.
extern "C" void DMA1_Stream7_IRQHandler(void) {
    HAL_DMA_IRQHandler(&alchemy::LedGetHdma());
}
