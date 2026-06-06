#pragma once
#include <cstdint>
#include "stm32h7xx_hal.h"

// Bootloader LED animation for Alchemy Lab V2.
// Drives the 102-LED WS2812 chain (6 pot rings × 16 + 6 button LEDs)
// on PD11 via TIM6 update → DMA1_Stream7 → GPIOD->BSRR.
//
// V2 routes the LED data line to PD11, which has no TIM PWM channel
// on the STM32H7. The V1 TIM3_CH4 + DMA-to-CCR approach doesn't port,
// so this driver uses the canonical alternative: timer-clocked DMA
// writes into GPIOD->BSRR, with each WS2812 bit encoded as 3 sub-cells
// at 2.4 MHz (1.25 µs per bit).
//
// Chain order is unchanged from V1; see kRingStart in alchemy_leds.cpp.

namespace alchemy {

void LedInit();
void LedUpdate(uint32_t t_ms);  // compute frame + push to DMA (non-blocking)

// Called by DMA1_Stream7_IRQHandler — do not call directly.
DMA_HandleTypeDef& LedGetHdma();

} // namespace alchemy
