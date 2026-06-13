#include <cstdint>
#include "stm32h750xx.h"

#include "bootloader.h"
#include "daisy_seed.h"

#include "usbd_def.h"
#include "usbd_desc.h"
#include "usbd_dfu.h"
#include "usbd_dfu_if.h"
#include "system.h"

using namespace daisy;

#ifndef DSY_BOOT_TIMEOUT_MS
#define DSY_BOOT_TIMEOUT_MS 2000
#endif

namespace {
// PCA9557PW register map (NXP datasheet). The chip has no address
// auto-increment, so each register is accessed individually.
constexpr uint8_t kPca9557RegInput    = 0x00u;
constexpr uint8_t kPca9557RegOutput   = 0x01u;
constexpr uint8_t kPca9557RegPolarity = 0x02u;
constexpr uint8_t kPca9557RegConfig   = 0x03u; // 1 = input, 0 = output

// Known-good boot state, matching the V2 firmware's expander init:
// every output line driven high (DG411 switches open, MCP4728 LDAC
// inactive), no input inversion. The Config byte is derived per-call so
// only the requested button bit is an input.
constexpr uint8_t kPca9557OutputBoot   = 0xFFu;
constexpr uint8_t kPca9557PolarityBoot = 0x00u;

constexpr uint32_t kExpanderI2cTimeoutMs   = 5u; // per-transaction timeout
// I²C poll rate-limit. 1 ms gives an 8-sample debounce window of ~8 ms,
// matching the old on-MCU stay buttons (debounced at the 1 ms audio-block
// rate) so "hold through power-on" still latches inside short grace
// windows like the -10ms build variant.
constexpr uint32_t kExpanderPollIntervalMs = 1u;
} // namespace

uint32_t daisy::startup_process(QSPIHandle::Config* ext_qspi_cfg)
{
  // Enable backup SRAM
  System::InitBackupSram();

  // Write the bootloader version
  boot_info.version = System::BootInfo::Version::v6_1;

  if (boot_info.status == System::BootInfo::Type::JUMP)
  {
    boot_info.status = System::BootInfo::Type::INVALID;
    // Do jump
    typedef void _Noreturn (*EntryPoint)(void);

    auto memory = System::GetMemoryRegion(boot_info.data);

    bool ready_to_jump = true;
    if (memory == System::MemoryRegion::QSPI)
    {
      HAL_Init();
      QSPIHandle::Config qspi_config;

      qspi_config.device = QSPIHandle::Config::Device::IS25LP064A;
      qspi_config.mode = QSPIHandle::Config::Mode::MEMORY_MAPPED;

      // TODO: FIX THIS TO USE Correct Pinout based on qspi_->GetConfig()
      if (ext_qspi_cfg) {
        qspi_config.pin_config = ext_qspi_cfg->pin_config;
      } else {
        qspi_config.pin_config.io0 = Pin(PORTF, 8);
        qspi_config.pin_config.io1 = Pin(PORTF, 9);
        qspi_config.pin_config.io2 = Pin(PORTF, 7);
        qspi_config.pin_config.io3 = Pin(PORTF, 6);
        qspi_config.pin_config.clk = Pin(PORTF, 10);
        qspi_config.pin_config.ncs = Pin(PORTG, 6);
      }

      QSPIHandle qspi;
      HAL_Delay(2);
      if (qspi.Init(qspi_config) != QSPIHandle::Result::OK)
      {
        ready_to_jump = false;
      }
    }
    // If QSPI fails to initialize.. We're going to avoid the hard fault, and reset
    if (ready_to_jump)
    {
      volatile uint32_t application_address = *(volatile uint32_t *)(boot_info.data + 4);
      EntryPoint application = (EntryPoint)(application_address);
      SCB->VTOR = boot_info.data;
      __set_MSP(*((volatile uint32_t *)boot_info.data));
      application();
    }
    else
    {
      // Not sure _what_ we wanna do here, but reset and recover..
      boot_info.status = System::BootInfo::Type::INVALID;
      boot_info.data = 0;
      boot_info.version = System::BootInfo::Version::v6_1;
      HAL_NVIC_SystemReset();
    }
  }

  if (boot_info.status == System::BootInfo::Type::SKIP_TIMEOUT)
  {
    boot_info.status = System::BootInfo::Type::INVALID;
    // do the regular startup, but skip the timeout
    return 100;
  }
  else if (boot_info.status == System::BootInfo::Type::INF_TIMEOUT)
  {
    boot_info.status = System::BootInfo::Type::INVALID;
    // do startup permanently into boot/DFU mode (uint32_t max milliseconds, or 1000+ hours)
    return UINT32_MAX;
  }

  return DSY_BOOT_TIMEOUT_MS;
}

uint8_t DSY_QSPI_BSS qspi_buffer[PROGRAM_SPACE];
// uint8_t DSY_SRAM_EXEC sram_program[SRAM_SPACE / 2];
uint8_t DSY_SRAM_EXEC sram_program[SRAM_SPACE - 32768];
uint8_t DSY_ITCMRAM_EXEC itcmram_program[ITCMRAM_SPACE];

static constexpr uint32_t INVALID_ADDRESS = 0xFFFFFFFF;

// Bootloader::Result Bootloader::Init(DaisySeed &seed, uint32_t timeout)
Bootloader::Result Bootloader::Init(QSPIHandle& qspi, Pin led_pin, Pin btn_pin, uint32_t timeout, deinit_cb_t deinit_cb, void* deinit_context)
{
  timeout_start_ = System::GetNow();
  timeout_ = timeout;
  pwm_tick_ = timeout_start_;
  angle_ = -M_PI / 4; // LED will start at 0 like this

  // hw_ = &seed;
  qspi_ = &qspi;
  // store optional deinit callback/context
  deinit_cb_ = deinit_cb;
  deinit_context_ = deinit_context;
  if (led_pin.IsValid()) {
    led_.Init(led_pin, GPIO::Mode::OUTPUT);
    has_led_ = true;
  } else {
    has_led_ = false;
  }

  // Zero fill the first few addresses to avoid reinit bugs
  for (size_t i = 0; i < 32; i++)
  {
    sram_program[i] = 0;
  }

  do_error_ = false;
  error_led_ = false;
  error_step_ = 0;
  error_tick_ = 0;

  do_happy_ = false;
  happy_led_ = false;
  happy_step_ = 0;
  happy_tick_ = 0;

  // dsy_gpio_pin button{dsy_gpio_port::DSY_GPIOG, 3};
  if (btn_pin.IsValid()) {
    boot_button_.Init(btn_pin);
  } else {
    dsy_gpio_pin button{dsy_gpio_port::DSY_GPIOG, 3};
    boot_button_.Init(button, 1000, Switch::TYPE_MOMENTARY, Switch::POLARITY_NORMAL, Switch::PULL_NONE);
  }

  boot_button_pressed_ = false;
  num_stay_buttons_ = 0;
  has_expander_stay_ = false;
  expander_debounce_ = 0xFFu; // released (active-low: 1 = not pressed)
  expander_pressed_ = false;
  downloading_binary_ = false;

  state_ = State::CHECK_SD;

  return Result::OK;
}

Bootloader::Result Bootloader::AddStayButton(Pin pin, Switch::Polarity polarity, Switch::Pull pull)
{
  if (!pin.IsValid() || num_stay_buttons_ >= kMaxStayButtons)
    return Result::ERR;

  stay_buttons_[num_stay_buttons_].Init(pin, 0.f, Switch::TYPE_MOMENTARY, polarity, pull);
  num_stay_buttons_++;

  return Result::OK;
}

Bootloader::Result Bootloader::AddExpanderStayButton(Pin scl, Pin sda, uint8_t address, uint8_t io_bit)
{
  has_expander_stay_ = false;

  if (!scl.IsValid() || !sda.IsValid() || io_bit > 7)
    return Result::ERR;

  I2CHandle::Config cfg;
  cfg.periph         = I2CHandle::Config::Peripheral::I2C_1;
  cfg.speed          = I2CHandle::Config::Speed::I2C_400KHZ;
  cfg.mode           = I2CHandle::Config::Mode::I2C_MASTER;
  cfg.pin_config.scl = scl;
  cfg.pin_config.sda = sda;

  if (expander_i2c_.Init(cfg) != I2CHandle::Result::OK)
    return Result::ERR;

  // Put the expander in its known-good state: the requested bit an input,
  // every other line a driven output held high. A failed ACK here means
  // the expander isn't present/reachable, so leave the feature disabled.
  const uint8_t config_boot = static_cast<uint8_t>(1u << io_bit);
  const uint8_t writes[3][2] = {
    {kPca9557RegOutput,   kPca9557OutputBoot},
    {kPca9557RegPolarity, kPca9557PolarityBoot},
    {kPca9557RegConfig,   config_boot},
  };
  for (auto &w : writes)
  {
    uint8_t buf[2] = {w[0], w[1]};
    if (expander_i2c_.TransmitBlocking(address, buf, 2, kExpanderI2cTimeoutMs)
        != I2CHandle::Result::OK)
      return Result::ERR;
  }

  expander_addr_      = address;
  expander_io_bit_    = io_bit;
  expander_debounce_  = 0xFFu; // released
  expander_pressed_   = false;
  expander_poll_tick_ = System::GetNow();
  has_expander_stay_  = true;

  return Result::OK;
}

void Bootloader::PollExpanderStayButton()
{
  if (!has_expander_stay_)
    return;

  // LoopProcess() can spin far faster than our 1 ms sample cadence, so
  // rate-limit the I²C traffic. Eight consistent samples (~8 ms) latch a
  // deliberate press.
  uint32_t now = System::GetNow();
  if (now - expander_poll_tick_ < kExpanderPollIntervalMs)
    return;
  expander_poll_tick_ = now;

  // Read the PCA9557 input register. We deliberately do NOT use
  // I2CHandle::ReadDataAtAddress() here: this libDaisy revision forgets
  // the 7-bit→8-bit address shift in that one method (it hands the
  // unshifted address to HAL_I2C_Mem_Read), so it would talk to the wrong
  // device and the expander would never ACK. TransmitBlocking() and
  // ReceiveBlocking() shift correctly — so set the command byte to the
  // input register, then read one byte back. The explicit pointer write
  // is required because AddExpanderStayButton() left the command register
  // pointing at the config register (its last write).
  uint8_t reg = 0xFFu;            // default to "released" if I²C fails
  uint8_t cmd = kPca9557RegInput; // 0x00
  if (expander_i2c_.TransmitBlocking(expander_addr_, &cmd, 1, kExpanderI2cTimeoutMs)
      != I2CHandle::Result::OK)
    return;
  if (expander_i2c_.ReceiveBlocking(expander_addr_, &reg, 1, kExpanderI2cTimeoutMs)
      != I2CHandle::Result::OK)
    return;

  // Active-low input with an external pull-up: a pressed button reads 0.
  const bool sample_high = (reg & (1u << expander_io_bit_)) != 0u;
  expander_debounce_
      = static_cast<uint8_t>((expander_debounce_ << 1) | (sample_high ? 1u : 0u));

  // Eight consecutive samples agree -> settled state; otherwise hold.
  const bool was_pressed = expander_pressed_;
  if (expander_debounce_ == 0x00u)
    expander_pressed_ = true;
  else if (expander_debounce_ == 0xFFu)
    expander_pressed_ = false;

  // Rising edge latches DFU mode until reset, exactly like the on-MCU
  // stay buttons handled in AudioProcess().
  if (expander_pressed_ && !was_pressed)
  {
    boot_button_pressed_ = true;
    do_happy_            = true;
  }
}

Bootloader::Result Bootloader::IoInit()
{
  InitDFU();

  // SD interface init
  SdmmcHandler::Config sd_cfg;
  sd_cfg.Defaults();
  sd_cfg.speed = SdmmcHandler::Speed::MEDIUM_SLOW;
  sd_cfg.width = SdmmcHandler::BusWidth::BITS_1;
  sd_.Init(sd_cfg);
  sd_skip_ = false;

//  USB interface init
#if !DSY_DFU_USE_EXT_USB
  USBHostHandle::Config config;
  msd_.Init(config);
  usb_skip_ = false;
  fsi_.Init(FatFSInterface::Config::MEDIA_USB | FatFSInterface::Config::MEDIA_SD);
#else
  fsi_.Init(FatFSInterface::Config::MEDIA_SD);
#endif

  return Result::OK;
}

Bootloader::Result Bootloader::InitDFU()
{
  if (!dfu_initialized_)
  {
    dfu_initialized_ = true;
    // return (Result)dfu.Init(&hw_->qspi);
    return (Result)dfu.Init(qspi_);
  }

  return Result::OK;
}

Bootloader::Result Bootloader::DeinitDFU()
{
  if (dfu_initialized_)
  {
    dfu_initialized_ = false;
    return (Result)dfu.DeInit();
  }

  return Result::OK;
}

Bootloader::Result Bootloader::DeInit()
{
  DeinitDFU();
  HAL_PWREx_DisableUSBVoltageDetector();

  // TODO: Add a DeInitCallback that is provided in `Init()` function.
  // If a deinit callback was provided, call it with the stored context.
  if (deinit_cb_)
  {
    deinit_cb_(deinit_context_);
  }
  return Result::OK;
}

// NOTE -- this is very destructive to any code that might attempt to run after
// The locals here will all be in dtcmram (on the stack), so this should be fine
uint32_t Bootloader::FillTargetMemory()
{
  uint32_t entry_address = *(uint32_t *)(qspi_buffer + 4);
  auto mem = System::GetMemoryRegion(entry_address);

  switch (mem)
  {
  case System::SRAM_D1:
  {
    // sram_program = (uint8_t*) System::kSramStart;
    for (size_t i = 0; i < sizeof(sram_program); i++)
    {
      sram_program[i] = qspi_buffer[i];
    }
    // hw_->qspi.DeInit();
    qspi_->DeInit();
    return (uint32_t)sram_program;
  }
  case System::QSPI:
  {
    // WARNING -- this will need to change with multi-programs
    // (should be the beginning of the program, not the memory)
    return QSPI_BASE + System::kQspiBootloaderOffset;
  }
  default:
  {
    // If we got here, then the stack address is valid, but the
    // entry point is not, meaning the user should know their
    // build isn't going to work
    TriggerError(1);
    return INVALID_ADDRESS;
  }
  }

  return INVALID_ADDRESS;
}

void Bootloader::LoadProgramAndJump(uint8_t error_code)
{
  // Deinitialize the fatfs related peripherals
  DeinitFatfs();

  // If the stack pointer isn't here, then either the
  // download failed or was invalid, or a program
  // has never been written to flash
  uint32_t *stack_ptr = (uint32_t *)qspi_buffer;
  // The stack pointer itself won't be valid without any stack frames, so we subtract one
  auto mem = System::GetMemoryRegion((*stack_ptr) - 1);
  if (mem == System::QSPI || mem == System::INTERNAL_FLASH || mem == System::INVALID_ADDRESS)
  {
    TriggerError(error_code);
    return;
  }

  uint32_t program_start = FillTargetMemory();

  if (program_start == INVALID_ADDRESS)
  {
    TriggerError(error_code);
    return;
  }

  DeInit();

  // // disable interupts NOTE -- These two seem to cause
  // // errors for the target application
  // // __set_PRIMASK(1);
  // // __disable_irq();
  // RCC->CIER = 0x00000000;

  // hw_->SetLed(false);

  // typedef void _Noreturn (*EntryPoint)(void);

  // volatile uint32_t application_address = *(__IO uint32_t *)(program_start + 4);
  // EntryPoint application = (EntryPoint)(application_address);
  // SCB->VTOR = program_start;
  // __set_MSP(*(__IO uint32_t *)program_start);
  // application();

  boot_info.status = System::BootInfo::Type::JUMP;
  boot_info.data = program_start;

  HAL_NVIC_SystemReset();
  while (1)
    ;
}

void Bootloader::ManageLed()
{
  if (do_happy_)
  {
    HappyLed();
  }
  else if (do_error_)
  {
    ErrorLed();
  }
  else if (downloading_binary_ || (dfu_initialized_ && dfu.GetDfuInitiated()))
  {
    // hw_->SetLed(true);
    if (has_led_)
      led_.Write(true);
  }
  else
  {
    uint32_t time = System::GetNow();
    if (time > pwm_tick_)
    {
      if (has_led_) {
        pwm_tick_ = time;
        angle_ += (2 * M_PI / 1000.f) / sine_hz_;
        bool led = sin(angle_) * sine_fid_ + sine_fid_ - 1 > time % (sine_fid_ * 2);
        // hw_->SetLed(led);
        led_.Write(led);
      }
    }
  }
}

void Bootloader::TriggerError(uint8_t error_code)
{
  do_error_ = true;
  error_led_ = false;
  error_step_ = 0;
  error_tick_ = System::GetNow();
  // hw_->SetLed(error_led_);
  if (has_led_) {
    led_.Write(error_led_);
  }
  error_code_ = error_code;
}

void Bootloader::ErrorLed()
{
  uint32_t now = System::GetNow();
  if (now - error_tick_ >= ERROR_PERIOD_MS)
  {
    error_step_++;
    error_tick_ = now;
    error_led_ = !error_led_;
    // hw_->SetLed(error_led_);
    if (has_led_) {
      led_.Write(error_led_);
    }
    if (error_step_ >= (uint32_t)(error_code_ * 2) + 1)
    {
      do_error_ = false;
      ResetTimeout();
    }
  }
}

void Bootloader::HappyLed()
{
  if (has_led_) {
    uint32_t now = System::GetNow();
    if ((now - happy_tick_) >= HAPPY_PERIOD_MS)
    {
      happy_step_++;
      happy_tick_ = now;
      happy_led_ = !happy_led_;
      // hw_->SetLed(happy_led_);
      led_.Write(happy_led_);
      if (happy_step_ > HAPPY_BLINKS)
      {
        do_happy_ = false;
      }
    }
  }
}

void Bootloader::AudioProcess(AudioHandle::InputBuffer in, AudioHandle::OutputBuffer out, size_t size)
{
  ManageLed();

  boot_button_.Debounce();
  bool stay_pressed = boot_button_.RisingEdge();

  for (size_t i = 0; i < num_stay_buttons_; i++)
  {
    stay_buttons_[i].Debounce();
    stay_pressed |= stay_buttons_[i].RisingEdge();
  }

  if (stay_pressed)
  {
    boot_button_pressed_ = true;
    do_happy_ = true;
  }
}

Bootloader::UiState Bootloader::GetUiState()
{
  if (do_error_)
    return UiState::FAULT;
  if (downloading_binary_ || (dfu_initialized_ && dfu.GetDfuInitiated()))
    return UiState::UPDATING;
  if (boot_button_pressed_ || timeout_ == UINT32_MAX)
    return UiState::ARMED;
  return UiState::GRACE;
}

void Bootloader::LoopProcess()
{
  // Poll the off-MCU (I²C expander) stay button here in the main loop
  // rather than the audio ISR, so the blocking I²C read never stalls the
  // audio callback. No-op unless AddExpanderStayButton() succeeded.
  PollExpanderStayButton();

  // Always run this loop -- it will be no-op if the dfu is not busy
  dfu.ProcessIoRequests();

  // Handle switch case
  switch (state_)
  {
  case State::CHECK_SD:
  {
#if DSY_DFU_USE_EXT_USB
    // if using external USB for DFU, skip USB mass storage check
    const State next_state = State::CHECK_DFU;
#else
    const State next_state = State::CHECK_USB;
#endif
    if (sd_skip_)
    {
      state_ = next_state;
      break;
    }

    FatFS_Path_ = fsi_.GetSDPath();
    FatFS_Obj_ = &fsi_.GetSDFileSystem();

    FatfsResult res = SearchBin();

    if (res == FatfsResult::ERROR)
    {
      // Either there was a .bin file with an invalid executable or
      // a drive was present that failed to mount / open
      TriggerError(3);
      state_ = next_state;
      sd_skip_ = true;
    }
    else if (res == FatfsResult::PRESENT)
    {
      LoadProgramAndJump(4);
      // If we got here without restarting, the loading encountered an error
      state_ = next_state;
    }
    else if (res == FatfsResult::ALREADY_LOADED)
    {
      state_ = next_state;
      sd_skip_ = true;
    }
    else if (res == FatfsResult::ABSENT)
    {
      state_ = next_state;
    }
    break;
  }
  case State::CHECK_USB:
  {
    const State next_state = State::CHECK_DFU;
    if (usb_skip_)
    {
      state_ = next_state;
      break;
    }

    FatFS_Path_ = fsi_.GetUSBPath();
    FatFS_Obj_ = &fsi_.GetUSBFileSystem();

    msd_.Process();

    if (!msd_.GetReady())
    {
      state_ = next_state;
      break;
    }

    FatfsResult res = SearchBin();

    if (res == FatfsResult::ERROR)
    {
      TriggerError(5);
      state_ = next_state;
      usb_skip_ = true;
    }
    else if (res == FatfsResult::PRESENT)
    {
      LoadProgramAndJump(6);

      state_ = next_state;
    }
    else if (res == FatfsResult::ALREADY_LOADED)
    {
      state_ = next_state;
      usb_skip_ = true;
    }
    else if (res == FatfsResult::ABSENT)
    {
      state_ = next_state;
    }
    break;
  }
  case State::CHECK_DFU:
  {
    bool dfu_done = dfu.GetDfuComplete();

    if (dfu_done)
    {
      LoadProgramAndJump(7);

      DeinitDFU();
      InitDFU();
      break;
    }
    state_ = State::CHECK_TIMEOUT;
    break;
  }
  case State::CHECK_TIMEOUT:
  {
    bool timeout_elapsed = (System::GetNow() - timeout_start_ > timeout_);
    bool dfu_ongoing = dfu.GetDfuInitiated();

    if (timeout_elapsed && !do_error_ && !boot_button_pressed_ && !dfu_ongoing)
    {
      LoadProgramAndJump(8);
    }

    state_ = State::CHECK_SD;
    break;
  }
  }
}

///////////////////////////////////////////////////
// FatFS
///////////////////////////////////////////////////

void Bootloader::UpdateLog(bool success, const char *attempted_file, uint32_t address, const char *message)
{
  address += QSPI_INITIAL;
  // create / update the log
  size_t log_number = 1;
  if (f_open(&FatfsFile_, BOOTLOADER_LOG_NAME, FA_READ | FA_OPEN_EXISTING) == FR_OK)
  {
    // The file exists, so we need to count how many entries it has.
    // Newlines will be our proxy for this.
    UINT data_read;
    do
    {
      f_read(&FatfsFile_, sram_program, FILE_BUFF_LEN, &data_read);
      for (size_t i = 0; i < data_read; i++)
        if (sram_program[i] == '\n')
          log_number++;
    } while (data_read == FILE_BUFF_LEN);

    f_close(&FatfsFile_);
  }

  if (f_open(&FatfsFile_, BOOTLOADER_LOG_NAME, FA_WRITE | FA_OPEN_APPEND) == FR_OK)
  {
    UINT data_to_write;
    UINT data_written;

    if (success)
    {
      data_to_write = sprintf((char *)sram_program,
                              "%d. Successfully flashed file \"%s\" to address 0x%08lX\n", log_number, attempted_file, address);
    }
    else
    {
      data_to_write = sprintf((char *)sram_program,
                              "%d. Encountered error when attempting to flash \"%s\" to address 0x%08lX: %s\n", log_number, attempted_file, address, message);
    }

    f_write(&FatfsFile_, sram_program, data_to_write, &data_written);
    f_close(&FatfsFile_);
  }
}

Bootloader::FatfsResult Bootloader::EnsureValidBinary(size_t file_size, System::MemoryRegion *mem)
{
  // right now, we're just expecting the raw binary
  uint32_t stack_ptr;
  uint32_t entry_point;
  UINT read;
  f_read(&FatfsFile_, &stack_ptr, sizeof(uint32_t), &read);
  f_read(&FatfsFile_, &entry_point, sizeof(uint32_t), &read);

  // The -1 places the stack_ptr within the actual memory space
  auto stack_location = System::GetMemoryRegion(stack_ptr - 1);
  if (stack_location == System::QSPI || stack_location == System::INTERNAL_FLASH || stack_location == System::INVALID_ADDRESS)
  {
    return FatfsResult::ERROR; // no need to rewind if the file isn't valid
  }

  // verifying that a valid memory space is used
  *mem = System::GetMemoryRegion(entry_point);

  FatfsResult valid = FatfsResult::PRESENT;
  if (*mem == System::INVALID_ADDRESS || *mem == System::INTERNAL_FLASH)
    valid = FatfsResult::ERROR;

  // Verifying that the sizes match up
  switch (*mem)
  {
  case System::SRAM_D1:
    // if (file_size > System::kSramEnd - System::kSramStart)
    //   valid = false;
    break;
  case System::QSPI:
    // if (file_size > System::kQspiEnd - System::kQspiStart)
    //   valid = false;
    break;
  default:
    valid = FatfsResult::ERROR;
    break;
  }

  f_rewind(&FatfsFile_);

  // Performing a binary compare
  bool identical = true;
  UINT data_read;
  uint32_t data_written = 0;
  uint8_t *qspi_ptr = (uint8_t *)(System::kQspiBootloaderOffset + QSPI_INITIAL);
  do
  {
    f_read(&FatfsFile_, sram_program, FILE_BUFF_LEN, &data_read);

    for (size_t i = 0; i < data_read; i++)
    {
      if (sram_program[i] != qspi_ptr[data_written + i])
      {
        identical = false;
        break;
      }
    }

    if (!identical)
      break;

    data_written += data_read;
  } while (data_read == FILE_BUFF_LEN);

  f_rewind(&FatfsFile_);

  if (identical)
    valid = FatfsResult::ALREADY_LOADED;

  return valid;
}

Bootloader::FatfsResult Bootloader::LoadFAT(FILINFO *info)
{
  size_t file_size = info->fsize;

  if (f_open(&FatfsFile_, info->fname, FA_OPEN_EXISTING | FA_READ) != FR_OK)
  {
    f_close(&FatfsFile_);
    UpdateLog(false, info->fname, System::kQspiBootloaderOffset, "unable to open file");
    return FatfsResult::ERROR;
  }

  System::MemoryRegion mem;

  FatfsResult binary_check = EnsureValidBinary(file_size, &mem);

  if (binary_check == FatfsResult::ALREADY_LOADED)
  {
    // No need to log this case (?)
    return ALREADY_LOADED;
  }

  if (binary_check == FatfsResult::PRESENT)
  {
    // Check if DFU is occurring
    if (dfu.GetDfuInitiated())
    {
      // Simply abort
      return ABSENT;
    }
    // Indicate that binary is being flashed
    downloading_binary_ = true;
    // Ensure DFU can't interrupt
    DeinitDFU();

    // Write file data to QSPI
    UINT data_read;
    uint32_t data_written = 0;

    do
    {

      if (data_written % PAGE_SIZE == 0)
      {
        // hw_->qspi.Erase(System::kQspiBootloaderOffset + data_written, System::kQspiBootloaderOffset + data_written + PAGE_SIZE);
        qspi_->Erase(System::kQspiBootloaderOffset + data_written, System::kQspiBootloaderOffset + data_written + PAGE_SIZE);
      }
      f_read(&FatfsFile_, sram_program, FILE_BUFF_LEN, &data_read);

      // // Ensuring the memory isn't overrun
      // switch (mem)
      // {
      //   case System::AXI_SRAM:
      //     if (data_written + data_read >= System::kSramEnd - System::kSramStart)
      //       return Result::ERR;
      //     break;
      //   case System::QSPI:
      //     if (data_written + data_read >= System::kQspiEnd - System::kQspiStart)
      //       return Result::ERR;
      //     break;
      //   default:
      //     return Result::ERR;
      // }

      // hw_->qspi.Write(System::kQspiBootloaderOffset + data_written, data_read, sram_program);
      qspi_->Write(System::kQspiBootloaderOffset + data_written, data_read, sram_program);
      data_written += data_read;
    } while (data_read == FILE_BUFF_LEN);

    f_close(&FatfsFile_);
    UpdateLog(true, info->fname, System::kQspiBootloaderOffset, "");

    return FatfsResult::PRESENT;
  }
  else
  {
    f_close(&FatfsFile_);
    UpdateLog(false, info->fname, System::kQspiBootloaderOffset, "file does not contain executable code");
    return FatfsResult::ERROR;
  }

  return FatfsResult::PRESENT;
}

Bootloader::FatfsResult Bootloader::SearchBin()
{
  // Mount Media
  if (f_mount(FatFS_Obj_, FatFS_Path_, 1) == FR_OK)
  {
    DIR dir;
    FILINFO info;
    FRESULT result = FR_OK;

    if (f_opendir(&dir, FatFS_Path_) != FR_OK)
      return FatfsResult::ERROR;

    if (f_chdrive(FatFS_Path_) != FR_OK)
      return FatfsResult::ERROR;

    do
    {
      result = f_readdir(&dir, &info);
      // Exit if bad read or NULL fname
      if (result != FR_OK || info.fname[0] == 0)
        break;
      // Skip if its a directory or a hidden file.
      if (info.fattrib & (AM_HID | AM_DIR))
        continue;

      if (strstr(info.fname, ".bin") || strstr(info.fname, ".BIN"))
      {
        auto status = LoadFAT(&info);
        f_closedir(&dir);
        return status;
      }
    } while (result == FR_OK);

    f_closedir(&dir);
  }

  return FatfsResult::ABSENT;
}

void Bootloader::DeinitFatfs()
{
  // TODO -- add sd deinit
#if !DSY_DFU_USE_EXT_USB
  msd_.Deinit();
#endif
}
