#ifndef DSY_BOOTLOADER
#define DSY_BOOTLOADER

#include <cstdint>
#include "daisy_seed.h"
#include "per/i2c.h"
#include "dfu.h"
#include "fatfs.h"

namespace daisy
{
/** @addtogroup serial
@{
*/

#define SRAM_SPACE 0x80000U
#define ITCMRAM_SPACE 0x10000U
#define PROGRAM_SPACE SRAM_SPACE + ITCMRAM_SPACE
#define EXEC_START 0x24000000U

// TODO --  also make this part of qspi
#define QSPI_INITIAL 0x90000000U

#define DSY_SRAM_EXEC __attribute__((section(".sram_exec")))
#define DSY_ITCMRAM_EXEC __attribute__((section(".itcmram_exec")))

/**
   @author Corvus Prudens
    @date 14 July, 2021

    @brief Presents a DFU device and endpoints to the USB host,
    and downloads an application if initiated within 5 seconds.
    Jumps to existing program after if present. Breathing LED indicates
    idle bootloader. An SOS pattern indicates the application is not
    correctly configured to run from the bootloader.
*/
// C-style deinit callback: takes a context pointer
typedef void (*deinit_cb_t)(void*);

class Bootloader
{
  public:
    enum Result
    {
      OK = 0,
      ERR
    };

    enum State
    {
      CHECK_SD = 0,
      CHECK_USB,
      CHECK_DFU,
      CHECK_TIMEOUT,
    };

    Bootloader() {}
    ~Bootloader() {}

    /** Initializes the Bootloader manager
     *
     *  \param seed Pointer to initialized seed hardware class
     */
  //Result Init(DaisySeed &seed, uint32_t timeout);
  // New Init accepts an optional deinit callback and context pointer
  Result Init(QSPIHandle &qspi, Pin led_pin, Pin btn_pin, uint32_t timeout, deinit_cb_t deinit_cb = nullptr, void* deinit_context = nullptr);

    /** A separate initialization for IO that takes some time.
     *  Should be called after Init and before any LoopProcess calls.
     *  This permits an immediate interface  startup so the bootloader
     *  _feels_ fast.
     */
    Result IoInit();

    /** Registers an additional momentary button that latches the
     *  bootloader into DFU mode until the next reset when pressed —
     *  identical behavior to the BOOT button. Lets a product expose
     *  "stay in the bootloader" on panel buttons when the BOOT pin
     *  isn't reachable. Call after Init() and before audio starts.
     *
     *  \param pin      GPIO the button is wired to
     *  \param polarity pressed level (default: pressed = low)
     *  \param pull     internal pull configuration (default: pull-up)
     */
    Result AddStayButton(Pin              pin,
                         Switch::Polarity polarity = Switch::POLARITY_INVERTED,
                         Switch::Pull     pull     = Switch::PULL_UP);

    /** Registers an off-MCU "stay in DFU" button that lives on a PCA9557
     *  I²C GPIO expander rather than an MCU pin — same latching behavior
     *  as AddStayButton(), but the button is read over I²C.
     *
     *  Alchemy Lab V2's B3 is wired this way (PCA9557 input IO6,
     *  active-low). Registering B3 here — instead of B1/B2 via
     *  AddStayButton() — leaves the B1+B2 boot chord free to pass through
     *  to the application, which reads it to enter calibration.
     *
     *  Brings up the I²C peripheral and puts the expander in a known state
     *  (the requested bit an input, every other line a driven output held
     *  high), then polls the button from LoopProcess(). If the expander
     *  can't be reached the feature is silently disabled and the
     *  bootloader runs normally. Call after Init().
     *
     *  \param scl     I²C clock pin              (Alchemy Lab V2: PB8)
     *  \param sda     I²C data pin               (Alchemy Lab V2: PB9)
     *  \param address PCA9557 7-bit I²C address  (Alchemy Lab V2: 0x18)
     *  \param io_bit  expander input bit (0..7) the button is wired to
     *                 (Alchemy Lab V2: 6 = IO6)
     */
    Result AddExpanderStayButton(Pin scl, Pin sda, uint8_t address, uint8_t io_bit);

    /** User-facing bootloader state, for driving board-specific
     *  indicators beyond the single status LED. */
    enum class UiState
    {
      GRACE,    /**< Grace window open; jumps to the app on timeout */
      ARMED,    /**< Latched in DFU mode until reset (button press or
                     infinite timeout) */
      UPDATING, /**< DFU transfer in progress */
      FAULT,    /**< Error blink sequence active */
    };

    /** \return the current user-facing bootloader state. */
    UiState GetUiState();

    /** Handles audio and interface related processes. Currently
     *  only updates the LED and button states, but may include
     *  audio-based firmware updating in the future.
     */
    void AudioProcess(AudioHandle::InputBuffer in, AudioHandle::OutputBuffer out, size_t size);

    /** Handles the main bootloader state machine, and jumps to
     *  the target application if the conditions are right.
     */
    void LoopProcess();

    /** Triggers an error sequence on the user LED
     *  \param error_code the number of times the LED will blink in sequence
     */
    void TriggerError(uint8_t error_code);

    Bootloader(const Bootloader &other) = default;
    Bootloader &operator=(const Bootloader &other) = default;

  private:
    Result DeInit();

    Result InitDFU();
    Result DeinitDFU();
    void LoadProgramAndJump(uint8_t error_code);
    void ManageLed();

    /** Polls the PCA9557-hosted stay button over I²C (rate-limited) and
     *  latches DFU mode on a debounced press. No-op until
     *  AddExpanderStayButton() has succeeded. */
    void PollExpanderStayButton();

    uint32_t FillTargetMemory();
    void ErrorLed();
    void HappyLed();

    void ResetTimeout() { timeout_start_ = System::GetNow(); }

    enum FatfsResult
    {
      ABSENT,
      PRESENT,
      ALREADY_LOADED,
      QUERYING,
      ERROR,
    };

    // FatFS operations
    void UpdateLog(bool success, const char *attempted_file, uint32_t address, const char *message);
    FatfsResult EnsureValidBinary(size_t file_size, System::MemoryRegion *mem);
    FatfsResult LoadFAT(FILINFO *info);
    FatfsResult SearchBin();
    FatfsResult TryLoadingSD();
    FatfsResult TryLoadingUSB();
    void DeinitFatfs();

    enum FatfsMount
    {
      NONE = 0,
      SD,
      USB,
    };

    const char *FatFS_Path_;
    FATFS *FatFS_Obj_;

    SdmmcHandler sd_;
    FatFSInterface fsi_;
    USBHostHandle msd_;

    bool sd_skip_;
    bool usb_skip_;
    FIL FatfsFile_;

    static constexpr const char *BOOTLOADER_LOG_NAME = "daisy_boot_log.txt";
    static constexpr uint32_t PAGE_SIZE = 65536;
    static constexpr uint32_t FILE_BUFF_LEN = 65536;

    static constexpr uint32_t HAPPY_BLINKS = 10;
    static constexpr uint32_t HAPPY_PERIOD_MS = 50;
    static constexpr uint32_t ERROR_PERIOD_MS = 200;

    // Originally fixed to only work on Daisy Seed
    // DaisySeed *hw_;
    // Now abstracted to work with/without LED and using QSPI pointer.
    QSPIHandle* qspi_;
  // Optional deinit callback and context supplied at Init()
  deinit_cb_t deinit_cb_;
  void* deinit_context_;
    bool has_led_;
    GPIO led_;

    DFUHandle dfu;

    State state_;

    Switch boot_button_;
    bool boot_button_pressed_;
    bool dfu_initialized_;

    static constexpr size_t kMaxStayButtons = 4;
    Switch stay_buttons_[kMaxStayButtons];
    size_t num_stay_buttons_;

    // Off-MCU "stay" button on a PCA9557 I²C expander (Alchemy Lab V2 B3).
    I2CHandle expander_i2c_;
    bool      has_expander_stay_;  // true once the expander init succeeds
    uint8_t   expander_addr_;      // PCA9557 7-bit address
    uint8_t   expander_io_bit_;    // input bit the button is wired to
    uint8_t   expander_debounce_;  // 8-sample shift register, bit0 = newest
    bool      expander_pressed_;   // debounced state, for rising-edge detect
    uint32_t  expander_poll_tick_; // last poll time (ms), for rate limiting

    bool downloading_binary_;
    bool do_error_;
    bool error_led_;
    uint32_t error_tick_;
    uint32_t error_step_;
    uint8_t error_code_;

    bool do_happy_;
    bool happy_led_;
    uint32_t happy_tick_;
    uint32_t happy_step_;

    static constexpr uint32_t sine_fid_ = 10;
    static constexpr uint32_t sine_hz_ = 1.f;
    float angle_;
    uint32_t pwm_tick_;

    uint32_t timeout_ = 2000; // 2 seconds
    uint32_t timeout_start_;
};

/** @} */

/** This function handles the bootloader startup before any other initialization
 * \param ext_qspi_cfg If left null, this will use the normal Daisy Seed QSPI pinout
 *   otherwise, the pin_config provided here will be used instead.
 * \returns Timeout length
*/
uint32_t startup_process(QSPIHandle::Config* ext_qspi_cfg=nullptr);

} // namespace daisy

#endif // DSY_BOOTLOADER
