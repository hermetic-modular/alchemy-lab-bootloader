# Daisy Bootloader — Alchemy Lab

## Summary

This is the Alchemy Lab V2 fork of the electrosmith Daisy Bootloader 
by Hermetic Modular for the Hermetic Modular Alchemy Lab Eurorack 
platform. V2 is the production version of the module.
It runs on the Daisy Seed2 DFM (STM32H750IB) mounted on the Alchemy Lab
V2 mainboard and enumerates as `Alchemy Lab` over USB DFU.

**Your Alchemy Lab ships with this installed.** You don't need to change
or adjust any of this unless you have a particular reason. Standard
user firmwares live with the Alchemy SDK, not here.

Divergences from upstream:

1. **DFU on the front-panel USB-C.** The V2 panel's USB-C port is wired
   to the Seed2 DFM's external USB pins (PB14/PB15 = USB1 OTG_HS in FS
   mode), so the default build serves DFU there (`extdfu`). The Seed2
   DFM's onboard micro-USB (PA11/PA12) remains reachable through the
   STM32 ROM bootloader for installing/recovering this bootloader, or
   via a `DSY_DFU_USE_EXT_USB=0` bench build.
2. **B3 latches update mode.** Pressing panel button B3 while the
   bootloader is running — or holding it through power-on — keeps the
   module in DFU mode until the next reset, the same behavior as the
   (unreachable) BOOT pin. B3 isn't an on-MCU GPIO like B1/B2: it hangs
   off the PCA9557 I²C expander (I²C1 = PB8/PB9, 7-bit address 0x18,
   input IO6), so the bootloader brings up I²C to read it.
   Implemented as a general `Bootloader::AddExpanderStayButton()` API.
3. **LED feedback on the panel.** All 102 WS2812 LEDs on the V2 chain
   are driven from PD11 (D26) via **TIM6 update → DMA1_Stream7 →
   GPIOD->BSRR**, rendering the bootloader state: warm-white comet per
   ring while the grace window is open, breathing rings with the B3
   accents lit once update mode is latched, a fast bright comet during
   a DFU transfer, and a red flash on errors. See
   [`shared/alchemy_leds.cpp`](shared/alchemy_leds.cpp) for the driver
   and [`bootloader/boot_linker.lds`](bootloader/boot_linker.lds) for
   the `.d2_bss` section that holds the 32 KB BSRR cell buffer in
   RAM_D2 (0x30008000+).

The program allows for firmware updates in a few ways:

- USB DFU on either the Daisy's built-in USB port, or an external port
connected to the Daisy's USB-capable pins
- Placing a file on a media drive (either SD Card, or as USB Host)

The bootloader stores firmware in the Daisy's QSPI flash starting at address
0x90040000 (256kB offset from QSPI start address).
The maximum size of a valid program will depend on how the program is compiled.
If a program is compiled for execution within the processor's internal memories
(ideal for best performance), the maximum size is 512kB with a custom linker
script. Meanwhile, a program compiled with `APP_TYPE=BOOT_QSPI` will execute the
program directly from the QSPI flash, allowing for rograms up to ~7.75MB in
size, but performance becomes more cache-dependent.

After checking for, and performing any necessary firmware updates, the bootloader
updates its state in the Daisy's backup SRAM, and does a full reset to uninitialize
any peripherals, etc. used for firmware update.
After the reset, the application will do minimal initialization to either startup the
QSPI, or to copy the binary from QSPI into SRAM for execution, and then jump to the
user firmware.

libDaisy allows users to trigger a jump back to the bootloader with control over the
timeout before booting back to the application (including an "infinite" timeout).

## Installing the bootloader

The bootloader lives in internal flash at `0x08000000`, which the STM32
**ROM** bootloader programs — and on the STM32H750 the ROM DFU only
enumerates on USB OTG_FS (PA11/PA12), i.e. the Seed2 DFM's **onboard
micro-USB**, never the front USB-C. So, once per board:

1. Plug into the Seed2 DFM's onboard micro-USB.
2. Enter the ROM bootloader: hold BOOT, tap RESET (or call
   `System::ResetToBootloader(System::BootloaderMode::STM)` from
   running firmware).
3. ```sh
   dfu-util -a 0 -s 0x08000000:leave \
     -D dist/dsy_bootloader_v6_5-alchemyv2-extdfu-2000ms.bin \
     -d ,0483:df11
   ```

The `dist/` binaries are build output (git-ignored) — generate them
first with `./ci/build_release.sh`, or after a plain `make` in
`bootloader/` point `-D` straight at the matching `bootloader/build/*.bin`.

This only rewrites internal flash; the QSPI application, presets, and
calibration records survive. Note the front USB-C cannot recover a
corrupted bootloader — keep the onboard port (or SWD) as the factory
fallback.

## Organization

- bootloader: the bootloader application source code
- cube_dfu: exports from STM32CubeMX providing USB classes that were not present
in libDaisy
- shared: the bootloader implementation, which can be used in other applications
to create customized bootloaders
- examples: example programs that are built for the bootloader
- utils: utility programs that assist in the development of the bootloader
- ci: helper scripts used for compiling multiple variants at once
- dist: latest distributable binaries in all variants of the current version of
the bootloader

## Development and Debugging

The `.vscode/` directory contains tasks for building the default configuration,
and debug configurations for the bootloader and examples.

When attempting to debug applications running on the bootloader, it is important to program the Daisy with the example using supported bootloader methods prior to attempting to launch the debugger.
At this time, the debug launch commands _do not_ program the application into the Daisy's QSPI flash, meaning the debugger may attach to out-dated, or incorrect firmware if the binary is not loaded through the bootloader first.


## Customization

There are a few ways of customizing the bootloader build:

1. Custom descriptor manufacturer/product strings
2. Custom timeouts/USB configuration
3. Custom hardware targets, etc.

### Build variables and C defines

The USB port and grace timeout are plain make variables (defaults shown;
see [`bootloader/Makefile`](bootloader/Makefile)):

```sh
make DSY_DFU_USE_EXT_USB=1 DSY_BOOT_TIMEOUT_MS=2000
```

The output name follows automatically
(`dsy_bootloader_v6_5-alchemyv2-extdfu-2000ms.bin`), or can be pinned
with `TARGET_SUFFIX=...`. The two C defines for controlling USB
descriptors are `DSY_USB_DESC_MFR_STR` and `DSY_USB_DESC_PRODUCT_STR`
(defaults: `Electrosmith` / `Alchemy Lab`), passed via `EXTRA_C_DEFS`:

```sh
#!/bin/bash

# Customize these values:
MFR_STR="My Company"
PRODUCT_STR="Thingamabob 9000"

# build the defines
EXTRA_C_DEFS=""
EXTRA_C_DEFS+=" -DDSY_USB_DESC_MFR_STR=\\\"${MFR_STR// /\\ }\\\""
EXTRA_C_DEFS+=" -DDSY_USB_DESC_PRODUCT_STR=\\\"${PRODUCT_STR// /\\ }\\\""

# build it!

root_dir=$(pwd)
cd $root_dir/bootloader
make clean;
EXTRA_C_DEFS="${EXTRA_C_DEFS}" make DSY_BOOT_TIMEOUT_MS=10
OUTBIN=$(ls build/ | grep .bin)
echo "done building: ${OUTBIN}"
cd $root_dir
```

After building, this will provide the following output:

```
Memory region         Used Size  Region Size  %age Used
           FLASH:      127044 B       128 KB     96.93%
         DTCMRAM:       18468 B       128 KB     14.09%
       SRAM_EXEC:        480 KB       480 KB    100.00%
      SRAM_SPARE:       19620 B        32 KB     59.88%
      RAM_D2_DMA:       17880 B        32 KB     54.57%
          RAM_D2:          0 GB       256 KB      0.00%
          RAM_D3:          0 GB        64 KB      0.00%
     BACKUP_SRAM:          12 B         4 KB      0.29%
    ITCMRAM_EXEC:          0 GB        64 KB      0.00%
           SDRAM:          0 GB        64 MB      0.00%
       QSPIFLASH:        576 KB      7936 KB      7.26%
arm-none-eabi-objcopy -O ihex build/dsy_bootloader_v6_4-extdfu-10ms.elf build/dsy_bootloader_v6_4-extdfu-10ms.hex
arm-none-eabi-objcopy -O binary -S build/dsy_bootloader_v6_4-extdfu-10ms.elf build/dsy_bootloader_v6_4-extdfu-10ms.bin
done building: dsy_bootloader_v6_4-extdfu-10ms.bin
```

### Custom Hardware Integration

If the build-customizations aren't enough, and you need to make further tweaks (e.g. holding a button on startup consistently entering the bootloader, etc.) these can be done by building your own application that uses the `shared/` files.

The signature for the `Bootloader::Init` method has inputs for the most commonly tweaked things:

```cpp
  Result Init(QSPIHandle &qspi, Pin led_pin, Pin btn_pin, uint32_t timeout, deinit_cb_t deinit_cb = nullptr, void* deinit_context = nullptr);
```

In most cases, the `qspi` parameter will simply be the corresponding SOMs (i.e. DaisySeed, DaisyPatchSM) qspi member.

The `led_pin` parameter is the pin used as an output to indicate bootloader state visually

The `btn_pin` parameter is the pin that will be configured as an input to read to _remain_ in the bootloader once the program is running.
Additional on-MCU panel buttons with the same latching behavior can be registered after `Init()` via `Bootloader::AddStayButton(pin, polarity, pull)`. For buttons that hang off a PCA9557 I²C expander rather than an MCU pin, `Bootloader::AddExpanderStayButton(scl, sda, address, io_bit)` brings up I²C and reads them the same way — this fork registers Alchemy Lab V2's B3 (PCA9557 IO6) that way in [`bootloader/main.cpp`](bootloader/main.cpp), deliberately leaving B1 (PB12) and B2 (PG9) unregistered so the app can use the B1+B2 chord for calibration.
If you'd like to program the bootloader to _always_ stay in the bootloader if this is held down at startup, it's possible to tweak the application flow to do so:

```cpp
const daisy::Pin kButtonPin = seed::D0;

daisy::GPIO btn;
btn.Init(kButtonPin, daisy::GPIO::Mode::INPUT, GPIO::Pull::PULLUP);

timeout_ms = startup_process(&qspi_config);
if (!btn.Read()) {
    timeout_ms = UINT32_MAX;
}

// business as usual
hw.Init(true);
boot.Init(hw.qspi, Pin(daisy::PORTC, 7), kButtonPin, timeout_ms, MyDeInitCallback, (void*)&hw);
hw.StartAudio(AudioCallback);
boot.IoInit();

while(1) {
    boot.LoopProcess();
}
```

The `timeout` param controls how long the LoopProcess method will continue to wait for updates, before automatically resetting and jumping to the application. This value is in milliseconds.
As seen above, the "infinite" timeout is done by setting this to UINT32_MAX, which is ~50 days.

The `deinit_cb` parameter takes an optional deinitialization callback with a signature `void Callback(void* context)` that is called prior to the bootloader attempting to jump to the application firmware.

The `deinit_context` is an optional parameter that will be passed to the `deinit_cb` when it is run.

### Going further

Beyond this, it is possible to add new methods of firmware update, remove existing ones, etc.

In most cases, we recommend creating a new repo for your project, and loading the DaisyBootloader as a submodule.
This lets you easily update to the latest bootloader versions while maintaining your customizations.
If your project requires modifications to the bootloader source code not possible with the existing API, we recommend creating a fork of the repo to facilitate syncronization with future changes, or even contributing enhancements to the API for improved customization.
