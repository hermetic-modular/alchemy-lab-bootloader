#include "bootloader.h"
#include "daisy_seed.h"
#include "alchemy_leds.h"

using namespace daisy;

DaisySeed hw;
Bootloader boot;

// Deinit callback for DaisySeed-based build. Stops audio and de-inits the hardware.
void DaisyDeInitCallback(void* context)
{
	DaisySeed* seed = reinterpret_cast<DaisySeed*>(context);
	if (seed)
	{
		seed->StopAudio();
		seed->DeInit();
	}
}

void AudioCallback(AudioHandle::InputBuffer  in,
				   AudioHandle::OutputBuffer out,
				   size_t                    size)
{
	for (size_t i = 0; i < size; i++)
	{
		out[0][i] = out[1][i] = 0;
	}

	boot.AudioProcess(in, out, size);
}

static alchemy::LedMode LedModeFor(Bootloader::UiState state)
{
	switch (state)
	{
		case Bootloader::UiState::ARMED:    return alchemy::LedMode::kArmed;
		case Bootloader::UiState::UPDATING: return alchemy::LedMode::kUpdating;
		case Bootloader::UiState::FAULT:    return alchemy::LedMode::kFault;
		default:                            return alchemy::LedMode::kGrace;
	}
}

int main(void) {

	uint32_t timeout_ms = startup_process();

	hw.Configure();
	hw.Init(true);

	SCB_DisableDCache();

	boot.Init(hw.qspi, Pin(daisy::PORTC, 7), Pin(), timeout_ms, DaisyDeInitCallback, (void*)&hw);

	// Alchemy Lab V2 panel button B3 latches DFU mode until the next
	// reset: pressing it while the bootloader runs — or holding it
	// through power-on — keeps the bootloader alive so firmware can be
	// flashed over the front USB-C port without access to the BOOT pin.
	//
	// B3 is deliberately used here instead of B1/B2: unlike those on-MCU
	// buttons, B3 hangs off the PCA9557 I²C expander (I²C1 = PB8/PB9,
	// 7-bit addr 0x18, input IO6). Leaving B1/B2 unregistered frees the
	// B1+B2 boot chord to pass through to the application, which reads it
	// to enter calibration.
	boot.AddExpanderStayButton(Pin(daisy::PORTB, 8), // I²C1 SCL
							   Pin(daisy::PORTB, 9), // I²C1 SDA
							   0x18,                 // PCA9557 7-bit address
							   6);                   // IO6 = B3

	alchemy::LedInit();

	hw.StartAudio(AudioCallback);

	boot.IoInit();

	while(1)
	{
		boot.LoopProcess();
		alchemy::LedUpdate(System::GetNow(), LedModeFor(boot.GetUiState()));
	}
}
