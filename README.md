# Adafruit seesawPeripheral Library[![Build Status](https://github.com/adafruit/Adafruit_seesawPeripheral/workflows/Arduino%20Library%20CI/badge.svg)](https://github.com/adafruit/Adafruit_seesawPeripheral/actions)[![Documentation](https://github.com/adafruit/ci-arduino/blob/master/assets/doxygen_badge.svg)](http://adafruit.github.io/Adafruit_seesawPeripheral/html/index.html)

Library for making seesaw i2c peripherals in Arduino core

To install, use the Arduino Library Manager and search for 'Adafruit seesaw Peripheral' and install the library.

## Source layout

The public include remains `Adafruit_seesawPeripheral.h`. Shared protocol code
lives in `src/`, with hardware-specific code in `src/arch/avr/` and
`src/arch/stm32/`. Transform lookup tables shared by the spectrum backends live
in `src/dsp/`. The AVR FHT implementation and its original documentation remain
together in `src/arch/avr/`.

The [proposed infrared command set](IR_PROTOCOL.md) describes the byte-stream
interface under development. IR is not enabled in existing firmware.

## Example portability

The STM32 board and peripheral sketches are grouped in [examples/stm32](examples/stm32/).

General feature examples, including `example_eeprom` and the combined-feature
`example_stm32c011`, are enabled in CI for the larger tinyAVR and supported STM32
targets. Spectrum capture uses AVR FHT or the STM32 FFT backend. Product examples
keep their original board wiring and use explicitly
marked alternate pin mappings where supported on other targets.

The large NeoPixel buffers in `example_neodriver` and `example_pid5690` need
more RAM than the 8 KiB tinyAVR parts provide. NeoDriver also uses an AVR-only
activity-LED hook. `example_pid5752` needs the 24-pin tinyAVR pinout: its four
encoders, address straps, interrupt and NeoPixel need 13 GPIOs, while the
STM32C011 has only 12 header GPIOs in addition to its onboard LED.

## ATtiny416 support

Select megaTinyCore's **ATtiny416** target and start with `example_gpioonly`
or `example_adc`. It uses the same 20-pin GPIO, ADC, PWM, and debug-UART pin
mapping as ATtiny816, and reports hardware ID `0x46`. The host-side seesaw
library must recognize this ID.

The ATtiny416 has only 4 KiB flash and 256 bytes RAM. Keep serial debugging
disabled and check both memory totals before adding features. The existing
PWM example exceeds flash capacity; even GPIO plus PWM with EEPROM and
debugging disabled is too large with megaTinyCore 2.6.11. FHT and large
NeoPixel buffers require a larger chip. ATtiny416 is not in the CI matrix.

## STM32C011 core support

Select STM32duino's generic **STM32C011F6Ux** target and start with
`examples/stm32/example_stm32c011`. This backend supports GPIO direction, bulk
read/write/toggle, pull-up/pull-down selection, optional active-low GPIO change
interrupts, 12-bit ADC reads, PWM, NeoPixel, encoders, UART, EEPROM,
and an opt-in SPI controller bridge. Audio spectrum capture is described below.

The C011 default example enables GPIO, ADC, PWM, NeoPixel, EEPROM, and one
encoder, with product code 6586. Its `build_opt.h` disables the unused printf
UART and core EXTI callbacks to save RAM; GPIO changes and encoders are polled.
Compile with `--build-property upload.maximum_size=30720` to reserve EEPROM.

I2C uses PB7 (SDA) and PB6 (SCL), with address `0x49` in the example. The target
requires a 48 MHz peripheral clock and retains hardware clock stretching as a
safety fallback. Call `Adafruit_seesawPeripheral_run()` regularly to process
queued commands and sample GPIO changes. ADC replies contain the last completed
conversion; allow conversion time after selecting a channel. ADC status is zero
on success and one for an invalid channel or a conversion failure.

On C011, C031, C051, and G071, `CONFIG_ADC` also enables the internal die
temperature sensor through the standard seesaw `getTemp()` / `get_temp()` call
(`STATUS_TEMP`, signed 16.16 degrees Celsius). It uses factory calibration and
VREFINT supply compensation; C0 uses a typical slope, while G071 has two factory
calibration points. This measures chip temperature, not precision ambient
temperature. Allow 1 ms between selecting the register and reading it; an
immediate repeated START returns the previous reading. A failed conversion
retains the previous reading (zero until the first success) and sets ADC status
to one. Temperature sensing is disabled with ADC, including in FHT builds.
`examples/stm32/example_stm32_temperature` prints a reading each second on the debug
UART (PA0 TX, 115200 baud) while continuing to serve I2C.

All supported STM32 targets expose their factory-programmed 96-bit unique ID
at status base `0x00`, register `0x05` (`SEESAW_STATUS_UID`). Read 12 bytes:
UID words 0, 1, and 2 in address order, with each word sent most significant
byte first. The ID is read-only, survives resets and reflashing, and is available
without ADC or EEPROM, including in spectrum builds. No conversion delay is
needed. Host libraries without a UID helper can use a raw 12-byte register read;
the result can be displayed as a 24-digit hexadecimal serial number.

Protocol GPIO indices match the C011 breakout labels: 0–8 map to PA0–PA8,
11/12 to PA11/PA12, 14 to PC14, and 15 to the onboard PC15 LED. The LED
supports digital output and PWM. All other indices, including 9, 10, and 13,
are reserved; SWDIO and SWCLK remain available for debugging.
Only indices 0–8 and 11/12 support ADC. I2C and configured address or
interrupt pins are excluded from ordinary GPIO/ADC access. Enable
`CONFIG_INTERRUPT_PIN` only on an exposed GPIO pin; its output is open-drain.

This replaces the earlier C011 mapping of 9/10 to PA11/PA12 and 15 to PC14.
Update host sketches when installing this firmware. Pin settings for GPIO,
interrupts, address straps, UART, encoders, and SPI use these protocol numbers.
`CONFIG_I2C_SDA_PIN` and `CONFIG_I2C_SCL_PIN` still use physical STM32duino pin
constants, defaulting to `PB7` and `PB6`; their wiring has not changed.

Enable `CONFIG_PWM` (or `CONFIG_PWM_16BIT`) for PWM on indices 0–8, 11, 14, and 15.
Both settings accept 16-bit duty values, from 0 through 65535. Frequency is
shared across active PWM outputs, defaults to 1000 Hz, and accepts 1–65535 Hz;
zero is rejected. Timer resolution limits the available duty steps at high
frequencies. D3/D11 share TIM1 channel 4, D7/D14 share TIM3 channel 2, and
D8/D15 share TIM3 channel 3: use only one pin from each pair at a time.
GPIO configuration or an ADC read
releases that pin from PWM; a software reset releases all PWM outputs.
On C011, PWM uses the timer registers directly without allocating
`HardwareTimer` objects, allowing all five timers to coexist with EEPROM.

Enable `CONFIG_NEOPIXEL` for 800 kHz output through Adafruit_NeoPixel on any
valid GPIO. Set the output pin and byte length before sending SHOW. The default
`CONFIG_NEOPIXEL_BUF_MAX` is 192 bytes (64 RGB or 48 RGBW pixels); hosts provide
the bytes in the strip's color order. Lengths are clamped to that capacity, and
buffer writes preserve only the portion that fits. Storage is allocated once;
`begin()` fails if allocation fails. Software reset clears the buffer and pin
selection. SHOW releases its selected pin from PWM and temporarily masks
interrupts while sending data, delaying I2C service and GPIO-change polling.

Enable `CONFIG_ENCODER` and set `CONFIG_NUM_ENCODERS` from 1 through 4, with
`CONFIG_ENCODER0_A_PIN` / `CONFIG_ENCODER0_B_PIN` and corresponding pairs for
additional encoders. Each input must be a distinct valid GPIO. Inputs start with
pull-ups; connect a mechanical encoder's common terminal to ground. Keep these
pins configured as inputs while using the encoder.

Position and delta are signed 32-bit values. Reading either clears that
encoder's delta. With `CONFIG_INTERRUPT_PIN` configured, enable interrupts per
encoder to assert the shared active-low output while its delta is nonzero;
reading one encoder does not clear another encoder's pending interrupt. Counting
also works without an interrupt pin. `CONFIG_ENCODER_2TICKS` selects the shared
decoder's two-tick mode. Encoders are polled by `run()`, so long NeoPixel shows
or slow application code can miss transitions. Reset clears counts and interrupt
enables and samples each input's current phase.

`examples/example_uart` enables the UART bridge on PA0 (TX) and PA1 (RX),
reserved from GPIO/ADC/PWM while enabled. Use 3.3 V logic on these raw pins.
`CONFIG_UART_RX_PIN`, `CONFIG_UART_TX_PIN`, and `CONFIG_UART_SERCOM` may select
another valid hardware-serial mapping. Keep Serial debug output disabled when
using the bridge. Reset selects 9600 baud and clears buffered data and interrupt
enables; a zero baud command is ignored. RX-ready status is live, and an enabled
RX interrupt stays asserted until the receive buffer is empty. Each I2C DATA
read consumes one byte (0xFF when empty); writes can carry up to 30 bytes with
the default 32-byte command buffer. Long interrupt-masked NeoPixel shows can
lose incoming serial bytes. Check flash usage when combining features.

`examples/example_eeprom` and the C011 default example enable `CONFIG_EEPROM`.
Other sketches must enable it explicitly.
It emulates 256 bytes in the final 2 KiB flash page at `0x08007800`. Reserve that
page when linking/programming: the application, including initialized data,
must fit below it (30 KiB maximum). `begin()` fails if the application overlaps
the page or its 2 KiB RAM workspace cannot be allocated. Writes preserve the
whole page, including bytes outside the 256-byte protocol window.

Each changed write command erases/programs the page once; unchanged writes skip
the erase. Writes are deferred to `run()` and can delay I2C replies while flash
is busy. Allow completion and read back the bytes to check success. Flash has
limited endurance; avoid frequent updates, and do not interrupt power during a
write. Updates are not power-loss atomic. Software reset does not erase data.
Byte `0xFF` holds the persistent base I2C address: values `0x08`–`0x77` take
effect on the next reset before address straps are applied; other values use
`CONFIG_I2C_PERIPH_ADDR`.

### STM32 factory-ROM bootloader

The [C011 I2C bootloading demo](extras/stm32_i2c_bootloader/README.md) includes
a Nano/Uno/Metro USB-to-I2C bridge and a Python updater with flash backup,
readback verification, and EEPROM preservation.

The C011 backend enables `CONFIG_BOOTLOADER` by default. Write exactly these six
bytes in one transaction to the current seesaw I2C address:
`00 7E B0 07 10 AD`. The four-byte key spells "BOOTLOAD" in leetspeak. Shorter
commands, incorrect keys, and trailing bytes are ignored; `00 7E FF` is not
accepted. Normal seesaw software reset remains `00 7F FF`.
Define `CONFIG_BOOTLOADER 0` before including the library to omit ROM entry.

The command requests a clean reset, then enters ST's factory ROM before Arduino
initializes peripherals. No BOOT0 wire or option-byte change is needed. ROM uses
PB6/SCL and PB7/SDA at 7-bit I2C address `0x64` and speaks ST's
[AN4221 protocol](https://www.st.com/resource/en/application_note/an4221-i2c-protocol-used-in-the-stm32-bootloader-stmicroelectronics.pdf),
not seesaw commands. Use 3.3 V pull-ups on the raw bus; a 5 V host needs a
bidirectional level shifter. The breakout's QT connectors are level shifted.

Preserve the final 2 KiB EEPROM page at `0x08007800`: limit application images
to 30720 bytes, erase only the required application pages, and verify written
bytes before using ROM Go at `0x08000000`. Do not change option bytes or
mass-erase. Keep SWD recovery available if power or an update is interrupted;
this key prevents accidental entry, not unauthorized firmware updates.

## STM32C031 breakout support

The STM32C031G6U6 Rev A breakout uses the 28-pin generic **STM32C031G6Ux**
variant: 32 KiB flash, 12 KiB SRAM, and a 48 MHz peripheral clock.
`examples/stm32/example_stm32c031` enables GPIO, ADC, PWM, NeoPixel, one encoder on
PA2/PA3, EEPROM, and I2C ROM entry (product **6587**). PC14 is the active-low,
open-drain interrupt output; PB8 and PC6 are address straps. The provisional hardware ID is `0x91`;
host libraries must recognize that ID before using their normal `begin()`.
The backend supplies the missing 48 MHz `SystemClock_Config()` startup hook
for this generic variant, using the internal oscillator and HAL clock APIs.

Protocol numbers use the board-label map below, independently of STM32duino's
dense core indices. This replaces the earlier C031 bring-up numbering:

| Protocol indices | Board pins |
| --- | --- |
| 0–8 | PA0–PA8 |
| 11, 12, 15 | PA11, PA12, PA15 |
| 16, 17 | PB0, PB1 |
| 19–21 | PB3–PB5 |
| 22 | PC6 — ADDR1 in the default firmware |
| 24 | PB8 — ADDR0 in the default firmware |
| 30 | PC14 — INT in the default firmware |
| 31 | PC15 onboard LED |

These are 20 header GPIOs plus the LED before feature reservations. The default
firmware reserves D22/D24/D30, leaving 17 header GPIOs plus the LED. SWD,
I2C, reset, and all unlisted protocol numbers stay unavailable. ADC supports
0–8, 11/12, and 16/17; PWM supports every available GPIO except 12 (PA12).
These PWM groups share channels: **3/11**, **5/15**, **6/20/24/22**,
**7/21/30**, and **8/16/31**. Use only one available pin from each group at a time.

The address straps use internal pull-ups. Leave both floating for **0x49**;
ground PB8/ADDR0 for **0x4A**, PC6/ADDR1 for **0x4B**, or both for **0x4C**.
Straps are sampled at startup and software reset, and add to the base address
(including an EEPROM-configured base). Remove the corresponding configuration
defines in a custom build to reclaim INT or address pins as ordinary GPIOs.

The C011 feature rules above also apply, including the optional SPI controller
with header-configured pins. EEPROM reserves `0x08007800` and limits the
application to 30 KiB. The example's `build_opt.h` removes the unused core
printf UART and EXTI callback table; seesaw GPIO/encoder polling and I2C are
unchanged. The C031 keeps STM32duino's existing PWM implementation; its 12 KiB
RAM accommodates EEPROM, NeoPixel storage, and timer allocations.
The same BOOTLOAD key enters the C031 ROM, whose PB6/PB7 I2C address is
**0x63**, not the C011's 0x64; see
[ST AN2606](https://www.st.com/resource/en/application_note/cd00167594-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf).
The [shared I2C updater](extras/stm32_i2c_bootloader) detects the target.
Application-to-ROM entry, write/readback, and restart have passed on C031 hardware;
physical BOOT0 recovery and option-byte writes remain separate checks.

STM32duino 3.0.0 includes this variant's sources but not its board-menu entry
or linker script. Add the following to `boards.local.txt` beside that core's
`boards.txt`, preserving any existing entries. This uses the core's supplied
G6Ux variant and its existing C031 linker script; no core source changes are
needed. Restart the IDE after adding the entry.

```ini
GenC0.menu.pnum.GENERIC_C031G6UX=Generic C031G6Ux
GenC0.menu.pnum.GENERIC_C031G6UX.upload.maximum_size=32768
GenC0.menu.pnum.GENERIC_C031G6UX.upload.maximum_data_size=12288
GenC0.menu.pnum.GENERIC_C031G6UX.build.board=GENERIC_C031G6UX
GenC0.menu.pnum.GENERIC_C031G6UX.build.product_line=STM32C031xx
GenC0.menu.pnum.GENERIC_C031G6UX.build.variant=STM32C0xx/C031G(4-6)U
GenC0.menu.pnum.GENERIC_C031G6UX.build.ldscript=../C031C(4-6)(T-U)/ldscript.ld
```

Compile with the EEPROM page reserved:

```sh
arduino-cli compile --fqbn "STMicroelectronics:stm32:GenC0:pnum=GENERIC_C031G6UX,xserial=generic,usb=none,opt=oslto,dbg=none,rtlib=nano,upload_method=OpenOCDSTLink" --build-property upload.maximum_size=30720 --library . examples/stm32/example_stm32c031
```

The linker uses the 30 KiB application limit and 12 KiB RAM size. This
target-specific example is included in the C031 CI platform matrix.

## STM32C051 breakout support

The STM32C051G8U6 Rev A breakout uses the 28-pin generic **STM32C051G8Ux**
variant with 64 KiB flash, 12 KiB SRAM, and a 48 MHz internal clock. Use the
[C031 board pin table and PWM groups](#stm32c031-breakout-support) for this board
too, including **D31** for the onboard LED. Older C051 firmware used dense
Arduino pin numbers; update sketches that used those numbers before reflashing.
The stock firmware reports product **6588** and hardware ID **0x92**.

`examples/stm32/example_stm32c051` enables GPIO, ADC, PWM, NeoPixel, encoder, UART,
SPI, and EEPROM together. UART reserves PA0/PA1; the encoder uses PA2/PA3;
PC14 (D30) is the interrupt output. Leave both address pins open for **0x49**.
Ground AD0 (PB8/D24) for **0x4A**, AD1 (PC6/D22) for **0x4B**, or both for
**0x4C**, then reset. These offsets also apply to an EEPROM-configured base
address. The example selects PA4–PA7 for SPI using the
four `CONFIG_SPI_*_PIN` defines; change them for other valid pin assignments. EEPROM
uses the final 2 KiB page at **0x0800F800**, so reserve **63488 bytes** for the
application. Do not use the C011/C031 EEPROM address or image-size limit.
The bridge exposes one configured SPI bus, not multiple simultaneous buses.
Additional I2C instances on the C051 are not exposed by this backend.

The BOOTLOAD key enters ROM I2C at **0x76** on PB6/PB7. ST's C051 ROM also
initializes its SPI interfaces, so isolate attached SPI peripherals when
using the ROM loader. The ROM's I2C limit is 400 kHz; see
[ST AN2606](https://www.st.com/resource/en/application_note/cd00167594-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf).

As with C031, STM32duino 3.0.0 supplies the G8Ux source files without a menu
entry or linker script. Add this entry to the same `boards.local.txt`:

```ini
GenC0.menu.pnum.GENERIC_C051G8UX=Generic C051G8Ux
GenC0.menu.pnum.GENERIC_C051G8UX.upload.maximum_size=65536
GenC0.menu.pnum.GENERIC_C051G8UX.upload.maximum_data_size=12288
GenC0.menu.pnum.GENERIC_C051G8UX.build.board=GENERIC_C051G8UX
GenC0.menu.pnum.GENERIC_C051G8UX.build.product_line=STM32C051xx
GenC0.menu.pnum.GENERIC_C051G8UX.build.variant=STM32C0xx/C051G(6-8)U
GenC0.menu.pnum.GENERIC_C051G8UX.build.ldscript=../C051C(6-8)(T-U)/ldscript.ld
```

```sh
arduino-cli compile --fqbn "STMicroelectronics:stm32:GenC0:pnum=GENERIC_C051G8UX,xserial=generic,usb=none,opt=oslto,dbg=none,rtlib=nano,upload_method=OpenOCDSTLink" --build-property upload.maximum_size=63488 --library . examples/stm32/example_stm32c051
```

This example is included in the C051 CI platform matrix.

## STM32G071 breakout support

The STM32G071GBU6 Rev A breakout uses the standard 28-pin generic
**STM32G071GBUx** target, not the alternate **UxN** pinout. It has 128 KiB
flash and 36 KiB SRAM. STM32duino supplies its 64 MHz clock initialization;
the backend selects matching I2C timing and SPI clock limits. The provisional
hardware ID is **0x93**, which host libraries must recognize. The stock firmware
reports product **6589**.

G071 uses the C051 header numbering, including the D31 onboard LED. AD0
(PB8/D24) and AD1 (PC6/D22) select 0x49–0x4C: ground a strap and reset
to add 1 or 2 respectively. INT is PC14/D30. ADC inputs are **D0–7 and
D16/17**. PA12 and PC14/15 have no PWM. Shared timer groups are **D0/5/15**,
**D6/20**, and **D7/21**; use one PWM output from each group at a time.

**DAC:** D4/PA4 and D5/PA5 are independent, buffered analog outputs. To set
one, write `0A 01 pin high low` over I²C with a 12-bit value (0–4095,
MSB first). For example, `0A 01 04 08 00` sets D4 to half the 3.3 V supply.
Read one byte from `0A 00`: 0 = OK; 1 = invalid pin, value, or length. The
DAC capability is bit 10 in STATUS OPTIONS. Selecting GPIO, PWM, ADC, or
NeoPixel output on that pin releases its DAC; configuring SPI takes D4–D7.
Reset releases both outputs. Near the rails, the buffered output is not exact.

`examples/stm32/example_stm32g071` enables GPIO, ADC, DAC, PWM, NeoPixel, encoder, UART,
SPI, and EEPROM. Its UART is USART4 on PA0/PA1, encoder is PA2/PA3, and
interrupt output is PC14. The example selects PA4–PA7 through the four
`CONFIG_SPI_*_PIN` defines; SPI clock requests range from 250 kHz through
32 MHz. EEPROM occupies **0x0801F800**, the final 2 KiB page;
the application must fit within **129024 bytes**.

The BOOTLOAD key enters ROM I2C at **0x51** on PB6/PB7. This 28-pin package
requires ROM V11.1 or later. Check the actual ROM version before updating:
ST documents extra stretching and single-page erase precautions for V11.3.
The ROM also initializes SPI, so isolate attached SPI peripherals while
using it. See [ST AN2606](https://www.st.com/resource/en/application_note/cd00167594-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf).

This target is already present in STM32duino 3.0.0's board menu:

```sh
arduino-cli compile --fqbn "STMicroelectronics:stm32:GenG0:pnum=GENERIC_G071GBUX,xserial=generic,usb=none,opt=oslto,dbg=none,rtlib=nano,upload_method=OpenOCDSTLink" --build-property upload.maximum_size=129024 --library . examples/stm32/example_stm32g071
```

This example is included in the G071 CI platform matrix.

## I2C-to-SPI controller bridge

`examples/stm32/example_spi` enables `CONFIG_SPI` alongside GPIO, ADC, and PWM.
The experimental module at `0x13` supports all four SPI modes, either bit
order, and held chip select across bounded chunks. Use it for e-paper displays
or other SPI devices, with ordinary seesaw GPIOs for D/C, reset, or BUSY.
All raw SPI/control signals use 3.3 V logic.

Define `CONFIG_SPI_CS_PIN`, `CONFIG_SPI_SCK_PIN`, `CONFIG_SPI_MISO_PIN`, and
`CONFIG_SPI_MOSI_PIN` before including the library, as in the example. CS may
use any available GPIO; SCK/MISO/MOSI must map to one hardware SPI peripheral.
The selected pins are reserved while SPI is configured; disabling SPI releases
them. Transfers run from `run()`, not the I2C callback.
Read status and consume received data before sending another chunk. See the
[SPI protocol](SPI_PROTOCOL.md) for registers, framing, clock limits, and errors.

## STM32 audio spectrum

`examples/stm32/example_stm32_spectrum` enables the existing `CONFIG_FHT` spectrum
interface on C011, C031, C051, and G071. The STM32 implementation uses the
STM32duino core's bundled CMSIS-DSP Q15 FFT, not the AVR assembly FHT.
ADC1 is triggered by TIM3 and writes 128 evenly spaced samples through DMA1
channel 1. Call `run()` frequently to process and publish frames. There can
be gaps between frames, but I2C interrupts do not change sample spacing
within a frame.

Connect an analog microphone's DC-biased output to PA0, with signal voltage
always between ground and 3.3 V. For the Adafruit SPW2430 breakout, supply
VIN from 3.3 V and use **DC**, not AC. Set `CONFIG_FHT_PIN` before including
the library to choose another initial ADC-capable protocol GPIO index.
The selected input is reserved from ordinary GPIO commands. This mode owns
ADC1, DMA1 channel 1, and TIM3; do not also enable `CONFIG_ADC`. PWM requests
using TIM3 are rejected, while other timers remain available. SPI, encoders,
NeoPixels, and EEPROM may coexist when pins and memory permit. Microphone
channel changes cannot take pins assigned to those features or active PWM.
The C051 and G071 have more flash for feature combinations than C011/C031.
EEPROM also needs a 2 KiB RAM buffer and reserved flash page.
Spectrum plus PWM uses nearly all of the C011's 32 KiB flash, so that
combination cannot retain the final 2 KiB EEPROM page.

NeoPixel output, flash writes, and SPI transfers can delay spectrum processing
and I2C servicing; completed DMA frames remain available. FFT processing also
delays the polling-based encoder decoder, so fast encoder edges can be missed.

The existing spectrum registers are unchanged:

- `CHANNEL` selects a protocol GPIO index, not a raw STM32 ADC channel.
  Invalid, address-strap, interrupt, and UART-reserved pins are ignored.
- `RATE` accepts codes 0..31 (larger values clamp to 31). The sample rate
  is approximately `312500 / (13 + code)` Hz, rounded to a timer
  tick. The default code 12 gives exactly 12,500 Hz.
- Read `RESULTS_LOWER` (32 bytes) followed by `RESULTS_UPPER` (32 bytes).
  LOWER latches all 64 bins; UPPER returns the second half of that frame.
  Bin `k` represents `k * sample_rate / 128` Hz. At the default rate the
  bin spacing is 97.65625 Hz; bin 0 is DC and Nyquist is not returned.

Signals above half the sample rate alias into lower bins. Use an analog
low-pass filter when needed; a piezo driven by a square wave can produce
strong harmonics as well as its fundamental.

Each frame has its measured mean removed, is multiplied by 8 and a Hann
window, and is transformed with CMSIS's 1/128 scaling. Output is a
zero-floored approximation to `16 * log2(magnitude)`, in 8-bit counts,
not calibrated sound pressure or dB SPL. The AVR microphone-specific
noise and peak tables are deliberately not applied to STM32. Digital
scaling does not improve the ADC's analog resolution; a very quiet
microphone may need an external analog amplifier.
