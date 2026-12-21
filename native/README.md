# Native C/DMA ADXL355 firmware

This firmware targets the original Raspberry Pi Pico (RP2040) and uses the Pico SDK, DMA-driven SPI FIFO bursts, and TinyUSB CDC. It is an alternative to `pico/main.py`, not a MicroPython script. The acquisition path uses static buffers and performs no garbage collection or heap queries.

The firmware is build-verified but still requires testing on the connected ADXL355 hardware. It does not by itself prove gapless 4 kHz acquisition.

## Hardware

Use the same 3.3 V power, ground, and SPI wiring as the MicroPython version:

| ADXL355 signal | Raspberry Pi Pico |
| --- | --- |
| MISO | GP16, physical pin 21 |
| CS | GP17, physical pin 22 |
| SCK | GP18, physical pin 24 |
| MOSI | GP19, physical pin 25 |
| INT1, PMOD pin 7 | GP21, physical pin 27 |

INT1 is required. DRDY on GP20 is not used. SPI0 runs at 10 MHz in mode 0. The sensor configuration remains nominal 4 kHz ODR, ±2 g, a 48-location FIFO watermark, and active-high INT1 with watermark and overflow mapped to it.

## Build

Install CMake, a build tool such as Make or Ninja, and the `arm-none-eabi-gcc` toolchain. Clone Pico SDK 1.5.1 with its submodules, including TinyUSB:

```sh
git clone --branch 1.5.1 --recursive https://github.com/raspberrypi/pico-sdk.git /path/to/pico-sdk
```

From this repository's root, set the SDK path and build:

```sh
export PICO_SDK_PATH=/path/to/pico-sdk
cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release
cmake --build native/build --parallel
```

On Windows, set `PICO_SDK_PATH` in the build environment instead of using `export`. The resulting UF2 is `native/build/adxl355_native.uf2`.

## Flash and run

Flashing this UF2 replaces the MicroPython firmware and removes the MicroPython REPL. Keep a copy of the MicroPython UF2 and `pico/main.py` if you want to switch back.

1. Disconnect the Pico from USB. Hold **BOOTSEL**, connect USB, and release BOOTSEL when the `RPI-RP2` drive appears.
2. Copy `native/build/adxl355_native.uf2` to that drive. The Pico reboots using the native firmware.
3. Close Thonny, `mpremote`, and other programs using the serial port. Replug the Pico and wait about two seconds.
4. Run the existing PC receiver, replacing the port:

   ```sh
   python pc/adxl355_fifo_experiment.py COM4 --seconds 10 --rate 4000 --csv
   ```

   On Linux, the port is typically `/dev/ttyACM0`.

The receiver sends the ASCII `S` controlled-start command. The native firmware remains in sensor standby until it receives that command. Use one controlled start per power-up and replug before another run. If the sensor ID cannot be read during initialization, the firmware stays idle and the receiver times out; check sensor power and the SPI wiring.

To return to MicroPython, reflash the MicroPython UF2 and copy `pico/main.py` to the board as `main.py` again.

## Acquisition and USB design

Each block contains 16 XYZ samples. A full-duplex DMA transaction clocks out one FIFO-read command byte and 144 dummy bytes while receiving the command response and 144 payload bytes into static buffers. The CPU services TinyUSB while the DMA transfer completes. Small register accesses remain blocking SPI transactions.

Completed 180-byte packets enter a 64 KiB application ring buffer. The main loop drains that buffer with nonblocking `tud_cdc_write()` calls and services `tud_task()` while idle and during DMA waits. At 4 kHz, the ring holds about 1.45 seconds of packet data, and the nominal payload rate is about 45 kB/s including packet overhead.

If the application ring is full, the firmware drops the new block and sets sticky flag `0x10`. Resulting block/sample sequence gaps and this flag indicate transport loss. A persistent PC or USB stall can still fill the ring, and any acquisition stall longer than the sensor FIFO's approximately 8 ms capacity can still overflow the ADXL355 FIFO.

## Packet compatibility and diagnostics

The native firmware uses the existing 180-byte packet layout, sync word, payload, and CRC32, so the current PC receiver and NPZ/CSV outputs remain compatible. Read-side timestamps, FIFO occupancy, block/sample sequences, controlled-start markers, and overflow reporting retain their meanings.

Native USB transmission is asynchronous. The firmware therefore leaves `prev_write_start_us` and `prev_write_end_us` at zero and never sets flag `0x80`. The PC reports write-side timing as unavailable rather than treating ring-buffer enqueue time as a completed USB write. Flag `0x10` means a short write in the MicroPython firmware and an application-ring overflow/dropped block in the native firmware.

Check the run for sequence gaps, FIFO overflow events, marker/empty-FIFO errors, bad packets, and transport-error flags before using the data for FFT analysis. A clean run is required to support a gapless-acquisition claim.
