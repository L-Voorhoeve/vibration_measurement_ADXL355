# Vibration measurement with ADXL355

Firmware and PC tools for vibration measurements using an Analog Devices EVAL-ADXL355-PMDZ accelerometer and a Raspberry Pi Pico (RP2040).

## Experimental FIFO/raw-block acquisition

`pico/main.py` is an experimental replacement for the earlier direct DRDY-polling firmware. It tests whether reading the ADXL355 FIFO in bursts and sending raw blocks over USB reduces the MicroPython and USB load at a nominal 4 kHz ODR. It has not been hardware-tested here and does **not** promise gapless 4 kHz acquisition. The 10-second run is a diagnostic experiment.

The matching PC receiver is `pc/adxl355_fifo_experiment.py`. It uses a new binary protocol, so do not use the receiver for the earlier per-sample firmware with this firmware.

### Wiring

Keep the existing power, ground, and SPI connections. The signals used by this firmware are:

| ADXL355 signal | Raspberry Pi Pico |
| --- | --- |
| CS | GP17, physical pin 22 |
| SCK | GP18, physical pin 24 |
| MOSI | GP19, physical pin 25 |
| MISO | GP16, physical pin 21 |
| INT1, PMOD pin 7 | GP21, physical pin 27 |

Use 3.3 V logic and power. DRDY on GP20 (physical pin 26) may remain connected, but this experiment does not use it. The new connection required for the FIFO watermark experiment is **INT1 to GP21**.

### Run the 10-second experiment

1. Copy `pico/main.py` to the Pico as `main.py`, replacing the previous version.
2. Replug the Pico so the sensor also powers up in a known state. Close Thonny, `mpremote`, and any other program using its serial port.
3. On the PC, install the receiver dependencies if needed:

   ```sh
   python -m pip install pyserial numpy matplotlib
   ```

4. Run the receiver, replacing the port with the Pico's port:

   ```sh
   python pc/adxl355_fifo_experiment.py /dev/ttyACM0 --seconds 10 --rate 4000 --csv
   ```

   On Windows, use a port such as `COM3`:

   ```sh
   python pc/adxl355_fifo_experiment.py COM3 --seconds 10 --rate 4000 --csv
   ```

   Add `--no-plot` to reduce PC work during the run. The PNG is created after acquisition, not live. The NPZ is always saved; CSV and PNG are optional. Use `--output-dir` to choose their directory. Ctrl-C stops acquisition and saves the blocks received so far.

The firmware settings are `ODR_CODE = 0` (nominal 4 kHz), `RANGE_CODE = 1` (±2 g), a FIFO watermark of 48 axis locations (16 XYZ samples), and active-high INT1. The watermark and FIFO-overflow interrupts are both routed to INT1. If the ODR is changed on the Pico, also change the receiver's `--rate` value.

### Packet and saved data

Each packet is 168 bytes: a 4-byte sync word, a 16-byte header, 144 bytes of raw FIFO data (16 XYZ samples), and a 4-byte CRC32. The PC checks the CRC, the X-axis marker bits, and the empty-FIFO bits before accepting a block as valid XYZ data.

The NPZ contains:

- `raw_payloads`, `block_sequence`, `block_first_sequence`, `block_start_us`, `block_end_us`, `block_flags`, and validity masks for every CRC-valid block received.
- `xyz_g` for valid blocks, converted from signed 20-bit values using the ±2 g scale factor.
- `time_us` and `time_s` for compatibility with analysis scripts. **These per-sample times are reconstructed within each block and are approximate.** The block timestamps are measured on the Pico around the FIFO read; they are not individual sensor sample timestamps. CSV times have the same limitation.

### Interpret the run carefully

- **Block sequence gaps** count missing Pico block numbers, which can indicate USB/PC packet loss.
- **Pico sample-sequence gaps** count gaps in the Pico's block-read sequence. They do not include samples overwritten inside the sensor FIFO.
- **FIFO overflow** means the sensor overwrote its oldest data. A run with overflow is not gapless, even if the received rate looks close to 4 kHz.
- **Marker-error or empty-FIFO-error blocks** indicate invalid FIFO alignment or reads. Power-cycle the Pico and sensor, check INT1 and SPI wiring, and repeat. If no valid blocks are received, the experiment has failed rather than produced usable vibration data.
- **Long block intervals** are block-level diagnostics and are not directly comparable with the earlier per-sample `timing gaps` metric.
- **PC-observed rate** includes transport and PC scheduling. The estimated rate from clean block intervals is also diagnostic, not proof that no samples were lost.

The ADXL355 FIFO holds 96 axis locations, or 32 XYZ samples (about 8 ms at 4 kHz). A blocking USB write can still overrun it. For later FFT work, use the NPZ rather than the reconstructed-time CSV and select only continuous, clean segments after validating their timing.

### Local checks

The protocol tests use only the Python standard library:

```sh
python -m unittest discover -s tests -v
python -m py_compile pico/main.py pc/adxl355_fifo_experiment.py
```

These checks do not replace testing on the Pico and ADXL355 hardware.
