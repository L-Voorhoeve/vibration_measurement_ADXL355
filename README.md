# Vibration measurement with ADXL355

Firmware and PC tools for vibration measurements using an Analog Devices EVAL-ADXL355-PMDZ accelerometer and a Raspberry Pi Pico (RP2040).

## Experimental FIFO/raw-block acquisition

`pico/main.py` is an experimental replacement for the earlier direct DRDY-polling firmware. It tests whether reading the ADXL355 FIFO in bursts and sending raw blocks over USB reduces the MicroPython and USB load at a nominal 4 kHz ODR. It has not been hardware-tested here and does **not** promise gapless 4 kHz acquisition. The 10-second run is a diagnostic experiment.

The matching PC receiver is `pc/adxl355_fifo_experiment.py`. It uses a binary protocol and a controlled-start command, so install matching versions of both files. An older receiver does not start the updated Pico firmware, and an older Pico firmware does not emit the controlled-start marker.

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

1. Copy `pico/main.py` to the Pico as `main.py`, replacing the previous version. Use the matching updated `pc/adxl355_fifo_experiment.py` on the PC.
2. Close Thonny, `mpremote`, and any other program using the serial port, then replug the Pico and wait about two seconds. The firmware initializes the sensor in standby and then waits without measuring or sending packets.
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

   The receiver sends the ASCII `S` start command, and the Pico then clears its run diagnostics and starts measuring. Use one controlled start per power-up; replug the Pico before each new run.

   Add `--no-plot` to skip the post-run PNG. The PNG is created after acquisition, not live. The NPZ is always saved; CSV and PNG are optional. Use `--output-dir` to choose their directory. Ctrl-C stops acquisition and saves the blocks received so far.

The firmware settings are `ODR_CODE = 0` (nominal 4 kHz), `RANGE_CODE = 1` (±2 g), a FIFO watermark of 48 axis locations (16 XYZ samples), and active-high INT1. The watermark and FIFO-overflow interrupts are both routed to INT1. If the ODR is changed on the Pico, also change the receiver's `--rate` value.

Immediately before measurement, the controlled-start routine captures and clears the latched status, resets the block/sample sequences and run-overflow state, and marks the first transmitted block. Overflow status detected during any later FIFO poll is latched until a complete packet reports it; a short poll therefore cannot silently discard an overflow event.

### Managed-GC experiment

At controlled start, the Pico performs a collection and then disables automatic GC; automatic GC remains enabled while it waits for the PC start command. After each transmitted block's FIFO/STATUS read, `manage_gc()` checks free memory. The defaults in `pico/main.py` are:

- `GC_COLLECT_THRESHOLD = 16_384`: collect below this many free bytes once `GC_COLLECT_COOLDOWN_MS = 100` has elapsed.
- `GC_MINIMUM_FREE = 4_096`: collect immediately below this level and raise `RuntimeError("GC heap guard triggered")` if a collection cannot restore it.

Manual collection occurs after the FIFO burst has popped 48 locations. Its duration is included in the existing pack/CRC measurement, not in the FIFO-burst or STATUS-read measurements. Compare FIFO/STATUS maxima and overflow events rather than treating a large pack/CRC maximum alone as a failure.

These thresholds are starting points, not measured optima for every MicroPython build. Check `gc.mem_free()` and adjust them if collections occur on every cooldown or the heap guard stops the run. Replug the Pico after each experiment to leave managed-GC mode. Manual pauses are intentional and do not guarantee gapless acquisition. No packet-format or PC-receiver change is required.

### Packet and saved data

Each packet is 180 bytes: a 4-byte sync word, a 28-byte header, 144 bytes of raw FIFO data (16 XYZ samples), and a 4-byte CRC32. The sample count remains fixed at 16; header byte 6 contains the pre-burst `FIFO_ENTRIES` value, which the PC validates as 48–96 locations.

The header timestamps are `start_us` immediately before the FIFO burst, `fifo_end_us` immediately after the burst and before the STATUS read, and `end_us` after the STATUS read but before packet packing and USB writing. Thus, `fifo_end_us - start_us` is the FIFO-burst duration and `end_us - fifo_end_us` is the STATUS-read duration.

A packet cannot contain the timestamps of its own completed USB write. The header therefore carries `prev_write_start_us` and `prev_write_end_us` for the **previous transmitted block**, captured immediately before and after `output.write(packet)`. Flag `0x80` marks these fields as valid. The PC realigns them to the described block only when the flag is present and block sequences are consecutive; the final received block and associations across sequence gaps have no valid write timing. These diagnostics add two timer reads and eight bytes per block, so they can slightly affect the timing being measured. The PC checks the CRC, the X-axis marker bits, and the empty-FIFO bits before accepting a block as valid XYZ data.

| Flag bit | Meaning |
| --- | --- |
| `0x01` | Current DATA_RDY status. |
| `0x02` | Current FIFO-watermark status. |
| `0x04` | One or more overflow events detected since the previous completely written block. This is an event-block marker, not an exact event count. |
| `0x08` | Sticky overflow seen since the controlled start. |
| `0x10` | Sticky short-write indication. |
| `0x20` | Controlled-start marker, normally on block 0. |
| `0x40` | Overflow was already latched immediately before the controlled start; reported separately from in-run events and normally accompanied by `0x20`. |
| `0x80` | The previous-write timestamp fields are valid for the preceding transmitted block. |

The NPZ contains:

- `raw_payloads`, `block_sequence`, `block_fifo_entries`, `block_first_sequence`, `block_start_us`, `block_fifo_end_us`, `block_end_us`, `block_flags`, and validity masks for every CRC-valid block received.
- `block_fifo_read_us` and `block_status_read_us`, derived from the three read-side header timestamps for every block.
- `block_write_timing_valid`, `block_write_start_us`, `block_write_end_us`, `block_pack_crc_us`, `block_usb_write_us`, and `block_post_write_us`. These arrays are aligned to the block that performed the write, not the following packet that carried the timestamps. Invalid or unavailable measurements have `block_write_timing_valid = False` and zero duration fields.
- `block_controlled_start`, `block_pre_start_overflow`, and `block_overflow_event` masks. `metrics_json` also records the controlled-start location, median/maximum read and write durations with associated block sequences, FIFO occupancy, and the first in-run overflow-event block's index, sequence number, timestamps, entry count, and read durations.
- `xyz_g` for valid blocks, converted from signed 20-bit values using the ±2 g scale factor.
- `time_us` and `time_s` for compatibility with analysis scripts. **These per-sample times are reconstructed within each block and are approximate.** The header timestamps bracket the FIFO burst and STATUS read on the Pico; they are not individual sensor sample timestamps. CSV times have the same limitation.

For a described block, `block_pack_crc_us = block_write_start_us - block_end_us`, `block_usb_write_us = block_write_end_us - block_write_start_us`, and `block_post_write_us = following_block_start_us - block_write_end_us`. The post-write interval includes subsequent scheduling, waiting, and the next FIFO-entries read.

### Interpret the run carefully

- **Block sequence gaps** count missing Pico block numbers, which can indicate USB/PC packet loss.
- **Pico sample-sequence gaps** count gaps in the Pico's block-read sequence. They do not include samples overwritten inside the sensor FIFO.
- **Pre-start overflow** is reported separately with flag `0x40`. It describes status latched before the controlled start and is not counted as an in-run event.
- **FIFO overflow-event blocks** carry flag `0x04` and report overflow detected during the run, including events first seen during short FIFO polls. The receiver prints the first event block's index, sequence number, and Pico timestamp. Multiple events between two transmitted blocks can share one event-block marker. Any in-run overflow means the run is not verified gapless.
- **FIFO read diagnostics** separate the FIFO-burst duration from the STATUS-read duration and record pre-burst occupancy. A large FIFO-burst duration localizes a stall to the burst; a large STATUS-read duration localizes it to the following register read. High pre-burst entry counts indicate accumulated backlog. The receiver prints median/maximum values and the corresponding measurements for the first overflow-event block.
- **Write-side diagnostics** separate pack/CRC time, actual `output.write()` time, and the post-write interval. A large USB-write duration localizes a stall to the write call; a large pack/CRC duration localizes it to the preceding packet-preparation path; a large post-write interval with a short write points to subsequent scheduling or waiting. These measurements localize stalls but do not by themselves identify their root cause.
- **A missing controlled-start marker** produces a warning and means the run did not use the intended controlled-start firmware path. Check that both updated files are installed.
- **Marker-error or empty-FIFO-error blocks** indicate invalid FIFO alignment or reads. Power-cycle the Pico and sensor, check INT1 and SPI wiring, and repeat. If no valid blocks are received, the experiment has failed rather than produced usable vibration data.
- **Long block intervals** are read-timing diagnostics, not proof of missing samples and not directly comparable with the earlier per-sample `timing gaps` metric. The block-period estimate is only an indication for further inspection.
- **PC-observed rate** includes transport and PC scheduling. The estimated rate from clean block intervals is also diagnostic, not proof that no samples were lost.

The ADXL355 FIFO holds 96 axis locations, or 32 XYZ samples (about 8 ms at 4 kHz). A blocking USB write or a stalled FIFO/STATUS read can still overrun it. For later FFT work, use the NPZ rather than the reconstructed-time CSV and select only continuous, clean segments after validating their timing.

### Local checks

The protocol tests use only the Python standard library:

```sh
python -m unittest discover -s tests -v
python -m py_compile pico/main.py pc/adxl355_fifo_experiment.py
```

These checks do not replace testing on the Pico and ADXL355 hardware.
