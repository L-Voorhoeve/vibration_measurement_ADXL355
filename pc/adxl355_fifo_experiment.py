import argparse
import binascii
import json
import struct
import time
from datetime import datetime
from pathlib import Path

SYNC = b"\xA5\x5A\xC3\x3C"
SAMPLES_PER_BLOCK = 16
LOCATIONS_PER_BLOCK = SAMPLES_PER_BLOCK * 3
FIFO_CAPACITY = 96
PAYLOAD_OFFSET = 32
PAYLOAD_SIZE = SAMPLES_PER_BLOCK * 9
CRC_OFFSET = PAYLOAD_OFFSET + PAYLOAD_SIZE
PACKET_SIZE = CRC_OFFSET + 4
SCALE = 256000.0

FLAG_DATA_RDY = 0x01
FLAG_FIFO_FULL = 0x02
FLAG_OVERFLOW_EVENT = 0x04
FLAG_OVERFLOW_SEEN = 0x08
FLAG_SHORT_WRITE = 0x10
FLAG_CONTROLLED_START = 0x20
FLAG_PRE_START_OVERFLOW = 0x40
FLAG_WRITE_TIMING_VALID = 0x80
START_COMMAND = b"S"


def fifo_read_duration(block):
    return (block["fifo_end_us"] - block["start_us"]) & 0xFFFFFFFF


def status_read_duration(block):
    return (block["end_us"] - block["fifo_end_us"]) & 0xFFFFFFFF


def write_timing_for_block(blocks, index):
    if index + 1 >= len(blocks):
        return None
    block = blocks[index]
    following = blocks[index + 1]
    if not following["flags"] & FLAG_WRITE_TIMING_VALID:
        return None
    if following["block_sequence"] != ((block["block_sequence"] + 1) & 0xFFFF):
        return None
    return {
        "write_start_us": following["prev_write_start_us"],
        "write_end_us": following["prev_write_end_us"],
        "pack_crc_us": (
            following["prev_write_start_us"] - block["end_us"]
        ) & 0xFFFFFFFF,
        "usb_write_us": (
            following["prev_write_end_us"] - following["prev_write_start_us"]
        ) & 0xFFFFFFFF,
        "post_write_us": (
            following["start_us"] - following["prev_write_end_us"]
        ) & 0xFFFFFFFF,
    }


def max_timing_index(write_timings, key):
    indices = [
        index for index, timing in enumerate(write_timings) if timing is not None
    ]
    if not indices:
        return None
    return max(indices, key=lambda index: write_timings[index][key])


def parse_packet(packet):
    if len(packet) != PACKET_SIZE:
        raise ValueError("incorrect packet length")
    if packet[:4] != SYNC:
        raise ValueError("incorrect sync word")
    expected_crc = struct.unpack_from("<I", packet, CRC_OFFSET)[0]
    actual_crc = binascii.crc32(packet[4:CRC_OFFSET]) & 0xFFFFFFFF
    if actual_crc != expected_crc:
        raise ValueError("CRC mismatch")

    block_sequence = struct.unpack_from("<H", packet, 4)[0]
    fifo_entries = packet[6]
    flags = packet[7]
    (
        first_sequence,
        start_us,
        fifo_end_us,
        end_us,
        prev_write_start_us,
        prev_write_end_us,
    ) = struct.unpack_from("<IIIIII", packet, 8)
    if not LOCATIONS_PER_BLOCK <= fifo_entries <= FIFO_CAPACITY:
        raise ValueError("invalid pre-burst FIFO entry count")

    raw = packet[PAYLOAD_OFFSET:CRC_OFFSET]
    values = []
    marker_ok = True
    empty_ok = True
    for sample_index in range(SAMPLES_PER_BLOCK):
        axes = []
        sample_offset = sample_index * 9
        for axis in range(3):
            offset = sample_offset + axis * 3
            third = raw[offset + 2]
            if third & 0x02:
                empty_ok = False
            if bool(third & 0x01) != (axis == 0):
                marker_ok = False
            word = (raw[offset] << 16) | (raw[offset + 1] << 8) | third
            value = (word >> 4) & 0xFFFFF
            if value & 0x80000:
                value -= 0x100000
            axes.append(value)
        values.append(axes)

    return {
        "block_sequence": block_sequence,
        "fifo_entries": fifo_entries,
        "first_sequence": first_sequence,
        "start_us": start_us,
        "fifo_end_us": fifo_end_us,
        "end_us": end_us,
        "prev_write_start_us": prev_write_start_us,
        "prev_write_end_us": prev_write_end_us,
        "flags": flags,
        "raw": raw,
        "values": values,
        "marker_ok": marker_ok,
        "empty_ok": empty_ok,
        "valid": marker_ok and empty_ok,
    }


class PacketBuffer:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_packets = 0
        self.resync_bytes = 0

    def _retain_sync_prefix(self):
        keep = 0
        maximum = min(len(self.buffer), len(SYNC) - 1)
        for length in range(1, maximum + 1):
            if self.buffer[-length:] == SYNC[:length]:
                keep = length
        discarded = len(self.buffer) - keep
        if keep:
            del self.buffer[:-keep]
        else:
            self.buffer.clear()
        return discarded

    def feed(self, chunk):
        self.buffer.extend(chunk)
        packets = []
        while True:
            sync_index = self.buffer.find(SYNC)
            if sync_index < 0:
                self.resync_bytes += self._retain_sync_prefix()
                break
            if sync_index:
                self.resync_bytes += sync_index
                del self.buffer[:sync_index]
            if len(self.buffer) < PACKET_SIZE:
                break
            candidate = bytes(self.buffer[:PACKET_SIZE])
            try:
                packet = parse_packet(candidate)
            except ValueError:
                self.bad_packets += 1
                del self.buffer[0]
                continue
            del self.buffer[:PACKET_SIZE]
            packets.append(packet)
        return packets


def receive_blocks(ser, seconds, timeout=5.0):
    ser.reset_input_buffer()
    written = ser.write(START_COMMAND)
    if written != len(START_COMMAND):
        raise RuntimeError("Could not send the controlled-start command to the Pico")
    ser.flush()

    stream = PacketBuffer()
    blocks = []
    started = None
    last_data = time.monotonic()
    timed_out = False
    interrupted = False

    try:
        while started is None or time.monotonic() - started < seconds:
            chunk = ser.read(4096)
            now = time.monotonic()
            if chunk:
                last_data = now
                for block in stream.feed(chunk):
                    block["received_at"] = now
                    blocks.append(block)
                    if started is None:
                        started = now
            if now - last_data >= timeout:
                if started is None:
                    raise RuntimeError(
                        "Timed out waiting for FIFO packets after the start command; "
                        "check that the matching Pico firmware is running, INT1 is "
                        "connected, and the sensor is configured"
                    )
                timed_out = True
                break
    except KeyboardInterrupt:
        interrupted = True

    return blocks, stream, timed_out, interrupted


def calculate_metrics(blocks, stream, nominal_rate, np):
    expected_block_sequence = None
    expected_sample_sequence = None
    block_sequence_gaps = 0
    sample_sequence_gaps = 0
    out_of_order_blocks = 0

    for block in blocks:
        block_sequence = block["block_sequence"]
        first_sequence = block["first_sequence"]
        if expected_block_sequence is not None:
            gap = (block_sequence - expected_block_sequence) & 0xFFFF
            if 0 < gap < 0x8000:
                block_sequence_gaps += gap
            elif gap:
                out_of_order_blocks += 1
        if expected_sample_sequence is not None:
            gap = (first_sequence - expected_sample_sequence) & 0xFFFFFFFF
            if 0 < gap < 0x80000000:
                sample_sequence_gaps += gap
            elif gap:
                out_of_order_blocks += 1
        expected_block_sequence = (block_sequence + 1) & 0xFFFF
        expected_sample_sequence = (first_sequence + SAMPLES_PER_BLOCK) & 0xFFFFFFFF

    nominal_sample_period_us = 1000000.0 / nominal_rate
    nominal_block_period_us = nominal_sample_period_us * SAMPLES_PER_BLOCK
    period_candidates = []
    long_block_intervals = 0
    long_interval_block_period_estimate = 0

    for previous, current in zip(blocks, blocks[1:]):
        block_delta = (current["block_sequence"] - previous["block_sequence"]) & 0xFFFF
        sample_delta = (current["first_sequence"] - previous["first_sequence"]) & 0xFFFFFFFF
        time_delta = (current["start_us"] - previous["start_us"]) & 0xFFFFFFFF
        if not (0 < time_delta < 0x80000000) or not (0 < sample_delta < 0x80000000):
            continue
        if block_delta == 1 and sample_delta == SAMPLES_PER_BLOCK:
            if time_delta > nominal_block_period_us * 1.5:
                long_block_intervals += 1
                long_interval_block_period_estimate += max(
                    0, int(round(time_delta / nominal_block_period_us)) - 1
                )
            if (
                previous["valid"]
                and current["valid"]
                and not ((previous["flags"] | current["flags"]) & FLAG_OVERFLOW_EVENT)
            ):
                candidate_rate = sample_delta * 1000000.0 / time_delta
                if nominal_rate * 0.5 <= candidate_rate <= nominal_rate * 2.0:
                    period_candidates.append(time_delta / sample_delta)

    if period_candidates:
        period_us = float(np.median(period_candidates))
        estimated_rate = 1000000.0 / period_us
    else:
        period_us = nominal_sample_period_us
        estimated_rate = nominal_rate

    valid_blocks = [block for block in blocks if block["valid"]]
    pc_observed_rate = 0.0
    if len(blocks) > 1:
        elapsed = blocks[-1]["received_at"] - blocks[0]["received_at"]
        if elapsed > 0:
            pc_observed_rate = (len(blocks) - 1) * SAMPLES_PER_BLOCK / elapsed

    fifo_read_durations = [fifo_read_duration(block) for block in blocks]
    status_read_durations = [status_read_duration(block) for block in blocks]
    fifo_entry_counts = [block["fifo_entries"] for block in blocks]
    write_timings = [
        write_timing_for_block(blocks, index) for index in range(len(blocks))
    ]
    pack_crc_durations = [
        timing["pack_crc_us"] for timing in write_timings if timing is not None
    ]
    usb_write_durations = [
        timing["usb_write_us"] for timing in write_timings if timing is not None
    ]
    post_write_durations = [
        timing["post_write_us"] for timing in write_timings if timing is not None
    ]
    max_pack_crc_index = max_timing_index(write_timings, "pack_crc_us")
    max_usb_write_index = max_timing_index(write_timings, "usb_write_us")
    max_post_write_index = max_timing_index(write_timings, "post_write_us")

    start_indices = [
        index for index, block in enumerate(blocks)
        if block["flags"] & FLAG_CONTROLLED_START
    ]
    overflow_event_indices = [
        index for index, block in enumerate(blocks)
        if block["flags"] & FLAG_OVERFLOW_EVENT
    ]
    start_block = blocks[start_indices[0]] if start_indices else None
    first_overflow_block = (
        blocks[overflow_event_indices[0]] if overflow_event_indices else None
    )

    metrics = {
        "blocks_received": len(blocks),
        "valid_blocks": len(valid_blocks),
        "samples_saved": len(valid_blocks) * SAMPLES_PER_BLOCK,
        "pc_observed_rate_hz": float(pc_observed_rate),
        "estimated_rate_from_clean_block_intervals_hz": float(estimated_rate),
        "estimated_sample_period_us": float(period_us),
        "block_sequence_gaps": int(block_sequence_gaps),
        "pico_sample_sequence_gaps": int(sample_sequence_gaps),
        "out_of_order_indicators": int(out_of_order_blocks),
        "long_block_intervals": int(long_block_intervals),
        "long_interval_block_period_estimate": int(long_interval_block_period_estimate),
        "median_fifo_read_us": (
            float(np.median(fifo_read_durations)) if fifo_read_durations else 0.0
        ),
        "max_fifo_read_us": max(fifo_read_durations, default=0),
        "median_status_read_us": (
            float(np.median(status_read_durations)) if status_read_durations else 0.0
        ),
        "max_status_read_us": max(status_read_durations, default=0),
        "max_fifo_entries": max(fifo_entry_counts, default=0),
        "mean_fifo_entries": (
            sum(fifo_entry_counts) / len(fifo_entry_counts) if fifo_entry_counts else 0.0
        ),
        "write_timing_blocks": len(usb_write_durations),
        "median_pack_crc_us": (
            float(np.median(pack_crc_durations)) if pack_crc_durations else 0.0
        ),
        "max_pack_crc_us": max(pack_crc_durations, default=0),
        "max_pack_crc_block_sequence": (
            blocks[max_pack_crc_index]["block_sequence"]
            if max_pack_crc_index is not None else None
        ),
        "median_usb_write_us": (
            float(np.median(usb_write_durations)) if usb_write_durations else 0.0
        ),
        "max_usb_write_us": max(usb_write_durations, default=0),
        "max_usb_write_block_sequence": (
            blocks[max_usb_write_index]["block_sequence"]
            if max_usb_write_index is not None else None
        ),
        "median_post_write_us": (
            float(np.median(post_write_durations)) if post_write_durations else 0.0
        ),
        "max_post_write_us": max(post_write_durations, default=0),
        "max_post_write_block_sequence": (
            blocks[max_post_write_index]["block_sequence"]
            if max_post_write_index is not None else None
        ),
        "controlled_start_markers": len(start_indices),
        "controlled_start_marker_seen": bool(start_indices),
        "controlled_start_block_index": start_indices[0] if start_indices else None,
        "controlled_start_block_sequence": (
            start_block["block_sequence"] if start_block is not None else None
        ),
        "controlled_start_start_us": (
            start_block["start_us"] if start_block is not None else None
        ),
        "controlled_start_flags": (
            start_block["flags"] if start_block is not None else None
        ),
        "pre_start_overflow_reported": any(
            block["flags"] & FLAG_PRE_START_OVERFLOW for block in blocks
        ),
        "fifo_overflow_event_blocks": len(overflow_event_indices),
        "first_fifo_overflow_event_index": (
            overflow_event_indices[0] if overflow_event_indices else None
        ),
        "first_fifo_overflow_event_block_sequence": (
            first_overflow_block["block_sequence"]
            if first_overflow_block is not None else None
        ),
        "first_fifo_overflow_event_start_us": (
            first_overflow_block["start_us"]
            if first_overflow_block is not None else None
        ),
        "first_fifo_overflow_event_fifo_entries": (
            first_overflow_block["fifo_entries"]
            if first_overflow_block is not None else None
        ),
        "first_fifo_overflow_event_fifo_read_us": (
            fifo_read_duration(first_overflow_block)
            if first_overflow_block is not None else None
        ),
        "first_fifo_overflow_event_status_read_us": (
            status_read_duration(first_overflow_block)
            if first_overflow_block is not None else None
        ),
        "fifo_overflow_seen": any(
            block["flags"] & (FLAG_OVERFLOW_EVENT | FLAG_OVERFLOW_SEEN) for block in blocks
        ),
        "marker_error_blocks": sum(not block["marker_ok"] for block in blocks),
        "empty_fifo_error_blocks": sum(not block["empty_ok"] for block in blocks),
        "short_write_flag_blocks": sum(bool(block["flags"] & FLAG_SHORT_WRITE) for block in blocks),
        "bad_packets": stream.bad_packets,
        "resync_bytes": stream.resync_bytes,
    }
    return metrics, valid_blocks, period_us


def make_arrays(blocks, valid_blocks, period_us, np):
    if valid_blocks:
        time_chunks = []
        offsets = (SAMPLES_PER_BLOCK - 1 - np.arange(SAMPLES_PER_BLOCK)) * period_us
        for block in valid_blocks:
            times = np.rint(block["start_us"] - offsets).astype(np.int64)
            time_chunks.append(times)
        time_int64 = np.concatenate(time_chunks)
        time_us = (time_int64 & 0xFFFFFFFF).astype(np.uint32)
        time_s = (time_int64 - time_int64[0]).astype(np.float64) / 1000000.0
        xyz_g = np.asarray(
            [block["values"] for block in valid_blocks], dtype=np.float32
        ).reshape(-1, 3) / SCALE
        xyz_g = xyz_g.astype(np.float32)
    else:
        time_int64 = np.empty(0, dtype=np.int64)
        time_us = np.empty(0, dtype=np.uint32)
        time_s = np.empty(0, dtype=np.float64)
        xyz_g = np.empty((0, 3), dtype=np.float32)

    if blocks:
        raw_payloads = np.frombuffer(
            b"".join(block["raw"] for block in blocks), dtype=np.uint8
        ).reshape(len(blocks), PAYLOAD_SIZE)
    else:
        raw_payloads = np.empty((0, PAYLOAD_SIZE), dtype=np.uint8)

    write_timings = [
        write_timing_for_block(blocks, index) for index in range(len(blocks))
    ]

    arrays = {
        "time_us": time_us,
        "time_s": time_s,
        "xyz_g": xyz_g,
        "raw_payloads": raw_payloads,
        "block_sequence": np.asarray([block["block_sequence"] for block in blocks], dtype=np.uint16),
        "block_fifo_entries": np.asarray([block["fifo_entries"] for block in blocks], dtype=np.uint8),
        "block_first_sequence": np.asarray([block["first_sequence"] for block in blocks], dtype=np.uint32),
        "block_start_us": np.asarray([block["start_us"] for block in blocks], dtype=np.uint32),
        "block_fifo_end_us": np.asarray([block["fifo_end_us"] for block in blocks], dtype=np.uint32),
        "block_end_us": np.asarray([block["end_us"] for block in blocks], dtype=np.uint32),
        "block_fifo_read_us": np.asarray(
            [fifo_read_duration(block) for block in blocks], dtype=np.uint32
        ),
        "block_status_read_us": np.asarray(
            [status_read_duration(block) for block in blocks], dtype=np.uint32
        ),
        "block_write_timing_valid": np.asarray(
            [timing is not None for timing in write_timings], dtype=bool
        ),
        "block_write_start_us": np.asarray(
            [timing["write_start_us"] if timing is not None else 0 for timing in write_timings],
            dtype=np.uint32,
        ),
        "block_write_end_us": np.asarray(
            [timing["write_end_us"] if timing is not None else 0 for timing in write_timings],
            dtype=np.uint32,
        ),
        "block_pack_crc_us": np.asarray(
            [timing["pack_crc_us"] if timing is not None else 0 for timing in write_timings],
            dtype=np.uint32,
        ),
        "block_usb_write_us": np.asarray(
            [timing["usb_write_us"] if timing is not None else 0 for timing in write_timings],
            dtype=np.uint32,
        ),
        "block_post_write_us": np.asarray(
            [timing["post_write_us"] if timing is not None else 0 for timing in write_timings],
            dtype=np.uint32,
        ),
        "block_flags": np.asarray([block["flags"] for block in blocks], dtype=np.uint8),
        "block_overflow_event": np.asarray(
            [bool(block["flags"] & FLAG_OVERFLOW_EVENT) for block in blocks], dtype=bool
        ),
        "block_controlled_start": np.asarray(
            [bool(block["flags"] & FLAG_CONTROLLED_START) for block in blocks], dtype=bool
        ),
        "block_pre_start_overflow": np.asarray(
            [bool(block["flags"] & FLAG_PRE_START_OVERFLOW) for block in blocks], dtype=bool
        ),
        "block_valid": np.asarray([block["valid"] for block in blocks], dtype=bool),
        "block_marker_ok": np.asarray([block["marker_ok"] for block in blocks], dtype=bool),
        "block_empty_ok": np.asarray([block["empty_ok"] for block in blocks], dtype=bool),
    }
    return arrays


def main():
    parser = argparse.ArgumentParser(
        description="Receive and save raw ADXL355 FIFO blocks from the experimental Pico firmware"
    )
    parser.add_argument("port", help="For example COM3 or /dev/ttyACM0")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--rate", type=float, default=4000.0, help="Nominal sensor ODR in Hz")
    parser.add_argument("--csv", action="store_true", help="Also save reconstructed-time CSV")
    parser.add_argument("--no-plot", action="store_true", help="Do not create a PNG after acquisition")
    parser.add_argument("--output-dir", default=".", help="Directory for NPZ, CSV, and PNG files")
    parser.add_argument("--timeout", type=float, default=5.0, help="Seconds without data before stopping")
    args = parser.parse_args()
    if args.seconds <= 0 or args.rate <= 0 or args.timeout <= 0:
        parser.error("--seconds, --rate, and --timeout must be positive")

    import numpy as np
    import serial

    ser = serial.Serial(
        args.port, baudrate=115200, timeout=0.05, write_timeout=5.0
    )
    try:
        blocks, stream, timed_out, interrupted = receive_blocks(
            ser, args.seconds, args.timeout
        )
    finally:
        ser.close()

    if not blocks:
        raise RuntimeError("No complete FIFO packets were received")

    metrics, valid_blocks, period_us = calculate_metrics(blocks, stream, args.rate, np)
    arrays = make_arrays(blocks, valid_blocks, period_us, np)
    metrics["nominal_rate_hz"] = float(args.rate)
    metrics["timed_out"] = bool(timed_out)
    metrics["interrupted"] = bool(interrupted)
    metrics["timestamp_note"] = (
        "block_start_us and block_end_us are Pico timestamps; "
        "time_us/time_s and CSV times are reconstructed within each block and are approximate"
    )

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = output_dir / f"adxl355_fifo_{stamp}"
    npz_path = Path(str(base) + ".npz")
    np.savez_compressed(
        npz_path,
        **arrays,
        nominal_rate_hz=np.asarray(args.rate),
        estimated_sample_period_us=np.asarray(period_us),
        metrics_json=np.asarray(json.dumps(metrics)),
        timestamp_note=np.asarray(metrics["timestamp_note"]),
    )
    print(f"Saved raw blocks and diagnostics to {npz_path}")

    sample_count = len(arrays["time_us"])
    if args.csv and sample_count:
        csv_path = Path(str(base) + ".csv")
        np.savetxt(
            csv_path,
            np.column_stack((arrays["time_s"], arrays["xyz_g"])),
            delimiter=",",
            header="time_s,x_g,y_g,z_g",
            comments="",
        )
        print(f"Saved reconstructed-time CSV to {csv_path}")

    if not args.no_plot and sample_count:
        import matplotlib.pyplot as plt

        png_path = Path(str(base) + ".png")
        step = max(1, sample_count // 5000)
        fig, ax = plt.subplots(figsize=(12, 6))
        for index, label in enumerate(("X", "Y", "Z")):
            ax.plot(
                arrays["time_s"][::step],
                arrays["xyz_g"][::step, index],
                label=label,
                linewidth=0.7,
            )
        ax.set_xlabel("Time (s), reconstructed within blocks")
        ax.set_ylabel("Acceleration (g)")
        ax.set_title(f"ADXL355 FIFO experiment — {sample_count} samples")
        ax.grid(True, alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(png_path, dpi=150)
        plt.close(fig)
        print(f"Saved plot to {png_path}")

    print(f"Blocks received: {metrics['blocks_received']}; valid XYZ blocks: {metrics['valid_blocks']}")
    print(f"Samples saved: {sample_count}")
    print(f"PC-observed rate (transport included): {metrics['pc_observed_rate_hz']:.2f} samples/s")
    print(
        "Estimated rate from clean block intervals: "
        f"{metrics['estimated_rate_from_clean_block_intervals_hz']:.2f} samples/s"
    )
    print(
        f"Block sequence gaps: {metrics['block_sequence_gaps']}; "
        f"Pico sample-sequence gaps: {metrics['pico_sample_sequence_gaps']}"
    )
    print(
        f"Long block intervals: {metrics['long_block_intervals']}; "
        "block-period estimate (not proven loss): "
        f"{metrics['long_interval_block_period_estimate']}"
    )
    print(
        f"FIFO burst read us: median {metrics['median_fifo_read_us']:.1f}, "
        f"max {metrics['max_fifo_read_us']}; STATUS read us: median "
        f"{metrics['median_status_read_us']:.1f}, max {metrics['max_status_read_us']}; "
        f"max pre-read entries {metrics['max_fifo_entries']}"
    )
    if metrics["write_timing_blocks"]:
        print(
            f"Pack/CRC us: median {metrics['median_pack_crc_us']:.1f}, "
            f"max {metrics['max_pack_crc_us']}; USB write us: median "
            f"{metrics['median_usb_write_us']:.1f}, max {metrics['max_usb_write_us']}; "
            f"post-write us: median {metrics['median_post_write_us']:.1f}, "
            f"max {metrics['max_post_write_us']}"
        )
        print(
            f"Write timing blocks: {metrics['write_timing_blocks']}; "
            f"max pack/CRC block {metrics['max_pack_crc_block_sequence']}; "
            f"max USB write block {metrics['max_usb_write_block_sequence']}; "
            f"max post-write block {metrics['max_post_write_block_sequence']}"
        )
    else:
        print(
            "Write-side timing: unavailable for these packets "
            "(asynchronous/native USB or missing timing markers)"
        )
    if metrics["controlled_start_marker_seen"]:
        print(
            "Controlled-start block: index "
            f"{metrics['controlled_start_block_index']}; sequence "
            f"{metrics['controlled_start_block_sequence']}; Pico timestamp "
            f"{metrics['controlled_start_start_us']} us; "
            f"flags 0x{metrics['controlled_start_flags']:02x}"
        )
    else:
        print(
            "WARNING: controlled-start marker not seen; "
            "ensure both updated files are installed"
        )
    print(f"Pre-start overflow reported: {metrics['pre_start_overflow_reported']}")
    if metrics["first_fifo_overflow_event_index"] is None:
        print("FIFO overflow-event blocks in received data: 0")
    else:
        print(
            "FIFO overflow-event blocks in received data: "
            f"{metrics['fifo_overflow_event_blocks']}; first at block index "
            f"{metrics['first_fifo_overflow_event_index']}, sequence "
            f"{metrics['first_fifo_overflow_event_block_sequence']}, "
            f"Pico timestamp {metrics['first_fifo_overflow_event_start_us']} us"
        )
    if metrics["first_fifo_overflow_event_index"] is not None:
        print(
            "First event read diagnostics: pre-read entries="
            f"{metrics['first_fifo_overflow_event_fifo_entries']}; FIFO burst="
            f"{metrics['first_fifo_overflow_event_fifo_read_us']} us; STATUS read="
            f"{metrics['first_fifo_overflow_event_status_read_us']} us"
        )
    print(f"Sticky overflow seen in received data: {metrics['fifo_overflow_seen']}")
    print(
        f"Marker-error blocks: {metrics['marker_error_blocks']}; "
        f"empty-FIFO-error blocks: {metrics['empty_fifo_error_blocks']}; "
        f"bad packets: {metrics['bad_packets']}; resync bytes: {metrics['resync_bytes']}"
    )
    print(f"Transport-error-flag blocks: {metrics['short_write_flag_blocks']}")
    print("Within-block timestamps are approximate; use block timestamps for gap diagnosis")

    if not valid_blocks:
        raise RuntimeError(
            "No valid XYZ blocks: FIFO alignment/empty-marker checks failed; "
            "power-cycle the Pico and sensor, check INT1, and repeat the experiment"
        )


if __name__ == "__main__":
    main()
