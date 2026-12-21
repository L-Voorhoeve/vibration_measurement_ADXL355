import binascii
import importlib.util
import struct
import unittest
from pathlib import Path

MODULE_PATH = Path(__file__).parents[1] / "pc" / "adxl355_fifo_experiment.py"
SPEC = importlib.util.spec_from_file_location("adxl355_fifo_experiment", MODULE_PATH)
protocol = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(protocol)


def encode_location(value, x_marker=False, empty=False):
    word = (value & 0xFFFFF) << 4
    if x_marker:
        word |= 0x01
    if empty:
        word |= 0x02
    return bytes(((word >> 16) & 0xFF, (word >> 8) & 0xFF, word & 0xFF))


def make_packet(
    block_sequence=0, first_sequence=0, start_us=4000, end_us=None,
    flags=0, values=None, fifo_entries=48, fifo_end_us=None,
    prev_write_start_us=0, prev_write_end_us=0
):
    if fifo_end_us is None:
        fifo_end_us = start_us + 900
    if end_us is None:
        end_us = fifo_end_us + 100
    if values is None:
        values = [[sample, -sample, sample * 2] for sample in range(protocol.SAMPLES_PER_BLOCK)]
    payload = bytearray()
    for sample in values:
        for axis, value in enumerate(sample):
            payload.extend(encode_location(value, x_marker=axis == 0))
    packet = bytearray(protocol.PACKET_SIZE)
    packet[:4] = protocol.SYNC
    struct.pack_into(
        "<HBBIIIIII", packet, 4, block_sequence, fifo_entries, flags,
        first_sequence, start_us, fifo_end_us, end_us,
        prev_write_start_us, prev_write_end_us
    )
    packet[protocol.PAYLOAD_OFFSET:protocol.CRC_OFFSET] = payload
    crc = binascii.crc32(packet[4:protocol.CRC_OFFSET]) & 0xFFFFFFFF
    struct.pack_into("<I", packet, protocol.CRC_OFFSET, crc)
    return bytes(packet)


class MedianOnly:
    @staticmethod
    def median(values):
        ordered = sorted(values)
        return ordered[len(ordered) // 2]


class FakeSerial:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.writes = []
        self.input_reset = False
        self.flushed = False

    def reset_input_buffer(self):
        self.input_reset = True

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def flush(self):
        self.flushed = True

    def read(self, size):
        if self.chunks:
            return self.chunks.pop(0)
        return b""


class ProtocolTests(unittest.TestCase):
    def test_packet_layout(self):
        self.assertEqual(protocol.PACKET_SIZE, 180)
        self.assertEqual(protocol.PAYLOAD_OFFSET, 32)
        self.assertEqual(protocol.CRC_OFFSET, 176)
        self.assertEqual(struct.calcsize("<HBBIIIIII"), 28)

    def test_signed_20_bit_decoding_and_markers(self):
        values = [[0, 1, -1], [0x7FFFF, -0x80000, 123456]]
        values.extend([[0, 0, 0]] * (protocol.SAMPLES_PER_BLOCK - len(values)))
        packet = make_packet(values=values)
        parsed = protocol.parse_packet(packet)
        self.assertTrue(parsed["valid"])
        self.assertEqual(parsed["values"][:2], values[:2])

    def test_fifo_entries_and_read_timestamps(self):
        parsed = protocol.parse_packet(make_packet(
            fifo_entries=73,
            start_us=1000,
            fifo_end_us=2500,
            end_us=2700,
        ))
        self.assertEqual(parsed["fifo_entries"], 73)
        self.assertEqual(parsed["fifo_end_us"], 2500)
        self.assertEqual(protocol.fifo_read_duration(parsed), 1500)
        self.assertEqual(protocol.status_read_duration(parsed), 200)

    def test_write_timings_are_aligned_to_described_block(self):
        first = protocol.parse_packet(make_packet(
            block_sequence=10,
            first_sequence=160,
            start_us=1000,
            fifo_end_us=2000,
            end_us=2500,
        ))
        following = protocol.parse_packet(make_packet(
            block_sequence=11,
            first_sequence=176,
            start_us=6500,
            fifo_end_us=7400,
            end_us=7500,
            flags=protocol.FLAG_WRITE_TIMING_VALID,
            prev_write_start_us=3500,
            prev_write_end_us=5500,
        ))
        blocks = [first, following]
        timing = protocol.write_timing_for_block(blocks, 0)
        self.assertEqual(timing["write_start_us"], 3500)
        self.assertEqual(timing["write_end_us"], 5500)
        self.assertEqual(timing["pack_crc_us"], 1000)
        self.assertEqual(timing["usb_write_us"], 2000)
        self.assertEqual(timing["post_write_us"], 1000)
        self.assertIsNone(protocol.write_timing_for_block(blocks, 1))

        first["received_at"] = 0.0
        following["received_at"] = 0.004
        metrics, _, _ = protocol.calculate_metrics(
            blocks, protocol.PacketBuffer(), 4000.0, MedianOnly
        )
        self.assertEqual(metrics["write_timing_blocks"], 1)
        self.assertEqual(metrics["max_pack_crc_us"], 1000)
        self.assertEqual(metrics["max_pack_crc_block_sequence"], 10)
        self.assertEqual(metrics["max_usb_write_us"], 2000)
        self.assertEqual(metrics["max_usb_write_block_sequence"], 10)
        self.assertEqual(metrics["max_post_write_us"], 1000)
        self.assertEqual(metrics["max_post_write_block_sequence"], 10)

    def test_write_timing_rejects_invalid_or_nonconsecutive_blocks(self):
        first = protocol.parse_packet(make_packet(
            block_sequence=10, start_us=1000, fifo_end_us=2000, end_us=2500
        ))
        invalid = protocol.parse_packet(make_packet(
            block_sequence=11,
            start_us=6500,
            prev_write_start_us=3500,
            prev_write_end_us=5500,
        ))
        nonconsecutive = protocol.parse_packet(make_packet(
            block_sequence=12,
            start_us=6500,
            flags=protocol.FLAG_WRITE_TIMING_VALID,
            prev_write_start_us=3500,
            prev_write_end_us=5500,
        ))
        self.assertIsNone(protocol.write_timing_for_block([first, invalid], 0))
        self.assertIsNone(protocol.write_timing_for_block([first, nonconsecutive], 0))

    def test_invalid_fifo_entry_count_is_rejected(self):
        for entries in (47, 97):
            with self.subTest(entries=entries):
                with self.assertRaises(ValueError):
                    protocol.parse_packet(make_packet(fifo_entries=entries))

    def test_marker_error_is_rejected(self):
        packet = bytearray(make_packet())
        packet[protocol.PAYLOAD_OFFSET + 5] |= 0x01
        crc = binascii.crc32(packet[4:protocol.CRC_OFFSET]) & 0xFFFFFFFF
        struct.pack_into("<I", packet, protocol.CRC_OFFSET, crc)
        parsed = protocol.parse_packet(bytes(packet))
        self.assertFalse(parsed["marker_ok"])
        self.assertFalse(parsed["valid"])

    def test_empty_fifo_error_is_rejected(self):
        packet = bytearray(make_packet())
        packet[protocol.PAYLOAD_OFFSET + 2] |= 0x02
        crc = binascii.crc32(packet[4:protocol.CRC_OFFSET]) & 0xFFFFFFFF
        struct.pack_into("<I", packet, protocol.CRC_OFFSET, crc)
        parsed = protocol.parse_packet(bytes(packet))
        self.assertFalse(parsed["empty_ok"])
        self.assertFalse(parsed["valid"])

    def test_fragmented_reads_and_noise(self):
        first = make_packet(block_sequence=4, first_sequence=64)
        second = make_packet(block_sequence=5, first_sequence=80, start_us=8000)
        stream = protocol.PacketBuffer()
        parsed = []
        for byte in b"noise" + first + second:
            parsed.extend(stream.feed(bytes((byte,))))
        self.assertEqual([block["block_sequence"] for block in parsed], [4, 5])
        self.assertEqual(stream.bad_packets, 0)
        self.assertGreater(stream.resync_bytes, 0)

    def test_bad_crc_resynchronizes_to_next_packet(self):
        damaged = bytearray(make_packet(block_sequence=1))
        damaged[protocol.PAYLOAD_OFFSET] ^= 0xFF
        good = make_packet(block_sequence=2, first_sequence=16)
        stream = protocol.PacketBuffer()
        parsed = stream.feed(bytes(damaged) + good)
        self.assertEqual([block["block_sequence"] for block in parsed], [2])
        self.assertEqual(stream.bad_packets, 1)

    def test_clean_block_metrics(self):
        blocks = []
        for index in range(3):
            block = protocol.parse_packet(make_packet(
                block_sequence=index,
                first_sequence=index * protocol.SAMPLES_PER_BLOCK,
                start_us=4000 + index * 4000,
                flags=protocol.FLAG_CONTROLLED_START if index == 0 else 0,
            ))
            block["received_at"] = index * 0.004
            blocks.append(block)
        metrics, valid, period = protocol.calculate_metrics(
            blocks, protocol.PacketBuffer(), 4000.0, MedianOnly
        )
        self.assertEqual(len(valid), 3)
        self.assertEqual(metrics["block_sequence_gaps"], 0)
        self.assertEqual(metrics["pico_sample_sequence_gaps"], 0)
        self.assertEqual(period, 250.0)
        self.assertEqual(metrics["estimated_rate_from_clean_block_intervals_hz"], 4000.0)
        self.assertTrue(metrics["controlled_start_marker_seen"])
        self.assertEqual(metrics["controlled_start_block_index"], 0)
        self.assertEqual(metrics["write_timing_blocks"], 0)
        self.assertIsNone(metrics["max_pack_crc_block_sequence"])
        self.assertIsNone(metrics["max_usb_write_block_sequence"])
        self.assertIsNone(metrics["max_post_write_block_sequence"])
        self.assertEqual(metrics["fifo_overflow_event_blocks"], 0)
        self.assertIsNone(metrics["first_fifo_overflow_event_index"])
        self.assertFalse(metrics["pre_start_overflow_reported"])

    def test_sequence_gaps_are_separate_from_fifo_overflow(self):
        first = protocol.parse_packet(make_packet(
            block_sequence=0, first_sequence=0, start_us=4000
        ))
        second = protocol.parse_packet(make_packet(
            block_sequence=2, first_sequence=32, start_us=12000, flags=0x0C
        ))
        first["received_at"] = 0.0
        second["received_at"] = 0.004
        metrics, _, _ = protocol.calculate_metrics(
            [first, second], protocol.PacketBuffer(), 4000.0, MedianOnly
        )
        self.assertEqual(metrics["block_sequence_gaps"], 1)
        self.assertEqual(metrics["pico_sample_sequence_gaps"], 16)
        self.assertEqual(metrics["fifo_overflow_event_blocks"], 1)
        self.assertEqual(metrics["first_fifo_overflow_event_index"], 1)
        self.assertEqual(metrics["first_fifo_overflow_event_block_sequence"], 2)
        self.assertEqual(metrics["first_fifo_overflow_event_start_us"], 12000)
        self.assertTrue(metrics["fifo_overflow_seen"])

    def test_startup_and_in_run_overflow_are_separate(self):
        blocks = []
        for index, flags in enumerate((0x60, 0x00, 0x0C)):
            block = protocol.parse_packet(make_packet(
                block_sequence=index,
                first_sequence=index * protocol.SAMPLES_PER_BLOCK,
                start_us=4000 + index * 4000,
                flags=flags,
            ))
            block["received_at"] = index * 0.004
            blocks.append(block)
        metrics, _, _ = protocol.calculate_metrics(
            blocks, protocol.PacketBuffer(), 4000.0, MedianOnly
        )
        self.assertTrue(metrics["controlled_start_marker_seen"])
        self.assertEqual(metrics["controlled_start_block_index"], 0)
        self.assertTrue(metrics["pre_start_overflow_reported"])
        self.assertEqual(metrics["fifo_overflow_event_blocks"], 1)
        self.assertEqual(metrics["first_fifo_overflow_event_index"], 2)
        self.assertEqual(metrics["first_fifo_overflow_event_block_sequence"], 2)
        self.assertEqual(metrics["first_fifo_overflow_event_start_us"], 12000)
        self.assertEqual(metrics["first_fifo_overflow_event_fifo_entries"], 48)
        self.assertEqual(metrics["first_fifo_overflow_event_fifo_read_us"], 900)
        self.assertEqual(metrics["first_fifo_overflow_event_status_read_us"], 100)
        self.assertEqual(metrics["max_fifo_read_us"], 900)
        self.assertEqual(metrics["max_status_read_us"], 100)
        self.assertEqual(metrics["max_fifo_entries"], 48)
        self.assertTrue(metrics["fifo_overflow_seen"])

    def test_receiver_sends_controlled_start(self):
        packet = make_packet(flags=protocol.FLAG_CONTROLLED_START)
        ser = FakeSerial([packet[:7], packet[7:]])
        blocks, _, timed_out, interrupted = protocol.receive_blocks(
            ser, 0.01, 0.2
        )
        self.assertEqual(ser.writes, [protocol.START_COMMAND])
        self.assertTrue(ser.input_reset)
        self.assertTrue(ser.flushed)
        self.assertEqual(len(blocks), 1)
        self.assertTrue(blocks[0]["flags"] & protocol.FLAG_CONTROLLED_START)
        self.assertFalse(timed_out)
        self.assertFalse(interrupted)

    def test_crc_covers_header_and_payload(self):
        packet = bytearray(make_packet())
        packet[8] ^= 0x01
        with self.assertRaises(ValueError):
            protocol.parse_packet(bytes(packet))


if __name__ == "__main__":
    unittest.main()
