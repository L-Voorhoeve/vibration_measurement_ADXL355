import sys
import time
import gc
import ustruct as struct
import ubinascii as binascii
from machine import Pin, SPI

ODR_CODE = 0
RANGE_CODE = 1
FIFO_WATERMARK = 48
SAMPLES_PER_BLOCK = 16
LOCATIONS_PER_BLOCK = SAMPLES_PER_BLOCK * 3
PAYLOAD_OFFSET = 32
PAYLOAD_SIZE = SAMPLES_PER_BLOCK * 9
CRC_OFFSET = PAYLOAD_OFFSET + PAYLOAD_SIZE
PACKET_SIZE = CRC_OFFSET + 4
SYNC = b"\xA5\x5A\xC3\x3C"

REG_STATUS = 0x04
REG_FIFO_ENTRIES = 0x05
REG_FIFO_DATA = 0x11
REG_FILTER = 0x28
REG_FIFO_SAMPLES = 0x29
REG_INT_MAP = 0x2A
REG_RANGE = 0x2C
REG_POWER_CTL = 0x2D
REG_DEVID_AD = 0x00
POWER_STANDBY = 0x01
POWER_MEASURE = 0x00
INT_MAP_VALUE = 0x06
STATUS_FIFO_OVR = 0x04
FLAG_OVERFLOW_EVENT = 0x04
FLAG_OVERFLOW_SEEN = 0x08
FLAG_SHORT_WRITE = 0x10
FLAG_CONTROLLED_START = 0x20
FLAG_PRE_START_OVERFLOW = 0x40
FLAG_WRITE_TIMING_VALID = 0x80
START_COMMAND = "S"
START_COMMAND_BYTES = b"S"
GC_COLLECT_THRESHOLD = 16_384
GC_MINIMUM_FREE = 4_096
GC_COLLECT_COOLDOWN_MS = 100

spi = SPI(0, baudrate=10_000_000, polarity=0, phase=0,
          sck=Pin(18), mosi=Pin(19), miso=Pin(16))
cs = Pin(17, Pin.OUT, value=1)
int1 = Pin(21, Pin.IN)
read_byte = bytearray(1)


def write_register(register, value):
    cs.value(0)
    spi.write(bytes((register << 1, value)))
    cs.value(1)


def read_with_command(command):
    cs.value(0)
    spi.write(command)
    spi.readinto(read_byte)
    cs.value(1)
    return read_byte[0]


def read_register(register):
    return read_with_command(bytes(((register << 1) | 1,)))


FIFO_ENTRIES_COMMAND = bytes(((REG_FIFO_ENTRIES << 1) | 1,))
FIFO_DATA_COMMAND = bytes(((REG_FIFO_DATA << 1) | 1,))
STATUS_COMMAND = bytes(((REG_STATUS << 1) | 1,))

packet = bytearray(PACKET_SIZE)
packet[:4] = SYNC
payload_view = memoryview(packet)[PAYLOAD_OFFSET:CRC_OFFSET]
crc_view = memoryview(packet)[4:CRC_OFFSET]
output = sys.stdout.buffer

fifo_event = 0
block_sequence = 0
sample_sequence = 0
overflow_seen = 0
overflow_pending = 0
transport_error = 0
pre_start_overflow = 0
start_pending = 0
prev_write_start_us = 0
prev_write_end_us = 0
write_timing_valid = 0
started_us = 0
last_gc_collection_ms = 0


def fifo_isr(pin):
    global fifo_event
    fifo_event = 1


def manage_gc():
    global last_gc_collection_ms

    free_bytes = gc.mem_free()
    if free_bytes >= GC_COLLECT_THRESHOLD:
        return
    now = time.ticks_ms()
    if (
        free_bytes >= GC_MINIMUM_FREE
        and time.ticks_diff(now, last_gc_collection_ms) < GC_COLLECT_COOLDOWN_MS
    ):
        return
    gc.collect()
    last_gc_collection_ms = now
    if gc.mem_free() < GC_MINIMUM_FREE:
        raise RuntimeError("GC heap guard triggered")


def send_fifo_block():
    global block_sequence, sample_sequence, overflow_seen, overflow_pending
    global transport_error, pre_start_overflow, start_pending
    global prev_write_start_us, prev_write_end_us, write_timing_valid

    entries = read_with_command(FIFO_ENTRIES_COMMAND)
    if entries < LOCATIONS_PER_BLOCK:
        status = read_with_command(STATUS_COMMAND)
        if status & STATUS_FIFO_OVR:
            overflow_seen = 1
            overflow_pending = 1
        return

    start_us = time.ticks_diff(time.ticks_us(), started_us) & 0xFFFFFFFF

    cs.value(0)
    spi.write(FIFO_DATA_COMMAND)
    spi.readinto(payload_view)
    cs.value(1)
    fifo_end_us = time.ticks_diff(time.ticks_us(), started_us) & 0xFFFFFFFF

    status = read_with_command(STATUS_COMMAND)
    end_us = time.ticks_diff(time.ticks_us(), started_us) & 0xFFFFFFFF
    manage_gc()

    if status & STATUS_FIFO_OVR:
        overflow_seen = 1
        overflow_pending = 1

    flags = status & 0x03
    if overflow_pending:
        flags |= FLAG_OVERFLOW_EVENT
    if overflow_seen:
        flags |= FLAG_OVERFLOW_SEEN
    if transport_error:
        flags |= FLAG_SHORT_WRITE
    if start_pending:
        flags |= FLAG_CONTROLLED_START
        if pre_start_overflow:
            flags |= FLAG_PRE_START_OVERFLOW
    if write_timing_valid:
        flags |= FLAG_WRITE_TIMING_VALID

    struct.pack_into(
        "<HBBIIIIII", packet, 4,
        block_sequence,
        entries,
        flags,
        sample_sequence,
        start_us,
        fifo_end_us,
        end_us,
        prev_write_start_us,
        prev_write_end_us
    )
    crc = binascii.crc32(crc_view) & 0xFFFFFFFF
    struct.pack_into("<I", packet, CRC_OFFSET, crc)

    write_start_us = time.ticks_diff(time.ticks_us(), started_us) & 0xFFFFFFFF
    written = output.write(packet)
    write_end_us = time.ticks_diff(time.ticks_us(), started_us) & 0xFFFFFFFF
    prev_write_start_us = write_start_us
    prev_write_end_us = write_end_us
    write_timing_valid = 1

    if written is None or written == PACKET_SIZE:
        overflow_pending = 0
        start_pending = 0
        pre_start_overflow = 0
    else:
        transport_error = 1

    block_sequence = (block_sequence + 1) & 0xFFFF
    sample_sequence = (sample_sequence + SAMPLES_PER_BLOCK) & 0xFFFFFFFF


def wait_for_start():
    while True:
        command = sys.stdin.read(1)
        if command == START_COMMAND or command == START_COMMAND_BYTES:
            return
        if not command:
            time.sleep_ms(1)


def start_measurement():
    global fifo_event, block_sequence, sample_sequence, overflow_seen
    global overflow_pending, transport_error, pre_start_overflow, start_pending
    global prev_write_start_us, prev_write_end_us, write_timing_valid
    global started_us, last_gc_collection_ms

    write_register(REG_POWER_CTL, POWER_STANDBY)
    status = read_with_command(STATUS_COMMAND)
    pre_start_overflow = 1 if status & STATUS_FIFO_OVR else 0
    fifo_event = 0
    block_sequence = 0
    sample_sequence = 0
    overflow_seen = 0
    overflow_pending = 0
    transport_error = 0
    start_pending = 1
    prev_write_start_us = 0
    prev_write_end_us = 0
    write_timing_valid = 0

    int1.irq(handler=fifo_isr, trigger=Pin.IRQ_RISING)
    gc.collect()
    gc.disable()
    last_gc_collection_ms = time.ticks_ms()
    started_us = time.ticks_us()
    write_register(REG_POWER_CTL, POWER_MEASURE)


write_register(REG_POWER_CTL, POWER_STANDBY)
time.sleep_ms(5)
if read_register(REG_DEVID_AD) != 0xAD:
    raise RuntimeError("ADXL355 not found; check SPI wiring and power")

write_register(REG_FILTER, ODR_CODE)
range_value = read_register(REG_RANGE)
write_register(REG_RANGE, (range_value & 0xBC) | 0x40 | RANGE_CODE)
write_register(REG_FIFO_SAMPLES, FIFO_WATERMARK)
write_register(REG_INT_MAP, INT_MAP_VALUE)

time.sleep_ms(50)
gc.collect()
wait_for_start()
start_measurement()

while True:
    if fifo_event or int1.value():
        fifo_event = 0
        send_fifo_block()
