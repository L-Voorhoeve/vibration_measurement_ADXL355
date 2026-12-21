#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/dma.h"
#include "hardware/spi.h"
#include "tusb.h"

#define SPI_MISO_PIN 16
#define SPI_CS_PIN 17
#define SPI_SCK_PIN 18
#define SPI_MOSI_PIN 19
#define INT1_PIN 21

#define REG_STATUS 0x04
#define REG_FIFO_ENTRIES 0x05
#define REG_FIFO_DATA 0x11
#define REG_FILTER 0x28
#define REG_FIFO_SAMPLES 0x29
#define REG_INT_MAP 0x2A
#define REG_RANGE 0x2C
#define REG_POWER_CTL 0x2D
#define REG_DEVID_AD 0x00

#define ODR_CODE 0
#define RANGE_CODE 1
#define FIFO_WATERMARK 48
#define POWER_STANDBY 0x01
#define POWER_MEASURE 0x00
#define INT_MAP_VALUE 0x06
#define STATUS_FIFO_OVR 0x04

#define FLAG_OVERFLOW_EVENT 0x04
#define FLAG_OVERFLOW_SEEN 0x08
#define FLAG_TRANSPORT_ERROR 0x10
#define FLAG_CONTROLLED_START 0x20
#define FLAG_PRE_START_OVERFLOW 0x40

#define START_COMMAND 'S'

enum {
    SAMPLES_PER_BLOCK = 16,
    LOCATIONS_PER_BLOCK = SAMPLES_PER_BLOCK * 3,
    PAYLOAD_OFFSET = 32,
    PAYLOAD_SIZE = SAMPLES_PER_BLOCK * 9,
    CRC_OFFSET = PAYLOAD_OFFSET + PAYLOAD_SIZE,
    PACKET_SIZE = CRC_OFFSET + 4,
    FIFO_DMA_SIZE = PAYLOAD_SIZE + 1,
    USB_RING_SIZE = 64 * 1024
};

_Static_assert(LOCATIONS_PER_BLOCK == 48, "unexpected FIFO block size");
_Static_assert(FIFO_WATERMARK == LOCATIONS_PER_BLOCK, "watermark must match block size");
_Static_assert(PAYLOAD_OFFSET == 32, "unexpected payload offset");
_Static_assert(PAYLOAD_SIZE == 144, "unexpected payload size");
_Static_assert(CRC_OFFSET == 176, "unexpected CRC offset");
_Static_assert(PACKET_SIZE == 180, "unexpected packet size");
_Static_assert(FIFO_DMA_SIZE == 145, "unexpected DMA transfer size");

static uint8_t fifo_tx[FIFO_DMA_SIZE] = {(REG_FIFO_DATA << 1) | 1};
static uint8_t fifo_rx[FIFO_DMA_SIZE];
static uint8_t packet[PACKET_SIZE] = {0xA5, 0x5A, 0xC3, 0x3C};
static uint8_t usb_ring[USB_RING_SIZE];
static uint32_t usb_head;
static uint32_t usb_tail;
static uint32_t usb_count;

static int tx_dma_channel;
static int rx_dma_channel;
static dma_channel_config tx_dma_config;
static dma_channel_config rx_dma_config;

static bool measuring;
static uint16_t block_sequence;
static uint32_t sample_sequence;
static bool overflow_seen;
static bool overflow_pending;
static bool transport_error;
static bool pre_start_overflow;
static bool start_pending;
static uint32_t started_us;

static uint32_t elapsed_us(void) {
    return time_us_32() - started_us;
}

static void put_u16(uint8_t *destination, uint16_t value) {
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *destination, uint32_t value) {
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
    destination[2] = (uint8_t)(value >> 16);
    destination[3] = (uint8_t)(value >> 24);
}

static uint32_t crc32_ieee(const uint8_t *data, uint32_t length) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t index = 0; index < length; ++index) {
        crc ^= data[index];
        for (unsigned bit = 0; bit < 8; ++bit) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

static void usb_ring_reset(void) {
    usb_head = 0;
    usb_tail = 0;
    usb_count = 0;
}

static bool usb_ring_write(const uint8_t *data, uint32_t length) {
    if (length > USB_RING_SIZE - usb_count) {
        return false;
    }
    uint32_t first = USB_RING_SIZE - usb_head;
    if (first > length) {
        first = length;
    }
    memcpy(usb_ring + usb_head, data, first);
    memcpy(usb_ring, data + first, length - first);
    usb_head += length;
    if (usb_head >= USB_RING_SIZE) {
        usb_head -= USB_RING_SIZE;
    }
    usb_count += length;
    return true;
}

static void usb_service(void) {
    tud_task();
    if (!tud_ready() || usb_count == 0) {
        return;
    }
    uint32_t available = tud_cdc_write_available();
    if (available == 0) {
        return;
    }
    uint32_t length = usb_count;
    uint32_t contiguous = USB_RING_SIZE - usb_tail;
    if (length > contiguous) {
        length = contiguous;
    }
    if (length > available) {
        length = available;
    }
    uint32_t written = tud_cdc_write(usb_ring + usb_tail, length);
    if (written != 0) {
        usb_tail += written;
        if (usb_tail >= USB_RING_SIZE) {
            usb_tail -= USB_RING_SIZE;
        }
        usb_count -= written;
        tud_cdc_write_flush();
    }
}

static void select_sensor(bool selected) {
    gpio_put(SPI_CS_PIN, !selected);
}

static void write_register(uint8_t reg, uint8_t value) {
    uint8_t transmission[2] = {(uint8_t)(reg << 1), value};
    select_sensor(true);
    spi_write_blocking(spi0, transmission, sizeof(transmission));
    select_sensor(false);
}

static uint8_t read_register(uint8_t reg) {
    uint8_t transmission[2] = {(uint8_t)((reg << 1) | 1), 0};
    uint8_t response[2];
    select_sensor(true);
    spi_write_read_blocking(spi0, transmission, response, sizeof(transmission));
    select_sensor(false);
    return response[1];
}

static void initialize_spi(void) {
    spi_init(spi0, 10000000);
    spi_set_format(spi0, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(SPI_MISO_PIN, GPIO_FUNC_SPI);
    gpio_set_function(SPI_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(SPI_MOSI_PIN, GPIO_FUNC_SPI);
    gpio_init(SPI_CS_PIN);
    gpio_set_dir(SPI_CS_PIN, GPIO_OUT);
    gpio_put(SPI_CS_PIN, 1);
    gpio_init(INT1_PIN);
    gpio_set_dir(INT1_PIN, GPIO_IN);
}

static bool configure_sensor(void) {
    write_register(REG_POWER_CTL, POWER_STANDBY);
    sleep_ms(5);
    if (read_register(REG_DEVID_AD) != 0xAD) {
        return false;
    }
    write_register(REG_FILTER, ODR_CODE);
    uint8_t range = read_register(REG_RANGE);
    write_register(REG_RANGE, (uint8_t)((range & 0xBC) | 0x40 | RANGE_CODE));
    write_register(REG_FIFO_SAMPLES, FIFO_WATERMARK);
    write_register(REG_INT_MAP, INT_MAP_VALUE);
    sleep_ms(50);
    return true;
}

static void initialize_dma(void) {
    tx_dma_channel = dma_claim_unused_channel(true);
    rx_dma_channel = dma_claim_unused_channel(true);

    tx_dma_config = dma_channel_get_default_config((uint)tx_dma_channel);
    channel_config_set_transfer_data_size(&tx_dma_config, DMA_SIZE_8);
    channel_config_set_dreq(&tx_dma_config, spi_get_dreq(spi0, true));
    channel_config_set_read_increment(&tx_dma_config, true);
    channel_config_set_write_increment(&tx_dma_config, false);

    rx_dma_config = dma_channel_get_default_config((uint)rx_dma_channel);
    channel_config_set_transfer_data_size(&rx_dma_config, DMA_SIZE_8);
    channel_config_set_dreq(&rx_dma_config, spi_get_dreq(spi0, false));
    channel_config_set_read_increment(&rx_dma_config, false);
    channel_config_set_write_increment(&rx_dma_config, true);
}

static void read_fifo_burst(void) {
    select_sensor(true);
    dma_channel_configure(
        (uint)rx_dma_channel,
        &rx_dma_config,
        fifo_rx,
        &spi_get_hw(spi0)->dr,
        FIFO_DMA_SIZE,
        false
    );
    dma_channel_configure(
        (uint)tx_dma_channel,
        &tx_dma_config,
        &spi_get_hw(spi0)->dr,
        fifo_tx,
        FIFO_DMA_SIZE,
        false
    );
    dma_start_channel_mask((1u << tx_dma_channel) | (1u << rx_dma_channel));
    while (dma_channel_is_busy((uint)tx_dma_channel) ||
           dma_channel_is_busy((uint)rx_dma_channel)) {
        usb_service();
    }
    while (spi_is_busy(spi0)) {
        tight_loop_contents();
    }
    select_sensor(false);
}

static void start_measurement(void) {
    measuring = false;
    write_register(REG_POWER_CTL, POWER_STANDBY);
    uint8_t status = read_register(REG_STATUS);
    pre_start_overflow = (status & STATUS_FIFO_OVR) != 0;
    block_sequence = 0;
    sample_sequence = 0;
    overflow_seen = false;
    overflow_pending = false;
    transport_error = false;
    start_pending = true;
    usb_ring_reset();
    started_us = time_us_32();
    write_register(REG_POWER_CTL, POWER_MEASURE);
    measuring = true;
}

static void poll_start_command(void) {
    uint8_t commands[64];
    while (tud_cdc_available()) {
        uint32_t count = tud_cdc_read(commands, sizeof(commands));
        for (uint32_t index = 0; index < count; ++index) {
            if (commands[index] == START_COMMAND && !measuring) {
                start_measurement();
            }
        }
    }
}

static void acquire_block(void) {
    uint8_t entries = read_register(REG_FIFO_ENTRIES);
    if (entries < LOCATIONS_PER_BLOCK) {
        uint8_t status = read_register(REG_STATUS);
        if (status & STATUS_FIFO_OVR) {
            overflow_seen = true;
            overflow_pending = true;
        }
        return;
    }

    uint32_t start_us = elapsed_us();
    read_fifo_burst();
    uint32_t fifo_end_us = elapsed_us();
    uint8_t status = read_register(REG_STATUS);
    uint32_t end_us = elapsed_us();

    if (status & STATUS_FIFO_OVR) {
        overflow_seen = true;
        overflow_pending = true;
    }

    uint8_t flags = status & 0x03;
    if (overflow_pending) {
        flags |= FLAG_OVERFLOW_EVENT;
    }
    if (overflow_seen) {
        flags |= FLAG_OVERFLOW_SEEN;
    }
    if (transport_error) {
        flags |= FLAG_TRANSPORT_ERROR;
    }
    if (start_pending) {
        flags |= FLAG_CONTROLLED_START;
        if (pre_start_overflow) {
            flags |= FLAG_PRE_START_OVERFLOW;
        }
    }

    put_u16(packet + 4, block_sequence);
    packet[6] = entries;
    packet[7] = flags;
    put_u32(packet + 8, sample_sequence);
    put_u32(packet + 12, start_us);
    put_u32(packet + 16, fifo_end_us);
    put_u32(packet + 20, end_us);
    put_u32(packet + 24, 0);
    put_u32(packet + 28, 0);
    memcpy(packet + PAYLOAD_OFFSET, fifo_rx + 1, PAYLOAD_SIZE);
    put_u32(packet + CRC_OFFSET, crc32_ieee(packet + 4, CRC_OFFSET - 4));

    if (usb_ring_write(packet, PACKET_SIZE)) {
        overflow_pending = false;
        start_pending = false;
        pre_start_overflow = false;
    } else {
        transport_error = true;
    }

    block_sequence = (uint16_t)(block_sequence + 1u);
    sample_sequence += SAMPLES_PER_BLOCK;
    usb_service();
}

int main(void) {
    stdio_init_all();
    initialize_spi();
    initialize_dma();
    bool sensor_ok = configure_sensor();
    tud_init(0);

    if (!sensor_ok) {
        while (true) {
            usb_service();
        }
    }

    while (true) {
        usb_service();
        poll_start_command();
        if (measuring && gpio_get(INT1_PIN)) {
            acquire_block();
        }
    }
}
