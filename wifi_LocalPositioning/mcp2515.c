#include "mcp2515.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"

/* Wait ~1 ms. Inside a FreeRTOS task sleep_ms() would keep the core busy and starve
 * the other tasks pinned to it, so yield to the scheduler when it is running. */
static void wait_1ms(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) vTaskDelay(pdMS_TO_TICKS(1));
    else                                                    sleep_ms(1);
}

static inline void cs_select(void)   { gpio_put(MCP2515_PIN_CS, 0); }
static inline void cs_deselect(void) { gpio_put(MCP2515_PIN_CS, 1); }

void mcp2515_init(void)
{
    /* Keep the Zumo RGB LED clock inactive. */
    gpio_init(6);
    gpio_put(6, 0);
    gpio_set_dir(6, GPIO_OUT);
    /* Establish CS high before starting SPI. */
    gpio_init(MCP2515_PIN_CS);
    gpio_put(MCP2515_PIN_CS, 1);
    gpio_set_dir(MCP2515_PIN_CS, GPIO_OUT);

    spi_init(MCP2515_SPI_PORT, MCP2515_SPI_BAUD);
    spi_set_format(MCP2515_SPI_PORT, 8,
                   SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(MCP2515_PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(MCP2515_PIN_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(MCP2515_PIN_MOSI, GPIO_FUNC_SPI);
    gpio_init(MCP2515_PIN_INT);
    gpio_set_dir(MCP2515_PIN_INT, GPIO_IN);
    gpio_pull_up(MCP2515_PIN_INT);
    mcp2515_reset();
}

void mcp2515_reset(void) {
    uint8_t cmd = MCP2515_CMD_RESET;
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, &cmd, 1);
    cs_deselect();
    for (int i = 0; i < 10; i++) wait_1ms();
}

uint8_t mcp2515_read_register(uint8_t address) {
    uint8_t tx[3] = { MCP2515_CMD_READ, address, 0x00 };
    uint8_t rx[3];
    cs_select();
    spi_write_read_blocking(MCP2515_SPI_PORT, tx, rx, 3);
    cs_deselect();
    return rx[2];
}


void mcp2515_write_register(uint8_t address, uint8_t value) {
    uint8_t tx[3] = { MCP2515_CMD_WRITE, address, value };
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, tx, 3);
    cs_deselect();
}

void mcp2515_modify_register(uint8_t address, uint8_t mask, uint8_t value) {
    uint8_t tx[4] = { MCP2515_CMD_BIT_MODIFY, address, mask, value };
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, tx, 4);
    cs_deselect();
}

uint8_t mcp2515_read_status(void) {
    uint8_t tx[2] = { MCP2515_CMD_READ_STATUS, 0x00 };
    uint8_t rx[2];
    cs_select();
    spi_write_read_blocking(MCP2515_SPI_PORT, tx, rx, 2);
    cs_deselect();
    return rx[1];
}

bool mcp2515_set_mode(uint8_t mode)
{
    mcp2515_modify_register(MCP2515_CANCTRL,
                           MCP2515_MODE_MASK, mode);

    absolute_time_t deadline = make_timeout_time_ms(100);
    do {
        uint8_t status = mcp2515_read_register(MCP2515_CANSTAT);
        if ((status & MCP2515_MODE_MASK) == mode) {
            return true;
        }
        wait_1ms();                      // yields to other tasks under FreeRTOS
    } while (!time_reached(deadline));
    return false;
}
bool mcp2515_set_bitrate_500kbps_8mhz(void) {
    if (!mcp2515_set_mode(MCP2515_MODE_CONFIG)) {
    return false;
    }
    mcp2515_write_register(MCP2515_CNF1, 0x00);
    mcp2515_write_register(MCP2515_CNF2, 0x90);
    mcp2515_write_register(MCP2515_CNF3, 0x02);
    mcp2515_write_register(MCP2515_CANINTE, MCP2515_CANINTF_RX0IF);
    // Accept all messages, no filters/masks; BUKT (0x04): RXB0 full -> roll over to RXB1.
    mcp2515_write_register(MCP2515_RXB0CTRL, 0x64);
    mcp2515_write_register(MCP2515_RXB1CTRL, 0x60);
    return true;
}
bool mcp2515_send_message(const can_frame_t *frame) {
    if (frame->dlc > 8) return false;

    uint8_t sidh = (uint8_t)(frame->id >> 3);
    uint8_t sidl = (uint8_t)((frame->id & 0x07) << 5);
    mcp2515_write_register(MCP2515_TXB0SIDH, sidh);
    mcp2515_write_register(MCP2515_TXB0SIDL, sidl);
    // Read the ID back: if the chip is unplugged or SPI is broken, MISO reads
    // 0x00/0xFF and every later check would look like a successful send.
    if (mcp2515_read_register(MCP2515_TXB0SIDH) != sidh ||
        mcp2515_read_register(MCP2515_TXB0SIDL) != sidl) {
        return false;
    }
    // In any mode other than NORMAL nothing reaches the bus (LOOPBACK sends to itself).
    if ((mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK) != MCP2515_MODE_NORMAL &&
        (mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK) != MCP2515_MODE_LOOPBACK) {
        return false;
    }
    mcp2515_write_register(MCP2515_TXB0DLC, frame->dlc);

    for (uint8_t i = 0; i < frame->dlc; i++) {
        mcp2515_write_register(MCP2515_TXB0D0 + i, frame->data[i]);
    }
    uint8_t cmd = MCP2515_CMD_RTS_TXB0;   // request-to-send TXB0
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, &cmd, 1);
    cs_deselect();

    // Wait up to ~20 ms for TXREQ to clear (frame sent and ACKed).
    uint32_t timeout = 20;
    while (mcp2515_read_register(MCP2515_TXB0CTRL) & 0x08) {
        if (timeout == 0) {
            // Nobody ACKed (e.g. Zumo not on the bus): abort so TXB0 is free again.
            mcp2515_modify_register(MCP2515_TXB0CTRL, 0x08, 0x00);
            return false;
        }
        timeout--;
        wait_1ms();
    }
    mcp2515_modify_register(MCP2515_CANINTF, MCP2515_CANINTF_TX0IF, 0x00);
    return true;
}
bool mcp2515_message_available(void) {
    return (mcp2515_read_register(MCP2515_CANINTF) &
            (MCP2515_CANINTF_RX0IF | MCP2515_CANINTF_RX1IF)) != 0;
}
// Copies receive buffer 'off' (0 = RXB0, MCP2515_RXB1_OFFSET = RXB1) and frees it.
static void read_rx_buffer(uint8_t off, uint8_t flag, can_frame_t *frame) {
    uint8_t sidh = mcp2515_read_register(MCP2515_RXB0SIDH + off);
    uint8_t sidl = mcp2515_read_register(MCP2515_RXB0SIDL + off);
    frame->id = ((uint32_t)sidh << 3) | (sidl >> 5);

    frame->dlc = mcp2515_read_register(MCP2515_RXB0DLC + off) & 0x0F;
    if (frame->dlc > 8) frame->dlc = 8;   // never copy more than data[] holds
    for (uint8_t i = 0; i < frame->dlc; i++) {
        frame->data[i] = mcp2515_read_register(MCP2515_RXB0D0 + off + i);
    }
    mcp2515_modify_register(MCP2515_CANINTF, flag, 0x00);
}
// Reads RXB0 first (with rollover it holds the older frame), then RXB1.
bool mcp2515_read_message(can_frame_t *frame) {
    uint8_t intf = mcp2515_read_register(MCP2515_CANINTF);
    /* 0xFF = MISO stuck high (chip unplugged / bad wire): not real frames. Without this
     * check the caller's "while (read_message)" loop would never end. */
    if (intf == 0xFF) return false;
    if (intf & MCP2515_CANINTF_RX0IF) {
        read_rx_buffer(0, MCP2515_CANINTF_RX0IF, frame);
        return true;
    }
    if (intf & MCP2515_CANINTF_RX1IF) {
        read_rx_buffer(MCP2515_RXB1_OFFSET, MCP2515_CANINTF_RX1IF, frame);
        return true;
    }
    return false;
}
