/*
 * mcp2515.c - Minimal MCP2515 CAN controller driver over SPI (RP2040 / Pico SDK).
 *
 * Every transaction follows the same pattern:
 *   CS low -> send instruction byte -> send address/data bytes -> CS high
 */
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

/* Chip select is active low and driven by software (not by the SPI peripheral),
 * so a whole multi-byte transaction stays inside one CS-low window. */
static inline void cs_select(void)   { gpio_put(MCP2515_PIN_CS, 0); }
static inline void cs_deselect(void) { gpio_put(MCP2515_PIN_CS, 1); }

/* Configure the pins and SPI peripheral, then reset the MCP2515.
 * After this the chip is in configuration mode. */
void mcp2515_init(void)
{
    /* Keep the Zumo RGB LED clock inactive.
     * On the Zumo 2040 the RGB LEDs share GP3 (our MOSI) as their data line and use
     * GP6 as their clock. Holding GP6 low stops SPI traffic from changing the LEDs. */
    gpio_init(6);
    gpio_put(6, 0);
    gpio_set_dir(6, GPIO_OUT);

    /* Establish CS high (deselected) before starting SPI so the MCP2515
     * does not see spurious clock edges as a command. */
    gpio_init(MCP2515_PIN_CS);
    gpio_put(MCP2515_PIN_CS, 1);
    gpio_set_dir(MCP2515_PIN_CS, GPIO_OUT);

    /* SPI mode 0,0 (CPOL=0, CPHA=0), 8-bit words, MSB first - supported by the MCP2515. */
    spi_init(MCP2515_SPI_PORT, MCP2515_SPI_BAUD);
    spi_set_format(MCP2515_SPI_PORT, 8,
                   SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);

    /* Hand MISO/SCK/MOSI over to the SPI peripheral. */
    gpio_set_function(MCP2515_PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(MCP2515_PIN_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(MCP2515_PIN_MOSI, GPIO_FUNC_SPI);

    /* INT pin is open-drain active low on the MCP2515, so use a pull-up.
     * (Configured for future use; the code currently polls CANINTF instead.) */
    gpio_init(MCP2515_PIN_INT);
    gpio_set_dir(MCP2515_PIN_INT, GPIO_IN);
    gpio_pull_up(MCP2515_PIN_INT);

    mcp2515_reset();
}

/* Software reset: all registers return to defaults and the chip enters config mode. */
void mcp2515_reset(void) {
    uint8_t cmd = MCP2515_CMD_RESET;
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, &cmd, 1);
    cs_deselect();
    for (int i = 0; i < 10; i++) wait_1ms();   // let the oscillator restart and the reset complete
}

/* READ: send [0x03, addr, dummy]; the register value is clocked out
 * on MISO during the third byte. */
uint8_t mcp2515_read_register(uint8_t address) {
    uint8_t tx[3] = { MCP2515_CMD_READ, address, 0x00 };
    uint8_t rx[3];
    cs_select();
    spi_write_read_blocking(MCP2515_SPI_PORT, tx, rx, 3);
    cs_deselect();
    return rx[2];   // bytes 0-1 are garbage received while sending command + address
}

/* WRITE: send [0x02, addr, value]. */
void mcp2515_write_register(uint8_t address, uint8_t value) {
    uint8_t tx[3] = { MCP2515_CMD_WRITE, address, value };
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, tx, 3);
    cs_deselect();
}

/* BIT MODIFY: only the bits set in 'mask' are changed to the matching bits of 'value'.
 * Used to clear flags or change the mode without touching the other bits. */
void mcp2515_modify_register(uint8_t address, uint8_t mask, uint8_t value) {
    uint8_t tx[4] = { MCP2515_CMD_BIT_MODIFY, address, mask, value };
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, tx, 4);
    cs_deselect();
}

/* READ STATUS: one-byte summary of RX/TX buffer flags (returned in the 2nd byte). */
uint8_t mcp2515_read_status(void) {
    uint8_t tx[2] = { MCP2515_CMD_READ_STATUS, 0x00 };
    uint8_t rx[2];
    cs_select();
    spi_write_read_blocking(MCP2515_SPI_PORT, tx, rx, 2);
    cs_deselect();
    return rx[1];
}

/* Request an operating mode (REQOP bits in CANCTRL) and wait up to 100 ms
 * until CANSTAT confirms the chip actually switched.
 * Returns false if it never switches (usually wiring/SPI problem, or no
 * bus/oscillator when going to normal mode). */
bool mcp2515_set_mode(uint8_t mode)
{
    mcp2515_modify_register(MCP2515_CANCTRL,
                           MCP2515_MODE_MASK, mode);

    absolute_time_t deadline = make_timeout_time_ms(100);
    do {
        uint8_t status = mcp2515_read_register(MCP2515_CANSTAT);
        if ((status & MCP2515_MODE_MASK) == mode) {   // OPMOD == requested mode?
            return true;
        }
        wait_1ms();                      // yields to other tasks under FreeRTOS
    } while (!time_reached(deadline));
    return false;
}

/* Configure 500 kbps bit timing for an 8 MHz crystal, enable the RX0 interrupt
 * flag and make RXB0 accept every frame. Leaves the chip in config mode;
 * the caller must switch to NORMAL afterwards.
 *
 * Bit timing math:
 *   TQ (time quantum) = 2 * (BRP + 1) / Fosc = 2 * 1 / 8 MHz = 250 ns
 *   1 bit at 500 kbps = 2 us = 8 TQ
 *   8 TQ = Sync(1) + PropSeg(1) + PhaseSeg1(3) + PhaseSeg2(3)  -> sample point 62.5 %
 * NOTE: with a 16 MHz crystal these values give 1 Mbps instead. */
bool mcp2515_set_bitrate_500kbps_8mhz(void) {
    if (!mcp2515_set_mode(MCP2515_MODE_CONFIG)) {   // CNFx can only be written in config mode
    return false;
    }
    mcp2515_write_register(MCP2515_CNF1, 0x00);  // SJW = 1 TQ, BRP = 0
    mcp2515_write_register(MCP2515_CNF2, 0x90);  // BTLMODE = 1, SAM = 0 (1 sample), PHSEG1 = 3 TQ, PRSEG = 1 TQ
    mcp2515_write_register(MCP2515_CNF3, 0x02);  // PHSEG2 = 3 TQ
    mcp2515_write_register(MCP2515_CANINTE, MCP2515_CANINTF_RX0IF); // INT pin goes low when RXB0 receives
    // RXM = 11: accept all messages, no filters/masks. BUKT (0x04) = when RXB0 is
    // still full, a new frame rolls over into RXB1 instead of being lost.
    mcp2515_write_register(MCP2515_RXB0CTRL, 0x64);
    mcp2515_write_register(MCP2515_RXB1CTRL, 0x60);
    return true;
}

/* Transmit one standard-ID frame through TXB0 and wait (up to ~1 s) for it to go out. */
bool mcp2515_send_message(const can_frame_t *frame) {
    if (frame->dlc > 8) return false;   // classic CAN carries at most 8 data bytes

    /* Split the 11-bit ID: SIDH = ID[10:3], SIDL bits 7..5 = ID[2:0]
     * (SIDL bit 3 = EXIDE stays 0 -> standard frame). */
    uint8_t sidh = (uint8_t)(frame->id >> 3);
    uint8_t sidl = (uint8_t)((frame->id & 0x07) << 5);
    mcp2515_write_register(MCP2515_TXB0SIDH, sidh);
    mcp2515_write_register(MCP2515_TXB0SIDL, sidl);
    mcp2515_write_register(MCP2515_TXB0DLC, frame->dlc);   // RTR bit = 0 -> data frame

    /* Load the payload bytes one register at a time. */
    for (uint8_t i = 0; i < frame->dlc; i++) {
        mcp2515_write_register(MCP2515_TXB0D0 + i, frame->data[i]);
    }

    uint8_t cmd = MCP2515_CMD_RTS_TXB0;   // request-to-send TXB0
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, &cmd, 1);
    cs_deselect();

    /* Poll TXREQ (TXB0CTRL bit 3): it clears when the frame was sent and ACKed.
     * If nobody ACKs within ~20 ms, clear TXREQ to abort and report failure. */
    uint32_t timeout = 20;
    while (mcp2515_read_register(MCP2515_TXB0CTRL) & 0x08) {
        if (timeout == 0) {
            mcp2515_modify_register(MCP2515_TXB0CTRL, 0x08, 0x00);  // abort pending TX
            return false;
        }
        timeout--;
        wait_1ms();
    }
    mcp2515_modify_register(MCP2515_CANINTF, MCP2515_CANINTF_TX0IF, 0x00);  // clear "TX done" flag
    return true;
}

/* RX0IF / RX1IF in CANINTF are set by the chip when RXB0 / RXB1 hold an unread frame. */
bool mcp2515_message_available(void) {
    return (mcp2515_read_register(MCP2515_CANINTF) &
            (MCP2515_CANINTF_RX0IF | MCP2515_CANINTF_RX1IF)) != 0;
}

/* Copy the frame out of receive buffer 'off' (0 = RXB0, MCP2515_RXB1_OFFSET = RXB1)
 * and clear its flag so the chip can use the buffer again. */
static void read_rx_buffer(uint8_t off, uint8_t flag, can_frame_t *frame) {
    /* Rebuild the 11-bit ID from SIDH (ID[10:3]) and SIDL bits 7..5 (ID[2:0]). */
    uint8_t sidh = mcp2515_read_register(MCP2515_RXB0SIDH + off);
    uint8_t sidl = mcp2515_read_register(MCP2515_RXB0SIDL + off);
    frame->id = ((uint32_t)sidh << 3) | (sidl >> 5);

    frame->dlc = mcp2515_read_register(MCP2515_RXB0DLC + off) & 0x0F;   // low 4 bits = length
    if (frame->dlc > 8) frame->dlc = 8;   // 9..15 is legal on the wire (or SPI reading 0xFF):
                                          // never copy more than data[] holds
    for (uint8_t i = 0; i < frame->dlc; i++) {
        frame->data[i] = mcp2515_read_register(MCP2515_RXB0D0 + off + i);
    }
    mcp2515_modify_register(MCP2515_CANINTF, flag, 0x00);
}

/* Non-blocking read: if RXB0 or RXB1 has a frame, copy it into *frame, release the
 * buffer and return true; otherwise return false immediately. RXB0 first: with
 * rollover, RXB1 only fills while RXB0 is full, so RXB0 holds the older frame. */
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

