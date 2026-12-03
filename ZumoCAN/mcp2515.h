/*
 * mcp2515.h - Minimal driver for the Microchip MCP2515 stand-alone CAN controller.
 *
 * The RP2040 talks to the MCP2515 over SPI; the MCP2515 handles the CAN protocol
 * (bit timing, arbitration, CRC, ACK) and an external transceiver drives the bus.
 * This driver only supports standard 11-bit IDs and transmit buffer 0 (TXB0).
 * It receives into both receive buffers (RXB0 + RXB1 with rollover), so two
 * frames that arrive back to back are both kept.
 */
#ifndef MCP2515_H
#define MCP2515_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/spi.h"

/* ---------------------------------------------------------------------------
 * Wiring: Zumo 2040 (RP2040) <-> MCP2515 module
 * ------------------------------------------------------------------------- */
#define MCP2515_SPI_PORT   spi0      // RP2040 SPI peripheral used for the MCP2515
#define MCP2515_PIN_MISO   0         // GP0 = SPI0 RX  (MCP2515 SO)
#define MCP2515_PIN_CS     1         // GP1 = chip select, driven manually (active low)
#define MCP2515_PIN_SCK    2         // GP2 = SPI0 SCK (MCP2515 SCK)
#define MCP2515_PIN_MOSI   3         // GP3 = SPI0 TX  (MCP2515 SI)
#define MCP2515_PIN_INT    29        // GP29 = MCP2515 INT output (active low, currently only configured, not used).
                                     // Moved from GP28: the 3D-printed holder blocks GP28.
#define MCP2515_SPI_BAUD   1000000u  // SPI clock = 1 MHz (MCP2515 allows up to 10 MHz). 'u' = unsigned literal

/* ---------------------------------------------------------------------------
 * SPI instruction set (first byte sent after CS goes low) - datasheet table 12-1
 * ------------------------------------------------------------------------- */
#define MCP2515_CMD_RESET       0xC0  // Reset all registers to defaults, enter configuration mode
#define MCP2515_CMD_READ        0x03  // READ   <addr> -> returns register value
#define MCP2515_CMD_WRITE       0x02  // WRITE  <addr> <value>
#define MCP2515_CMD_RTS_TXB0    0x81  // Request To Send: start transmitting TXB0
#define MCP2515_CMD_READ_STATUS 0xA0  // Quick status byte (RX/TX flags)
#define MCP2515_CMD_BIT_MODIFY  0x05  // BIT MODIFY <addr> <mask> <value>: change only the bits set in mask

/* ---------------------------------------------------------------------------
 * Control / configuration register addresses
 * ------------------------------------------------------------------------- */
#define MCP2515_CANSTAT   0x0E  // Status: bits 7-5 = current operating mode (OPMOD)
#define MCP2515_CANCTRL   0x0F  // Control: bits 7-5 = requested operating mode (REQOP)
#define MCP2515_CNF1      0x2A  // Bit timing 1: SJW + baud rate prescaler (BRP)
#define MCP2515_CNF2      0x29  // Bit timing 2: BTLMODE, SAM, PHSEG1, PRSEG
#define MCP2515_CNF3      0x28  // Bit timing 3: PHSEG2
#define MCP2515_CANINTE   0x2B  // Interrupt enable (which events pull the INT pin low)
#define MCP2515_CANINTF   0x2C  // Interrupt flags (which events happened)

/* Transmit buffer 0 registers */
#define MCP2515_TXB0CTRL  0x30  // TX control: bit 3 = TXREQ (1 while message is pending)
#define MCP2515_TXB0SIDH  0x31  // Standard ID bits 10..3
#define MCP2515_TXB0SIDL  0x32  // Standard ID bits 2..0 in bits 7..5
#define MCP2515_TXB0DLC   0x35  // Data length code (0-8)
#define MCP2515_TXB0D0    0x36  // First of 8 data bytes (0x36..0x3D)

/* Receive buffer 0 registers */
#define MCP2515_RXB0CTRL  0x60  // RX control: bits 6-5 = RXM (filter/mask mode)
#define MCP2515_RXB0SIDH  0x61  // Received standard ID bits 10..3
#define MCP2515_RXB0SIDL  0x62  // Received standard ID bits 2..0 in bits 7..5
#define MCP2515_RXB0DLC   0x65  // Received data length code (low 4 bits)
#define MCP2515_RXB0D0    0x66  // First of 8 received data bytes (0x66..0x6D)
#define MCP2515_RXB1CTRL  0x70  // Receive buffer 1: same layout as RXB0, 0x10 higher
#define MCP2515_RXB1_OFFSET 0x10

/* Bits inside CANINTE / CANINTF */
#define MCP2515_CANINTF_RX0IF 0x01  // RXB0 holds a new message
#define MCP2515_CANINTF_RX1IF 0x02  // RXB1 holds a new message
#define MCP2515_CANINTF_TX0IF 0x04  // TXB0 finished transmitting

/* Operating modes (value of bits 7-5 in CANCTRL / CANSTAT) */
#define MCP2515_MODE_NORMAL     0x00  // Send and receive on the bus
#define MCP2515_MODE_SLEEP      0x20  // Low power
#define MCP2515_MODE_LOOPBACK   0x40  // Internal loopback, nothing goes on the bus (good for testing)
#define MCP2515_MODE_LISTENONLY 0x60  // Receive only, never ACKs or transmits
#define MCP2515_MODE_CONFIG     0x80  // Required to change CNFx, filters and masks
#define MCP2515_MODE_MASK       0xE0  // Mask selecting the 3 mode bits

/* One standard (11-bit ID) CAN frame */
typedef struct {
    uint32_t id;       // CAN identifier (only the low 11 bits are used)
    uint8_t  dlc;      // Data length code: number of valid bytes in data[] (0-8)
    uint8_t  data[8];  // Payload
} can_frame_t;

/* --- Public API (see mcp2515.c for details) --- */
void    mcp2515_init(void);                         // Set up GPIO + SPI and reset the chip
void    mcp2515_reset(void);                        // Send the RESET instruction
uint8_t mcp2515_read_register(uint8_t address);     // Read one register
void    mcp2515_write_register(uint8_t address, uint8_t value);              // Write one register
void    mcp2515_modify_register(uint8_t address, uint8_t mask, uint8_t value); // Change selected bits
uint8_t mcp2515_read_status(void);                  // Quick RX/TX status byte
bool    mcp2515_set_mode(uint8_t mode);             // Request a mode and wait until it is active
bool    mcp2515_set_bitrate_500kbps_8mhz(void);     // 500 kbps bit timing for an 8 MHz crystal
bool    mcp2515_send_message(const can_frame_t *frame); // Transmit via TXB0 (blocking)
bool    mcp2515_message_available(void);            // true if RXB0 or RXB1 holds a new frame
bool    mcp2515_read_message(can_frame_t *frame);   // Copy the oldest frame out and free its buffer


#endif // MCP2515_H
