/**
 * @file    mcp2515.h
 * @brief   Register-level driver for the Microchip MCP2515 stand-alone CAN
 *          controller over SPI (STM32 HAL).
 */
#ifndef MCP2515_H
#define MCP2515_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

/* ---- Board configuration ------------------------------------------------- */
#ifndef MCP2515_OSC_HZ
#define MCP2515_OSC_HZ      8000000UL   /* crystal on the MCP2515 module */
#endif
#ifndef MCP2515_BITRATE
#define MCP2515_BITRATE     125000UL    /* must be identical on every node */
#endif
#define MCP2515_SPI_TIMEOUT 10U         /* ms */

/* ---- SPI instructions ---------------------------------------------------- */
#define MCP_INSTR_RESET         0xC0
#define MCP_INSTR_READ          0x03
#define MCP_INSTR_WRITE         0x02
#define MCP_INSTR_BIT_MODIFY    0x05
#define MCP_INSTR_READ_STATUS   0xA0
#define MCP_INSTR_LOAD_TX(n)    (uint8_t)(0x40 | ((n) << 1))  /* from TXBnSIDH */
#define MCP_INSTR_RTS(mask)     (uint8_t)(0x80 | ((mask) & 0x07))
#define MCP_INSTR_READ_RX(n)    (uint8_t)(0x90 | ((n) << 2))  /* from RXBnSIDH */

/* ---- Registers ----------------------------------------------------------- */
#define MCP_CANSTAT   0x0E
#define MCP_CANCTRL   0x0F
#define MCP_TEC       0x1C
#define MCP_REC       0x1D
#define MCP_CNF3      0x28
#define MCP_CNF2      0x29
#define MCP_CNF1      0x2A
#define MCP_CANINTE   0x2B
#define MCP_CANINTF   0x2C
#define MCP_EFLG      0x2D
#define MCP_TXBCTRL(n) (uint8_t)(0x30 + 0x10 * (n))
#define MCP_RXB0CTRL  0x60
#define MCP_RXB1CTRL  0x70
#define MCP_RXM0SIDH  0x20
#define MCP_RXM1SIDH  0x24

/* CANCTRL / CANSTAT operating modes (bits 7..5) */
#define MCP_MODE_MASK       0xE0
#define MCP_MODE_NORMAL     0x00
#define MCP_MODE_LOOPBACK   0x40
#define MCP_MODE_LISTENONLY 0x60
#define MCP_MODE_CONFIG     0x80

/* TXBnCTRL bits */
#define MCP_TXB_ABTF   0x40
#define MCP_TXB_MLOA   0x20
#define MCP_TXB_TXERR  0x10
#define MCP_TXB_TXREQ  0x08

/* READ STATUS result bits */
#define MCP_STAT_RX0IF  0x01
#define MCP_STAT_RX1IF  0x02
#define MCP_STAT_TX0REQ 0x04
#define MCP_STAT_TX1REQ 0x10
#define MCP_STAT_TX2REQ 0x40

#define MCP_TX_BUFFERS  3
#define MCP_MAX_FILTERS 6

typedef enum {
    MCP2515_OK = 0,
    MCP2515_ERR_SPI,
    MCP2515_ERR_TIMEOUT,
    MCP2515_ERR_BITRATE,
    MCP2515_ERR_NO_TXBUF,
    MCP2515_ERR_PARAM
} mcp2515_status_t;

typedef struct {
    uint32_t id;        /* 11-bit standard or 29-bit extended identifier */
    uint8_t  extended;  /* 1 = 29-bit identifier */
    uint8_t  rtr;       /* 1 = remote frame */
    uint8_t  dlc;       /* 0..8 */
    uint8_t  data[8];
} can_frame_t;

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;
} mcp2515_t;

typedef struct {
    uint8_t eflg;
    uint8_t tec;
    uint8_t rec;
} mcp2515_errors_t;

mcp2515_status_t mcp2515_init(mcp2515_t *dev);
mcp2515_status_t mcp2515_set_mode(mcp2515_t *dev, uint8_t mode);
uint8_t          mcp2515_get_mode(mcp2515_t *dev);

/* Accept only the listed standard IDs (n = 1..6). Call before going normal,
 * or the function switches to configuration mode and back by itself. */
mcp2515_status_t mcp2515_set_std_filters(mcp2515_t *dev, const uint16_t *ids, uint8_t n);

/* Send on any free buffer. Returns the buffer index used in *buf (may be NULL). */
mcp2515_status_t mcp2515_send(mcp2515_t *dev, const can_frame_t *f, uint8_t *buf);

/* Fine-grained TX control: load a specific buffer with a priority (0..3),
 * then start one or several buffers at the same instant with RTS. */
mcp2515_status_t mcp2515_load_tx(mcp2515_t *dev, uint8_t buf, const can_frame_t *f, uint8_t prio);
mcp2515_status_t mcp2515_request_to_send(mcp2515_t *dev, uint8_t buf_mask);
uint8_t          mcp2515_tx_ctrl(mcp2515_t *dev, uint8_t buf);
bool             mcp2515_tx_busy(mcp2515_t *dev, uint8_t buf);

/* Non-blocking: returns true and fills *f if a frame was waiting (RXB0 first). */
bool             mcp2515_receive(mcp2515_t *dev, can_frame_t *f);

uint8_t          mcp2515_read_status(mcp2515_t *dev);
uint8_t          mcp2515_read_reg(mcp2515_t *dev, uint8_t reg);
mcp2515_status_t mcp2515_write_reg(mcp2515_t *dev, uint8_t reg, uint8_t val);
mcp2515_status_t mcp2515_bit_modify(mcp2515_t *dev, uint8_t reg, uint8_t mask, uint8_t val);
void             mcp2515_get_errors(mcp2515_t *dev, mcp2515_errors_t *e);

#endif /* MCP2515_H */
