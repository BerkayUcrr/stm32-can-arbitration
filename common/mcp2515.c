/**
 * @file    mcp2515.c
 * @brief   Register-level driver for the Microchip MCP2515 CAN controller.
 */
#include "mcp2515.h"
#include <string.h>

/* Bit timing: 8 time quanta per bit = Sync(1) + Prop(1) + PS1(3) + PS2(3),
 * sample point 62.5 %, SJW = 1 TQ. */
#define TQ_PER_BIT  8U
#define CNF2_VALUE  0x90U   /* BTLMODE=1, PHSEG1=2 (3 TQ), PRSEG=0 (1 TQ) */
#define CNF3_VALUE  0x02U   /* PHSEG2=2 (3 TQ) */

static const uint8_t filter_addr[MCP_MAX_FILTERS] = { 0x00, 0x04, 0x08, 0x10, 0x14, 0x18 };

/* ---- low level SPI -------------------------------------------------------- */

static inline void cs_low(mcp2515_t *dev)  { HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET); }
static inline void cs_high(mcp2515_t *dev) { HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET); }

static mcp2515_status_t spi_tx(mcp2515_t *dev, const uint8_t *buf, uint16_t len)
{
    return (HAL_SPI_Transmit(dev->hspi, (uint8_t *)buf, len, MCP2515_SPI_TIMEOUT) == HAL_OK)
           ? MCP2515_OK : MCP2515_ERR_SPI;
}

static mcp2515_status_t spi_rx(mcp2515_t *dev, uint8_t *buf, uint16_t len)
{
    return (HAL_SPI_Receive(dev->hspi, buf, len, MCP2515_SPI_TIMEOUT) == HAL_OK)
           ? MCP2515_OK : MCP2515_ERR_SPI;
}

static mcp2515_status_t write_regs(mcp2515_t *dev, uint8_t reg, const uint8_t *vals, uint8_t n)
{
    uint8_t hdr[2] = { MCP_INSTR_WRITE, reg };
    cs_low(dev);
    mcp2515_status_t st = spi_tx(dev, hdr, 2);
    if (st == MCP2515_OK) st = spi_tx(dev, vals, n);
    cs_high(dev);
    return st;
}

uint8_t mcp2515_read_reg(mcp2515_t *dev, uint8_t reg)
{
    uint8_t hdr[2] = { MCP_INSTR_READ, reg };
    uint8_t val = 0xFF;
    cs_low(dev);
    if (spi_tx(dev, hdr, 2) == MCP2515_OK) (void)spi_rx(dev, &val, 1);
    cs_high(dev);
    return val;
}

mcp2515_status_t mcp2515_write_reg(mcp2515_t *dev, uint8_t reg, uint8_t val)
{
    return write_regs(dev, reg, &val, 1);
}

mcp2515_status_t mcp2515_bit_modify(mcp2515_t *dev, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t buf[4] = { MCP_INSTR_BIT_MODIFY, reg, mask, val };
    cs_low(dev);
    mcp2515_status_t st = spi_tx(dev, buf, 4);
    cs_high(dev);
    return st;
}

uint8_t mcp2515_read_status(mcp2515_t *dev)
{
    uint8_t cmd = MCP_INSTR_READ_STATUS;
    uint8_t val = 0;
    cs_low(dev);
    if (spi_tx(dev, &cmd, 1) == MCP2515_OK) (void)spi_rx(dev, &val, 1);
    cs_high(dev);
    return val;
}

/* ---- identifier packing -------------------------------------------------- */

static void pack_id(uint32_t id, uint8_t extended, uint8_t out[4])
{
    if (extended) {
        uint16_t sid = (uint16_t)((id >> 18) & 0x7FF);
        out[0] = (uint8_t)(sid >> 3);
        out[1] = (uint8_t)(((sid & 0x07) << 5) | 0x08 | ((id >> 16) & 0x03));
        out[2] = (uint8_t)(id >> 8);
        out[3] = (uint8_t)id;
    } else {
        out[0] = (uint8_t)((id >> 3) & 0xFF);
        out[1] = (uint8_t)((id & 0x07) << 5);
        out[2] = 0;
        out[3] = 0;
    }
}

/* ---- mode / init ----------------------------------------------------------- */

uint8_t mcp2515_get_mode(mcp2515_t *dev)
{
    return mcp2515_read_reg(dev, MCP_CANSTAT) & MCP_MODE_MASK;
}

mcp2515_status_t mcp2515_set_mode(mcp2515_t *dev, uint8_t mode)
{
    if (mcp2515_bit_modify(dev, MCP_CANCTRL, MCP_MODE_MASK, mode) != MCP2515_OK)
        return MCP2515_ERR_SPI;

    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 10U) {
        if (mcp2515_get_mode(dev) == mode) return MCP2515_OK;
    }
    return MCP2515_ERR_TIMEOUT;
}

mcp2515_status_t mcp2515_init(mcp2515_t *dev)
{
    if (!dev || !dev->hspi) return MCP2515_ERR_PARAM;

    uint32_t div = 2U * TQ_PER_BIT * MCP2515_BITRATE;
    if ((MCP2515_OSC_HZ % div) != 0U || (MCP2515_OSC_HZ / div) == 0U || (MCP2515_OSC_HZ / div) > 64U)
        return MCP2515_ERR_BITRATE;
    uint8_t brp = (uint8_t)(MCP2515_OSC_HZ / div - 1U);

    cs_high(dev);
    HAL_Delay(2);

    uint8_t cmd = MCP_INSTR_RESET;
    cs_low(dev);
    mcp2515_status_t st = spi_tx(dev, &cmd, 1);
    cs_high(dev);
    if (st != MCP2515_OK) return st;
    HAL_Delay(5);

    if (mcp2515_get_mode(dev) != MCP_MODE_CONFIG) return MCP2515_ERR_TIMEOUT;

    /* CNF3, CNF2, CNF1 are consecutive registers (0x28..0x2A) */
    uint8_t cnf[3] = { CNF3_VALUE, CNF2_VALUE, brp /* SJW = 1 TQ */ };
    if ((st = write_regs(dev, MCP_CNF3, cnf, 3)) != MCP2515_OK) return st;

    /* Receive everything until filters are configured, rollover RXB0 -> RXB1 */
    mcp2515_write_reg(dev, MCP_RXB0CTRL, 0x60 | 0x04);
    mcp2515_write_reg(dev, MCP_RXB1CTRL, 0x60);

    for (uint8_t i = 0; i < MCP_TX_BUFFERS; i++) mcp2515_write_reg(dev, MCP_TXBCTRL(i), 0x00);

    mcp2515_write_reg(dev, MCP_CANINTE, 0x03);  /* RX0IE | RX1IE -> INT pin */
    mcp2515_write_reg(dev, MCP_CANINTF, 0x00);

    return mcp2515_set_mode(dev, MCP_MODE_NORMAL);
}

mcp2515_status_t mcp2515_set_std_filters(mcp2515_t *dev, const uint16_t *ids, uint8_t n)
{
    if (!ids || n == 0U || n > MCP_MAX_FILTERS) return MCP2515_ERR_PARAM;

    uint8_t prev_mode = mcp2515_get_mode(dev);
    mcp2515_status_t st = mcp2515_set_mode(dev, MCP_MODE_CONFIG);
    if (st != MCP2515_OK) return st;

    uint8_t mask[4] = { 0xFF, 0xE0, 0x00, 0x00 };  /* all 11 SID bits must match */
    write_regs(dev, MCP_RXM0SIDH, mask, 4);
    write_regs(dev, MCP_RXM1SIDH, mask, 4);

    for (uint8_t i = 0; i < MCP_MAX_FILTERS; i++) {
        uint8_t f[4];
        pack_id(ids[i % n] & 0x7FFU, 0, f);
        write_regs(dev, filter_addr[i], f, 4);
    }

    mcp2515_write_reg(dev, MCP_RXB0CTRL, 0x04);  /* RXM=00 (filters on), BUKT=1 */
    mcp2515_write_reg(dev, MCP_RXB1CTRL, 0x00);

    return mcp2515_set_mode(dev, prev_mode);
}

/* ---- transmit -------------------------------------------------------------- */

mcp2515_status_t mcp2515_load_tx(mcp2515_t *dev, uint8_t buf, const can_frame_t *f, uint8_t prio)
{
    if (buf >= MCP_TX_BUFFERS || !f || f->dlc > 8U) return MCP2515_ERR_PARAM;

    uint8_t pkt[1 + 5 + 8];
    pkt[0] = MCP_INSTR_LOAD_TX(buf);
    pack_id(f->id, f->extended, &pkt[1]);
    pkt[5] = (uint8_t)((f->rtr ? 0x40 : 0x00) | (f->dlc & 0x0F));
    memcpy(&pkt[6], f->data, f->dlc);

    cs_low(dev);
    mcp2515_status_t st = spi_tx(dev, pkt, (uint16_t)(6U + f->dlc));
    cs_high(dev);
    if (st != MCP2515_OK) return st;

    return mcp2515_bit_modify(dev, MCP_TXBCTRL(buf), 0x03, prio & 0x03);
}

mcp2515_status_t mcp2515_request_to_send(mcp2515_t *dev, uint8_t buf_mask)
{
    uint8_t cmd = MCP_INSTR_RTS(buf_mask);
    cs_low(dev);
    mcp2515_status_t st = spi_tx(dev, &cmd, 1);
    cs_high(dev);
    return st;
}

uint8_t mcp2515_tx_ctrl(mcp2515_t *dev, uint8_t buf)
{
    return mcp2515_read_reg(dev, MCP_TXBCTRL(buf));
}

bool mcp2515_tx_busy(mcp2515_t *dev, uint8_t buf)
{
    static const uint8_t req_bit[MCP_TX_BUFFERS] = { MCP_STAT_TX0REQ, MCP_STAT_TX1REQ, MCP_STAT_TX2REQ };
    if (buf >= MCP_TX_BUFFERS) return false;
    return (mcp2515_read_status(dev) & req_bit[buf]) != 0U;
}

mcp2515_status_t mcp2515_send(mcp2515_t *dev, const can_frame_t *f, uint8_t *buf)
{
    static const uint8_t req_bit[MCP_TX_BUFFERS] = { MCP_STAT_TX0REQ, MCP_STAT_TX1REQ, MCP_STAT_TX2REQ };
    uint8_t status = mcp2515_read_status(dev);

    for (uint8_t i = 0; i < MCP_TX_BUFFERS; i++) {
        if ((status & req_bit[i]) == 0U) {
            mcp2515_status_t st = mcp2515_load_tx(dev, i, f, 0);
            if (st == MCP2515_OK) st = mcp2515_request_to_send(dev, (uint8_t)(1U << i));
            if (st == MCP2515_OK && buf) *buf = i;
            return st;
        }
    }
    return MCP2515_ERR_NO_TXBUF;
}

/* ---- receive --------------------------------------------------------------- */

static void read_rx_buffer(mcp2515_t *dev, uint8_t n, can_frame_t *f)
{
    uint8_t cmd = MCP_INSTR_READ_RX(n);
    uint8_t raw[13] = { 0 };

    cs_low(dev);
    if (spi_tx(dev, &cmd, 1) == MCP2515_OK) (void)spi_rx(dev, raw, sizeof raw);
    cs_high(dev);  /* raising CS clears RXnIF */

    memset(f, 0, sizeof *f);
    uint16_t sid = (uint16_t)(((uint16_t)raw[0] << 3) | (raw[1] >> 5));
    if (raw[1] & 0x08) {
        f->extended = 1;
        f->id  = ((uint32_t)sid << 18) | ((uint32_t)(raw[1] & 0x03) << 16)
               | ((uint32_t)raw[2] << 8) | raw[3];
        f->rtr = (raw[4] & 0x40) ? 1 : 0;
    } else {
        f->id  = sid;
        f->rtr = (raw[1] & 0x10) ? 1 : 0;
    }
    f->dlc = raw[4] & 0x0F;
    if (f->dlc > 8U) f->dlc = 8U;
    memcpy(f->data, &raw[5], f->dlc);
}

bool mcp2515_receive(mcp2515_t *dev, can_frame_t *f)
{
    uint8_t status = mcp2515_read_status(dev);
    if (status & MCP_STAT_RX0IF) { read_rx_buffer(dev, 0, f); return true; }
    if (status & MCP_STAT_RX1IF) { read_rx_buffer(dev, 1, f); return true; }
    return false;
}

void mcp2515_get_errors(mcp2515_t *dev, mcp2515_errors_t *e)
{
    e->eflg = mcp2515_read_reg(dev, MCP_EFLG);
    e->tec  = mcp2515_read_reg(dev, MCP_TEC);
    e->rec  = mcp2515_read_reg(dev, MCP_REC);
}
