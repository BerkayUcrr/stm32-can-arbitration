/**
 * @file    status_responder.c
 */
#include "status_responder.h"
#include "can_protocol.h"
#include "dwt_timer.h"

#define RESPONDER_TX_BUF      0U
#define RESPONDER_TIMEOUT_US  50000U

void responder_init(responder_t *r, mcp2515_t *can)
{
    r->can = can;
    r->state = RESPONDER_IDLE;
    r->lost_arbitration = false;
    r->tx_error = false;
    r->start_cycles = 0;
    r->latency_us = 0;
}

bool responder_start(responder_t *r, const can_frame_t *f)
{
    if (r->state == RESPONDER_PENDING) {
        mcp2515_bit_modify(r->can, MCP_TXBCTRL(RESPONDER_TX_BUF), MCP_TXB_TXREQ, 0);
    }

    dwt_delay_us(RESPONSE_HOLDOFF_US);

    r->lost_arbitration = false;
    r->tx_error = false;

    if (mcp2515_load_tx(r->can, RESPONDER_TX_BUF, f, 3) != MCP2515_OK ||
        mcp2515_request_to_send(r->can, 1U << RESPONDER_TX_BUF) != MCP2515_OK) {
        r->state = RESPONDER_FAILED;
        return false;
    }

    r->start_cycles = dwt_cycles();
    r->state = RESPONDER_PENDING;
    return true;
}

responder_state_t responder_poll(responder_t *r)
{
    if (r->state != RESPONDER_PENDING) return r->state;

    uint8_t ctrl = mcp2515_tx_ctrl(r->can, RESPONDER_TX_BUF);
    if (ctrl & MCP_TXB_MLOA)  r->lost_arbitration = true;
    if (ctrl & MCP_TXB_TXERR) r->tx_error = true;

    uint32_t elapsed_us = dwt_cycles_to_us(dwt_cycles() - r->start_cycles);

    if ((ctrl & MCP_TXB_TXREQ) == 0U) {
        r->latency_us = elapsed_us;
        r->state = RESPONDER_DONE;
    } else if (elapsed_us > RESPONDER_TIMEOUT_US) {
        mcp2515_bit_modify(r->can, MCP_TXBCTRL(RESPONDER_TX_BUF), MCP_TXB_TXREQ, 0);
        r->state = RESPONDER_FAILED;
    }
    return r->state;
}
