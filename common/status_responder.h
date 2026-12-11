/**
 * @file    status_responder.h
 * @brief   Sends a status frame in reply to CRASH_EVENT and watches the
 *          MCP2515 TXB0CTRL register to record whether the frame lost
 *          bus arbitration (MLOA) before it was finally transmitted.
 */
#ifndef STATUS_RESPONDER_H
#define STATUS_RESPONDER_H

#include <stdbool.h>
#include <stdint.h>
#include "mcp2515.h"

typedef enum {
    RESPONDER_IDLE = 0,
    RESPONDER_PENDING,
    RESPONDER_DONE,
    RESPONDER_FAILED
} responder_state_t;

typedef struct {
    mcp2515_t        *can;
    responder_state_t state;
    bool              lost_arbitration;
    bool              tx_error;
    uint32_t          start_cycles;
    uint32_t          latency_us;      /* request -> frame on the bus */
} responder_t;

void              responder_init(responder_t *r, mcp2515_t *can);
bool              responder_start(responder_t *r, const can_frame_t *f);
responder_state_t responder_poll(responder_t *r);

#endif /* STATUS_RESPONDER_H */
