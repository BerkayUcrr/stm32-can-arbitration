/**
 * @file    can_protocol.h
 * @brief   CAN identifiers and payload layout shared by all nodes.
 *
 *  ID     Sender  Receiver  Meaning
 *  0x001  Node 2  1, 3      CRASH_EVENT    : crash confirmed
 *  0x010  Node 3  Node 2    HAZARD_STATUS  : hazard lights active   (high priority)
 *  0x015  Node 1  Node 2    UNLOCK_STATUS  : doors unlocked         (low priority)
 *  0x7FF  Node 2  -         BUS_FILLER     : lowest priority frame keeping the bus busy
 */
#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H

#include <stdint.h>

#define CAN_ID_CRASH_EVENT     0x001U
#define CAN_ID_HAZARD_STATUS   0x010U
#define CAN_ID_UNLOCK_STATUS   0x015U
#define CAN_ID_BUS_FILLER      0x7FFU

/* CRASH_EVENT payload: [0] magic, [1] sequence, [2..3] peak deceleration in mg (int16, big endian) */
#define CRASH_EVENT_MAGIC      0xC5U
#define CRASH_EVENT_DLC        4U

/* *_STATUS payload: [0] status code, [1] sequence echoed from CRASH_EVENT */
#define HAZARD_STATUS_ACTIVE   0x99U
#define UNLOCK_STATUS_OPEN     0x88U
#define STATUS_DLC             2U

#define BUS_FILLER_DLC         8U
#define BUS_FILLER_COUNT       4U

/* Responders wait this long after CRASH_EVENT before queuing their status,
 * so that both requests are pending while the first BUS_FILLER is on the bus. */
#define RESPONSE_HOLDOFF_US    150U

#endif /* CAN_PROTOCOL_H */
