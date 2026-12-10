#ifndef FIRST_DELIVERY_H
#define FIRST_DELIVERY_H

#include <stdint.h>

enum {
    FD_INIT = 100, FD_SELECT, FD_APPROACH, FD_CHASE, FD_LOAD, FD_ABANDON,
    FD_ALIGN, FD_INSERT, FD_RETREAT, FD_TURN, FD_SEARCH, FD_RECOVER, FD_SWING,
    FD_PILE_CLEAR = 114, FD_ADVANCE_RESELECT,
    FD_START_CENTER = 116, FD_START_SPIN, FD_START_REVERSE
};

/* Common start/stop entry for physical and UART5 keys. */
uint8_t first_delivery_start(uint8_t source);
uint8_t first_delivery_controls(void);
void first_delivery_observe_lower(void);
void first_delivery_update(void);
void first_delivery_stop(uint8_t source);

#endif

