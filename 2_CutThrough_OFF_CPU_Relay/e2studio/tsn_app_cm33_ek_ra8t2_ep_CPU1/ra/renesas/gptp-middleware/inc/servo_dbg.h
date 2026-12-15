/* Servo debug counters (2026-11-11 investigation: some boards stay at -50..-66 ms offset after a reset).
 * Written by processing_master_time() (clock_control.c), cleared in initialize_ptp_hardware_functionality()
 * (hw_adapt.c), printed on the console status screen (gptp_gm_ep.c). Offsets are in microseconds (saturated). */
#ifndef SERVO_DBG_H
#define SERVO_DBG_H

#include <stdint.h>

typedef struct
{
    uint32_t n_calls;            /* processing_master_time() calls on the hardware-clock instance */
    uint32_t n_set;              /* |offset| > SET_THRESHOLD: set_clock_value() */
    uint32_t n_adj;              /* set_and_adjust() */
    uint32_t n_virtual;          /* calls on another instance (virtual clock only) */
    int32_t  last_off_us;        /* last measured offset_from_master */
    int32_t  last_set_off_us;    /* offset that triggered the last set */
    int32_t  after_set_off_us;   /* first measured offset after a set */
    int32_t  min_off_us;
    int32_t  max_off_us;
    uint32_t after_set_pending;
    uint32_t first_lock_call;    /* n_calls when |offset| first dropped below 1 us (0 = never) */
    uint32_t unlock_events;      /* locked -> |offset| above 1 us again */
    uint32_t locked;
} servo_dbg_t;

extern servo_dbg_t g_servo_dbg;

#endif /* SERVO_DBG_H */
