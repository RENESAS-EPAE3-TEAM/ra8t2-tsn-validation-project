#ifndef GPTP_API_H_

#define GPTP_API_H_

#include "types.h"

/***********************************************************************************************************************
 * Typedef definitions
 **********************************************************************************************************************/
typedef enum
{
    GPTP_PULSE_PERIOD_SEC,   /* 1sec */
    GPTP_PULSE_PERIOD_MSEC   /* 1msec */
}gptp_pulse_period_t;

/* notify event type */
typedef enum
{
    GPTP_EVENT_PORT_NETDEV_DOWN = 0,    /* network device(port) link down */
    GPTP_EVENT_PORT_NETDEV_UP,          /* network device(port) link up */
    GPTP_EVENT_CLOCK_SYNCED,            /* clock device synced with GM(Grand Masater) */
    GPTP_EVENT_CLOCK_UNSYNCED,          /* clock device unsynced with GM(Grand Masater) */
}gptp_event_type_t;

/* notify event */
typedef struct st_gptp_event
{
    gptp_event_type_t   type;
    union
    {
        struct
        {
            int port;   /* port number */
        }netdev;        /* use only GPTP_EVENT_PORT_NETDEV_xxx events */
    }param;
}gptp_event_t;

/* callback function for notifying events */
typedef void (*gptp_notify_t)( gptp_event_t *pEvent, void *pParam );

typedef struct st_gptp_config
{
    int             txQueId;            /* UM_ETHER_NETIF tx queue number for sending frames */
    int             rxQueId;            /* UM_ETHER_NETIF rx queue number for receiving frames */
    int             rxTaskPriority;     /* priority of task for receiving processing within gptp stack */
    gptp_notify_t   notify;             /* callback function for notifying events */
    void           *pParam;             /* user parameter used in callback functions */
}gptp_config_t;

/***********************************************************************************************************************
 * Function prototypes
 **********************************************************************************************************************/
extern int gptp_clock_pulser( gptp_pulse_period_t period );

#endif /* GPTP_API_H_ */
