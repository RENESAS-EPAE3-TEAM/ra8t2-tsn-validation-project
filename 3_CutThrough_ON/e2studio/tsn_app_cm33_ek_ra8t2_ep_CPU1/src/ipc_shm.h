/***********************************************************************************************************************
 * File Name    : ipc_shm.h
 * Description  : Inter-core channel in shared user SRAM (CPU0 = CM85, CPU1 = CM33).
 *
 *   The SAME file is in both projects (_CPU0/src and _CPU1/src); keep the two copies identical.
 *
 *   Layout: a fixed 32 KB block at IPC_SHM_BASE, the last 32 KB of CPU0's RAM partition (RAM_CPU0_S,
 *   0x22000000..0x220EA000 in solution.xml). Neither image links anything there: CPU1's partition starts at
 *   0x220EA000, and CPU0 checks at run time that its own RAM use ends below IPC_SHM_BASE (ipc_shm_init()).
 *   User SRAM, not TCM -- TCM is core-local.
 *
 *   Two single-producer / single-consumer rings, one per direction. The producer only writes `head`, the
 *   consumer only writes `tail`; a __DMB() orders the slot copy against the index update. No lock needed.
 *
 *   Cache: CPU0 D-cache is disabled (BSP_CFG_DCACHE_ENABLED 0), CPU1 (CM33) has none, so no cache maintenance.
 *   If the CM85 D-cache is ever enabled, this region must become non-cacheable first (#error below).
 *
 *   CPU0 owns the block: it zeroes it and writes `magic` LAST, before R_BSP_SecondaryCoreStart().
 *   CPU1 must check ipc_shm_ready() before touching the rings.
 **********************************************************************************************************************/
#ifndef IPC_SHM_H_
#define IPC_SHM_H_

#include <stdbool.h>
#include <stdint.h>
#include "bsp_api.h"

#if (0U == BSP_CFG_CPU_CORE) && BSP_CFG_DCACHE_ENABLED
 #error "ipc_shm: CM85 D-cache is on -- make IPC_SHM_BASE non-cacheable (MPU) before using the rings"
#endif

#define IPC_SHM_BASE        (0x220E2000UL)          /* last 32 KB of RAM_CPU0_S */
#define IPC_SHM_SIZE        (0x8000UL)
#define IPC_SHM_MAGIC       (0x49504331UL)          /* "IPC1"; bump when the layout changes */
#define IPC_RING_SLOTS      (256U)                  /* power of 2 */

/* Message types */
#define IPC_MSG_ECHO_REQ    (1U)                    /* CPU1 -> CPU0, CPU0 sends it back as ECHO_RSP */
#define IPC_MSG_ECHO_RSP    (2U)

/* One fixed 32-byte slot. word[] meaning depends on type. */
typedef struct
{
    uint32_t type;
    uint32_t seq;
    uint32_t word[6];
} ipc_msg_t;

/* head and tail on separate 32-byte lines: each is written by one core only. */
typedef struct
{
    volatile uint32_t head;                         /* written by the producer */
    uint32_t          pad0[7];
    volatile uint32_t tail;                         /* written by the consumer */
    uint32_t          pad1[7];
    ipc_msg_t         slot[IPC_RING_SLOTS];
} ipc_ring_t;

typedef struct
{
    volatile uint32_t magic;                        /* IPC_SHM_MAGIC once CPU0 finished the init */
    volatile uint32_t cpu0_tick;                    /* CPU0 FreeRTOS tick, alive check */
    volatile uint32_t cpu0_echo_count;              /* ECHO_REQ handled by CPU0 */
    uint32_t          pad[5];
    ipc_ring_t        to_cpu0;                      /* CPU1 produces, CPU0 consumes */
    ipc_ring_t        to_cpu1;                      /* CPU0 produces, CPU1 consumes */
} ipc_shm_t;

#define IPC_SHM             ((ipc_shm_t *) IPC_SHM_BASE)

/* CPU0 only. Returns false (and leaves the block alone) if CPU0's RAM use reaches IPC_SHM_BASE. */
bool ipc_shm_init(void);

/* Both cores. True once CPU0 published the block. */
bool ipc_shm_ready(void);

/* Both cores. Non-blocking; false = ring full / empty. */
bool ipc_ring_push(ipc_ring_t * p_ring, ipc_msg_t const * p_msg);
bool ipc_ring_pop(ipc_ring_t * p_ring, ipc_msg_t * p_msg);

#endif /* IPC_SHM_H_ */
