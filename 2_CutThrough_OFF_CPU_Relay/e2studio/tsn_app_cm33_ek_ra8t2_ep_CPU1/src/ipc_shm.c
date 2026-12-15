/***********************************************************************************************************************
 * File Name    : ipc_shm.c
 * Description  : SPSC rings in shared SRAM, see ipc_shm.h.
 *
 *   The SAME file is in both projects (_CPU0/src and _CPU1/src); keep the two copies identical.
 **********************************************************************************************************************/
#include <string.h>
#include "ipc_shm.h"

/* The whole layout must fit the reserved block. */
_Static_assert(sizeof(ipc_shm_t) <= IPC_SHM_SIZE, "ipc_shm_t larger than the reserved block");
_Static_assert(0U == (IPC_RING_SLOTS & (IPC_RING_SLOTS - 1U)), "IPC_RING_SLOTS must be a power of 2");

#if (0U == BSP_CFG_CPU_CORE)

/* End of CPU0's used RAM, from fsp_gen.lld (.ram.endof). */
extern uint8_t __ddsc_RAM_END;

bool ipc_shm_init (void)
{
    if ((uint32_t) &__ddsc_RAM_END > IPC_SHM_BASE)
    {
        return false;
    }

    memset((void *) IPC_SHM_BASE, 0, sizeof(ipc_shm_t));
    __DMB();
    IPC_SHM->magic = IPC_SHM_MAGIC;
    __DMB();

    return true;
}

#endif

bool ipc_shm_ready (void)
{
    return IPC_SHM_MAGIC == IPC_SHM->magic;
}

bool ipc_ring_push (ipc_ring_t * p_ring, ipc_msg_t const * p_msg)
{
    uint32_t head = p_ring->head;

    if ((head - p_ring->tail) >= IPC_RING_SLOTS)
    {
        return false;
    }

    p_ring->slot[head & (IPC_RING_SLOTS - 1U)] = *p_msg;
    __DMB();                                        /* slot visible before the new head */
    p_ring->head = head + 1U;

    return true;
}

bool ipc_ring_pop (ipc_ring_t * p_ring, ipc_msg_t * p_msg)
{
    uint32_t tail = p_ring->tail;

    if (p_ring->head == tail)
    {
        return false;
    }

    __DMB();                                        /* read the slot only after seeing the head */
    *p_msg = p_ring->slot[tail & (IPC_RING_SLOTS - 1U)];
    __DMB();                                        /* slot read done before handing it back */
    p_ring->tail = tail + 1U;

    return true;
}
