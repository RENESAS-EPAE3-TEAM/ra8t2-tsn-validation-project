#include "new_thread0.h"
#include "ipc_shm.h"

/* Max messages handled per pass before the tick is refreshed. */
#define IPC_ECHO_BURST  (64U)

/* New Thread entry function */
/* pvParameters contains TaskHandle_t */
void new_thread0_entry(void *pvParameters) {
	FSP_PARAMETER_NOT_USED(pvParameters);

	/* Publish the shared block before CPU1 runs, so CPU1 never sees a half-initialised ring.
	 * If CPU0's RAM ever grows into IPC_SHM_BASE, the block is left alone and CPU1's
	 * "ipc" command reports it as not ready. */
	bool ipc_ok = ipc_shm_init();

	/* Clocks and pins are already set up by the BSP before any thread runs, so CPU1 (CM33, gPTP + terminal) can
	 * be released now. It starts at the CPU1 flash partition (BSP_PARTITION_FLASH_CPU1_S_START). */
#if BSP_MULTICORE_PROJECT
	R_BSP_SecondaryCoreStart();
#endif

	if (!ipc_ok) {
		while (1) {
			vTaskDelay(1);
		}
	}

	/* Step 4 echo responder: every ECHO_REQ from CPU1 goes straight back as ECHO_RSP.
	 * Busy-polls -- CPU0 has nothing else to do yet. */
	while (1) {
		ipc_msg_t msg;
		uint32_t  n = 0U;

		while ((n < IPC_ECHO_BURST) && ipc_ring_pop(&IPC_SHM->to_cpu0, &msg)) {
			if (IPC_MSG_ECHO_REQ == msg.type) {
				msg.type = IPC_MSG_ECHO_RSP;
				while (!ipc_ring_push(&IPC_SHM->to_cpu1, &msg)) {
					/* CPU1 keeps at most IPC_RING_SLOTS in flight, so this only waits for CPU1 to drain */
				}
				IPC_SHM->cpu0_echo_count++;
			}
			n++;
		}

		IPC_SHM->cpu0_tick = xTaskGetTickCount();
	}
}
