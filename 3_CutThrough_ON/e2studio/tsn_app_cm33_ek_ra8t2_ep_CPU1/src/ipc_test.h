/***********************************************************************************************************************
 * File Name    : ipc_test.h
 * Description  : Step 4 inter-core channel test, CPU1 console side. See ipc_test.c.
 **********************************************************************************************************************/
#ifndef IPC_TEST_H_
#define IPC_TEST_H_

#include <stdint.h>

void ipc_test_print_status(void);

/* count 0 = default (1000000), window 0 = 1. Blocks the caller until done or CPU0 stops answering for 1 s. */
void ipc_test_run(uint32_t count, uint32_t window);

#endif /* IPC_TEST_H_ */
