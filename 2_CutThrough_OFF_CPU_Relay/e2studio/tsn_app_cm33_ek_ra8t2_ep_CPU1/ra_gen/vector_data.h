/* generated vector header file - do not edit */
#ifndef VECTOR_DATA_H
#define VECTOR_DATA_H
#ifdef __cplusplus
        extern "C" {
        #endif
/* Number of interrupts allocated */
#ifndef VECTOR_DATA_IRQ_COUNT
#define VECTOR_DATA_IRQ_COUNT    (6)
#endif
/* ISR prototypes */
void layer3_switch_gwdi_isr(void);
void layer3_switch_eaei_isr(void);
void rmac_phy_easi_isr(void);
void gpt_counter_overflow_isr(void);

/* Vector table allocations */
#define VECTOR_NUMBER_ETHER_GWDI0 ((IRQn_Type) 0) /* ETHER GWDI0 (GWCA Data Interrupt 0) */
#define ETHER_GWDI0_IRQn          ((IRQn_Type) 0) /* ETHER GWDI0 (GWCA Data Interrupt 0) */
#define VECTOR_NUMBER_ETHER_EAEI0 ((IRQn_Type) 1) /* ETHER EAEI0 (ETHA0 Error Interrupt) */
#define ETHER_EAEI0_IRQn          ((IRQn_Type) 1) /* ETHER EAEI0 (ETHA0 Error Interrupt) */
#define VECTOR_NUMBER_ETHER_EAEI1 ((IRQn_Type) 2) /* ETHER EAEI1 (ETHA1 Error Interrupt) */
#define ETHER_EAEI1_IRQn          ((IRQn_Type) 2) /* ETHER EAEI1 (ETHA1 Error Interrupt) */
#define VECTOR_NUMBER_ETHER_EASI0 ((IRQn_Type) 3) /* ETHER EASI0 (ETHA0 Status Interrupt) */
#define ETHER_EASI0_IRQn          ((IRQn_Type) 3) /* ETHER EASI0 (ETHA0 Status Interrupt) */
#define VECTOR_NUMBER_ETHER_EASI1 ((IRQn_Type) 4) /* ETHER EASI1 (ETHA1 Status Interrupt) */
#define ETHER_EASI1_IRQn          ((IRQn_Type) 4) /* ETHER EASI1 (ETHA1 Status Interrupt) */
#define VECTOR_NUMBER_GPT0_COUNTER_OVERFLOW ((IRQn_Type) 5) /* GPT0 COUNTER OVERFLOW (Overflow) */
#define GPT0_COUNTER_OVERFLOW_IRQn          ((IRQn_Type) 5) /* GPT0 COUNTER OVERFLOW (Overflow) */
/* The number of entries required for the ICU vector table. */
#define BSP_ICU_VECTOR_NUM_ENTRIES (6)

#ifdef __cplusplus
        }
        #endif
#endif /* VECTOR_DATA_H */
