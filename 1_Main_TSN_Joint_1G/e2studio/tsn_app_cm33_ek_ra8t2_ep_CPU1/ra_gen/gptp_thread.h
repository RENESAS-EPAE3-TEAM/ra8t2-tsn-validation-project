/* generated thread header file - do not edit */
#ifndef GPTP_THREAD_H_
#define GPTP_THREAD_H_
#include "bsp_api.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "hal_data.h"
#ifdef __cplusplus
                extern "C" void gptp_thread_entry(void * pvParameters);
                #else
extern void gptp_thread_entry(void *pvParameters);
#endif
#include "r_ether_api.h"
#include "r_rmac.h"
#include "rm_gptp_eswm.h"

FSP_HEADER
/** Ether on RMAC Instance. */
extern const ether_instance_t g_ether1;

/** Access the RMAC instance using these structures when calling API functions directly (::p_api is not used). */
extern rmac_instance_ctrl_t g_ether1_ctrl;
extern const ether_cfg_t g_ether1_cfg;

#ifndef app_ether_rx_callback
void app_ether_rx_callback(ether_callback_args_t *p_args);
#endif
/** Ether on RMAC Instance. */
extern const ether_instance_t g_ether0;

/** Access the RMAC instance using these structures when calling API functions directly (::p_api is not used). */
extern rmac_instance_ctrl_t g_ether0_ctrl;
extern const ether_cfg_t g_ether0_cfg;

#ifndef app_ether_rx_callback
void app_ether_rx_callback(ether_callback_args_t *p_args);
#endif
/* Instance for gPTP ESWM. */
extern gptp_eswm_instance_t g_gptp_eswm0;
extern gptp_eswm_instance_ctrl_t g_gptp_eswm0_ctrl;
extern gptp_eswm_cfg_t g_gptp_eswm0_cfg;

FSP_FOOTER
#endif /* GPTP_THREAD_H_ */
