/***********************************************************************************************************************
 * File Name    : lwip_feature.h
 * Description  : Enable/disable wrapper for the LwIP feature, run on the RA-Configurator-generated
 *                "Main Thread" (main_thread).
 **********************************************************************************************************************/
#ifndef LWIP_FEATURE_H
#define LWIP_FEATURE_H

#include <stdbool.h>

void lwip_feature_start(void);
void lwip_feature_stop(void);

/** Polled by main_thread_entry() -- true once app_feature_enable(APP_FEATURE_LWIP, true)
 *  has run (from app_feature_registry_init() or the RTT "enable lwip" command). */
bool lwip_feature_is_start_requested(void);

#endif /* LWIP_FEATURE_H */
