/* generated common source file - do not edit */
#include "common_data.h"

gpt_instance_ctrl_t g_timer0_ctrl;
#if 0
const gpt_extended_pwm_cfg_t g_timer0_pwm_extend =
{
    .trough_ipl             = (BSP_IRQ_DISABLED),
#if defined(VECTOR_NUMBER_GPT0_COUNTER_UNDERFLOW)
    .trough_irq             = VECTOR_NUMBER_GPT0_COUNTER_UNDERFLOW,
#else
    .trough_irq             = FSP_INVALID_VECTOR,
#endif
    .poeg_link              = GPT_POEG_LINK_POEG0,
    .output_disable         = (gpt_output_disable_t) ( GPT_OUTPUT_DISABLE_NONE),
    .adc_trigger            = (gpt_adc_trigger_t) ( GPT_ADC_TRIGGER_NONE),
    .dead_time_count_up     = 0,
    .dead_time_count_down   = 0,
    .adc_a_compare_match    = 0,
    .adc_b_compare_match    = 0,
    .interrupt_skip_source  = GPT_INTERRUPT_SKIP_SOURCE_NONE,
    .interrupt_skip_count   = GPT_INTERRUPT_SKIP_COUNT_0,
    .interrupt_skip_adc     = GPT_INTERRUPT_SKIP_ADC_NONE,
    .gtioca_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
    .gtiocb_disable_setting = GPT_GTIOC_DISABLE_PROHIBITED,
};
#endif
const gpt_extended_cfg_t g_timer0_extend =
		{
				.gtioca = { .output_enabled = false, .stop_level =
						GPT_PIN_LEVEL_LOW }, .gtiocb =
						{ .output_enabled = false, .stop_level =
								GPT_PIN_LEVEL_LOW }, .start_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .stop_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .clear_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .count_up_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .count_down_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .capture_a_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .capture_b_source =
						(gpt_source_t)(GPT_SOURCE_NONE), .capture_a_ipl =
						(BSP_IRQ_DISABLED), .capture_b_ipl = (BSP_IRQ_DISABLED),
				.compare_match_c_ipl = (BSP_IRQ_DISABLED),
				.compare_match_d_ipl = (BSP_IRQ_DISABLED),
				.compare_match_e_ipl = (BSP_IRQ_DISABLED),
				.compare_match_f_ipl = (BSP_IRQ_DISABLED),
#if defined(VECTOR_NUMBER_GPT0_CAPTURE_COMPARE_A)
    .capture_a_irq         = VECTOR_NUMBER_GPT0_CAPTURE_COMPARE_A,
#else
				.capture_a_irq = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_GPT0_CAPTURE_COMPARE_B)
    .capture_b_irq         = VECTOR_NUMBER_GPT0_CAPTURE_COMPARE_B,
#else
				.capture_b_irq = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_GPT0_COMPARE_C)
    .compare_match_c_irq   = VECTOR_NUMBER_GPT0_COMPARE_C,
#else
				.compare_match_c_irq = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_GPT0_COMPARE_D)
    .compare_match_d_irq   = VECTOR_NUMBER_GPT0_COMPARE_D,
#else
				.compare_match_d_irq = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_GPT0_COMPARE_E)
    .compare_match_e_irq   = VECTOR_NUMBER_GPT0_COMPARE_E,
#else
				.compare_match_e_irq = FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_GPT0_COMPARE_F)
    .compare_match_f_irq   = VECTOR_NUMBER_GPT0_COMPARE_F,
#else
				.compare_match_f_irq = FSP_INVALID_VECTOR,
#endif
				.compare_match_value = { (uint32_t) 0x0, /* CMP_A */
						(uint32_t) 0x0, /* CMP_B */(uint32_t) 0x0, /* CMP_C */
						(uint32_t) 0x0, /* CMP_D */(uint32_t) 0x0, /* CMP_E */
						(uint32_t) 0x0, /* CMP_F */}, .compare_match_status =
						((0U << 5U) | (0U << 4U) | (0U << 3U) | (0U << 2U)
								| (0U << 1U) | 0U), .capture_filter_gtioca =
						GPT_CAPTURE_FILTER_NONE, .capture_filter_gtiocb =
						GPT_CAPTURE_FILTER_NONE,
#if 0
    .p_pwm_cfg             = &g_timer0_pwm_extend,
#else
				.p_pwm_cfg = NULL,
#endif
#if 0
    .gtior_setting.gtior_b.gtioa  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.oadflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.oahld  = 0U,
    .gtior_setting.gtior_b.oae    = (uint32_t) false,
    .gtior_setting.gtior_b.oadf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfaen  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsa  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
    .gtior_setting.gtior_b.gtiob  = (0U << 4U) | (0U << 2U) | (0U << 0U),
    .gtior_setting.gtior_b.obdflt = (uint32_t) GPT_PIN_LEVEL_LOW,
    .gtior_setting.gtior_b.obhld  = 0U,
    .gtior_setting.gtior_b.obe    = (uint32_t) false,
    .gtior_setting.gtior_b.obdf   = (uint32_t) GPT_GTIOC_DISABLE_PROHIBITED,
    .gtior_setting.gtior_b.nfben  = ((uint32_t) GPT_CAPTURE_FILTER_NONE & 1U),
    .gtior_setting.gtior_b.nfcsb  = ((uint32_t) GPT_CAPTURE_FILTER_NONE >> 1U),
#else
				.gtior_setting.gtior = 0U,
#endif

				.gtioca_polarity = GPT_GTIOC_POLARITY_NORMAL, .gtiocb_polarity =
						GPT_GTIOC_POLARITY_NORMAL, };

const timer_cfg_t g_timer0_cfg = { .mode = TIMER_MODE_PERIODIC,
/* Actual period: 0.001 seconds. Actual duty: 50%. */.period_counts =
		(uint32_t) 0x3d090, .duty_cycle_counts = 0x1e848, .source_div =
		(timer_source_div_t) 0, .channel = 0, .p_callback =
		rm_lwip_sys_baremetal_timer_callback,
/** If NULL then do not add & */
#if defined(NULL)
    .p_context           = NULL,
#else
		.p_context = (void*) &NULL,
#endif
		.p_extend = &g_timer0_extend, .cycle_end_ipl = (1),
#if defined(VECTOR_NUMBER_GPT0_COUNTER_OVERFLOW)
    .cycle_end_irq       = VECTOR_NUMBER_GPT0_COUNTER_OVERFLOW,
#else
		.cycle_end_irq = FSP_INVALID_VECTOR,
#endif
		};
/* Instance structure to use this module. */
const timer_instance_t g_timer0 = { .p_ctrl = &g_timer0_ctrl, .p_cfg =
		&g_timer0_cfg, .p_api = &g_timer_on_gpt };
rm_lwip_sys_baremetal_ctrl_t lwip_sys_baremetal_ctrl;
rm_lwip_sys_baremetal_cfg_t lwip_sys_baremetal_cfg = { .p_timer_instance =
		&g_timer0 };

rm_lwip_sys_baremetal_instance_t lwip_sys_baremetal_instance = { .p_ctrl =
		&lwip_sys_baremetal_ctrl, .p_cfg = &lwip_sys_baremetal_cfg };

rm_lwip_sys_baremetal_instance_t* rm_lwip_sys_baremetal_set_instance(void) {
	return &lwip_sys_baremetal_instance;
}
gptp_sys_freertos_instance_ctrl_t g_gptp_sys_port0_ctrl;
gptp_sys_port_cfg_t g_gptp_sys_port0_cfg =
		{ .p_context = NULL, .p_extend = NULL, };

gptp_sys_port_instance_t g_gptp_sys_port0 = { .p_ctrl = &g_gptp_sys_port0_ctrl,
		.p_cfg = &g_gptp_sys_port0_cfg, };
gptp_instance_ctrl_t g_gptp0_ctrl;

const gptp_cfg_t g_gptp0_cfg = { .p_callback = NULL, .p_context = NULL,
		.p_extend = NULL, };

/* Instance structure to use this module. */
const gptp_instance_t g_gptp0 = { .p_ctrl = &g_gptp0_ctrl,
		.p_cfg = &g_gptp0_cfg, .p_api = &g_gptp_on_gptp, };
const ether_phy_lsi_cfg_t g_rmac_phy_lsi3 = { .address = 1, .type =
		ETHER_PHY_LSI_TYPE_KIT_COMPONENT, };
const ether_phy_lsi_cfg_t g_rmac_phy_lsi2 = { .address = 1, .type =
		ETHER_PHY_LSI_TYPE_KIT_COMPONENT, };
rmac_phy_instance_ctrl_t g_rmac_phy1_ctrl;
#define RA_NOT_DEFINED (1)
const rmac_phy_extended_cfg_t g_rmac_phy1_extended_cfg = {
		.p_target_init = NULL, .p_target_link_partner_ability_get = NULL,
		.frame_format = RMAC_PHY_FRAME_FORMAT_MDIO, .mdc_clock_rate = 2500000,
		.mdio_hold_time = 7, .mdio_capture_time = 0, .p_phy_lsi_cfg_list = {
#if (RA_NOT_DEFINED != g_rmac_phy_lsi2)
				&g_rmac_phy_lsi2,
#else
    	NULL,
#endif
#if (RA_NOT_DEFINED != g_rmac_phy_lsi3)
				&g_rmac_phy_lsi3,
#else
    	NULL,
#endif
				}, .default_phy_lsi_cfg_index = 1, .frame_preemption_enable =
				false, .frame_preemption_verification_interval = 10, .easi_irq =
				{
#if defined(VECTOR_NUMBER_ETHER_EASI0)
        VECTOR_NUMBER_ETHER_EASI0,
    #else
						FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_ETHER_EASI1)
        VECTOR_NUMBER_ETHER_EASI1,
    #else
						FSP_INVALID_VECTOR,
#endif
				}, .easi_ipl = { (12), (12), }, .p_callback = NULL, .p_context =
				NULL, };
#undef RA_NOT_DEFINED

const ether_phy_cfg_t g_rmac_phy1_cfg = {

.channel = 0, .phy_reset_wait_time = 0x00020000, .mii_bit_access_wait_time = 0,
		.flow_control = ETHER_PHY_FLOW_CONTROL_DISABLE, .mii_type =
				ETHER_PHY_MII_TYPE_GMII, .p_context = NULL, .p_extend =
				&g_rmac_phy1_extended_cfg,

};
/* Instance structure to use this module. */
const ether_phy_instance_t g_rmac_phy1 = { .p_ctrl = &g_rmac_phy1_ctrl, .p_cfg =
		&g_rmac_phy1_cfg, .p_api = &g_ether_phy_on_rmac_phy };
const ether_phy_lsi_cfg_t g_rmac_phy_lsi1 = { .address = 0, .type =
		ETHER_PHY_LSI_TYPE_KIT_COMPONENT, };
const ether_phy_lsi_cfg_t g_rmac_phy_lsi0 = { .address = 0, .type =
		ETHER_PHY_LSI_TYPE_KIT_COMPONENT, };
rmac_phy_instance_ctrl_t g_rmac_phy0_ctrl;
#define RA_NOT_DEFINED (1)
const rmac_phy_extended_cfg_t g_rmac_phy0_extended_cfg = {
		.p_target_init = NULL, .p_target_link_partner_ability_get = NULL,
		.frame_format = RMAC_PHY_FRAME_FORMAT_MDIO, .mdc_clock_rate = 2500000,
		.mdio_hold_time = 7, .mdio_capture_time = 0, .p_phy_lsi_cfg_list = {
#if (RA_NOT_DEFINED != g_rmac_phy_lsi0)
				&g_rmac_phy_lsi0,
#else
    	NULL,
#endif
#if (RA_NOT_DEFINED != g_rmac_phy_lsi1)
				&g_rmac_phy_lsi1,
#else
    	NULL,
#endif
				}, .default_phy_lsi_cfg_index = 0, .frame_preemption_enable =
				false, .frame_preemption_verification_interval = 10, .easi_irq =
				{
#if defined(VECTOR_NUMBER_ETHER_EASI0)
        VECTOR_NUMBER_ETHER_EASI0,
    #else
						FSP_INVALID_VECTOR,
#endif
#if defined(VECTOR_NUMBER_ETHER_EASI1)
        VECTOR_NUMBER_ETHER_EASI1,
    #else
						FSP_INVALID_VECTOR,
#endif
				}, .easi_ipl = { (12), (12), }, .p_callback = NULL, .p_context =
				NULL, };
#undef RA_NOT_DEFINED

const ether_phy_cfg_t g_rmac_phy0_cfg = {

.channel = 0, .phy_reset_wait_time = 0x00020000, .mii_bit_access_wait_time = 0,
		.flow_control = ETHER_PHY_FLOW_CONTROL_DISABLE, .mii_type =
				ETHER_PHY_MII_TYPE_GMII, .p_context = NULL, .p_extend =
				&g_rmac_phy0_extended_cfg,

};
/* Instance structure to use this module. */
const ether_phy_instance_t g_rmac_phy0 = { .p_ctrl = &g_rmac_phy0_ctrl, .p_cfg =
		&g_rmac_phy0_cfg, .p_api = &g_ether_phy_on_rmac_phy };
layer3_switch_instance_ctrl_t g_layer3_switch0_ctrl;

uint8_t g_layer3_switch0_mac_address_port0[6] = { 0x00, 0x11, 0x22, 0x33, 0x44,
		0x00 };
uint8_t g_layer3_switch0_mac_address_port1[6] = { 0x00, 0x11, 0x22, 0x33, 0x44,
		0x00 };
layer3_switch_l3_filter_t g_layer3_switch0_l3_filter_list[10];

#define RA_NOT_DEFINED (1)
layer3_switch_cbs_cfg_t p_cbs_cfg_list_port0 = { .band_width_list = { 0, 0, 0,
		0, 0, 0, 0, 0 }, .max_burst_num_list = { 0, 0, 0, 0, 0, 0, 0, 0 }, };
layer3_switch_cbs_cfg_t p_cbs_cfg_list_port1 = { .band_width_list = { 0, 0, 0,
		0, 0, 0, 0, 0 }, .max_burst_num_list = { 0, 0, 0, 0, 0, 0, 0, 0 }, };

layer3_switch_port_cfg_t g_layer3_switch0_port0_cfg = { .p_cbs_cfg =
		&p_cbs_cfg_list_port0, .forwarding_to_cpu_enable =
		((LAYER3_SWITCH_PORT_BITMASK_PORT2 | 0U)
				& (1 << BSP_FEATURE_ESWM_GWCA_PORT)), .p_mac_address =
		g_layer3_switch0_mac_address_port0, .p_callback = NULL,
		.p_callback_memory = NULL, .p_context = NULL, };
layer3_switch_port_cfg_t g_layer3_switch0_port1_cfg = { .p_cbs_cfg =
		&p_cbs_cfg_list_port1, .forwarding_to_cpu_enable =
		((LAYER3_SWITCH_PORT_BITMASK_PORT2 | 0U)
				& (1 << BSP_FEATURE_ESWM_GWCA_PORT)), .p_mac_address =
		g_layer3_switch0_mac_address_port1, .p_callback = NULL,
		.p_callback_memory = NULL, .p_context = NULL, };

layer3_switch_ts_reception_process_descriptor_t g_layer3_switch0_ts_descriptor_array0[16];
layer3_switch_ts_reception_process_descriptor_t g_layer3_switch0_ts_descriptor_array1[16];

layer3_switch_descriptor_queue_cfg_t g_layer3_switch0_ts_descriptor_array0_cfg =
		{ .descriptor_format = LAYER3_SWITCH_DISCRIPTOR_FORMTAT_TX_TIMESTAMP,
				.type = LAYER3_SWITCH_QUEUE_TYPE_TX, .write_back_mode =
						LAYER3_SWITCH_WRITE_BACK_MODE_FULL,
				.p_descriptor_array = NULL, .p_ts_descriptor_array =
						g_layer3_switch0_ts_descriptor_array0,
				.rx_timestamp_storage =
						LAYER3_SWITCH_RX_TIMESTAMP_STORAGE_DISABLE,
				.array_length = 16, .ports = 0, };

layer3_switch_descriptor_queue_cfg_t g_layer3_switch0_ts_descriptor_array1_cfg =
		{ .descriptor_format = LAYER3_SWITCH_DISCRIPTOR_FORMTAT_TX_TIMESTAMP,
				.type = LAYER3_SWITCH_QUEUE_TYPE_TX, .write_back_mode =
						LAYER3_SWITCH_WRITE_BACK_MODE_FULL,
				.p_descriptor_array = NULL, .p_ts_descriptor_array =
						g_layer3_switch0_ts_descriptor_array1,
				.rx_timestamp_storage =
						LAYER3_SWITCH_RX_TIMESTAMP_STORAGE_DISABLE,
				.array_length = 16, .ports = 0, };

const layer3_switch_extended_cfg_t g_layer3_switch0_extended_cfg = {
		.p_ether_phy_instances = {
#if (RA_NOT_DEFINED != g_rmac_phy0)
				&g_rmac_phy0,
#else
        NULL,
#endif
#if (RA_NOT_DEFINED != g_rmac_phy1)
				&g_rmac_phy1,
#else
        NULL,
#endif
				}, .fowarding_target_port_masks = {
				(LAYER3_SWITCH_PORT_BITMASK_PORT2 | 0U),
				(LAYER3_SWITCH_PORT_BITMASK_PORT2 | 0U), (0U), },
		.ipv_queue_preemptable_bitmask = { (0U), (0U), },
		.frame_preemption_fragment_size = {
				LAYER3_SWITCH_PREEMPTABLE_FRAME_FRAGMENT_SIZE_64BYTE,
				LAYER3_SWITCH_PREEMPTABLE_FRAME_FRAGMENT_SIZE_64BYTE, },
		.p_mac_addresses = { g_layer3_switch0_mac_address_port0,
				g_layer3_switch0_mac_address_port1 }, .ipv_queue_depth_list = {
				{ 64, 64, 64, 64, 64, 64, 64, 64 }, { 64, 64, 64, 64, 64, 64,
						64, 64 } }, .p_port_cfg_list = {
				&g_layer3_switch0_port0_cfg, &g_layer3_switch0_port1_cfg },
		.l3_filter_list = g_layer3_switch0_l3_filter_list,
		.l3_filter_list_length = 10, .etha_error_irq_port_0 =
#if defined(VECTOR_NUMBER_ETHER_EAEI0)
    VECTOR_NUMBER_ETHER_EAEI0,
    #else
				FSP_INVALID_VECTOR,
#endif
		.etha_error_irq_port_1 =
#if defined(VECTOR_NUMBER_ETHER_EAEI1)
    VECTOR_NUMBER_ETHER_EAEI1,
    #else
				FSP_INVALID_VECTOR,
#endif
		.etha_error_ipl_port_0 = (12), .etha_error_ipl_port_1 = (12),
		.p_gptp_instance =
#if (RA_NOT_DEFINED != g_gptp0)
				&g_gptp0,
#else
        NULL,
#endif

		.p_ts_descriptor_arrays = { &g_layer3_switch0_ts_descriptor_array0_cfg,
				&g_layer3_switch0_ts_descriptor_array1_cfg },

		.gptp_timer_numbers = { 0, 0 }, };
#undef RA_NOT_DEFINED

const ether_switch_cfg_t g_layer3_switch0_cfg = { .channel = 0,

#if defined(VECTOR_NUMBER_ETHER_GWDI0)
    .irq            = VECTOR_NUMBER_ETHER_GWDI0,
#else
		.irq = FSP_INVALID_VECTOR,
#endif

		.ipl = (12),

		.p_callback = NULL, .p_context = NULL, .p_extend =
				&g_layer3_switch0_extended_cfg, };

/* Instance structure to use this module. */
const ether_switch_instance_t g_layer3_switch0 = { .p_ctrl =
		&g_layer3_switch0_ctrl, .p_cfg = &g_layer3_switch0_cfg, .p_api =
		&g_ether_switch_on_layer3_switch };
ioport_instance_ctrl_t g_ioport_ctrl;
const ioport_instance_t g_ioport = { .p_api = &g_ioport_on_ioport, .p_ctrl =
		&g_ioport_ctrl, .p_cfg = &g_bsp_pin_cfg, };
void g_common_init(void) {
}
