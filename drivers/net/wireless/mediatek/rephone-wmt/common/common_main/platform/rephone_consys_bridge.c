// SPDX-License-Identifier: GPL-2.0-only
/* Native Rephone CONSYS adapter for the MediaTek WMT protocol core.
 * EMI descriptors/options retain MediaTek copyright2016 and provenance from
 * mt6768.c at ../SOURCE.json pin98ed03615457ba6648858a42f6f90cb049fd1b53.
 * No platform driver, raw MMIO mapping, secure call or power register writer.
 * Optional unsupported Android diagnostics explicitly fail or expose no data.
 */
#include "osal_typedef.h"
#include "mtk_wcn_consys_hw.h"
#include "mt6768.h"
#include "wmt_ic.h"
#include "../../../native/consys_native.h"
#include <linux/mutex.h>
#include <linux/module.h>

phys_addr_t gConEmiPhyBase;
unsigned long long gConEmiSize;
EXPORT_SYMBOL(gConEmiPhyBase);
EXPORT_SYMBOL(gConEmiSize);
static DEFINE_MUTEX(session_lock);
static bool session_on, session_pinned;
static int session_fault;
static int chip_reset_status;
#include "../../../btif-native/rephone_btif.h"
static EMI_CTRL_STATE_OFFSET mtk_wcn_emi_state_off = {
	.emi_apmem_ctrl_state = EXP_APMEM_CTRL_STATE,
	.emi_apmem_ctrl_host_sync_state = EXP_APMEM_CTRL_HOST_SYNC_STATE,
	.emi_apmem_ctrl_host_sync_num = EXP_APMEM_CTRL_HOST_SYNC_NUM,
	.emi_apmem_ctrl_chip_sync_state = EXP_APMEM_CTRL_CHIP_SYNC_STATE,
	.emi_apmem_ctrl_chip_sync_num = EXP_APMEM_CTRL_CHIP_SYNC_NUM,
	.emi_apmem_ctrl_chip_sync_addr = EXP_APMEM_CTRL_CHIP_SYNC_ADDR,
	.emi_apmem_ctrl_chip_sync_len = EXP_APMEM_CTRL_CHIP_SYNC_LEN,
	.emi_apmem_ctrl_chip_print_buff_start = EXP_APMEM_CTRL_CHIP_PRINT_BUFF_START,
	.emi_apmem_ctrl_chip_print_buff_len = EXP_APMEM_CTRL_CHIP_PRINT_BUFF_LEN,
	.emi_apmem_ctrl_chip_print_buff_idx = EXP_APMEM_CTRL_CHIP_PRINT_BUFF_IDX,
	.emi_apmem_ctrl_chip_int_status = EXP_APMEM_CTRL_CHIP_INT_STATUS,
	.emi_apmem_ctrl_chip_paded_dump_end = EXP_APMEM_CTRL_CHIP_PAGED_DUMP_END,
	.emi_apmem_ctrl_host_outband_assert_w1 = EXP_APMEM_CTRL_HOST_OUTBAND_ASSERT_W1,
	.emi_apmem_ctrl_chip_page_dump_num = EXP_APMEM_CTRL_CHIP_PAGE_DUMP_NUM,
	.emi_apmem_ctrl_assert_flag = EXP_APMEM_CTRL_ASSERT_FLAG,
};

static CONSYS_EMI_ADDR_INFO mtk_wcn_emi_addr_info = {
	.emi_phy_addr = CONSYS_EMI_FW_PHY_BASE,
	.paged_trace_off = CONSYS_EMI_PAGED_TRACE_OFFSET,
	.paged_dump_off = CONSYS_EMI_PAGED_DUMP_OFFSET,
	.full_dump_off = CONSYS_EMI_FULL_DUMP_OFFSET,
	.emi_remap_offset = CONSYS_EMI_MAPPING_OFFSET,
	.p_ecso = &mtk_wcn_emi_state_off,
	.emi_core_dump_offset = CONSYS_EMI_COREDUMP_OFFSET,
	.pda_dl_patch_flag = 1,
	.emi_met_size = 0, /* optional Android MET logger unsupported */
	.emi_met_data_offset = CONSYS_EMI_MET_DATA_OFFSET,
};

static int native_power(unsigned int on, unsigned int clock)
{
 int ret, state;
 u32 ip, hw, fw;
 if (clock != 1 || on > 1) return -EINVAL;
 mutex_lock(&session_lock);
 if (session_fault) { ret = session_fault; goto out; }
 if (!!on == session_on) { ret = 0; goto out; }
 if (!on && rephone_btif_active()) { ret = -EBUSY; goto out; }
 if (on && !try_module_get(THIS_MODULE)) { ret = -ENODEV; goto out; }
 ret = on ? rephone_consys_session_start() : rephone_consys_session_stop();
 state = rephone_consys_session_state();
 if (!ret && on) {
  ret = rephone_consys_identity(&ip, &hw, &fw);
  if (!ret) ret = mtk_wcn_soc_set_patch_info(ip, fw);
  if (ret) { rephone_consys_session_stop(); state = rephone_consys_session_state(); }
 }
 if (!ret && state != !!on) ret = -EIO;
 if (on) session_pinned = true;
 if (!ret) session_on = !!on;
 else if (!on || state != 0) session_fault = ret; /* unverified hardware is recovery-only */
 if (state == 0 && session_pinned) {
  session_pinned = false;module_put(THIS_MODULE);
 }
out:
 mutex_unlock(&session_lock);
 return ret;
}
INT32 mtk_wcn_consys_jtag_set_for_mcu(VOID)
{
 return -EOPNOTSUPP;
}

UINT32 mtk_wcn_consys_jtag_flag_ctrl(UINT32 en)
{
 return -EOPNOTSUPP;
}

UINT32 mtk_wcn_consys_hw_osc_en_ctrl(UINT32 en)
{
 return -EOPNOTSUPP;
}

P_WMT_CONSYS_IC_OPS mtk_wcn_get_consys_ic_ops(VOID)
{
 return NULL;
}

INT32 mtk_wcn_consys_sleep_info_read_all_ctrl(P_CONSYS_STATE state)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_sleep_info_clear(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_sleep_info_restore(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_hw_reg_ctrl(UINT32 on, UINT32 co_clock_type)
{
 return native_power(on, co_clock_type);
}

INT32 mtk_wcn_consys_hw_bt_paldo_ctrl(UINT32 enable)
{
 return enable && !session_on ? -ENOTCONN : 0;
}

INT32 mtk_wcn_consys_hw_wifi_paldo_ctrl(UINT32 enable)
{
 return enable && !session_on ? -ENOTCONN : 0;
}

INT32 mtk_wcn_consys_hw_efuse_paldo_ctrl(UINT32 enable, UINT32 co_clock_type)
{
 return enable && !session_on ? -ENOTCONN : 0;
}

INT32 mtk_wcn_consys_hw_vcn28_ctrl(UINT32 enable)
{
#ifdef CONFIG_MTK_COMBO_GPS
 /* The native session includes the VCN28 vote for its entire lifetime. */
 return READ_ONCE(session_on) ? 0 : -ENOTCONN;
#else
 return -EOPNOTSUPP;
#endif
}

UINT32 mtk_wcn_consys_soc_chipid(VOID)
{
 return 0x6768;
}

UINT32 mtk_wcn_consys_get_adie_chipid(VOID)
{
 return 0; /* A-die is queried through the firmware protocol, not fabricated. */
}

INT32 mtk_wcn_consys_detect_adie_chipid(UINT32 co_clock_type)
{
 return -EOPNOTSUPP;
}

struct pinctrl *mtk_wcn_consys_get_pinctrl(void)
{
 return NULL;
}

INT32 mtk_wcn_consys_hw_gpio_ctrl(UINT32 on)
{
 /* Pins/reset/supplies are aggregated in the native runtime lease. */
 return on && !session_on ? -ENOTCONN : 0;
}

INT32 mtk_wcn_consys_hw_pwr_on(UINT32 co_clock_type)
{
 return native_power(1, co_clock_type);
}

INT32 mtk_wcn_consys_hw_pwr_off(UINT32 co_clock_type)
{
 return native_power(0, co_clock_type);
}

INT32 mtk_wcn_consys_hw_rst(UINT32 co_clock_type)
{
 int ret;
 if (rephone_btif_active()) return -EBUSY;
 ret = native_power(0, co_clock_type);
 return ret ?: native_power(1, co_clock_type);
}

INT32 mtk_wcn_consys_hw_state_show(VOID)
{
 return session_fault ?: session_on;
}

INT32 mtk_wcn_consys_hw_restore(struct device *device)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_hw_init(VOID)
{
 int ret = rephone_consys_memory_info(&gConEmiPhyBase, &gConEmiSize);
 if (ret) return ret;
 mtk_wcn_emi_addr_info.emi_ap_phy_addr = gConEmiPhyBase;
 mtk_wcn_emi_addr_info.emi_size = gConEmiSize;
 mtk_wcn_emi_addr_info.emi_ram_bt_buildtime_offset = CONSYS_EMI_RAM_BT_BUILDTIME_OFFSET;
 mtk_wcn_emi_addr_info.emi_ram_wifi_buildtime_offset = CONSYS_EMI_RAM_WIFI_BUILDTIME_OFFSET;
 mtk_wcn_emi_addr_info.emi_ram_mcu_buildtime_offset = CONSYS_EMI_RAM_MCU_BUILDTIME_OFFSET;
 mtk_wcn_emi_addr_info.emi_patch_mcu_buildtime_offset = CONSYS_EMI_PATCH_MCU_BUILDTIME_OFFSET;
 return 0;
}

INT32 mtk_wcn_consys_hw_deinit(VOID)
{
 return native_power(0, 1);
}

PUINT8 mtk_wcn_consys_emi_virt_addr_get(UINT32 ctrl_state_offset)
{
 return NULL; /* raw aliases cannot outlive the serialized native lease */
}

INT32 mtk_wcn_consys_set_dbg_mode(UINT32 flag)
{
 return rephone_consys_memory_write(CONSYS_EMI_COREDUMP_OFFSET + EXP_APMEM_CTRL_CHIP_FW_DBGLOG_MODE, &flag, sizeof(flag));
}

INT32 mtk_wcn_consys_set_dynamic_dump(PUINT32 str_buf)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_co_clock_type(VOID)
{
 return 1;
}

P_CONSYS_EMI_ADDR_INFO mtk_wcn_consys_soc_get_emi_phy_add(VOID)
{
 return gConEmiPhyBase ? &mtk_wcn_emi_addr_info : NULL;
}

UINT32 mtk_wcn_consys_read_cpupcr(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_poll_cpucpr_dump(UINT32 times, UINT32 sleep_ms)
{
 return -EOPNOTSUPP;
}

VOID mtk_wcn_force_trigger_assert_debug_pin(VOID)
{
 pr_debug("Rephone: optional mtk_wcn_force_trigger_assert_debug_pin unavailable\n");
}

INT32 mtk_wcn_consys_read_irq_info_from_dts(PINT32 irq_num, PUINT32 irq_flag)
{
 return -EOPNOTSUPP;
}

VOID mtk_wcn_consys_hang_debug(VOID)
{
 pr_debug("Rephone: optional mtk_wcn_consys_hang_debug unavailable\n");
}

UINT32 mtk_consys_get_gps_lna_pin_num(VOID)
{
 return 0xffffffff;
}

INT32 mtk_wcn_consys_reg_ctrl(UINT32 is_write, enum CONSYS_BASE_ADDRESS_INDEX index, UINT32 offset,
		PUINT32 value)
{
 return -EOPNOTSUPP;
}

INT32 mtk_consys_check_reg_readable(VOID)
{
 return 0; /* raw host MMIO capability is not exposed */
}

INT32 mtk_consys_check_reg_readable_by_addr(SIZE_T addr)
{
 return 0; /* raw host MMIO capability is not exposed */
}

VOID mtk_wcn_consys_clock_fail_dump(VOID)
{
 pr_debug("Rephone: optional mtk_wcn_consys_clock_fail_dump unavailable\n");
}

INT32 mtk_consys_is_connsys_reg(UINT32 addr)
{
 return 0; /* raw host MMIO capability is not exposed */
}

VOID mtk_consys_set_mcif_mpu_protection(MTK_WCN_BOOL enable)
{
 pr_debug("Rephone: optional mtk_consys_set_mcif_mpu_protection unavailable\n");
}

INT32 mtk_consys_is_calibration_backup_restore_support(VOID)
{
 return 0; /* capability false: no backup/restore mapping is exported */
}

VOID mtk_consys_set_chip_reset_status(INT32 status)
{
 chip_reset_status = status;
}

INT32 mtk_consys_chip_reset_status(VOID)
{
 return chip_reset_status;
}

INT32 mtk_consys_is_ant_swap_enable_by_hwid(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_consys_dump_osc_state(P_CONSYS_STATE state)
{
 return -EOPNOTSUPP;
}

VOID mtk_wcn_consys_ic_get_ant_sel_cr_addr(PUINT32 default_invert_cr, PUINT32 default_invert_bit)
{
 pr_debug("Rephone: optional mtk_wcn_consys_ic_get_ant_sel_cr_addr unavailable\n");
}

INT32 mtk_wcn_consys_dump_gating_state(P_CONSYS_STATE state)
{
 return -EOPNOTSUPP;
}

UINT64 mtk_wcn_consys_get_options(VOID)
{
 return OPT_QUERY_ADIE | OPT_WIFI_LTE_COEX |
 OPT_BT_TSSI_FROM_WIFI_CONFIG_NEW_OPID | OPT_INIT_COEX_BEFORE_RF_CALIBRATION |
 OPT_COEX_CONFIG_ADJUST | OPT_COEX_CONFIG_ADJUST_NEW_FLAG | OPT_WIFI_LTE_COEX_TABLE_3 |
 OPT_COEX_EXT_ELNA_GAIN_P1_SUPPORT | OPT_NORMAL_PATCH_DWN_3 | OPT_PATCH_CHECKSUM;
}

INT32 mtk_wcn_consys_cmd_tx_timeout_dump(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_cmd_rx_timeout_dump(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_cmd_pre_rx_timeout_dump(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_coredump_timeout_dump(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_assert_timeout_dump(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wnc_consys_before_chip_reset_dump(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_pc_log_dump(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_ipi_timeout_dump(VOID)
{
 return -EOPNOTSUPP;
}

VOID mtk_wcn_consys_set_vcn33_1_voltage(UINT32 voltage)
{
 pr_debug("Rephone: optional mtk_wcn_consys_set_vcn33_1_voltage unavailable\n");
}

PVOID mtk_wcn_consys_clock_get_regmap(VOID)
{
 return NULL;
}

UINT32 mtk_wcn_consys_wakeup_btif_irq_pull_low(VOID)
{
 return -EOPNOTSUPP;
}

INT32 mtk_wcn_consys_get_debug_reg_ary_size(VOID)
{
 return 0;
}

P_REG_MAP_ADDR mtk_wcn_consys_get_debug_reg_ary(VOID)
{
 return NULL;
}

struct platform_device *get_consys_device(void)
{
 return NULL;
}

EXPORT_SYMBOL(mtk_wcn_consys_hw_wifi_paldo_ctrl);
EXPORT_SYMBOL(mtk_wcn_consys_hw_efuse_paldo_ctrl);
