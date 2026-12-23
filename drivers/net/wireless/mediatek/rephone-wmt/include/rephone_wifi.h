/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef REPHONE_WIFI_H
#define REPHONE_WIFI_H

#include <linux/types.h>

struct net_device;

enum ENUM_RESET_STATUS {
	RESET_FAIL,
	RESET_SUCCESS,
};

enum rephone_wifi_buffer {
	BUF_TYPE_NVRAM,
	BUF_TYPE_DRV_CFG,
	BUF_TYPE_FW_CFG,
	BUF_TYPE_XONV,
	BUF_TYPE_NUM,
};

/* Pass by value. Mode zero selects P2P, mode one selects a software AP. */
struct PARAM_CUSTOM_P2P_SET_STRUCT {
	u32 u4Enable;
	u32 u4Mode;
};

void register_set_p2p_mode_handler(int (*handler)(struct net_device *dev,
						  struct PARAM_CUSTOM_P2P_SET_STRUCT mode));
void register_set_wifi_test_mode_fwdl_handler(void (*handler)(int));
void register_is_wifi_in_test_mode_handler(u8 (*handler)(struct net_device *dev));
void register_file_buf_handler(u8 (*handler)(void *ctx, const char __user *buf, u16 len),
			       void *ctx, u8 type);
void update_driver_loaded_status(u8 loaded);
int update_wr_mtx_down_up_status(u8 down, u8 blocking);
u32 get_low_latency_mode(void);
u32 get_wifi_standalone_log_mode(void);
int wifi_reset_start(void);
int wifi_reset_end(enum ENUM_RESET_STATUS status);

#endif
