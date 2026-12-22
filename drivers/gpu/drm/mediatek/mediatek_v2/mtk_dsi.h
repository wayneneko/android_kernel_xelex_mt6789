/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#ifndef __MTK_DSI_H__
#define __MTK_DSI_H__

#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/clk.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_encoder.h>
#include <drm/drm_connector.h>
#include <drm/drm_panel.h>
#include <drm/drm_bridge.h>
#include <video/videomode.h>
#include <linux/hrtimer.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include "mtk_drm_crtc.h"
#include "mtk_drm_ddp_comp.h"
#include "mtk_panel_ext.h"
#ifndef DRM_CMDQ_DISABLE
#include <linux/soc/mediatek/mtk-cmdq-ext.h>
#else
#include "mtk-cmdq-ext.h"
#endif

enum MTK_CONNECTOR_PROP {
	CONNECTOR_PROP_PANEL_ID,
	CONNECTOR_PROP_MAX,
};

struct t_condition_wq {
	wait_queue_head_t wq;
	atomic_t condition;
};

struct mtk_dsi_driver_data {
	const u32 reg_cmdq0_ofs;
	const u32 reg_cmdq1_ofs;
	const u32 reg_vm_cmd_con_ofs;
	const u32 reg_vm_cmd_data0_ofs;
	const u32 reg_vm_cmd_data10_ofs;
	const u32 reg_vm_cmd_data20_ofs;
	const u32 reg_vm_cmd_data30_ofs;
	s32 (*poll_for_idle)(struct mtk_dsi *dsi, struct cmdq_pkt *handle);
	irqreturn_t (*irq_handler)(int irq, void *dev_id);
	char *esd_eint_compat;
	bool support_shadow;
	bool need_bypass_shadow;
	bool need_wait_fifo;
	bool dsi_buffer;
	bool dsi_irq_ts_debug;
	bool dsi_new_trail;
	u32 max_vfp;
	unsigned int (*mmclk_by_datarate)(struct mtk_dsi *dsi,
		struct mtk_drm_crtc *mtk_crtc, unsigned int en);
};

struct mtk_dsi {
	struct mtk_ddp_comp ddp_comp;
	struct device *dev;
	struct mipi_dsi_host host;
	struct drm_encoder encoder;
	struct drm_connector conn;
	struct drm_panel *panel;
	struct mtk_panel_ext *ext;
	struct cmdq_pkt_buffer cmdq_buf;
	struct drm_bridge *bridge;
	struct phy *phy;
	bool is_slave;
	struct mtk_dsi *slave_dsi;
	struct mtk_dsi *master_dsi;

	void __iomem *regs;

	struct clk *engine_clk;
	struct clk *digital_clk;
	struct clk *hs_clk;

	u32 data_rate;
	u32 d_rate;
	u32 bdg_data_rate;

	unsigned long mode_flags;
	enum mipi_dsi_pixel_format format;
	unsigned int lanes;
	struct videomode vm;
	int clk_refcnt;
	bool output_en;
	bool doze_enabled;
	u32 irq_data;
	wait_queue_head_t irq_wait_queue;
	struct mtk_dsi_driver_data *driver_data;

	struct t_condition_wq enter_ulps_done;
	struct t_condition_wq exit_ulps_done;
	struct t_condition_wq te_rdy;
	struct t_condition_wq frame_done;
	unsigned int hs_trail;
	unsigned int hs_prpr;
	unsigned int hs_zero;
	unsigned int lpx;
	unsigned int ta_get;
	unsigned int ta_sure;
	unsigned int ta_go;
	unsigned int da_hs_exit;
	unsigned int cont_det;
	unsigned int clk_zero;
	unsigned int clk_hs_prpr;
	unsigned int clk_hs_exit;
	unsigned int clk_hs_post;

	unsigned int vsa;
	unsigned int vbp;
	unsigned int vfp;
	unsigned int hsa_byte;
	unsigned int hbp_byte;
	unsigned int hfp_byte;
	/* for 6382 mipi hopping */
	bool bdg_mipi_hopping_sta;
	bool mipi_hopping_sta;
	bool panel_osc_hopping_sta;
	unsigned int data_phy_cycle;
	/* for Panel Master dcs read/write */
	struct mipi_dsi_device *dev_for_PM;
	/* property */
	struct drm_property *connector_property[CONNECTOR_PROP_MAX];
	unsigned int prop_val[CONNECTOR_PROP_MAX];
	bool pending_switch;

	/* Command-Mode adaptive V-Blank PLL & GCE TE sync */
	spinlock_t vsync_pll_lock;
	struct hrtimer vsync_hrtimer;
	struct hrtimer p26_porch_hrtimer;
	struct work_struct p26_pll_work;
	struct delayed_work p26_resync_work;
	bool dsi_reg_accessible;
	bool trig_loop_active;
	bool vsync_timer_active;
	bool p26_porch_timer_active;
	bool p26_lprx_active;
	bool p26_lprx_deferred_te;
	bool p26_resync_retry_soon;
	bool p26_outlier_pending;
	bool p26_idle_wake_deferred;
	bool p26_boot_te_probed;
	bool te_probe_active;
	bool te_probe_done;
	bool te_vblank_locked;
	bool p26_coldboot_dcs_done;
	bool p26_recovering;
	bool p26_shutdown_rails_off;
	bool p26_rails_unpowered;
	bool p26_recovery_clk_dropped;
	bool p26_ddic_dead;
	bool dcs45_valid;
	u8 p26_sync_mode;
	u8 p26_detected_te_mode;
	u8 p26_fast_resync_rem;
	u8 p26_period_reject_cnt;
	u8 dcs0e_val;
	u32 p26_consumed_dirty_seq;
	int dcs0e_ret;
	u16 dcs45_sl1;
	u16 dcs45_sl2;
	u16 dcs45_vtotal;
	u16 dcs45_vtot_cand;
	u16 dcs45_cal_sl;
	ktime_t dcs45_cal_t;
	ktime_t dcs45_vblank_anchor;
	ktime_t dcs45_last_meas_anchor;
	ktime_t p26_outlier_anchor;
	s64 dcs45_period_ns;
	s64 dcs45_locked_period_ns;
	unsigned int p26_target_pll_clk;
	unsigned int p26_hw_pll_clk;
	unsigned int te_probe_edges;
	unsigned int te_probe_max_edges;
	ktime_t te_probe_start;
	ktime_t te_probe_deadline;
	ktime_t te_first_edge;
	ktime_t te_last_edge;
	s64 te_min_delta_ns;
	s64 te_max_delta_ns;
	s64 locked_gap_thresh_ns;
	unsigned int te_cand_cnt;
	ktime_t te_cand_t[16];
	s64 te_cand_gap[16];
	ktime_t te_vblank_anchor;
	s64 vsync_period_ns;
	ktime_t next_vsync_target;
	ktime_t last_vsync_emit_time;
	ktime_t last_sf_sample_time;
	ktime_t last_gce_te_time;
	s64 p26_last_err_ns;
	s64 p26_max_abs_err_ns;
	unsigned int p26_resync_cnt;
	unsigned int p26_snap_cnt;
	unsigned int p26_porch_tick_age;
	unsigned int vsync_tick_cnt;
	unsigned int p26_cold_recover_cnt;
};

enum dsi_porch_type;

s32 mtk_dsi_poll_for_idle(struct mtk_dsi *dsi, struct cmdq_pkt *handle);
irqreturn_t mtk_dsi_irq_status(int irq, void *dev_id);
unsigned int mtk_dsi_set_mmclk_by_datarate_V1(struct mtk_dsi *dsi,
	struct mtk_drm_crtc *mtk_crtc, unsigned int en);
unsigned int mtk_dsi_set_mmclk_by_datarate_V2(struct mtk_dsi *dsi,
	struct mtk_drm_crtc *mtk_crtc, unsigned int en);
int mtk_dsi_get_virtual_width(struct mtk_dsi *dsi,
	struct drm_crtc *crtc);
int mtk_dsi_get_virtual_heigh(struct mtk_dsi *dsi,
	struct drm_crtc *crtc);
unsigned int mtk_dsi_default_rate(struct mtk_dsi *dsi);
struct mtk_panel_ext *mtk_dsi_get_panel_ext(struct mtk_ddp_comp *comp);
void mtk_disp_mutex_trigger(struct mtk_disp_mutex *mutex, void *handle);
void mtk_output_bdg_enable(struct mtk_dsi *dsi, int force_lcm_update);
unsigned int _dsi_get_pcw(unsigned long data_rate,
	unsigned int pcw_ratio);
int mtk_dsi_porch_setting(struct mtk_ddp_comp *comp, struct cmdq_pkt *handle,
			  enum dsi_porch_type type, unsigned int value);
void mtk_dsi_porch_config(struct mtk_dsi *dsi, struct cmdq_pkt *handle);

#endif
