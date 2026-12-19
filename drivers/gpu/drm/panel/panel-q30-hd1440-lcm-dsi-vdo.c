// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <drm/drm_modes.h>
#include <linux/delay.h>
#include <drm/drm_device.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>
#include <linux/backlight.h>

#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>
#include <video/of_videomode.h>
#include <video/videomode.h>

#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>

#define CONFIG_MTK_PANEL_EXT
#if defined(CONFIG_MTK_PANEL_EXT)
#include "../mediatek/mediatek_v2/mtk_drm_graphics_base.h"
#include "../mediatek/mediatek_v2/mtk_log.h"
#include "../mediatek/mediatek_v2/mtk_panel_ext.h"
#include "include/panel-q30-hd1440-lcm-dsi-vdo.h"
#endif

/*add by hodafone begin*/
#include <linux/proc_fs.h> 
#include <linux/seq_file.h>
#include <linux/of_gpio.h>
#include <linux/of.h>
#define PROC_NAME	"hodafone_lcm"
static struct proc_dir_entry *lcm_proc_entry;
/*add by hodafone end*/

#ifdef CONFIG_MTK_ROUND_CORNER_SUPPORT
#include "../mediatek/mtk_corner_pattern/mtk_data_hw_roundedpattern.h"
#endif

#define LCM_NAME "panel-q30_hd1440_lcm_dsi_vdo"

struct hodafone_lcm {
	struct device *dev;
	struct drm_panel panel;
	struct backlight_device *backlight;
	struct gpio_desc *reset_gpio, *disp_pwm_gpio, *vci_gpio;
	struct gpio_desc *pwr1_gpio, *pwr2_gpio;

	bool prepared;
	bool preparing;
	bool unpreparing;
	bool enabled;
	bool reset_low;
	bool lp_gesture_standby;
	bool rails_powered;
	
	char *board_name;

	int error;
};

static DEFINE_MUTEX(q30_lcm_rst_lock);
static struct hodafone_lcm *mlocalctx = NULL;

#define lcm_dcs_write_seq(ctx, seq...)                                         \
	({                                                                     \
		const u8 d[] = {seq};                                          \
		BUILD_BUG_ON_MSG(ARRAY_SIZE(d) > 64,                           \
				 "DCS sequence too big for stack");            \
		lcm_dcs_write(ctx, d, ARRAY_SIZE(d));                          \
	})

#define lcm_dcs_write_seq_static(ctx, seq...)                                  \
	({                                                                     \
		static const u8 d[] = {seq};                                   \
		lcm_dcs_write(ctx, d, ARRAY_SIZE(d));                          \
	})

static inline struct hodafone_lcm *panel_to_hodafone_lcm(struct drm_panel *panel)
{
	return container_of(panel, struct hodafone_lcm, panel);
}
#if 0
#define HODAFONE_Q30_V1_BOARD_NAME "q30_v1"
int is_board_q30_v1(struct hodafone_lcm *ctx) {
	if (ctx->board_name && (0 == strcmp(HODAFONE_Q20_V1_BOARD_NAME, ctx->board_name))) {
		
		return 1;
	}

	return 0;
}
#endif

static void lcm_dcs_write(struct hodafone_lcm *ctx, const void *data, size_t len)
{
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(ctx->dev);
	ssize_t ret;
	char *addr;

	if (ctx->error < 0)
		return;

	addr = (char *)data;
	if ((int)*addr < 0xB0)
		ret = mipi_dsi_dcs_write_buffer(dsi, data, len);
	else
		ret = mipi_dsi_generic_write(dsi, data, len);
	if (ret < 0) {
		dev_err(ctx->dev, "error %zd writing seq: %ph\n", ret, data);
		ctx->error = ret;
	}
}

static void lcm_power_down_panel_rails_locked(struct hodafone_lcm *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	ctx->reset_low = true;
	ctx->lp_gesture_standby = false;
	if (!ctx->pwr1_gpio && !ctx->pwr2_gpio)
		return;

	/*
	 * Reverse of LK lcm_init_power() (GPIO 157 -> 60 ms -> GPIO 158 -> 60 ms).
	 * Caller drops shared touch/panel VDDIO (GPIO 27) immediately afterward
	 * and then holds all rails at 0V for a 150 ms bulk-capacitor discharge
	 * window to prevent R63419 brownout latch-up.
	 */
	if (ctx->pwr2_gpio) {
		gpiod_set_value_cansleep(ctx->pwr2_gpio, 0);
		msleep(20);
	}
	if (ctx->pwr1_gpio)
		gpiod_set_value_cansleep(ctx->pwr1_gpio, 0);
	ctx->rails_powered = false;
}

static void lcm_power_up_rails_locked(struct hodafone_lcm *ctx)
{
	bool have_rails = ctx->pwr1_gpio || ctx->pwr2_gpio;

	if (!have_rails || ctx->rails_powered)
		return;

	/* Exact LK lcm_init_power() power-up sequence */
	if (ctx->pwr1_gpio) {
		gpiod_set_value_cansleep(ctx->pwr1_gpio, 1);
		msleep(60);
	}
	if (ctx->pwr2_gpio) {
		gpiod_set_value_cansleep(ctx->pwr2_gpio, 1);
		msleep(60);
	}
	ctx->rails_powered = true;
}

static void lcm_panel_init(struct hodafone_lcm *ctx, bool skip_hw_reset)
{
	if (!skip_hw_reset) {
		gpiod_set_value(ctx->reset_gpio, 1);
		mdelay(60);
		gpiod_set_value(ctx->reset_gpio, 0);
		mdelay(200);
		gpiod_set_value(ctx->reset_gpio, 1);
		mdelay(60);
	} else {
		pr_info("%s: skip hw reset for TP LP gesture wakeup\n",
			__func__);
	}
	
	lcm_dcs_write_seq_static(ctx, 0x53,0x2c);
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x2a,0x00,0x00,0x05,0x9f);
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x2b,0x00,0x00,0x05,0x9f);
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x36,0x00);
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x3a,0x77);
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x51,0x80);
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x55,0x00);
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x5e,0x00);
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x11);	/* sleep out */
	mdelay(125);
	lcm_dcs_write_seq_static(ctx, 0x35, 0x00); /* set_tear_on (V-Blank) after OTP reload */
	mdelay(10);
	lcm_dcs_write_seq_static(ctx, 0x29);	/* display on */
	mdelay(10);
	
}

#ifdef PANEL_SUPPORT_READBACK
static int lcm_dcs_read(struct hodafone_lcm *ctx, u8 cmd, void *data, size_t len)
{
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(ctx->dev);
	ssize_t ret;

	if (ctx->error < 0)
		return 0;

	ret = mipi_dsi_dcs_read(dsi, cmd, data, len);
	if (ret < 0) {
		dev_err(ctx->dev, "error %d reading dcs seq:(%#x)\n", ret, cmd);
		ctx->error = ret;
	}

	return ret;
}

static void lcm_panel_get_data(struct hodafone_lcm *ctx)
{
	u8 buffer[3] = {0};
	static int ret;

	if (ret == 0) {
		ret = lcm_dcs_read(ctx, 0x0A, buffer, 1);
		dev_err(ctx->dev, "return %d data(0x%08x) to dsi engine\n",
			 ret, buffer[0] | (buffer[1] << 8));
	}
}
#endif

static int lcm_disable(struct drm_panel *panel)
{
	struct hodafone_lcm *ctx = panel_to_hodafone_lcm(panel);

	pr_err("%s\n", __func__);
	if (!ctx->enabled)
		return 0;

	if (ctx->backlight) {
		ctx->backlight->props.power = FB_BLANK_POWERDOWN;
		backlight_update_status(ctx->backlight);
	}
	
	ctx->enabled = false;

	return 0;
}

static int lcm_unprepare(struct drm_panel *panel)
{
	struct hodafone_lcm *ctx = panel_to_hodafone_lcm(panel);
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(ctx->dev);

	mutex_lock(&q30_lcm_rst_lock);
	if (!ctx->prepared) {
		mutex_unlock(&q30_lcm_rst_lock);
		return 0;
	}
	ctx->unpreparing = true;
	mutex_unlock(&q30_lcm_rst_lock);

	pr_err("%s\n", __func__);
	ctx->error = 0;
	lcm_dcs_write_seq_static(ctx, 0x51, 0x00);
	mipi_dsi_dcs_set_tear_off(dsi);
	mdelay(10);
	mipi_dsi_dcs_set_display_off(dsi);
	mdelay(20);
	mipi_dsi_dcs_enter_sleep_mode(dsi);
	mdelay(150);

	mutex_lock(&q30_lcm_rst_lock);
	gpiod_set_value(ctx->reset_gpio, 0);
	ctx->lp_gesture_standby = false;
	ctx->reset_low = true;
	ctx->error = 0;
	ctx->unpreparing = false;
	ctx->prepared = false;
	mutex_unlock(&q30_lcm_rst_lock);

	/*
	 * On shutdown, leave GPIO 27/158/157 discharge to mtk_drm_shutdown() ->
	 * mtk_dsi_shutdown_panel_rails() right after drm_atomic_helper_shutdown()
	 * completes phy_power_off(), so rails are never discharged while MIPI
	 * D-PHY is still driving LP-11 onto R63419.
	 */
	return 0;
}

static int lcm_prepare(struct drm_panel *panel)
{
	struct hodafone_lcm *ctx = panel_to_hodafone_lcm(panel);
	bool skip_hw_reset;
	int ret;

	pr_err("%s\n", __func__);
	mutex_lock(&q30_lcm_rst_lock);
	if (ctx->prepared) {
		mutex_unlock(&q30_lcm_rst_lock);
		return 0;
	}
	if (system_state != SYSTEM_RUNNING) {
		mutex_unlock(&q30_lcm_rst_lock);
		return -ESHUTDOWN;
	}
	/*
	 * mtk_output_dsi_enable() powers DSI D-PHY to LP-11 before calling
	 * drm_panel_prepare(). If panel rails are currently off, reject here
	 * so mtk_dsi_p26_cold_recover() powers DSI OFF (LP-00) first and runs
	 * the exact GPIO 27 -> 157 -> 158 -> DSI LP-11 -> LCM_RST -> TP_RST
	 * cold bring-up sequence.
	 */
	if (!ctx->rails_powered) {
		mutex_unlock(&q30_lcm_rst_lock);
		return -EIO;
	}
	skip_hw_reset = ctx->lp_gesture_standby && !ctx->reset_low;
	ctx->lp_gesture_standby = false;
	ctx->preparing = true;
	ctx->error = 0;
	mutex_unlock(&q30_lcm_rst_lock);

	lcm_panel_init(ctx, skip_hw_reset);
	if (ctx->error < 0 && skip_hw_reset) {
		dev_warn(ctx->dev,
			 "%s: fast gesture init failed (%d), retrying with hw reset\n",
			 __func__, ctx->error);
		ctx->error = 0;
		lcm_panel_init(ctx, false);
	}

	ret = ctx->error;
	if (ret < 0) {
		mutex_lock(&q30_lcm_rst_lock);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		ctx->reset_low = true;
		ctx->lp_gesture_standby = false;
		ctx->preparing = false;
		ctx->prepared = false;
		mutex_unlock(&q30_lcm_rst_lock);
		return ret;
	}

	mutex_lock(&q30_lcm_rst_lock);
	ctx->preparing = false;
	ctx->reset_low = false;
	ctx->prepared = true;
	mutex_unlock(&q30_lcm_rst_lock);
#if defined(CONFIG_MTK_PANEL_EXT)
	mtk_panel_tch_rst(panel);
#endif
#ifdef PANEL_SUPPORT_READBACK
	lcm_panel_get_data(ctx);
#endif

	return ret;
}

static int lcm_enable(struct drm_panel *panel)
{
	struct hodafone_lcm *ctx = panel_to_hodafone_lcm(panel);

	pr_err("%s\n", __func__);
	if (ctx->enabled)
		return 0;
	
	if (ctx->backlight) {
		ctx->backlight->props.power = FB_BLANK_UNBLANK;
		backlight_update_status(ctx->backlight);
	}

	ctx->enabled = true;

	return 0;
}


#define PCLK_MODE0_IN_KHZ \
      ((FRAME_WIDTH + HFP + HSA + HBP) * (FRAME_HEIGHT + VFP + VSA + VBP) * FPS / 1000)

static const struct drm_display_mode default_mode = {
	.clock = PCLK_MODE0_IN_KHZ,
	.hdisplay = FRAME_WIDTH,
	.hsync_start = FRAME_WIDTH + HFP,
	.hsync_end = FRAME_WIDTH + HFP + HSA,
	.htotal = FRAME_WIDTH + HFP + HSA + HBP,
	.vdisplay = FRAME_HEIGHT,
	.vsync_start = FRAME_HEIGHT + VFP,
	.vsync_end = FRAME_HEIGHT + VFP + VSA,
	.vtotal = FRAME_HEIGHT + VFP + VSA + VBP,
};


#if defined(CONFIG_MTK_PANEL_EXT)

static struct mtk_panel_params ext_params = {
	.pll_clk = PLL_CLK,
	.data_rate = PLL_CLK*2,
	.data_rate_khz = PLL_CLK*2*1000,
	.vfp_low_power = 750,
	.cust_esd_check = 0,
	.esd_check_enable = 0,
	.lcm_esd_check_table[0] = {
		.cmd = 0x0A, .count = 1, .para_list[0] = 0x9C,
	},
	.physical_width_um = PHYSICAL_WIDTH,
	.physical_height_um = PHYSICAL_HEIGHT,
	.ssc_enable = 0,
	.phy_timcon = {
		.clk_hs_post = 0x23,
		.clk_hs_prpr = 0x2a,
	},
	.dyn = {
		.switch_en = 1,
		.pll_clk = PLL_CLK_SLOPE_MATCH,
		.data_rate = PLL_CLK_SLOPE_MATCH * 2,
	},
	//.cmd_null_pkt_en = 1,
    //.cmd_null_pkt_len = 200,
    //.lp_perline_en = 1,
};

static int panel_ext_reset(struct drm_panel *panel, int on)
{
	struct hodafone_lcm *ctx = panel_to_hodafone_lcm(panel);

	mutex_lock(&q30_lcm_rst_lock);
	gpiod_set_value(ctx->reset_gpio, on);
	ctx->reset_low = !on;
	if (!on)
		ctx->lp_gesture_standby = false;
	mutex_unlock(&q30_lcm_rst_lock);

	return 0;
}

static int lcm_tch_unprepared_reset(struct drm_panel *panel, int mode)
{
	struct hodafone_lcm *ctx = panel_to_hodafone_lcm(panel);
	int ret = 0;

	mutex_lock(&q30_lcm_rst_lock);
	if (ctx->prepared || ctx->preparing || ctx->unpreparing ||
	    !ctx->rails_powered) {
		ret = -EBUSY;
		goto out;
	}

	switch (mode) {
	case MTK_PANEL_OEM_RST_LOW:
		gpiod_set_value(ctx->reset_gpio, 0);
		ctx->reset_low = true;
		ctx->lp_gesture_standby = false;
		break;
	case MTK_PANEL_OEM_RST_RELEASE_FULL:
		gpiod_set_value(ctx->reset_gpio, 1);
		ctx->reset_low = false;
		ctx->lp_gesture_standby = false;
		break;
	case MTK_PANEL_OEM_RST_RELEASE_LPWG:
		gpiod_set_value(ctx->reset_gpio, 1);
		ctx->reset_low = false;
		ctx->lp_gesture_standby = true;
		break;
	default:
		ret = -EINVAL;
		break;
	}
out:
	mutex_unlock(&q30_lcm_rst_lock);
	return ret;
}

static int panel_ata_check(struct drm_panel *panel)
{
	/* Customer test by own ATA tool */
	return 1;
}

static int lcm_setbacklight_cmdq(void *dsi, dcs_write_gce cb,
		void *handle, unsigned int level)
{
	char bl_tb0[] = {0x51, 0xFF};

	pr_err("%s level %d\n", __func__,level);
	bl_tb0[1] = level;

	if (!cb)
		return -1;

	cb(dsi, handle, bl_tb0, ARRAY_SIZE(bl_tb0));
	

	return 0;
}

static int lcm_cold_recover(struct drm_panel *panel,
			    enum mtk_panel_cold_recover_stage stage)
{
	struct hodafone_lcm *ctx = panel_to_hodafone_lcm(panel);
	bool have_rails = ctx->pwr1_gpio || ctx->pwr2_gpio;
	int tch_ret;
	int ret;

	switch (stage) {
	case MTK_PANEL_COLD_RECOVER_POWER_CYCLE:
		if (system_state != SYSTEM_RUNNING)
			return -ESHUTDOWN;

		dev_warn(ctx->dev,
			 "%s: cold power-cycling panel+touch rails (pwr1=%d pwr2=%d)\n",
			 __func__, ctx->pwr1_gpio ? 1 : 0,
			 ctx->pwr2_gpio ? 1 : 0);

		mutex_lock(&q30_lcm_rst_lock);
		if (system_state != SYSTEM_RUNNING) {
			mutex_unlock(&q30_lcm_rst_lock);
			return -ESHUTDOWN;
		}
		ctx->lp_gesture_standby = false;
		ctx->preparing = true;
		ctx->error = 0;
		mutex_unlock(&q30_lcm_rst_lock);

		/*
		 * 1. Quiesce S3320T (IRQ off, TP_RST=0) outside panel lock
		 *    while keeping shared GPIO 27 HIGH until panel bias rails
		 *    (GPIO 158/157) are turned off first. Abort cleanly if
		 *    touch firmware update is active (-EBUSY).
		 */
		tch_ret = mtk_panel_tch_power_notify(MTK_PANEL_TCH_QUIESCE);
		if (tch_ret == -EBUSY) {
			dev_warn(ctx->dev,
				 "%s: touch busy (fw update active), deferring cold recovery\n",
				 __func__);
			mutex_lock(&q30_lcm_rst_lock);
			ctx->preparing = false;
			mutex_unlock(&q30_lcm_rst_lock);
			return -EBUSY;
		}

		/*
		 * 2. Exact reverse power-down while MT6789 DSI PHY is off
		 *    (LP-00 / 0V):
		 *      (a) LCM_RST (85)=0 -> PWR2 (158)=0 (20 ms) -> PWR1 (157)=0
		 *      (b) Shared VDDIO (27)=0
		 *      (c) Hold all rails + resets at 0V for 150 ms discharge
		 */
		mutex_lock(&q30_lcm_rst_lock);
		lcm_power_down_panel_rails_locked(ctx);
		ctx->prepared = false;
		mutex_unlock(&q30_lcm_rst_lock);

		if (!have_rails) {
			/*
			 * Legacy DTBO without pwr1/pwr2 GPIOs: never cut
			 * shared GPIO 27 while uncontrolled bias rails remain
			 * live. Hold TP_RST + LCM_RST low briefly and proceed
			 * to DSI LP-11 -> LCM_RST+DCS -> TP_RST=1.
			 */
			msleep(50);
			mutex_lock(&q30_lcm_rst_lock);
			if (system_state != SYSTEM_RUNNING) {
				ctx->preparing = false;
				mutex_unlock(&q30_lcm_rst_lock);
				return -ESHUTDOWN;
			}
			mutex_unlock(&q30_lcm_rst_lock);
			return 0;
		}

		mtk_panel_tch_power_notify(MTK_PANEL_TCH_RAIL_OFF);
		msleep(150);

		mutex_lock(&q30_lcm_rst_lock);
		if (system_state != SYSTEM_RUNNING) {
			ctx->preparing = false;
			mutex_unlock(&q30_lcm_rst_lock);
			return -ESHUTDOWN;
		}
		mutex_unlock(&q30_lcm_rst_lock);

		/*
		 * 3. Power up rails in exact Preloader + LK cold-boot order
		 *    (while DSI PHY is still off / LP-00):
		 *      (a) GPIO 27 = HIGH (200 ms, TP_RST GPIO 152 stays LOW)
		 *      (b) GPIO 157 = HIGH (60 ms) -> GPIO 158 = HIGH (60 ms)
		 */
		tch_ret = mtk_panel_tch_power_notify(MTK_PANEL_TCH_RAIL_ON);
		if (tch_ret < 0) {
			dev_err(ctx->dev,
				"%s: failed to re-enable shared rail (%d)\n",
				__func__, tch_ret);
			mutex_lock(&q30_lcm_rst_lock);
			ctx->preparing = false;
			mutex_unlock(&q30_lcm_rst_lock);
			return (tch_ret == -EBUSY) ? -EIO : tch_ret;
		}

		mutex_lock(&q30_lcm_rst_lock);
		if (system_state != SYSTEM_RUNNING) {
			ctx->preparing = false;
			mutex_unlock(&q30_lcm_rst_lock);
			/* Drop shared GPIO 27 back down before returning */
			mtk_panel_tch_power_notify(
				MTK_PANEL_TCH_SHUTDOWN_QUIESCE);
			mtk_panel_tch_power_notify(MTK_PANEL_TCH_RAIL_OFF);
			return -ESHUTDOWN;
		}
		lcm_power_up_rails_locked(ctx);
		mutex_unlock(&q30_lcm_rst_lock);
		return 0;

	case MTK_PANEL_COLD_RECOVER_INIT:
		/*
		 * 3. Re-initialize R63419 DDIC with full GPIO 85 hardware reset
		 *    now that MT6789 DSI PHY has completed clean LP-00 -> LP-11.
		 */
		ctx->error = 0;
		lcm_panel_init(ctx, false);
		ret = ctx->error;

		mutex_lock(&q30_lcm_rst_lock);
		ctx->preparing = false;
		if (ret == 0) {
			ctx->reset_low = false;
			ctx->prepared = true;
		} else {
			gpiod_set_value_cansleep(ctx->reset_gpio, 0);
			ctx->reset_low = true;
			ctx->prepared = false;
		}
		mutex_unlock(&q30_lcm_rst_lock);

		/*
		 * 4. Always restore S3320T power/reset (and reinit if awake) so
		 *    touch is never left powered down even if DDIC init fails.
		 */
		mtk_panel_tch_power_notify(MTK_PANEL_TCH_PWR_UP);

		if (ret < 0) {
			dev_err(ctx->dev,
				"%s: cold recovery DDIC init failed (%d)\n",
				__func__, ret);
			return ret;
		}

		dev_info(ctx->dev, "%s: cold recovery completed cleanly\n",
			 __func__);
		return 0;

	case MTK_PANEL_COLD_RECOVER_ABORT: {
		bool rails_on;

		mutex_lock(&q30_lcm_rst_lock);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		ctx->reset_low = true;
		ctx->preparing = false;
		ctx->prepared = false;
		rails_on = ctx->rails_powered;
		mutex_unlock(&q30_lcm_rst_lock);
		if (rails_on)
			mtk_panel_tch_power_notify(MTK_PANEL_TCH_PWR_UP);
		return 0;
	}

	default:
		return -EINVAL;
	}
}

static void lcm_shutdown_rails(struct drm_panel *panel)
{
	struct hodafone_lcm *ctx = panel_to_hodafone_lcm(panel);

	if (!ctx || (!ctx->pwr1_gpio && !ctx->pwr2_gpio))
		return;

	/*
	 * Called strictly from mtk_drm_shutdown() ->
	 * mtk_dsi_shutdown_panel_rails() under mtk_crtc->lock AFTER MT6789 DSI
	 * D-PHY has completed phy_power_off() (LP-00 / 0V).
	 *
	 * 1. Quiesce touch unconditionally (even if !ctx->rails_powered) so
	 *    GPIO 27/152 can never remain high across shutdown after an aborted
	 *    recovery, keeping shared GPIO 27 HIGH until GPIO 158/157 drop.
	 */
	mtk_panel_tch_power_notify(MTK_PANEL_TCH_SHUTDOWN_QUIESCE);

	/*
	 * 2. Assert LCM_RST (GPIO 85) low and drop panel bias rails in reverse
	 *    LK order (GPIO 158 -> 20 ms -> GPIO 157).
	 */
	mutex_lock(&q30_lcm_rst_lock);
	lcm_power_down_panel_rails_locked(ctx);
	ctx->prepared = false;
	mutex_unlock(&q30_lcm_rst_lock);

	/*
	 * 3. Cut shared touch+panel VDDIO rail (GPIO 27) last, then hold all
	 *    rails and both resets at 0V for 150 ms bulk-capacitor discharge.
	 */
	mtk_panel_tch_power_notify(MTK_PANEL_TCH_RAIL_OFF);
	msleep(150);

	dev_info(ctx->dev,
		 "%s: panel+touch rails cleanly discharged for shutdown\n",
		 __func__);
}

static struct mtk_panel_funcs ext_funcs = {
	.reset = panel_ext_reset,
	.set_backlight_cmdq = lcm_setbacklight_cmdq,
	.ata_check = panel_ata_check,
	.cold_recover = lcm_cold_recover,
	.shutdown_rails = lcm_shutdown_rails,
};
#endif

static int lcm_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &default_mode);
	if (!mode) {
		dev_info(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			default_mode.hdisplay, default_mode.vdisplay,
			drm_mode_vrefresh(&default_mode));
		return -ENOMEM;
	}

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = 80;
	connector->display_info.height_mm = 80;

	return 1;
}

static const struct drm_panel_funcs lcm_drm_funcs = {
	.disable = lcm_disable,
	.unprepare = lcm_unprepare,
	.prepare = lcm_prepare,
	.enable = lcm_enable,
	.get_modes = lcm_get_modes,
};


/*add by hodafone begin*/
static int lcm_debug_read(struct seq_file *m, void *v)                     
{
	seq_printf(m, "%s\n", LCM_NAME);
	return 0;
}

static int proc_hodafone_lcm_open(struct inode *inode, struct file *file)
{
	return single_open(file, lcm_debug_read, NULL);
};

static struct proc_ops hodafone_lcm_fops = {
	.proc_open  = proc_hodafone_lcm_open,
	.proc_read  = seq_read,
};

/*add by hodafone end*/

static int lcm_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct hodafone_lcm *ctx;
	struct device_node *backlight;
	int ret;
	struct device_node *dsi_node, *remote_node = NULL, *endpoint = NULL;

	dsi_node = of_get_parent(dev->of_node);
	if (dsi_node) {
		endpoint = of_graph_get_next_endpoint(dsi_node, NULL);
		if (endpoint) {
			remote_node = of_graph_get_remote_port_parent(endpoint);
			if (!remote_node) {
				pr_info("No panel connected,skip probe lcm\n");
				return -ENODEV;
			}
			pr_info("device node name:%s\n", remote_node->name);
		}
	}
	if (remote_node != dev->of_node) {
		pr_info("%s+ skip probe due to not current lcm\n", __func__);
		return -ENODEV;
	}

	ctx = devm_kzalloc(dev, sizeof(struct hodafone_lcm), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mipi_dsi_set_drvdata(dsi, ctx);

	mlocalctx = ctx;
	ctx->dev = dev;
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_EOT_PACKET 
					| MIPI_DSI_CLOCK_NON_CONTINUOUS;

	backlight = of_parse_phandle(dev->of_node, "backlight", 0);

	if (backlight) {
		ctx->backlight = of_find_backlight_by_node(backlight);
		of_node_put(backlight);

		if (!ctx->backlight)
			return -EPROBE_DEFER;
	}

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);

	if (IS_ERR(ctx->reset_gpio)) {
		dev_err(dev, "cannot get reset-gpios %ld\n",
			PTR_ERR(ctx->reset_gpio));
		return PTR_ERR(ctx->reset_gpio);
	}

	/*
	 * GPIO84 is configured as DISP_PWM function via pinmux,
	 * so we don't need to request it as a regular GPIO here.
	 * The PWM signal will be output through the pinmux configuration.
	 */
	ctx->disp_pwm_gpio = devm_gpiod_get_optional(dev, "disp_pwm", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->disp_pwm_gpio)) {
		dev_info(dev, "%s: disp_pwm gpio not available (using pinmux), err=%ld\n",
				__func__, PTR_ERR(ctx->disp_pwm_gpio));
		ctx->disp_pwm_gpio = NULL;
	}
	
	ctx->vci_gpio = devm_gpiod_get_optional(dev, "vci", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->vci_gpio)) {
		ret = PTR_ERR(ctx->vci_gpio);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(dev, "%s: cannot get vci gpio %d\n", __func__, ret);
		ctx->vci_gpio = NULL;
	}

	ctx->pwr1_gpio = devm_gpiod_get_optional(dev, "pwr1", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->pwr1_gpio)) {
		ret = PTR_ERR(ctx->pwr1_gpio);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(dev, "%s: cannot get pwr1 gpio %d\n", __func__, ret);
		ctx->pwr1_gpio = NULL;
	}

	ctx->pwr2_gpio = devm_gpiod_get_optional(dev, "pwr2", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->pwr2_gpio)) {
		ret = PTR_ERR(ctx->pwr2_gpio);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(dev, "%s: cannot get pwr2 gpio %d\n", __func__, ret);
		ctx->pwr2_gpio = NULL;
	}

	dev_info(dev, "%s: panel power rails pwr1=%s pwr2=%s\n", __func__,
		 ctx->pwr1_gpio ? "ok" : "none",
		 ctx->pwr2_gpio ? "ok" : "none");

	ctx->board_name = (char *)of_get_property(dev->of_node, "board_name", NULL);
	
	ctx->prepared = true;
	ctx->enabled = true;
	ctx->rails_powered = true;

	drm_panel_init(&ctx->panel, dev, &lcm_drm_funcs, DRM_MODE_CONNECTOR_DSI);

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);

	if (ret < 0)
		drm_panel_remove(&ctx->panel);

#if defined(CONFIG_MTK_PANEL_EXT)
	mtk_panel_tch_handle_reg(&ctx->panel);
	mtk_panel_tch_unprepared_rst_reg(&ctx->panel, lcm_tch_unprepared_reset);
	ret = mtk_panel_ext_create(dev, &ext_params, &ext_funcs, &ctx->panel);
	if (ret < 0)
		return ret;
#endif

	/*add by hodafone begin*/
	lcm_proc_entry = proc_create(PROC_NAME, 0777, NULL,&hodafone_lcm_fops);
	/*add by hodafone end*/
	
	pr_info("%s-\n", __func__);

	return ret;
}

static int lcm_remove(struct mipi_dsi_device *dsi)
{
	struct hodafone_lcm *ctx = mipi_dsi_get_drvdata(dsi);
#if defined(CONFIG_MTK_PANEL_EXT)
	struct mtk_panel_ctx *ext_ctx = find_panel_ctx(&ctx->panel);
#endif

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
#if defined(CONFIG_MTK_PANEL_EXT)
	mtk_panel_tch_unprepared_rst_reg(&ctx->panel, NULL);
	mtk_panel_detach(ext_ctx);
	mtk_panel_remove(ext_ctx);
#endif
	/*add by hodafone begin*/
	if (lcm_proc_entry)
		remove_proc_entry(PROC_NAME, NULL);
	/*add by hodafone end*/
	
	return 0;
}

static const struct of_device_id lcm_of_match[] = {
	{ .compatible = "mediatek,q30_panel_general,vdo", },
	{ }
};

MODULE_DEVICE_TABLE(of, lcm_of_match);

/*
 * Do not register .shutdown here: panel1@0 is a child of dsi0 so a DSI child
 * shutdown callback would execute BEFORE mtk_drm_shutdown() powers off DSI
 * D-PHY. All shutdown rail discharge (screen-on, Doze, screen-off, and
 * early-boot) is synchronized through mtk_drm_shutdown() ->
 * mtk_dsi_shutdown_panel_rails() -> lcm_shutdown_rails() after phy_power_off().
 */
static struct mipi_dsi_driver q30_lcm_driver = {
	.probe = lcm_probe,
	.remove = lcm_remove,
	.driver = {
		.name = LCM_NAME,
		.owner = THIS_MODULE,
		.of_match_table = lcm_of_match,
	},
};

module_mipi_dsi_driver(q30_lcm_driver);

MODULE_AUTHOR("Tai-Hua Tseng <tai-hua.tseng@mediatek.com>");
MODULE_DESCRIPTION("hodafonehw_panel_general vdo Panel Driver");
MODULE_LICENSE("GPL v2");
