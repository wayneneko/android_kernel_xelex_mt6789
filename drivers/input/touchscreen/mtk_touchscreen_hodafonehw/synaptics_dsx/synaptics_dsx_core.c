/*
 * Synaptics DSX touchscreen driver
 *
 * Copyright (C) 2012 Synaptics Incorporated
 *
 * Copyright (C) 2012 Alexandra Chin <alexandra.chin@tw.synaptics.com>
 * Copyright (C) 2012 Scott Lin <scott.lin@tw.synaptics.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

/*

ctp {
                        compatible = "synaptics,dsx";
                        reg = <0x67>;
                        device_type = "ctp";
                        status = "okay";
                        ctp_twi_id = <0x1>;
                        ctp_twi_addr = <0x67>;
                        vdd-supply = <&reg_ldoio0>;
                        synaptics,pwr-reg-name = "vdd";
                        synaptics,input-device-name = "touch_display";
                        synaptics,irq-gpio = <&pio PH 18 6 0xffffffff 0xffffffff 0>;
                        synaptics,irq-flags = <0x2008>; //IRQF_TRIGGER_LOW | IRQF_ONESHOT
                        synaptics,reset-gpio = <&pio PH 19 1 0xffffffff 0xffffffff 1>;
                        synaptics,reset-on-state = <0>;
                        synaptics,reset-delay-ms = <60>;
                        synaptics,reset-active-ms = <200>;
                        synaptics,firmware = "synaptics/passport_display.bin";
                        ctp_screen_max_x = <720>;
                        ctp_screen_max_y = <720>;
                        ctp_revert_x_flag = <0>;
                        ctp_revert_y_flag = <0>;
                        ctp_exchange_x_y_flag = <0>;
                    };

*/
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/reboot.h>
#include <linux/regulator/consumer.h>
#include <linux/ktime.h>
#include "synaptics_dsx_core.h"
#include <linux/input/mt.h>

#include "tpd.h"
#include "synaptics_dsx_core.h"
#include "synaptics_dsx_fw_update.h"
#include <linux/regulator/consumer.h>
#if IS_ENABLED(CONFIG_DRM_MEDIATEK) && IS_ENABLED(CONFIG_DRM_MEDIATEK_V2)
#include "mtk_panel_ext.h"
#else
#define MTK_PANEL_OEM_RST_LOW		0
#define MTK_PANEL_OEM_RST_RELEASE_FULL	1
#define MTK_PANEL_OEM_RST_RELEASE_LPWG	2
#endif

static struct synaptics_rmi4_data *g_rmi4_data;
static DEFINE_MUTEX(g_tpd_cb_mutex);

#define INPUT_PHYS_NAME "synaptics_dsx/touch_input_display"
// #define REPORT_2D_Z
#define REPORT_2D_W

#define RPT_TYPE (1 << 0)
#define RPT_X_LSB (1 << 1)
#define RPT_X_MSB (1 << 2)
#define RPT_Y_LSB (1 << 3)
#define RPT_Y_MSB (1 << 4)
#define RPT_Z (1 << 5)
#define RPT_WX (1 << 6)
#define RPT_WY (1 << 7)
#define RPT_DEFAULT (RPT_TYPE | RPT_X_LSB | RPT_X_MSB | RPT_Y_LSB | RPT_Y_MSB)

#define EXP_FN_WORK_DELAY_MS 1000 /* ms */
#define MAX_F11_TOUCH_WIDTH 15
#define MAX_Z 255

/*
 * One Euro Filter configuration for touch position smoothing.
 *
 * This adaptive low-pass filter adjusts its cutoff frequency based on input
 * velocity. When the finger moves slowly, the filter applies strong smoothing
 * to eliminate jitter. When the finger moves quickly, the filter backs off
 * to maintain responsiveness.
 *
 * Parameters are tunable at runtime via /sys/module/synaptics_dsx/parameters/
 * All frequency values are in Hz multiplied by 1000 (e.g., 1000 = 1.0 Hz).
 *
 * Reference: Casiez et al., "1 Euro Filter", CHI 2012
 */
#define FILTER_PRECISION_SCALE  1000

/* Pre-computed constant: 2 * PI * 1000 (scaled) for alpha calculation */
#define TWO_PI_SCALED           6283

/*
 * Tunable filter parameters with defaults for typical touch panels.
 * Adjust via sysfs if touch feels too jittery or too laggy.
 */
static int one_euro_min_cutoff = 1000;	/* 1.0 Hz - base cutoff frequency */
static int one_euro_beta = 7000;	/* 7.0 - speed coefficient */
static int one_euro_d_cutoff = 1000;	/* 1.0 Hz - derivative filter cutoff */
static int one_euro_deadzone = 1000;	/* 1.0 pixel - deadzone threshold */

module_param(one_euro_min_cutoff, int, 0644);
MODULE_PARM_DESC(one_euro_min_cutoff,
	"One Euro filter minimum cutoff frequency (Hz * 1000). "
	"Lower values = stronger smoothing but more latency. Default: 1000 (1.0 Hz)");

module_param(one_euro_beta, int, 0644);
MODULE_PARM_DESC(one_euro_beta,
	"One Euro filter speed coefficient (* 1000). "
	"Higher values = more responsive to fast movement. Default: 7000 (7.0)");

module_param(one_euro_d_cutoff, int, 0644);
MODULE_PARM_DESC(one_euro_d_cutoff,
	"One Euro filter derivative cutoff frequency (Hz * 1000). "
	"Smooths velocity estimate. Default: 1000 (1.0 Hz)");

module_param(one_euro_deadzone, int, 0644);
MODULE_PARM_DESC(one_euro_deadzone,
	"Deadzone threshold in sub-pixels (* 1000). Movements smaller than this "
	"are suppressed when stationary. 0 = disabled. Default: 1000 (1.0 pixel)");

#define CHECK_STATUS_TIMEOUT_MS 100

#define F01_STD_QUERY_LEN 21
#define F01_BUID_ID_OFFSET 18

/* F01_RMI_Query1 capability bits (matches drivers/input/rmi4/rmi_f01.c) */
#define F01_QRY1_HAS_LTS BIT(2)
#define F01_QRY1_HAS_ADJ_DOZE BIT(5)
#define F01_QRY1_HAS_ADJ_DOZE_HOFF BIT(6)

#define STATUS_NO_ERROR 0x00
#define STATUS_RESET_OCCURRED 0x01
#define STATUS_INVALID_CONFIG 0x02
#define STATUS_DEVICE_FAILURE 0x03
#define STATUS_CONFIG_CRC_FAILURE 0x04
#define STATUS_FIRMWARE_CRC_FAILURE 0x05
#define STATUS_CRC_IN_PROGRESS 0x06

#define NORMAL_OPERATION (0 << 0)
#define SENSOR_SLEEP (1 << 0)
#define NO_SLEEP_OFF (0 << 2)
#define NO_SLEEP_ON (1 << 2)
#define CONFIGURED (1 << 7)

#define BB10_SWIPE_HANDOFF_DELAY_MS		125
#define BB10_LPWG_WAKE_COOLDOWN_MS		1200
#define BB10_LPWG_HANDOFF_MAX_AGE_MS		1500
#define BB10_LPWG_GESTURE_SWIPE_UP		0x07
#define BB10_LPWG_F01_CTRL0_ACTIVE		(CONFIGURED | NO_SLEEP_ON)
#define BB10_LPWG_F01_SNOOZE_INTERVAL		0x02
#define BB10_LPWG_FAST_COMMIT_DIST_PCT		28
#define BB10_LPWG_FAST_COMMIT_VEL_DIST_PCT	18
#define BB10_LPWG_FAST_COMMIT_MIN_STEP_DY	22
#define BB10_LPWG_FAST_COMMIT_MAX_REVERSAL_PX	40
#define BB10_LPWG_WAKE_MIN_PTS			2
#define BB10_LPWG_WAKE_MIN_DY_PCT		8
#define BB10_LPWG_HW_ROI_X_MARGIN_PCT		5
#define BB10_LPWG_HW_ROI_MIN_WIDTH_PX		120
#define BB10_LPWG_HW_ROI_MIN_HEIGHT_PX		360
#define BB10_LPWG_HW_ROI_FAST_COMMIT_PAD_PX	32
#define BB10_F12_CTRL18_ROI_SIG_LEN		10

/*
 * BB10 OEM hardware LPWG wake hotzone tuning (P26 1440x1440 S3320T).
 *
 * Layer 1 (chip F12_CTRL18 ROI): narrows hardware detection to the center X
 * band (with a thumb-arc drift margin) and lower-screen Y band (coupled with
 * lpwg_start_y_pct and BB10_LPWG_FAST_COMMIT_DIST_PCT so fast-commit strokes
 * are never starved), eliminating off-zone IRQs and AP wakeups inside S3320T.
 *
 * Layer 2 (kernel Page4 F51[0x06] trajectory gate): validates touchdown
 * start_x (middle ~25% width), start_y (bottom edge >= 88% height, ~9.7 mm),
 * and upward dominance before emitting KEY_BB10_SWIPE_WAKE (297).
 */
static int lpwg_x_width_pct = 25;
static int lpwg_start_y_pct = 88;
static int lpwg_hw_roi_y_min_pct = 58;

module_param(lpwg_x_width_pct, int, 0644);
MODULE_PARM_DESC(lpwg_x_width_pct,
	"BB10 LPWG centered X start-zone width percentage [10..80]. Default: 25");

module_param(lpwg_start_y_pct, int, 0644);
MODULE_PARM_DESC(lpwg_start_y_pct,
	"BB10 LPWG minimum start Y percentage [50..96] (bottom edge = 100). Default: 88");

module_param(lpwg_hw_roi_y_min_pct, int, 0644);
MODULE_PARM_DESC(lpwg_hw_roi_y_min_pct,
	"BB10 LPWG hardware F12_CTRL18 ROI Y-min percentage [50..65] (auto-clamped for fast-commit headroom). Default: 58");

static int synaptics_rmi4_f12_restore_ctrl18(
		struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_f12_restore_ctrl20(
		struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_f12_set_enables(struct synaptics_rmi4_data *rmi4_data,
		unsigned short ctrl28);

static int synaptics_rmi4_free_fingers(struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_reinit_device_locked(
		struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_reinit_device(struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_reset_device(struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_sensor_report(struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_irq_enable_ext(struct synaptics_rmi4_data *rmi4_data,
		bool enable, bool attn_only, bool reset_locked);
static int synaptics_rmi4_irq_enable(struct synaptics_rmi4_data *rmi4_data,
		bool enable, bool attn_only);

static int __maybe_unused synaptics_rmi4_panel_oem_reset(int mode)
{
#if IS_ENABLED(CONFIG_DRM_MEDIATEK) && IS_ENABLED(CONFIG_DRM_MEDIATEK_V2)
	return mtk_panel_tch_oem_reset(mode);
#else
	return -ENODEV;
#endif
}

#if defined(CONFIG_PM) && IS_ENABLED(CONFIG_DRM_MEDIATEK) && \
	IS_ENABLED(CONFIG_DRM_MEDIATEK_V2)
static int synaptics_rmi4_panel_power_cb(void *ctx,
		enum mtk_panel_tch_power_event event);
#endif

static int synaptics_rmi4_wait_pm_resume(struct synaptics_rmi4_data *rmi4_data,
		unsigned int timeout_ms)
{
	unsigned long rem;

	if (!READ_ONCE(rmi4_data->pm_suspended))
		return 0;

	rem = wait_for_completion_timeout(&rmi4_data->pm_resume_cmpl,
			msecs_to_jiffies(timeout_ms));
	if (!rem && READ_ONCE(rmi4_data->pm_suspended)) {
		dev_warn(rmi4_data->pdev->dev.parent,
				"%s: timed out waiting for PM resume (%u ms)\n",
				__func__, timeout_ms);
		return -EBUSY;
	}
	return 0;
}

#ifdef CONFIG_PM
static int synaptics_oem_probe_i2c_once(struct synaptics_rmi4_data *rmi4_data,
		unsigned char reg_addr, unsigned char *val_out)
{
	struct i2c_client *i2c = to_i2c_client(rmi4_data->pdev->dev.parent);
	unsigned char page_buf[2] = { MASK_8BIT, 0x00 };
	unsigned char reg = reg_addr;
	unsigned char val = 0;
	struct i2c_msg msgs[2] = {
		{
			.addr = i2c->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = i2c->addr,
			.flags = I2C_M_RD,
			.len = 1,
			.buf = &val,
		},
	};
	int ret;

	mutex_lock(&rmi4_data->rmi4_io_ctrl_mutex);
	ret = i2c_master_send(i2c, page_buf, sizeof(page_buf));
	if (ret != sizeof(page_buf)) {
		rmi4_data->current_page = MASK_8BIT;
		mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);
		return ret < 0 ? ret : -EIO;
	}
	rmi4_data->current_page = 0x00;
	ret = i2c_transfer(i2c->adapter, msgs, 2);
	mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;

	if (val_out)
		*val_out = val;
	return 0;
}

static void synaptics_rmi4_drain_attn(struct synaptics_rmi4_data *rmi4_data);
static void synaptics_rmi4_invalidate_page(
		struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_sensor_sleep(struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_sensor_wake(struct synaptics_rmi4_data *rmi4_data);
static int synaptics_rmi4_wakeup_gesture_locked(
		struct synaptics_rmi4_data *rmi4_data, bool enable);
static int synaptics_rmi4_wakeup_gesture(struct synaptics_rmi4_data *rmi4_data,
		bool enable);
static int synaptics_rmi4_arm_oem_lpwg_locked(
		struct synaptics_rmi4_data *rmi4_data, bool after_sleep_in);
static int synaptics_rmi4_exit_oem_lpwg_locked(
		struct synaptics_rmi4_data *rmi4_data,
		unsigned char *p4_56_init_out,
		unsigned char *p4_56_final_out,
		int *polls_out,
		unsigned int max_polls,
		bool wait_pre_0x11_delay);
static int synaptics_rmi4_hard_clear_lpwg_locked(
		struct synaptics_rmi4_data *rmi4_data,
		bool release_full);
static int synaptics_rmi4_suspend_post(struct device *dev);
static int synaptics_rmi4_resume_early(struct device *dev);
#endif
static void synaptics_rmi4_prepare_shutdown(
		struct synaptics_rmi4_data *rmi4_data, const char *reason);
static int synaptics_rmi4_reboot_notifier(struct notifier_block *nb,
		unsigned long action, void *data);

static int synaptics_rmi4_suspend(struct device *dev);

static int synaptics_rmi4_resume(struct device *dev);

static ssize_t synaptics_rmi4_f01_reset_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count);

static ssize_t synaptics_rmi4_f01_productinfo_show(struct device *dev,
		struct device_attribute *attr, char *buf);

static ssize_t synaptics_rmi4_f01_buildid_show(struct device *dev,
		struct device_attribute *attr, char *buf);

static ssize_t synaptics_rmi4_f01_flashprog_show(struct device *dev,
		struct device_attribute *attr, char *buf);

static ssize_t synaptics_rmi4_suspend_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count);

static ssize_t synaptics_rmi4_wake_gesture_show(struct device *dev,
		struct device_attribute *attr, char *buf);

static ssize_t synaptics_rmi4_wake_gesture_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count);

#define WAKEUP_GESTURE_HOLD_MS 2000

static ssize_t synaptics_rmi4_swipe_wakeup_show(struct device *dev,
		struct device_attribute *attr, char *buf);

static ssize_t synaptics_rmi4_swipe_wakeup_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count);

static ssize_t synaptics_rmi4_parent_swipe_wakeup_show(struct device *dev,
		struct device_attribute *attr, char *buf);

static ssize_t synaptics_rmi4_parent_swipe_wakeup_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count);

static ssize_t synaptics_rmi4_swipe_standby_active_show(struct device *dev,
		struct device_attribute *attr, char *buf);

static ssize_t synaptics_rmi4_swipe_standby_active_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count);

static ssize_t synaptics_rmi4_parent_swipe_standby_active_show(
		struct device *dev, struct device_attribute *attr, char *buf);

static ssize_t synaptics_rmi4_parent_swipe_standby_active_store(
		struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count);

/*
 * One Euro Filter Implementation
 *
 * The following functions implement an adaptive low-pass filter designed
 * specifically for noisy human input signals like touch coordinates.
 * The filter automatically adjusts its smoothing based on input velocity.
 */

/*
 * Apply a simple low-pass filter using the given alpha value.
 * Formula: output = alpha * new_value + (1 - alpha) * previous_value
 *
 * All values are scaled by FILTER_PRECISION_SCALE for fixed-point math.
 * Returns the filtered value, still in scaled form.
 */
static int lowpass_filter(int alpha, int new_val, int prev_val)
{
	s64 result;

	/*
	 * Compute: alpha * new + (SCALE - alpha) * prev, then divide by SCALE.
	 * Using s64 to prevent overflow during multiplication.
	 */
	result = (s64)alpha * new_val +
		 (s64)(FILTER_PRECISION_SCALE - alpha) * prev_val;

	return (int)(result / FILTER_PRECISION_SCALE);
}

/*
 * Compute the filter coefficient (alpha) from a cutoff frequency.
 * Based on the formula: alpha = 1 / (1 + tau / Te)
 * where tau = 1 / (2 * PI * cutoff) and Te is the sample period.
 *
 * @cutoff_hz: Cutoff frequency in Hz (scaled by FILTER_PRECISION_SCALE)
 * @dt_ns: Time delta since last sample in nanoseconds
 *
 * Returns alpha scaled by FILTER_PRECISION_SCALE (range 0 to SCALE).
 */
static int compute_alpha(int cutoff_hz, s64 dt_ns)
{
	s64 dt_scaled;
	s64 tau_scaled;
	s64 alpha;

	/* Guard against division by zero or negative time delta */
	if (dt_ns <= 0 || cutoff_hz <= 0)
		return FILTER_PRECISION_SCALE; /* No filtering, pass through */

	/*
	 * Convert dt from nanoseconds to seconds (scaled).
	 * dt_scaled = dt_ns * SCALE / 1e9
	 */
	dt_scaled = dt_ns * FILTER_PRECISION_SCALE / 1000000000LL;
	if (dt_scaled <= 0)
		dt_scaled = 1; /* Minimum 1 to avoid issues with very fast samples */

	/*
	 * tau = SCALE^2 / (TWO_PI_SCALED * cutoff_hz)
	 * This is the time constant in scaled units.
	 */
	tau_scaled = (s64)FILTER_PRECISION_SCALE * FILTER_PRECISION_SCALE /
		     ((s64)TWO_PI_SCALED * cutoff_hz / FILTER_PRECISION_SCALE);

	/*
	 * alpha = dt / (dt + tau) = dt * SCALE / (dt + tau)
	 * Ensures alpha is in range [0, SCALE]
	 */
	alpha = dt_scaled * FILTER_PRECISION_SCALE / (dt_scaled + tau_scaled);

	/* Clamp alpha to valid range */
	if (alpha < 0)
		alpha = 0;
	if (alpha > FILTER_PRECISION_SCALE)
		alpha = FILTER_PRECISION_SCALE;

	return (int)alpha;
}

/*
 * Apply One Euro filter to a single axis value.
 *
 * This is the main entry point for filtering touch coordinates. The filter
 * maintains state between calls and automatically adjusts smoothing based
 * on how fast the input is changing.
 *
 * @state: Per-axis filter state (must persist between calls)
 * @raw_value: Raw coordinate value from the touch controller
 * @timestamp_ns: Current timestamp in nanoseconds (from ktime_get_ns)
 *
 * Returns the filtered coordinate value.
 */
static int one_euro_filter(struct one_euro_filter_state *state,
			   int raw_value, s64 timestamp_ns)
{
	s64 dt_ns;
	int dx;
	int dx_scaled;
	int alpha_d;
	int cutoff;
	int alpha;
	int raw_scaled;
	int filtered_output;
	int movement;

	/* First sample: initialize state and return raw value unchanged */
	if (!state->initialized) {
		state->filtered = raw_value * FILTER_PRECISION_SCALE;
		state->derivative = 0;
		state->timestamp_ns = timestamp_ns;
		state->last_reported = raw_value;
		state->initialized = true;
		return raw_value;
	}

	/* Calculate time delta since last sample */
	dt_ns = timestamp_ns - state->timestamp_ns;
	if (dt_ns <= 0) {
		/*
		 * Timestamp went backwards or no time elapsed.
		 * Return last reported value without updating state.
		 */
		return state->last_reported;
	}

	/* Scale raw value for fixed-point arithmetic */
	raw_scaled = raw_value * FILTER_PRECISION_SCALE;

	/*
	 * Estimate the derivative (rate of change).
	 * dx = (current - previous) / dt, scaled appropriately.
	 */
	dx = raw_scaled - state->filtered;

	/*
	 * Scale derivative by time: dx_per_second = dx * 1e9 / dt_ns
	 * To avoid overflow, divide first then multiply.
	 */
	if (dt_ns > 1000000) {
		/* dt > 1ms, safe to compute normally */
		dx_scaled = (int)((s64)dx * 1000000000LL / dt_ns);
	} else {
		/* Very small dt, limit the derivative magnitude */
		dx_scaled = dx * 1000;
	}

	/*
	 * Apply low-pass filter to the derivative estimate.
	 * This smooths the velocity signal used for adaptive cutoff.
	 */
	alpha_d = compute_alpha(one_euro_d_cutoff, dt_ns);
	state->derivative = lowpass_filter(alpha_d, dx_scaled, state->derivative);

	/*
	 * Compute adaptive cutoff frequency.
	 * Higher velocity -> higher cutoff -> less smoothing.
	 * cutoff = min_cutoff + beta * |derivative|
	 *
	 * Beta is scaled by FILTER_PRECISION_SCALE (e.g., 7000 = 7.0).
	 * Derivative is in scaled-pixels-per-second (velocity * SCALE).
	 * To get cutoff in scaled Hz, we must divide by SCALE^2.
	 */
	cutoff = one_euro_min_cutoff +
		 (int)((s64)one_euro_beta * abs(state->derivative) /
		       ((s64)FILTER_PRECISION_SCALE * FILTER_PRECISION_SCALE));

	/* Apply low-pass filter to the position */
	alpha = compute_alpha(cutoff, dt_ns);
	state->filtered = lowpass_filter(alpha, raw_scaled, state->filtered);

	/* Update timestamp for next iteration */
	state->timestamp_ns = timestamp_ns;

	/* Convert filtered value back from fixed-point */
	filtered_output = state->filtered / FILTER_PRECISION_SCALE;

	/*
	 * Apply deadzone: suppress small movements when nearly stationary.
	 */
	if (one_euro_deadzone > 0) {
		movement = abs(filtered_output - state->last_reported) *
			   FILTER_PRECISION_SCALE;
		if (movement < one_euro_deadzone)
			return state->last_reported;
	}

	/* Movement exceeds deadzone (or deadzone disabled), update and report */
	state->last_reported = filtered_output;
	return filtered_output;
}

/*
 * Reset filter state for a finger.
 * Called when a finger is lifted to ensure the next touch starts fresh.
 */
static void reset_finger_filter(struct finger_filter_state *filter)
{
	memset(filter, 0, sizeof(*filter));
}

struct synaptics_rmi4_f01_device_status {
	union {
		struct {
			unsigned char status_code:4;
			unsigned char reserved:2;
			unsigned char flash_prog:1;
			unsigned char unconfigured:1;
		} __packed;
		unsigned char data[1];
	};
};

struct synaptics_rmi4_f11_query_0_5 {
	union {
		struct {
			/* query 0 */
			unsigned char f11_query0_b0__2:3;
			unsigned char has_query_9:1;
			unsigned char has_query_11:1;
			unsigned char has_query_12:1;
			unsigned char has_query_27:1;
			unsigned char has_query_28:1;

			/* query 1 */
			unsigned char num_of_fingers:3;
			unsigned char has_rel:1;
			unsigned char has_abs:1;
			unsigned char has_gestures:1;
			unsigned char has_sensitibity_adjust:1;
			unsigned char f11_query1_b7:1;

			/* query 2 */
			unsigned char num_of_x_electrodes;

			/* query 3 */
			unsigned char num_of_y_electrodes;

			/* query 4 */
			unsigned char max_electrodes:7;
			unsigned char f11_query4_b7:1;

			/* query 5 */
			unsigned char abs_data_size:2;
			unsigned char has_anchored_finger:1;
			unsigned char has_adj_hyst:1;
			unsigned char has_dribble:1;
			unsigned char has_bending_correction:1;
			unsigned char has_large_object_suppression:1;
			unsigned char has_jitter_filter:1;
		} __packed;
		unsigned char data[6];
	};
};

struct synaptics_rmi4_f11_query_7_8 {
	union {
		struct {
			/* query 7 */
			unsigned char has_single_tap:1;
			unsigned char has_tap_and_hold:1;
			unsigned char has_double_tap:1;
			unsigned char has_early_tap:1;
			unsigned char has_flick:1;
			unsigned char has_press:1;
			unsigned char has_pinch:1;
			unsigned char has_chiral_scroll:1;

			/* query 8 */
			unsigned char has_palm_detect:1;
			unsigned char has_rotate:1;
			unsigned char has_touch_shapes:1;
			unsigned char has_scroll_zones:1;
			unsigned char individual_scroll_zones:1;
			unsigned char has_multi_finger_scroll:1;
			unsigned char has_multi_finger_scroll_edge_motion:1;
			unsigned char has_multi_finger_scroll_inertia:1;
		} __packed;
		unsigned char data[2];
	};
};

struct synaptics_rmi4_f11_query_9 {
	union {
		struct {
			unsigned char has_pen:1;
			unsigned char has_proximity:1;
			unsigned char has_large_object_sensitivity:1;
			unsigned char has_suppress_on_large_object_detect:1;
			unsigned char has_two_pen_thresholds:1;
			unsigned char has_contact_geometry:1;
			unsigned char has_pen_hover_discrimination:1;
			unsigned char has_pen_hover_and_edge_filters:1;
		} __packed;
		unsigned char data[1];
	};
};

struct synaptics_rmi4_f11_query_12 {
	union {
		struct {
			unsigned char has_small_object_detection:1;
			unsigned char has_small_object_detection_tuning:1;
			unsigned char has_8bit_w:1;
			unsigned char has_2d_adjustable_mapping:1;
			unsigned char has_general_information_2:1;
			unsigned char has_physical_properties:1;
			unsigned char has_finger_limit:1;
			unsigned char has_linear_cofficient_2:1;
		} __packed;
		unsigned char data[1];
	};
};

struct synaptics_rmi4_f11_query_27 {
	union {
		struct {
			unsigned char f11_query27_b0:1;
			unsigned char has_pen_position_correction:1;
			unsigned char has_pen_jitter_filter_coefficient:1;
			unsigned char has_group_decomposition:1;
			unsigned char has_wakeup_gesture:1;
			unsigned char has_small_finger_correction:1;
			unsigned char has_data_37:1;
			unsigned char f11_query27_b7:1;
		} __packed;
		unsigned char data[1];
	};
};

struct synaptics_rmi4_f11_ctrl_6_9 {
	union {
		struct {
			unsigned char sensor_max_x_pos_7_0;
			unsigned char sensor_max_x_pos_11_8:4;
			unsigned char f11_ctrl7_b4__7:4;
			unsigned char sensor_max_y_pos_7_0;
			unsigned char sensor_max_y_pos_11_8:4;
			unsigned char f11_ctrl9_b4__7:4;
		} __packed;
		unsigned char data[4];
	};
};

struct synaptics_rmi4_f11_data_1_5 {
	union {
		struct {
			unsigned char x_position_11_4;
			unsigned char y_position_11_4;
			unsigned char x_position_3_0:4;
			unsigned char y_position_3_0:4;
			unsigned char wx:4;
			unsigned char wy:4;
			unsigned char z;
		} __packed;
		unsigned char data[5];
	};
};

struct synaptics_rmi4_f12_query_5 {
	union {
		struct {
			unsigned char size_of_query6;
			struct {
				unsigned char ctrl0_is_present:1;
				unsigned char ctrl1_is_present:1;
				unsigned char ctrl2_is_present:1;
				unsigned char ctrl3_is_present:1;
				unsigned char ctrl4_is_present:1;
				unsigned char ctrl5_is_present:1;
				unsigned char ctrl6_is_present:1;
				unsigned char ctrl7_is_present:1;
			} __packed;
			struct {
				unsigned char ctrl8_is_present:1;
				unsigned char ctrl9_is_present:1;
				unsigned char ctrl10_is_present:1;
				unsigned char ctrl11_is_present:1;
				unsigned char ctrl12_is_present:1;
				unsigned char ctrl13_is_present:1;
				unsigned char ctrl14_is_present:1;
				unsigned char ctrl15_is_present:1;
			} __packed;
			struct {
				unsigned char ctrl16_is_present:1;
				unsigned char ctrl17_is_present:1;
				unsigned char ctrl18_is_present:1;
				unsigned char ctrl19_is_present:1;
				unsigned char ctrl20_is_present:1;
				unsigned char ctrl21_is_present:1;
				unsigned char ctrl22_is_present:1;
				unsigned char ctrl23_is_present:1;
			} __packed;
			struct {
				unsigned char ctrl24_is_present:1;
				unsigned char ctrl25_is_present:1;
				unsigned char ctrl26_is_present:1;
				unsigned char ctrl27_is_present:1;
				unsigned char ctrl28_is_present:1;
				unsigned char ctrl29_is_present:1;
				unsigned char ctrl30_is_present:1;
				unsigned char ctrl31_is_present:1;
			} __packed;
			struct {
				unsigned char ctrl32_is_present:1;
				unsigned char ctrl33_is_present:1;
				unsigned char ctrl34_is_present:1;
				unsigned char ctrl35_is_present:1;
				unsigned char ctrl36_is_present:1;
				unsigned char ctrl37_is_present:1;
				unsigned char ctrl38_is_present:1;
				unsigned char ctrl39_is_present:1;
			} __packed;
		};
		unsigned char data[6];
	};
};

struct synaptics_rmi4_f12_query_8 {
	union {
		struct {
			unsigned char size_of_query9;
			struct {
				unsigned char data0_is_present:1;
				unsigned char data1_is_present:1;
				unsigned char data2_is_present:1;
				unsigned char data3_is_present:1;
				unsigned char data4_is_present:1;
				unsigned char data5_is_present:1;
				unsigned char data6_is_present:1;
				unsigned char data7_is_present:1;
			} __packed;
			struct {
				unsigned char data8_is_present:1;
				unsigned char data9_is_present:1;
				unsigned char data10_is_present:1;
				unsigned char data11_is_present:1;
				unsigned char data12_is_present:1;
				unsigned char data13_is_present:1;
				unsigned char data14_is_present:1;
				unsigned char data15_is_present:1;
			} __packed;
		};
		unsigned char data[3];
	};
};

struct synaptics_rmi4_f12_ctrl_8 {
	union {
		struct {
			unsigned char max_x_coord_lsb;
			unsigned char max_x_coord_msb;
			unsigned char max_y_coord_lsb;
			unsigned char max_y_coord_msb;
			unsigned char rx_pitch_lsb;
			unsigned char rx_pitch_msb;
			unsigned char tx_pitch_lsb;
			unsigned char tx_pitch_msb;
			unsigned char low_rx_clip;
			unsigned char high_rx_clip;
			unsigned char low_tx_clip;
			unsigned char high_tx_clip;
			unsigned char num_of_rx;
			unsigned char num_of_tx;
			unsigned char sensor_flags;
		};
		unsigned char data[15];
	};
};

struct synaptics_rmi4_f12_ctrl_23 {
	union {
		struct {
			unsigned char obj_type_enable;
			unsigned char max_reported_objects;
		};
		unsigned char data[2];
	};
};

struct synaptics_rmi4_f12_finger_data {
	unsigned char object_type_and_status;
	unsigned char x_lsb;
	unsigned char x_msb;
	unsigned char y_lsb;
	unsigned char y_msb;
#ifdef REPORT_2D_Z
	unsigned char z;
#endif
#ifdef REPORT_2D_W
	unsigned char wx;
	unsigned char wy;
#endif
};

static struct device_attribute attrs[] = {
	__ATTR(reset, S_IWUSR,
			synaptics_rmi4_show_error,
			synaptics_rmi4_f01_reset_store),
	__ATTR(productinfo, S_IRUGO,
			synaptics_rmi4_f01_productinfo_show,
			synaptics_rmi4_store_error),
	__ATTR(buildid, S_IRUGO,
			synaptics_rmi4_f01_buildid_show,
			synaptics_rmi4_store_error),
	__ATTR(flashprog, S_IRUGO,
			synaptics_rmi4_f01_flashprog_show,
			synaptics_rmi4_store_error),
	__ATTR(suspend, S_IWUSR,
			synaptics_rmi4_show_error,
			synaptics_rmi4_suspend_store),
	__ATTR(swipe_wakeup_enable, (S_IRUGO | S_IWUSR | S_IWGRP),
			synaptics_rmi4_swipe_wakeup_show,
			synaptics_rmi4_swipe_wakeup_store),
	__ATTR(swipe_standby_active, (S_IRUGO | S_IWUSR | S_IWGRP),
			synaptics_rmi4_swipe_standby_active_show,
			synaptics_rmi4_swipe_standby_active_store),
};

static DEVICE_ATTR(wake_gesture, 0644,
		synaptics_rmi4_wake_gesture_show,
		synaptics_rmi4_wake_gesture_store);

static struct device_attribute dev_attr_parent_swipe_wakeup_enable =
	__ATTR(swipe_wakeup_enable, (S_IRUGO | S_IWUSR | S_IWGRP),
			synaptics_rmi4_parent_swipe_wakeup_show,
			synaptics_rmi4_parent_swipe_wakeup_store);

static struct device_attribute dev_attr_parent_swipe_standby_active =
	__ATTR(swipe_standby_active, (S_IRUGO | S_IWUSR | S_IWGRP),
			synaptics_rmi4_parent_swipe_standby_active_show,
			synaptics_rmi4_parent_swipe_standby_active_store);

static void enable_modem_power(int enable)
{
        struct regulator* set_ldo = NULL;
        set_ldo = regulator_get(NULL, "axp803-ldoio0");
        regulator_set_voltage(set_ldo,3300000,3300000);
        if(enable){
                regulator_enable(set_ldo);
        }else{
                regulator_disable(set_ldo);
        }
}

static ssize_t synaptics_rmi4_f01_reset_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	int retval;
	unsigned int reset;
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	if (sscanf(buf, "%u", &reset) != 1)
		return -EINVAL;

	if (reset != 1)
		return -EINVAL;

	retval = synaptics_rmi4_reset_device(rmi4_data);
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to issue reset command, error = %d\n",
				__func__, retval);
		return retval;
	}

	return count;
}

static ssize_t synaptics_rmi4_f01_productinfo_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "0x%02x 0x%02x\n",
			(rmi4_data->rmi4_mod_info.product_info[0]),
			(rmi4_data->rmi4_mod_info.product_info[1]));
}

static ssize_t synaptics_rmi4_f01_buildid_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	return snprintf(buf, PAGE_SIZE, "%u\n",
			rmi4_data->firmware_id);
}

static ssize_t synaptics_rmi4_f01_flashprog_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	int retval;
	struct synaptics_rmi4_f01_device_status device_status;
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_data_base_addr,
			device_status.data,
			sizeof(device_status.data));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to read device status, error = %d\n",
				__func__, retval);
		return retval;
	}

	return snprintf(buf, PAGE_SIZE, "%u\n",
			device_status.flash_prog);
}

static ssize_t synaptics_rmi4_suspend_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	unsigned int input;

	if (sscanf(buf, "%u", &input) != 1)
		return -EINVAL;

	if (input == 1)
		synaptics_rmi4_suspend(dev);
	else if (input == 0)
		synaptics_rmi4_resume(dev);
	else
		return -EINVAL;

	return count;
}

static inline bool synaptics_rmi4_supports_f12_dt2w(
		const struct synaptics_rmi4_data *rmi4_data)
{
	const struct synaptics_dsx_board_data *bdata;

	if (!rmi4_data || !rmi4_data->hw_if || !rmi4_data->hw_if->board_data)
		return false;

	bdata = rmi4_data->hw_if->board_data;
	return !bdata->touchpad && !rmi4_data->oem_tddi_lpwg &&
			rmi4_data->f12_wakeup_gesture &&
			rmi4_data->f12_ctrl20_valid &&
			rmi4_data->f12_ctrl27_valid &&
			rmi4_data->f12_orig_ctrl27_valid &&
			rmi4_data->f12_data4_valid;
}

static ssize_t synaptics_rmi4_wake_gesture_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);
	bool enabled;

	if (!rmi4_data || !rmi4_data->input_dev)
		return -ENODEV;

	mutex_lock(&rmi4_data->input_dev->mutex);
	enabled = READ_ONCE(rmi4_data->wakeup_gesture_en);
	mutex_unlock(&rmi4_data->input_dev->mutex);

	return scnprintf(buf, PAGE_SIZE, "%u\n", enabled ? 1 : 0);
}

#ifdef CONFIG_PM
/* Caller must hold standby_ctrl_mutex -> input_dev->mutex. */
static int synaptics_rmi4_apply_dt2w_state_locked(
		struct synaptics_rmi4_data *rmi4_data, bool enable)
{
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;
	unsigned char intr_status[MAX_INTR_REGISTERS + 1];
	unsigned short read_len;
	bool irq_masked = false;
	int ret;

	if (!rmi4_data->suspend || rmi4_data->stay_awake)
		return 0;

	if (READ_ONCE(rmi4_data->shutting_down) ||
			system_state != SYSTEM_RUNNING)
		return -EBUSY;

	if (enable == READ_ONCE(rmi4_data->enable_wakeup_gesture))
		return 0;

	ret = synaptics_rmi4_wait_pm_resume(rmi4_data, 1500);
	if (ret < 0)
		return ret;

	if (enable) {
		if (rmi4_data->pwr_reg && rmi4_data->pwr_reg_disabled) {
			ret = regulator_enable(rmi4_data->pwr_reg);
			if (ret < 0)
				return ret;
			rmi4_data->pwr_reg_disabled = false;
			msleep(bdata->power_delay_ms);
			synaptics_rmi4_invalidate_page(rmi4_data);
			if (rmi4_data->hw_if->ui_hw_init)
				rmi4_data->hw_if->ui_hw_init(rmi4_data);
		}

		ret = synaptics_rmi4_sensor_wake(rmi4_data);
		if (ret < 0)
			goto err_power_down;

		if (!rmi4_data->irq_enabled) {
			ret = synaptics_rmi4_irq_enable(rmi4_data, true, false);
			if (ret < 0)
				goto err_sleep;
		}

		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_enabled) {
			disable_irq(rmi4_data->irq);
			irq_masked = true;
		}
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		if (irq_masked)
			flush_work(&rmi4_data->irq_work);

		ret = synaptics_rmi4_wakeup_gesture(rmi4_data, true);
		if (ret < 0)
			goto err_unmask_sleep;

		read_len = min_t(unsigned short, rmi4_data->num_of_intr_regs,
				MAX_INTR_REGISTERS) + 1;
		synaptics_rmi4_reg_read(rmi4_data,
				rmi4_data->f01_data_base_addr,
				intr_status, read_len);

		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (!rmi4_data->irq_enabled) {
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			ret = -ENODEV;
			synaptics_rmi4_wakeup_gesture(rmi4_data, false);
			goto err_unmask_sleep;
		}
		if (!rmi4_data->irq_wake_enabled) {
			ret = enable_irq_wake(rmi4_data->irq);
			if (ret < 0) {
				mutex_unlock(&rmi4_data->rmi4_irq_mutex);
				dev_warn(rmi4_data->pdev->dev.parent,
						"%s: enable_irq_wake failed (%d)\n",
						__func__, ret);
				synaptics_rmi4_wakeup_gesture(rmi4_data, false);
				goto err_unmask_sleep;
			}
			rmi4_data->irq_wake_enabled = true;
		}
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);

		mutex_lock(&rmi4_data->rmi4_report_mutex);
		WRITE_ONCE(rmi4_data->enable_wakeup_gesture, true);
		mutex_unlock(&rmi4_data->rmi4_report_mutex);

		if (irq_masked) {
			mutex_lock(&rmi4_data->rmi4_irq_mutex);
			if (rmi4_data->irq_enabled)
				enable_irq(rmi4_data->irq);
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		}
		synaptics_rmi4_drain_attn(rmi4_data);
		return 0;

err_unmask_sleep:
		if (irq_masked) {
			mutex_lock(&rmi4_data->rmi4_irq_mutex);
			if (rmi4_data->irq_enabled)
				enable_irq(rmi4_data->irq);
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		}
		synaptics_rmi4_irq_enable(rmi4_data, false, false);
		cancel_work_sync(&rmi4_data->irq_work);
err_sleep:
		synaptics_rmi4_sensor_sleep(rmi4_data);
err_power_down:
		if (rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
			regulator_disable(rmi4_data->pwr_reg);
			rmi4_data->pwr_reg_disabled = true;
			WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);
		}
		return ret;
	}

	/* Disarm active DT2W while remaining suspended */
	mutex_lock(&rmi4_data->rmi4_irq_mutex);
	if (rmi4_data->irq_wake_enabled) {
		disable_irq_wake(rmi4_data->irq);
		rmi4_data->irq_wake_enabled = false;
	}
	mutex_unlock(&rmi4_data->rmi4_irq_mutex);

	synaptics_rmi4_irq_enable(rmi4_data, false, false);
	cancel_work_sync(&rmi4_data->irq_work);

	if (synaptics_rmi4_wakeup_gesture(rmi4_data, false) < 0)
		synaptics_rmi4_f12_restore_ctrl20(rmi4_data);
	synaptics_rmi4_sensor_sleep(rmi4_data);

	mutex_lock(&rmi4_data->rmi4_report_mutex);
	WRITE_ONCE(rmi4_data->enable_wakeup_gesture, false);
	mutex_unlock(&rmi4_data->rmi4_report_mutex);

	if (rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
		regulator_disable(rmi4_data->pwr_reg);
		rmi4_data->pwr_reg_disabled = true;
		WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);
	}

	return 0;
}
#endif

static ssize_t synaptics_rmi4_wake_gesture_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	bool input;
	bool prev;
	int ret = 0;
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	if (!rmi4_data || !rmi4_data->input_dev)
		return -ENODEV;

	if (kstrtobool(buf, &input))
		return -EINVAL;

	mutex_lock(&rmi4_data->standby_ctrl_mutex);
	mutex_lock(&rmi4_data->input_dev->mutex);
	if (input && !synaptics_rmi4_supports_f12_dt2w(rmi4_data)) {
		mutex_unlock(&rmi4_data->input_dev->mutex);
		mutex_unlock(&rmi4_data->standby_ctrl_mutex);
		return -EOPNOTSUPP;
	}
	prev = READ_ONCE(rmi4_data->wakeup_gesture_en);
	WRITE_ONCE(rmi4_data->wakeup_gesture_en, input);
#ifdef CONFIG_PM
	ret = synaptics_rmi4_apply_dt2w_state_locked(rmi4_data, input);
	if (ret < 0)
		WRITE_ONCE(rmi4_data->wakeup_gesture_en, prev);
#endif
	mutex_unlock(&rmi4_data->input_dev->mutex);
	mutex_unlock(&rmi4_data->standby_ctrl_mutex);

	return ret < 0 ? ret : count;
}

static void synaptics_rmi4_reset_lpwg_traj_locked(
		struct synaptics_rmi4_data *rmi4_data)
{
	rmi4_data->lpwg_traj_valid = false;
	rmi4_data->lpwg_traj_start_x = 0;
	rmi4_data->lpwg_traj_start_y = 0;
	rmi4_data->lpwg_traj_min_y = 0;
	rmi4_data->lpwg_traj_last_x = 0;
	rmi4_data->lpwg_traj_last_y = 0;
	rmi4_data->lpwg_traj_peak_dy = 0;
	rmi4_data->lpwg_traj_last_step_dy = 0;
	rmi4_data->lpwg_traj_pts = 0;
	rmi4_data->oem_lpwg_fast_commit_ready = false;
	rmi4_data->lp_handoff_traj_poisoned = false;
	rmi4_data->lp_handoff_traj_frozen = false;
}

static void synaptics_rmi4_reset_lpwg_state_locked(
		struct synaptics_rmi4_data *rmi4_data)
{
	synaptics_rmi4_reset_lpwg_traj_locked(rmi4_data);
	rmi4_data->gesture_wake_sent = false;
	rmi4_data->gesture_wake_jiffies = 0;
	rmi4_data->oem_lpwg_woke_by_gesture = false;
}

static void synaptics_rmi4_transform_xy(
		const struct synaptics_rmi4_data *rmi4_data, int *x, int *y)
{
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;
	int temp;

	if (bdata->swap_axes) {
		temp = *x;
		*x = *y;
		*y = temp;
	}
	if (bdata->x_flip && rmi4_data->sensor_max_x > 0)
		*x = rmi4_data->sensor_max_x - *x;
	if (bdata->y_flip && rmi4_data->sensor_max_y > 0)
		*y = rmi4_data->sensor_max_y - *y;
}

static void synaptics_rmi4_eval_fast_commit_locked(
		struct synaptics_rmi4_data *rmi4_data)
{
	int max_y = rmi4_data->sensor_max_y;
	int peak_dy = rmi4_data->lpwg_traj_peak_dy;
	int dx = abs(rmi4_data->lpwg_traj_last_x - rmi4_data->lpwg_traj_start_x);
	bool no_reversal;
	bool upward_dominant;
	bool dist_ok;

	if (!rmi4_data->lpwg_traj_valid || max_y <= 0) {
		rmi4_data->oem_lpwg_fast_commit_ready = false;
		return;
	}

	no_reversal = (rmi4_data->lpwg_traj_last_y <=
			rmi4_data->lpwg_traj_min_y +
			BB10_LPWG_FAST_COMMIT_MAX_REVERSAL_PX);
	upward_dominant = (peak_dy >= dx);
	dist_ok = (peak_dy >= (max_y * BB10_LPWG_FAST_COMMIT_DIST_PCT) / 100) ||
			(peak_dy >= (max_y * BB10_LPWG_FAST_COMMIT_VEL_DIST_PCT) / 100 &&
			 rmi4_data->lpwg_traj_last_step_dy >=
			 BB10_LPWG_FAST_COMMIT_MIN_STEP_DY);

	rmi4_data->oem_lpwg_fast_commit_ready =
			no_reversal && upward_dominant && dist_ok;
}

static void synaptics_rmi4_update_lpwg_traj_point_locked(
		struct synaptics_rmi4_data *rmi4_data, int x, int y)
{
	int dy;

	if (!rmi4_data->lpwg_traj_valid) {
		rmi4_data->lpwg_traj_valid = true;
		rmi4_data->lpwg_traj_start_x = x;
		rmi4_data->lpwg_traj_start_y = y;
		rmi4_data->lpwg_traj_min_y = y;
		rmi4_data->lpwg_traj_last_x = x;
		rmi4_data->lpwg_traj_last_y = y;
		rmi4_data->lpwg_traj_peak_dy = 0;
		rmi4_data->lpwg_traj_last_step_dy = 0;
		rmi4_data->lpwg_traj_pts = 1;
	} else {
		rmi4_data->lpwg_traj_last_step_dy =
				rmi4_data->lpwg_traj_last_y - y;
		if (y < rmi4_data->lpwg_traj_min_y)
			rmi4_data->lpwg_traj_min_y = y;
		rmi4_data->lpwg_traj_last_x = x;
		rmi4_data->lpwg_traj_last_y = y;
		dy = rmi4_data->lpwg_traj_start_y - y;
		if (dy > rmi4_data->lpwg_traj_peak_dy)
			rmi4_data->lpwg_traj_peak_dy = dy;
		rmi4_data->lpwg_traj_pts++;
	}

	synaptics_rmi4_eval_fast_commit_locked(rmi4_data);
}

struct bb10_lpwg_f51_traj {
	int xs[SYNAPTICS_SWIPE_BUFFER_EVENT_COUNT];
	int ys[SYNAPTICS_SWIPE_BUFFER_EVENT_COUNT];
	int count;
	int start_x;
	int start_y;
	int last_x;
	int last_y;
	int net_dy;
	int abs_dx;
};

static void synaptics_rmi4_get_lpwg_start_bounds(
		const struct synaptics_rmi4_data *rmi4_data,
		int *x_min_out, int *x_max_out, int *y_start_min_out)
{
	int x_width_pct = clamp(READ_ONCE(lpwg_x_width_pct), 10, 80);
	int start_y_pct = clamp(READ_ONCE(lpwg_start_y_pct), 50, 96);
	int max_x = rmi4_data->sensor_max_x;
	int max_y = rmi4_data->sensor_max_y;
	int center_x = max_x / 2;
	int half_span = (max_x * x_width_pct) / 200;

	if (x_min_out)
		*x_min_out = max(0, center_x - half_span);
	if (x_max_out)
		*x_max_out = min(max_x, center_x + half_span);
	if (y_start_min_out)
		*y_start_min_out = (max_y * start_y_pct) / 100;
}

static void synaptics_rmi4_parse_lpwg_f51(
		const struct synaptics_rmi4_data *rmi4_data,
		const unsigned char *p4_06,
		struct bb10_lpwg_f51_traj *traj)
{
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if ? rmi4_data->hw_if->board_data : NULL;
	int raw_max_x = (bdata && bdata->swap_axes) ?
			rmi4_data->sensor_max_y : rmi4_data->sensor_max_x;
	int raw_max_y = (bdata && bdata->swap_axes) ?
			rmi4_data->sensor_max_x : rmi4_data->sensor_max_y;
	int i;

	memset(traj, 0, sizeof(*traj));

	for (i = 0; i < SYNAPTICS_SWIPE_BUFFER_EVENT_COUNT; i++) {
		int px = p4_06[i * 4] | (p4_06[i * 4 + 1] << 8);
		int py = p4_06[i * 4 + 2] | (p4_06[i * 4 + 3] << 8);

		if (px == 0 && py == 0)
			break;
		/*
		 * S3320T F12_CTRL18 Ymax is 1440 while F12_CTRL8 max_y is 1439;
		 * clamp 1-px bezel-inclusive boundary coordinates before
		 * axis transform so bottom-edge touchdowns are never truncated.
		 */
		if (raw_max_x > 0 && px == raw_max_x + 1)
			px = raw_max_x;
		if (raw_max_y > 0 && py == raw_max_y + 1)
			py = raw_max_y;
		synaptics_rmi4_transform_xy(rmi4_data, &px, &py);
		if (px < 0 || py < 0 ||
				(rmi4_data->sensor_max_x > 0 &&
				 px > rmi4_data->sensor_max_x) ||
				(rmi4_data->sensor_max_y > 0 &&
				 py > rmi4_data->sensor_max_y))
			break;
		traj->xs[traj->count] = px;
		traj->ys[traj->count] = py;
		traj->count++;
	}

	if (traj->count > 0) {
		traj->start_x = traj->xs[0];
		traj->start_y = traj->ys[0];
		traj->last_x = traj->xs[traj->count - 1];
		traj->last_y = traj->ys[traj->count - 1];
		traj->net_dy = traj->start_y - traj->last_y;
		traj->abs_dx = abs(traj->last_x - traj->start_x);
	}
}

static bool synaptics_rmi4_lpwg_wake_traj_allowed(
		const struct synaptics_rmi4_data *rmi4_data,
		const struct bb10_lpwg_f51_traj *traj,
		int *x_min_out, int *x_max_out, int *y_start_min_out,
		const char **reason_out)
{
	int x_min = 0;
	int x_max = 0;
	int y_start_min = 0;
	int min_dy = 0;

	synaptics_rmi4_get_lpwg_start_bounds(rmi4_data,
			&x_min, &x_max, &y_start_min);
	if (x_min_out)
		*x_min_out = x_min;
	if (x_max_out)
		*x_max_out = x_max;
	if (y_start_min_out)
		*y_start_min_out = y_start_min;

	if (traj->count < BB10_LPWG_WAKE_MIN_PTS) {
		if (reason_out)
			*reason_out = "too_few_pts";
		return false;
	}

	if (rmi4_data->sensor_max_x > 0 &&
			(traj->start_x < x_min || traj->start_x > x_max)) {
		if (reason_out)
			*reason_out = "x_out_of_zone";
		return false;
	}

	if (rmi4_data->sensor_max_y > 0) {
		if (traj->start_y < y_start_min) {
			if (reason_out)
				*reason_out = "y_not_bottom";
			return false;
		}
		min_dy = (rmi4_data->sensor_max_y *
				BB10_LPWG_WAKE_MIN_DY_PCT) / 100;
		if (traj->net_dy < min_dy) {
			if (reason_out)
				*reason_out = "dy_too_short";
			return false;
		}
	} else if (traj->net_dy <= 0) {
		if (reason_out)
			*reason_out = "dy_too_short";
		return false;
	}

	if (traj->net_dy < traj->abs_dx) {
		if (reason_out)
			*reason_out = "not_upward";
		return false;
	}

	return true;
}

static void synaptics_rmi4_apply_lpwg_traj_locked(
		struct synaptics_rmi4_data *rmi4_data,
		const struct bb10_lpwg_f51_traj *traj)
{
	bool had_valid = rmi4_data->lpwg_traj_valid;
	int prev_last_y = rmi4_data->lpwg_traj_last_y;
	int count = traj->count;
	int i;

	if (count == 0)
		return;

	if (!rmi4_data->lpwg_traj_valid) {
		rmi4_data->lpwg_traj_valid = true;
		rmi4_data->lpwg_traj_start_x = traj->xs[0];
		rmi4_data->lpwg_traj_start_y = traj->ys[0];
		rmi4_data->lpwg_traj_min_y = traj->ys[0];
		rmi4_data->lpwg_traj_peak_dy = 0;
	}

	for (i = 0; i < count; i++) {
		int dy = rmi4_data->lpwg_traj_start_y - traj->ys[i];

		if (traj->ys[i] < rmi4_data->lpwg_traj_min_y)
			rmi4_data->lpwg_traj_min_y = traj->ys[i];
		if (dy > rmi4_data->lpwg_traj_peak_dy)
			rmi4_data->lpwg_traj_peak_dy = dy;
	}

	rmi4_data->lpwg_traj_last_x = traj->xs[count - 1];
	rmi4_data->lpwg_traj_last_y = traj->ys[count - 1];
	rmi4_data->lpwg_traj_pts = (unsigned int)count;

	if (count >= 3)
		rmi4_data->lpwg_traj_last_step_dy =
				(traj->ys[count - 3] - traj->ys[count - 1]) / 2;
	else if (count == 2)
		rmi4_data->lpwg_traj_last_step_dy = traj->ys[0] - traj->ys[1];
	else if (had_valid)
		rmi4_data->lpwg_traj_last_step_dy = prev_last_y - traj->ys[0];
	else
		rmi4_data->lpwg_traj_last_step_dy = 0;

	synaptics_rmi4_eval_fast_commit_locked(rmi4_data);
}

static void synaptics_rmi4_drain_attn(struct synaptics_rmi4_data *rmi4_data)
{
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;
	bool irq_masked = false;
	int loop;
	int retval;

	if (gpio_get_value(bdata->irq_gpio) != bdata->irq_on_state)
		return;

	flush_work(&rmi4_data->irq_work);
	if (gpio_get_value(bdata->irq_gpio) != bdata->irq_on_state)
		return;

	mutex_lock(&rmi4_data->rmi4_irq_mutex);
	if (rmi4_data->irq_enabled) {
		disable_irq(rmi4_data->irq);
		irq_masked = true;
	}
	mutex_unlock(&rmi4_data->rmi4_irq_mutex);

	if (irq_masked)
		flush_work(&rmi4_data->irq_work);

	for (loop = 0; loop < 8; loop++) {
		if (gpio_get_value(bdata->irq_gpio) != bdata->irq_on_state)
			break;
		retval = synaptics_rmi4_sensor_report(rmi4_data);
		if (retval < 0 && retval != -EAGAIN)
			break;
	}

	if (irq_masked) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_enabled)
			enable_irq(rmi4_data->irq);
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
	}
}

static inline bool synaptics_rmi4_is_gesture_effective(
		const struct synaptics_rmi4_data *rmi4_data)
{
	return !READ_ONCE(rmi4_data->shutting_down) &&
			system_state == SYSTEM_RUNNING &&
			READ_ONCE(rmi4_data->swipe_wakeup_enable) &&
			READ_ONCE(rmi4_data->swipe_standby_active);
}

static int synaptics_rmi4_parse_sysfs_bool(const char *buf, size_t count,
		bool *val_out)
{
	if (!buf || count == 0)
		return -EINVAL;

	if (buf[0] == '1' && (count == 1 || buf[1] == '\n' ||
			buf[1] == '\r' || buf[1] == '\0')) {
		*val_out = true;
		return 0;
	}

	if (buf[0] == '0' && (count == 1 || buf[1] == '\n' ||
			buf[1] == '\r' || buf[1] == '\0')) {
		*val_out = false;
		return 0;
	}

	return -EINVAL;
}

static int synaptics_rmi4_apply_gesture_state(
		struct synaptics_rmi4_data *rmi4_data)
{
	const struct synaptics_dsx_board_data *bdata;
	int ret = 0;
#ifdef CONFIG_PM
	bool is_suspended;
	bool effective;
	bool was_armed;
	bool was_pending;
#endif

	if (!rmi4_data || !rmi4_data->input_dev || !rmi4_data->hw_if ||
			!rmi4_data->hw_if->board_data)
		return -ENODEV;

	bdata = rmi4_data->hw_if->board_data;
	if (bdata->touchpad || !rmi4_data->oem_tddi_lpwg)
		return 0;

	/*
	 * standby_ctrl_mutex is the outermost lock for sysfs gesture/standby
	 * transitions and is NEVER acquired inside suspend()/resume().
	 * mtk_panel_tch_oem_reset() only acquires leaf locks
	 * (panel_ext_lock -> q30_lcm_rst_lock) without touching DRM locks.
	 */
	mutex_lock(&rmi4_data->standby_ctrl_mutex);
	mutex_lock(&rmi4_data->input_dev->mutex);

#ifdef CONFIG_PM
	if (rmi4_data->panel_cold_powered_down)
		goto out_unlock;

	is_suspended = rmi4_data->suspend && !rmi4_data->stay_awake;
	effective = synaptics_rmi4_is_gesture_effective(rmi4_data);

	if (is_suspended && effective) {
		if (!rmi4_data->oem_lpwg_armed &&
				!rmi4_data->oem_lpwg_pending &&
				!rmi4_data->oem_lpwg_exited_early &&
				!rmi4_data->lp_gesture_active) {
			ret = synaptics_rmi4_arm_oem_lpwg_locked(rmi4_data,
					false);
			if (ret == -EBUSY) {
				/*
				 * Panel is mid-transition (unpreparing or
				 * preparing). Defer arming to suspend_post();
				 * resume() clears oem_lpwg_pending if waking.
				 */
				rmi4_data->oem_lpwg_pending = true;
				ret = 0;
			}
		}
	} else if (is_suspended && !effective) {
		int rst_ret = 0;

		was_pending = rmi4_data->oem_lpwg_pending;
		was_armed = READ_ONCE(rmi4_data->oem_lpwg_armed);

		if (!was_armed && !was_pending)
			goto out_unlock;

		cancel_delayed_work(&rmi4_data->lp_handoff_work);
		rmi4_data->oem_lpwg_pending = false;

		if (was_armed) {
			int pm_ret;
			int exit_ret = -EBUSY;

			mutex_lock(&rmi4_data->rmi4_irq_mutex);
			if (rmi4_data->irq_wake_enabled) {
				disable_irq_wake(rmi4_data->irq);
				rmi4_data->irq_wake_enabled = false;
			}
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);

			synaptics_rmi4_irq_enable(rmi4_data, false, false);
			cancel_work_sync(&rmi4_data->irq_work);

			/*
			 * Keep oem_lpwg_armed true until hardware disarm and
			 * panel reset finish so resume_early() serializes on
			 * input_dev->mutex instead of entering lcm_prepare().
			 */
			pm_ret = synaptics_rmi4_wait_pm_resume(rmi4_data, 1500);
			if (pm_ret == 0) {
				exit_ret = synaptics_rmi4_exit_oem_lpwg_locked(
						rmi4_data, NULL, NULL, NULL,
						125, true);
				if (exit_ret == 0) {
					synaptics_rmi4_f12_set_enables(
							rmi4_data,
							rmi4_data->ctrl_28_address);
					synaptics_rmi4_f12_restore_ctrl18(
							rmi4_data);
					synaptics_rmi4_f12_restore_ctrl20(
							rmi4_data);
					if (rmi4_data->f01_doze_valid &&
							rmi4_data->f01_has_adj_doze) {
						synaptics_rmi4_reg_write(
								rmi4_data,
								rmi4_data->f01_doze_interval_addr,
								&rmi4_data->orig_doze_interval,
								sizeof(rmi4_data->orig_doze_interval));
					}
					synaptics_rmi4_sensor_sleep(rmi4_data);
					msleep(15);
				}
			}
			if (pm_ret < 0 || exit_ret < 0) {
				dev_warn(rmi4_data->pdev->dev.parent,
						"%s: BB10 OEM LPWG exit failed (pm=%d exit=%d), hard-clearing TDDI\n",
						__func__, pm_ret, exit_ret);
				rst_ret = synaptics_rmi4_hard_clear_lpwg_locked(
						rmi4_data, false);
			} else {
				rst_ret = synaptics_rmi4_panel_oem_reset(
						MTK_PANEL_OEM_RST_LOW);
			}

			if (rst_ret == 0 && rmi4_data->pwr_reg &&
					!rmi4_data->pwr_reg_disabled) {
				regulator_disable(rmi4_data->pwr_reg);
				rmi4_data->pwr_reg_disabled = true;
			}

			mutex_lock(&rmi4_data->rmi4_report_mutex);
			synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
			WRITE_ONCE(rmi4_data->lp_gesture_active, false);
			rmi4_data->oem_lpwg_exited_early = false;
			smp_store_release(&rmi4_data->oem_lpwg_armed, false);
			mutex_unlock(&rmi4_data->rmi4_report_mutex);
		} else if (rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
			regulator_disable(rmi4_data->pwr_reg);
			rmi4_data->pwr_reg_disabled = true;
		}
		dev_info(rmi4_data->pdev->dev.parent,
				"%s: BB10 OEM LPWG disarmed into deep sleep (was_armed=%d rst=%d)\n",
				__func__, was_armed ? 1 : 0, rst_ret);
	}
out_unlock:
#endif

	mutex_unlock(&rmi4_data->input_dev->mutex);
	mutex_unlock(&rmi4_data->standby_ctrl_mutex);
	return ret;
}

static ssize_t synaptics_rmi4_get_swipe_wakeup(
		struct synaptics_rmi4_data *rmi4_data, char *buf)
{
	bool enabled;

	if (!rmi4_data || !rmi4_data->input_dev)
		return -ENODEV;

	mutex_lock(&rmi4_data->input_dev->mutex);
	enabled = rmi4_data->swipe_wakeup_enable;
	mutex_unlock(&rmi4_data->input_dev->mutex);

	return scnprintf(buf, PAGE_SIZE, "%u\n", enabled ? 1 : 0);
}

static ssize_t synaptics_rmi4_set_swipe_wakeup(
		struct synaptics_rmi4_data *rmi4_data,
		const char *buf, size_t count)
{
	bool enable;
	int ret;

	if (!rmi4_data || !rmi4_data->input_dev || !rmi4_data->hw_if ||
			!rmi4_data->hw_if->board_data)
		return -ENODEV;

	ret = synaptics_rmi4_parse_sysfs_bool(buf, count, &enable);
	if (ret < 0)
		return ret;

	if (enable && (rmi4_data->hw_if->board_data->touchpad ||
			!rmi4_data->oem_tddi_lpwg))
		return -EOPNOTSUPP;

	mutex_lock(&rmi4_data->input_dev->mutex);
	WRITE_ONCE(rmi4_data->swipe_wakeup_enable, enable);
	mutex_unlock(&rmi4_data->input_dev->mutex);

	ret = synaptics_rmi4_apply_gesture_state(rmi4_data);

	dev_info(rmi4_data->pdev->dev.parent,
			"%s: swipe_wakeup_enable=%d (standby=%d suspend=%d lp_active=%d ret=%d)\n",
			__func__, enable ? 1 : 0,
			READ_ONCE(rmi4_data->swipe_standby_active) ? 1 : 0,
			READ_ONCE(rmi4_data->suspend) ? 1 : 0,
			READ_ONCE(rmi4_data->lp_gesture_active) ? 1 : 0,
			ret);

	if (ret < 0)
		return ret;

	return count;
}

static ssize_t synaptics_rmi4_get_swipe_standby_active(
		struct synaptics_rmi4_data *rmi4_data, char *buf)
{
	bool active;

	if (!rmi4_data || !rmi4_data->input_dev)
		return -ENODEV;

	mutex_lock(&rmi4_data->input_dev->mutex);
	active = rmi4_data->swipe_standby_active;
	if (active && rmi4_data->suspend && !rmi4_data->stay_awake &&
			rmi4_data->swipe_wakeup_enable &&
			!rmi4_data->lp_gesture_active &&
			!rmi4_data->oem_lpwg_pending) {
		active = false;
	}
	mutex_unlock(&rmi4_data->input_dev->mutex);

	return scnprintf(buf, PAGE_SIZE, "%u\n", active ? 1 : 0);
}

static ssize_t synaptics_rmi4_set_swipe_standby_active(
		struct synaptics_rmi4_data *rmi4_data,
		const char *buf, size_t count)
{
	bool active;
	int ret;

	if (!rmi4_data || !rmi4_data->input_dev || !rmi4_data->hw_if ||
			!rmi4_data->hw_if->board_data)
		return -ENODEV;

	ret = synaptics_rmi4_parse_sysfs_bool(buf, count, &active);
	if (ret < 0)
		return ret;

	if (active && (rmi4_data->hw_if->board_data->touchpad ||
			!rmi4_data->oem_tddi_lpwg))
		return -EOPNOTSUPP;

	mutex_lock(&rmi4_data->input_dev->mutex);
	WRITE_ONCE(rmi4_data->swipe_standby_active, active);
	mutex_unlock(&rmi4_data->input_dev->mutex);

	ret = synaptics_rmi4_apply_gesture_state(rmi4_data);
	if (ret < 0 && active) {
		mutex_lock(&rmi4_data->input_dev->mutex);
		if (rmi4_data->suspend && !rmi4_data->lp_gesture_active)
			WRITE_ONCE(rmi4_data->swipe_standby_active, false);
		mutex_unlock(&rmi4_data->input_dev->mutex);
	}

	dev_info(rmi4_data->pdev->dev.parent,
			"%s: swipe_standby_active=%d (enable=%d suspend=%d lp_active=%d ret=%d)\n",
			__func__,
			READ_ONCE(rmi4_data->swipe_standby_active) ? 1 : 0,
			READ_ONCE(rmi4_data->swipe_wakeup_enable) ? 1 : 0,
			READ_ONCE(rmi4_data->suspend) ? 1 : 0,
			READ_ONCE(rmi4_data->lp_gesture_active) ? 1 : 0,
			ret);

	if (ret < 0)
		return ret;

	return count;
}

static ssize_t synaptics_rmi4_swipe_wakeup_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	return synaptics_rmi4_get_swipe_wakeup(rmi4_data, buf);
}

static ssize_t synaptics_rmi4_swipe_wakeup_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	return synaptics_rmi4_set_swipe_wakeup(rmi4_data, buf, count);
}

static ssize_t synaptics_rmi4_parent_swipe_wakeup_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct platform_device *pdev = dev_get_drvdata(dev);
	struct synaptics_rmi4_data *rmi4_data =
			pdev ? platform_get_drvdata(pdev) : NULL;

	return synaptics_rmi4_get_swipe_wakeup(rmi4_data, buf);
}

static ssize_t synaptics_rmi4_parent_swipe_wakeup_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct platform_device *pdev = dev_get_drvdata(dev);
	struct synaptics_rmi4_data *rmi4_data =
			pdev ? platform_get_drvdata(pdev) : NULL;

	return synaptics_rmi4_set_swipe_wakeup(rmi4_data, buf, count);
}

static ssize_t synaptics_rmi4_swipe_standby_active_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	return synaptics_rmi4_get_swipe_standby_active(rmi4_data, buf);
}

static ssize_t synaptics_rmi4_swipe_standby_active_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	return synaptics_rmi4_set_swipe_standby_active(rmi4_data, buf, count);
}

static ssize_t synaptics_rmi4_parent_swipe_standby_active_show(
		struct device *dev, struct device_attribute *attr, char *buf)
{
	struct platform_device *pdev = dev_get_drvdata(dev);
	struct synaptics_rmi4_data *rmi4_data =
			pdev ? platform_get_drvdata(pdev) : NULL;

	return synaptics_rmi4_get_swipe_standby_active(rmi4_data, buf);
}

static ssize_t synaptics_rmi4_parent_swipe_standby_active_store(
		struct device *dev, struct device_attribute *attr,
		const char *buf, size_t count)
{
	struct platform_device *pdev = dev_get_drvdata(dev);
	struct synaptics_rmi4_data *rmi4_data =
			pdev ? platform_get_drvdata(pdev) : NULL;

	return synaptics_rmi4_set_swipe_standby_active(rmi4_data, buf, count);
}

static int synaptics_rmi4_f11_abs_report(struct synaptics_rmi4_data *rmi4_data,
		struct synaptics_rmi4_fn *fhandler)
{
	int retval;
	unsigned char touch_count = 0; /* number of touch points */
	unsigned char reg_index;
	unsigned char finger;
	unsigned char fingers_supported;
	unsigned char num_of_finger_status_regs;
	unsigned char finger_shift;
	unsigned char finger_status;
	unsigned char finger_status_reg[3];
	unsigned short data_addr;
	unsigned short data_offset;
	int x = 0;
	int y = 0;
#ifdef REPORT_2D_Z
	int z;
#endif
#ifdef REPORT_2D_W
	int wx;
	int wy;
#endif
	int temp;
	s64 timestamp_ns;
	struct synaptics_rmi4_f11_data_1_5 data;

	/*
	 * The number of finger status registers is determined by the
	 * maximum number of fingers supported - 2 bits per finger. So
	 * the number of finger status registers to read is:
	 * register_count = ceil(max_num_of_fingers / 4)
	 */
	fingers_supported = fhandler->num_of_data_points;
	num_of_finger_status_regs = (fingers_supported + 3) / 4;
	data_addr = fhandler->full_addr.data_base;

	retval = synaptics_rmi4_reg_read(rmi4_data,
			data_addr,
			finger_status_reg,
			num_of_finger_status_regs);
	if (retval < 0)
		return retval;

	mutex_lock(&(rmi4_data->rmi4_report_mutex));

	if (rmi4_data->suspend) {
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		return 0;
	}

	if (rmi4_data->lp_handoff_hold) {
		for (finger = 0; finger < fingers_supported; finger++) {
			reg_index = finger / 4;
			finger_shift = (finger % 4) * 2;
			finger_status =
				(finger_status_reg[reg_index] >> finger_shift)
				& MASK_2BIT;
			if (finger_status)
				touch_count++;
		}
		rmi4_data->lp_handoff_had_finger = (touch_count > 0);
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		return 0;
	}

	if (rmi4_data->ignore_touch) {
		for (finger = 0; finger < fingers_supported; finger++) {
			reg_index = finger / 4;
			finger_shift = (finger % 4) * 2;
			finger_status =
				(finger_status_reg[reg_index] >> finger_shift)
				& MASK_2BIT;
			if (finger_status)
				touch_count++;
		}
		if (touch_count > 0) {
			mutex_unlock(&rmi4_data->rmi4_report_mutex);
			return 0;
		}
		rmi4_data->ignore_touch = false;
	}

	for (finger = 0; finger < fingers_supported; finger++) {
		reg_index = finger / 4;
		finger_shift = (finger % 4) * 2;
		finger_status = (finger_status_reg[reg_index] >> finger_shift)
				& MASK_2BIT;

		/*
		 * Each 2-bit finger status field represents the following:
		 * 00 = finger not present
		 * 01 = finger present and data accurate
		 * 10 = finger present but data may be inaccurate
		 * 11 = reserved
		 */
		input_mt_slot(rmi4_data->input_dev, finger);
		input_mt_report_slot_state(rmi4_data->input_dev,
				MT_TOOL_FINGER, finger_status != 0);

		if (!finger_status) {
			/* Finger lifted - reset filter state for next touch */
			reset_finger_filter(&rmi4_data->finger_filter[finger]);
		}

		if (finger_status) {
			data_offset = data_addr +
					num_of_finger_status_regs +
					(finger * sizeof(data.data));
			retval = synaptics_rmi4_reg_read(rmi4_data,
					data_offset,
					data.data,
					sizeof(data.data));
			if (retval < 0) {
				mutex_unlock(&rmi4_data->rmi4_report_mutex);
				return retval;
			}

			x = (data.x_position_11_4 << 4) | data.x_position_3_0;
			y = (data.y_position_11_4 << 4) | data.y_position_3_0;
#ifdef REPORT_2D_Z
			z = data.z;
#endif
#ifdef REPORT_2D_W
			wx = data.wx;
			wy = data.wy;
#endif

			if (rmi4_data->hw_if->board_data->swap_axes) {
				temp = x;
				x = y;
				y = temp;
#ifdef REPORT_2D_W
				temp = wx;
				wx = wy;
				wy = temp;
#endif
			}

			if (rmi4_data->hw_if->board_data->x_flip)
				x = rmi4_data->sensor_max_x - x;
			if (rmi4_data->hw_if->board_data->y_flip)
				y = rmi4_data->sensor_max_y - y;

			/* Apply One Euro filter to reduce jitter */
			timestamp_ns = ktime_get_ns();
			x = one_euro_filter(&rmi4_data->finger_filter[finger].x,
					    x, timestamp_ns);
			y = one_euro_filter(&rmi4_data->finger_filter[finger].y,
					    y, timestamp_ns);
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_POSITION_X, x);
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_POSITION_Y, y);
#ifdef REPORT_2D_W
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_TOUCH_MAJOR, max(wx, wy));
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_TOUCH_MINOR, min(wx, wy));
#endif
#ifdef REPORT_2D_Z
			/* report 0xf9 (MAX_Z-6) for edge and 0x00 - 0xf6 (MAX_Z-9) for the reset */
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_PRESSURE, z);
#endif

			input_report_key(rmi4_data->input_dev,
					BTN_TOUCH, 1);

			input_sync(rmi4_data->input_dev);

			touch_count++;
		}
	}

	if (touch_count == 0) {
		input_report_key(rmi4_data->input_dev,
				BTN_TOUCH, 0);

		dev_dbg(rmi4_data->pdev->dev.parent, "%s: Touch UP\n", __func__);
		input_sync(rmi4_data->input_dev);
	}


	mutex_unlock(&(rmi4_data->rmi4_report_mutex));

	return touch_count;
}


static int synaptics_rmi4_cancel_touch(
	struct synaptics_rmi4_data *rmi4_data,
	unsigned char   finger)
{

	input_mt_slot(rmi4_data->input_dev, finger);
	input_mt_report_slot_state(rmi4_data->input_dev,
					MT_TOOL_FINGER, 1);
#ifdef REPORT_2D_Z
	/* report 0xfd for cancel */
	input_report_abs(rmi4_data->input_dev, ABS_MT_PRESSURE, MAX_Z-2);
#endif
	input_sync(rmi4_data->input_dev);
	return 0;
}

static int synaptics_rmi4_f12_abs_report(struct synaptics_rmi4_data *rmi4_data,
		struct synaptics_rmi4_fn *fhandler)
{
	int retval;
	unsigned char touch_count = 0; /* number of touch points */
	unsigned char finger;
	unsigned char fingers_to_process;
	unsigned char finger_status;
	unsigned char size_of_2d_data;
	unsigned short data_addr;
	int x;
	int y;
#ifdef REPORT_2D_Z
	int z;
#endif
#ifdef REPORT_2D_W
	int wx;
	int wy;
#endif
	int temp;
	s64 timestamp_ns;
	unsigned long stale_slots;
	struct synaptics_rmi4_f12_extra_data *extra_data;
	struct synaptics_rmi4_f12_finger_data *data;
	unsigned char gesture_detection[F12_GESTURE_DETECTION_LEN];

	fingers_to_process = fhandler->num_of_data_points;
	data_addr = fhandler->full_addr.data_base;
	extra_data = (struct synaptics_rmi4_f12_extra_data *)fhandler->extra;
	size_of_2d_data = sizeof(struct synaptics_rmi4_f12_finger_data);

	if (READ_ONCE(rmi4_data->suspend) &&
			READ_ONCE(rmi4_data->enable_wakeup_gesture)) {
		if (!rmi4_data->f12_data4_valid)
			return 0;

		retval = synaptics_rmi4_reg_read(rmi4_data,
				rmi4_data->f12_data4_addr,
				gesture_detection,
				sizeof(gesture_detection));
		if (retval < 0)
			return retval;

		if (gesture_detection[0] &&
				gesture_detection[0] != F12_UDG_DETECT) {
			mutex_lock(&rmi4_data->rmi4_report_mutex);
			if (rmi4_data->suspend &&
					rmi4_data->enable_wakeup_gesture) {
				pm_wakeup_event(&rmi4_data->pdev->dev,
						WAKEUP_GESTURE_HOLD_MS);
				input_report_key(rmi4_data->input_dev,
						KEY_WAKEUP, 1);
				input_sync(rmi4_data->input_dev);
				input_report_key(rmi4_data->input_dev,
						KEY_WAKEUP, 0);
				input_sync(rmi4_data->input_dev);
			}
			mutex_unlock(&rmi4_data->rmi4_report_mutex);
		}

		return 0;
	}

	/* Determine the total number of fingers to process */
	if (extra_data->data15_size) {
		retval = synaptics_rmi4_reg_read(rmi4_data,
				data_addr + extra_data->data15_offset,
				extra_data->data15_data,
				extra_data->data15_size);
		if (retval < 0)
			return retval;

		/* Start checking from the highest bit */
		temp = extra_data->data15_size - 1; /* Highest byte */
		finger = (fingers_to_process - 1) % 8; /* Highest bit */
		do {
			if (extra_data->data15_data[temp] & (1 << finger))
				break;

			if (finger) {
				finger--;
			} else {
				temp--; /* Move to the next lower byte */
				finger = 7;
			}

			fingers_to_process--;
		} while (fingers_to_process);

		dev_dbg(rmi4_data->pdev->dev.parent,
			"%s: Number of fingers to process = %d\n",
			__func__, fingers_to_process);
	}

	if (!fingers_to_process) {
		mutex_lock(&rmi4_data->rmi4_report_mutex);
		if (rmi4_data->suspend) {
			mutex_unlock(&rmi4_data->rmi4_report_mutex);
			return 0;
		}
		if (rmi4_data->lp_handoff_hold) {
			if (rmi4_data->lp_handoff_had_finger)
				rmi4_data->lp_handoff_traj_frozen = true;
			rmi4_data->lp_handoff_had_finger = false;
			mutex_unlock(&rmi4_data->rmi4_report_mutex);
			return 0;
		}
		if (false != rmi4_data->ignore_touch) {
			dev_info(rmi4_data->pdev->dev.parent,
				"%s: clear ignore_touch\n", __func__);
			rmi4_data->ignore_touch = false;
		}
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		synaptics_rmi4_free_fingers(rmi4_data);
		return 0;
	}

	retval = synaptics_rmi4_reg_read(rmi4_data,
			data_addr + extra_data->data1_offset,
			(unsigned char *)fhandler->data,
			fingers_to_process * size_of_2d_data);
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
			"%s: failed to read finger data, return %d\n",
			__func__, retval);
		return retval;
	}

	data = (struct synaptics_rmi4_f12_finger_data *)fhandler->data;

	mutex_lock(&(rmi4_data->rmi4_report_mutex));

	if (rmi4_data->suspend) {
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		return 0;
	}

	if (rmi4_data->lp_handoff_hold) {
		bool palm_or_other = false;
		int fx = 0;
		int fy = 0;

		for (finger = 0; finger < fingers_to_process; finger++) {
			struct synaptics_rmi4_f12_finger_data *finger_data =
					data + finger;
			finger_status = finger_data->object_type_and_status;
			if (finger_status == F12_FINGER_STATUS ||
					finger_status == F12_GLOVED_FINGER_STATUS) {
				touch_count++;
				if (touch_count == 1) {
					fx = (finger_data->x_msb << 8) |
							finger_data->x_lsb;
					fy = (finger_data->y_msb << 8) |
							finger_data->y_lsb;
					synaptics_rmi4_transform_xy(rmi4_data,
							&fx, &fy);
				}
			} else if (finger_status != F12_NO_OBJECT_STATUS &&
					finger_status != F12_HOVERING_FINGER_STATUS) {
				palm_or_other = true;
			}
		}
		if (palm_or_other || touch_count > 1) {
			rmi4_data->lp_handoff_traj_poisoned = true;
			rmi4_data->oem_lpwg_fast_commit_ready = false;
			rmi4_data->lp_handoff_fast_commit = false;
		} else if (touch_count == 0) {
			if (rmi4_data->lp_handoff_had_finger)
				rmi4_data->lp_handoff_traj_frozen = true;
		} else if (touch_count == 1 &&
				!rmi4_data->lp_handoff_traj_poisoned &&
				!rmi4_data->lp_handoff_traj_frozen) {
			synaptics_rmi4_update_lpwg_traj_point_locked(rmi4_data,
					fx, fy);
			rmi4_data->lp_handoff_fast_commit =
					rmi4_data->oem_lpwg_fast_commit_ready;
		}
		rmi4_data->lp_handoff_had_finger = (touch_count > 0);
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		return 0;
	}

	/* if we are currently ignoring touch, check if all fingers are released */
	touch_count = 0;
	for (finger = 0; finger < fingers_to_process; finger++) {
		struct synaptics_rmi4_f12_finger_data *finger_data = data + finger;
		finger_status = finger_data->object_type_and_status;
		
		if (finger_status != F12_NO_OBJECT_STATUS &&
				finger_status != F12_HOVERING_FINGER_STATUS)
			touch_count++;
	}

	if (rmi4_data->ignore_touch) {
		if (touch_count > 0) {
			/* simply ignore the touches while ignore_touch is set */
			dev_dbg(rmi4_data->pdev->dev.parent, "%s: ignore_touch=%d, ignoring touches\n",	__func__, rmi4_data->ignore_touch);
			mutex_unlock(&rmi4_data->rmi4_report_mutex);
			return 0;
		}

		dev_info(rmi4_data->pdev->dev.parent, "%s: reset ignore_touch to false\n", __func__);
		rmi4_data->ignore_touch = false;
	}

	/* Snapshot the slots that were down last interrupt; the loop below
	 * rebuilds f12_active_slots with the slots down this interrupt. */
	stale_slots = rmi4_data->f12_active_slots;
	rmi4_data->f12_active_slots = 0;

	touch_count = 0;
	for (finger = 0; finger < fingers_to_process; finger++) {
		struct synaptics_rmi4_f12_finger_data *finger_data = data + finger;
		finger_status = finger_data->object_type_and_status;

		dev_dbg(rmi4_data->pdev->dev.parent, "%s: finger=%d finger_status=%x\n",
				__func__, finger, finger_status);

		switch (finger_status) {
		case F12_FINGER_STATUS:
		case F12_GLOVED_FINGER_STATUS:
			input_mt_slot(rmi4_data->input_dev, finger);
			input_mt_report_slot_state(rmi4_data->input_dev,
					MT_TOOL_FINGER, 1);
			rmi4_data->f12_active_slots |= (1UL << finger);

			x = (finger_data->x_msb << 8) | (finger_data->x_lsb);
			y = (finger_data->y_msb << 8) | (finger_data->y_lsb);
#ifdef REPORT_2D_Z
			z = finger_data->z;
#endif
#ifdef REPORT_2D_W
			wx = finger_data->wx;
			wy = finger_data->wy;
#endif

			if (rmi4_data->hw_if->board_data->swap_axes) {
				temp = x;
				x = y;
				y = temp;
#ifdef REPORT_2D_W
				temp = wx;
				wx = wy;
				wy = temp;
#endif
			}

			if (rmi4_data->hw_if->board_data->x_flip)
				x = rmi4_data->sensor_max_x - x;
			if (rmi4_data->hw_if->board_data->y_flip)
				y = rmi4_data->sensor_max_y - y;

			/* Apply One Euro filter to reduce jitter */
			timestamp_ns = ktime_get_ns();
			x = one_euro_filter(&rmi4_data->finger_filter[finger].x,
					    x, timestamp_ns);
			y = one_euro_filter(&rmi4_data->finger_filter[finger].y,
					    y, timestamp_ns);

			dev_dbg(rmi4_data->pdev->dev.parent, "%s: finger=%d x=%d y=%d ma=%d mi=%d\n",
					__func__, finger, x, y, max(wx, wy), min(wx, wy));
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_POSITION_X, x);
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_POSITION_Y, y);
#ifdef REPORT_2D_W
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_TOUCH_MAJOR, max(wx, wy));
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_TOUCH_MINOR, min(wx, wy));
#endif
#ifdef REPORT_2D_Z
			input_report_abs(rmi4_data->input_dev,
					ABS_MT_PRESSURE, z);
#endif

			input_report_key(rmi4_data->input_dev,
					BTN_TOUCH, 1);

			input_sync(rmi4_data->input_dev);

			touch_count++;
			break;
		case F12_PALM_STATUS:
			reset_finger_filter(&rmi4_data->finger_filter[finger]);
			synaptics_rmi4_cancel_touch(rmi4_data, finger);
			touch_count++;
			rmi4_data->ignore_touch = true;
			dev_info(rmi4_data->pdev->dev.parent,
				"Large object detected\n");
			break;
		default:
			/* Finger lifted - reset filter and update the slot */
			reset_finger_filter(&rmi4_data->finger_filter[finger]);
			input_mt_slot(rmi4_data->input_dev, finger);
			input_report_key(rmi4_data->input_dev,
					BTN_TOUCH, 0);
			input_mt_report_slot_state(rmi4_data->input_dev,
					MT_TOOL_FINGER, 0);
			stale_slots &= ~(1UL << finger);
			dev_dbg(rmi4_data->pdev->dev.parent,
				"%s: Finger release f=%d, I=%d,S=%d\n",
				__func__, fingers_to_process, finger, finger_status);
			break;
		}
	}

	/*
	 * Finger records are reported packed from record 0 and
	 * fingers_to_process is capped at the highest present record, so a
	 * slot that was down in a previous interrupt but sits above the
	 * highest present record this time never gets its release from the
	 * loop. Send the missing up here.
	 */
	stale_slots &= ~rmi4_data->f12_active_slots;
	if (stale_slots) {
		do {
			finger = __ffs(stale_slots);
			stale_slots &= ~(1UL << finger);
			reset_finger_filter(&rmi4_data->finger_filter[finger]);
			input_mt_slot(rmi4_data->input_dev, finger);
			input_mt_report_slot_state(rmi4_data->input_dev,
					MT_TOOL_FINGER, 0);
			dev_info(rmi4_data->pdev->dev.parent,
				"%s: release stale slot %d\n", __func__, finger);
		} while (stale_slots);
		input_sync(rmi4_data->input_dev);
	}

	if (touch_count == 0) {
		input_report_key(rmi4_data->input_dev,
				BTN_TOUCH, 0);
		input_report_key(rmi4_data->input_dev,
				BTN_TOOL_FINGER, 0);

		dev_dbg(rmi4_data->pdev->dev.parent, "%s: Touch UP\n", __func__);
		input_sync(rmi4_data->input_dev);
	}


	mutex_unlock(&(rmi4_data->rmi4_report_mutex));

	return touch_count;
}

static int synaptics_rmi4_report_touch(struct synaptics_rmi4_data *rmi4_data,
		struct synaptics_rmi4_fn *fhandler)
{
	int retval = 0;

	dev_dbg(rmi4_data->pdev->dev.parent,
			"%s: Function %02x reporting\n",
			__func__, fhandler->fn_number);

	switch (fhandler->fn_number) {
	case SYNAPTICS_RMI4_F11:
		retval = synaptics_rmi4_f11_abs_report(rmi4_data,
				fhandler);
		if (retval < 0)
			return retval;

		if (retval)
			rmi4_data->fingers_on_2d = true;
		else
			rmi4_data->fingers_on_2d = false;
		break;
	case SYNAPTICS_RMI4_F12:
		retval = synaptics_rmi4_f12_abs_report(rmi4_data,
				fhandler);
		if (retval < 0)
			return retval;

		if (retval)
			rmi4_data->fingers_on_2d = true;
		else
			rmi4_data->fingers_on_2d = false;
		break;
	default:
		break;
	}

	return retval;
}

//int mdss_fb_send_panel_dead(int fb_num);

static int synaptics_rmi4_sensor_report(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	unsigned char data[MAX_INTR_REGISTERS + 1];
	unsigned char *intr = &data[1];
	struct synaptics_rmi4_f01_device_status status;
	struct synaptics_rmi4_fn *fhandler;
	struct synaptics_rmi4_exp_fhandler *exp_fhandler;
	struct synaptics_rmi4_device_info *rmi;
	struct device *dev = rmi4_data->pdev->dev.parent;

	rmi = &(rmi4_data->rmi4_mod_info);

	/*
	 * Get interrupt status information from F01 Data1 register to
	 * determine the source(s) that are flagging the interrupt.
	 */
	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_data_base_addr,
			data,
			rmi4_data->num_of_intr_regs + 1);
	if (retval < 0) {
		dev_err(dev,
				"%s: Failed to read interrupt status\n",
				__func__);
		return retval;
	}

	status.data[0] = data[0];
	if (READ_ONCE(rmi4_data->oem_lpwg_armed)) {
		unsigned char data4[5] = { 0 };
		unsigned char p4_06[SYNAPTICS_SWIPE_BUFFER_EVENT_COUNT *
				SYNAPTICS_SWIPE_BUFFER_EVENT_SIZE] = { 0 };
		unsigned char dummy = 0;
		int r_d4 = -EINVAL;
		int r_p6 = -EINVAL;

		if (rmi4_data->f12_data4_valid)
			r_d4 = synaptics_rmi4_reg_read(rmi4_data,
					rmi4_data->f12_data4_addr,
					data4, sizeof(data4));
		if (r_d4 >= 0 && data4[0] == BB10_LPWG_GESTURE_SWIPE_UP) {
			r_p6 = synaptics_rmi4_reg_read(rmi4_data, 0x0406,
					p4_06, sizeof(p4_06));
			/* Switch back to Page 0 */
			synaptics_rmi4_reg_read(rmi4_data,
					rmi4_data->f01_data_base_addr,
					&dummy, 1);
		}

		mutex_lock(&rmi4_data->rmi4_report_mutex);
		if (!rmi4_data->oem_lpwg_armed) {
			mutex_unlock(&rmi4_data->rmi4_report_mutex);
			return 0;
		}
		if (r_d4 >= 0 && data4[0] == BB10_LPWG_GESTURE_SWIPE_UP) {
			struct bb10_lpwg_f51_traj traj;
			unsigned long now = jiffies;
			bool cooldown_expired = !rmi4_data->gesture_wake_sent ||
					time_after(now,
						rmi4_data->gesture_wake_jiffies +
						msecs_to_jiffies(
							BB10_LPWG_WAKE_COOLDOWN_MS));

			if (r_p6 >= 0)
				synaptics_rmi4_parse_lpwg_f51(rmi4_data,
						p4_06, &traj);
			else
				memset(&traj, 0, sizeof(traj));

			if (cooldown_expired) {
				const struct synaptics_dsx_board_data *bdata =
						rmi4_data->hw_if->board_data;
				const char *reject_reason = NULL;
				int x_min = 0, x_max = 0, y_min = 0;

				/*
				 * Clear any expired previous wake/trajectory
				 * state (e.g. after a Proximity-NEAR pocket
				 * reject) so a subsequent Power-key wake
				 * cannot inherit stale handoff/fast-commit.
				 */
				if (rmi4_data->gesture_wake_sent)
					synaptics_rmi4_reset_lpwg_state_locked(
							rmi4_data);

				if (r_p6 < 0) {
					dev_warn_ratelimited(dev,
							"BB10 OEM LPWG swipe IRQ rejected (reason=f51_read_err ret=%d)\n",
							r_p6);
					mutex_unlock(&rmi4_data->rmi4_report_mutex);
					if (gpio_get_value(bdata->irq_gpio) !=
							bdata->irq_on_state)
						pm_relax(dev);
					return 0;
				}
				if (!synaptics_rmi4_lpwg_wake_traj_allowed(
						rmi4_data, &traj,
						&x_min, &x_max, &y_min,
						&reject_reason)) {
					dev_info_ratelimited(dev,
							"BB10 OEM LPWG swipe IRQ rejected (reason=%s pts=%d start=%d,%d last=%d,%d net_dy=%d dx=%d zone=x[%d..%d] y>=%d)\n",
							reject_reason,
							traj.count,
							traj.start_x,
							traj.start_y,
							traj.last_x,
							traj.last_y,
							traj.net_dy,
							traj.abs_dx,
							x_min, x_max, y_min);
					mutex_unlock(&rmi4_data->rmi4_report_mutex);
					if (gpio_get_value(bdata->irq_gpio) !=
							bdata->irq_on_state)
						pm_relax(dev);
					return 0;
				}

				synaptics_rmi4_reset_lpwg_traj_locked(rmi4_data);
				synaptics_rmi4_apply_lpwg_traj_locked(rmi4_data,
						&traj);
				rmi4_data->gesture_wake_sent = true;
				rmi4_data->gesture_wake_jiffies = now;
				rmi4_data->oem_lpwg_woke_by_gesture = true;
				pm_wakeup_event(dev, 2000);
				input_report_key(rmi4_data->input_dev,
						KEY_BB10_SWIPE_WAKE, 1);
				input_sync(rmi4_data->input_dev);
				input_report_key(rmi4_data->input_dev,
						KEY_BB10_SWIPE_WAKE, 0);
				input_sync(rmi4_data->input_dev);
			} else if (r_p6 >= 0) {
				synaptics_rmi4_apply_lpwg_traj_locked(rmi4_data,
						&traj);
			}
			dev_info(dev,
					"BB10 OEM LPWG swipe IRQ (wake=%d pts=%u x=%d->%d y=%d->%d min_y=%d peak_dy=%d step=%d fast=%d)\n",
					cooldown_expired ? 1 : 0,
					rmi4_data->lpwg_traj_pts,
					rmi4_data->lpwg_traj_start_x,
					rmi4_data->lpwg_traj_last_x,
					rmi4_data->lpwg_traj_start_y,
					rmi4_data->lpwg_traj_last_y,
					rmi4_data->lpwg_traj_min_y,
					rmi4_data->lpwg_traj_peak_dy,
					rmi4_data->lpwg_traj_last_step_dy,
					rmi4_data->oem_lpwg_fast_commit_ready ? 1 : 0);
		} else if (status.unconfigured && !status.flash_prog) {
			dev_warn(dev,
					"BB10 OEM LPWG unexpected unconfigured status=0x%02x intr=0x%02x\n",
					data[0], intr[0]);
		}
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		return 0;
	}

	if (status.unconfigured && !status.flash_prog) {
		dev_info(dev, "%s: Reconfiguring controller\n", __func__);
		retval = synaptics_rmi4_reinit_device(rmi4_data);
		if (retval < 0) {
			dev_err(dev,
					"%s: Failed to reinit device\n",
					__func__);
			return retval;
		}
	}

	/*
	 * Traverse the function handler list and service the source(s)
	 * of the interrupt accordingly.
	 */
	if (!list_empty(&rmi->support_fn_list)) {
		list_for_each_entry(fhandler, &rmi->support_fn_list, link) {
			if (fhandler->num_of_data_sources) {
				if (fhandler->intr_mask &
						intr[fhandler->intr_reg_num]) {
					retval = synaptics_rmi4_report_touch(rmi4_data, fhandler);
					if (retval < 0) {
						dev_err(dev,
						"%s: Failed to report "
						"touch\n", __func__);
						return retval;
					}

					switch (fhandler->fn_number) {
					case SYNAPTICS_RMI4_F01:
						if (status.status_code == STATUS_RESET_OCCURRED) {
							return -EAGAIN;
						} else if (status.status_code != STATUS_NO_ERROR) {
							dev_err(dev,
								"%s: Status error %d\n",
								__func__, status.status_code);
							return -EAGAIN;
						}
						break;
					default:
						break;
					}
				}
			}
		}
	}

	mutex_lock(&rmi4_data->exp_data.mutex);
	if (!list_empty(&rmi4_data->exp_data.list)) {
		list_for_each_entry(exp_fhandler, &rmi4_data->exp_data.list, link) {
			if (!exp_fhandler->insert &&
					!exp_fhandler->remove &&
					(exp_fhandler->exp_fn->attn != NULL))
				retval = exp_fhandler->exp_fn->attn(rmi4_data, intr[0]);
			if (retval)
				break;
		}
	}
	mutex_unlock(&rmi4_data->exp_data.mutex);

	return retval;
}

static void synaptics_rmi4_diable_irq_nosync(
	int irq, struct synaptics_rmi4_data *rmi4_data, bool disable)
{
	if (disable) {
		disable_irq_nosync(irq);
	} else {
		enable_irq(irq);
	}
}

static irqreturn_t synaptics_rmi4_irq(int irq, void *data)
{
	struct synaptics_rmi4_data *rmi4_data = data;

	if (READ_ONCE(rmi4_data->suspend)) {
		if (READ_ONCE(rmi4_data->lp_gesture_active))
			pm_wakeup_event(rmi4_data->pdev->dev.parent, 1000);
		else if (READ_ONCE(rmi4_data->enable_wakeup_gesture))
			pm_wakeup_event(&rmi4_data->pdev->dev,
					WAKEUP_GESTURE_HOLD_MS);
	}

	synaptics_rmi4_diable_irq_nosync(irq, rmi4_data, true);
	queue_work(rmi4_data->workqueue, &rmi4_data->irq_work);

	return IRQ_HANDLED;
}

static void synaptics_rmi4_irq_work(struct work_struct *work)
{
	struct synaptics_rmi4_data *rmi4_data =
			container_of(work, struct synaptics_rmi4_data,
					irq_work);
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;
	int loop;
	int retval;

	if (READ_ONCE(rmi4_data->pm_suspended)) {
		unsigned long rem;

		rem = wait_for_completion_timeout(&rmi4_data->pm_resume_cmpl,
				msecs_to_jiffies(1500));
		if (!rem && READ_ONCE(rmi4_data->pm_suspended)) {
			dev_warn(rmi4_data->pdev->dev.parent,
					"%s: timed out waiting for PM resume\n",
					__func__);
			goto reenable_irq;
		}
	}

	mutex_lock(&rmi4_data->rmi4_irq_mutex);
	if (true != rmi4_data->irq_enabled) {
		/* IRQ is disabled. Must be a race conditon */
		dev_dbg(rmi4_data->pdev->dev.parent,
			"IRQ is disabled. exit.\n");
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		goto exit;
	}
	mutex_unlock(&rmi4_data->rmi4_irq_mutex);

	if (gpio_get_value(bdata->irq_gpio) != bdata->irq_on_state) {
		dev_dbg(rmi4_data->pdev->dev.parent,
				"%s:No interrupt (irq_gpio = %d), abandon\n",
				__func__,
				gpio_get_value(bdata->irq_gpio));
		goto reenable_irq;
	}

	for (loop = 0; loop < 32; loop++) {
		if (!READ_ONCE(rmi4_data->irq_enabled))
			break;
		retval = synaptics_rmi4_sensor_report(rmi4_data);
		if (retval < 0 && retval != -EAGAIN)
			break;
		if (gpio_get_value(bdata->irq_gpio) != bdata->irq_on_state)
			break;
	}

reenable_irq:
	mutex_lock(&rmi4_data->rmi4_irq_mutex);
	if (rmi4_data->irq_enabled)
		synaptics_rmi4_diable_irq_nosync(rmi4_data->irq,
				rmi4_data, false);
	mutex_unlock(&rmi4_data->rmi4_irq_mutex);

exit:
	return;
}

static void synaptics_rmi4_lp_handoff_work(struct work_struct *work)
{
	struct synaptics_rmi4_data *rmi4_data =
			container_of(to_delayed_work(work),
					struct synaptics_rmi4_data,
					lp_handoff_work);
	struct synaptics_rmi4_fn *fhandler;
	bool irq_masked = false;
	bool had_finger = false;
	bool fast_commit = false;
	bool emit_fast_commit = false;

	if (!rmi4_data->input_dev)
		return;

	mutex_lock(&rmi4_data->input_dev->mutex);

	if (READ_ONCE(rmi4_data->suspend) ||
			!READ_ONCE(rmi4_data->lp_handoff_hold)) {
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return;
	}

	if (synaptics_rmi4_wait_pm_resume(rmi4_data, 1500) < 0) {
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return;
	}

	mutex_lock(&rmi4_data->rmi4_irq_mutex);
	if (rmi4_data->irq_enabled) {
		disable_irq(rmi4_data->irq);
		irq_masked = true;
	}
	mutex_unlock(&rmi4_data->rmi4_irq_mutex);

	if (irq_masked)
		flush_work(&rmi4_data->irq_work);

	mutex_lock(&rmi4_data->rmi4_report_mutex);
	if (rmi4_data->suspend || !rmi4_data->lp_handoff_hold) {
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		goto out_unmask;
	}
	had_finger = rmi4_data->lp_handoff_had_finger;
	fast_commit = rmi4_data->lp_handoff_fast_commit;
	WRITE_ONCE(rmi4_data->lp_handoff_hold, false);
	rmi4_data->lp_handoff_had_finger = false;
	rmi4_data->lp_handoff_fast_commit = false;
	synaptics_rmi4_reset_lpwg_traj_locked(rmi4_data);
	rmi4_data->fingers_on_2d = false;
	mutex_unlock(&rmi4_data->rmi4_report_mutex);

	synaptics_rmi4_sensor_report(rmi4_data);
	if (!rmi4_data->fingers_on_2d && had_finger &&
			!list_empty(&rmi4_data->rmi4_mod_info.support_fn_list)) {
		list_for_each_entry(fhandler,
				&rmi4_data->rmi4_mod_info.support_fn_list,
				link) {
			if (fhandler->fn_number == SYNAPTICS_RMI4_F12 ||
					fhandler->fn_number == SYNAPTICS_RMI4_F11)
				synaptics_rmi4_report_touch(rmi4_data,
						fhandler);
		}
	}

	if (!rmi4_data->fingers_on_2d && fast_commit) {
		mutex_lock(&rmi4_data->rmi4_report_mutex);
		if (!rmi4_data->suspend) {
			input_report_key(rmi4_data->input_dev,
					KEY_BB10_SWIPE_COMMIT, 1);
			input_sync(rmi4_data->input_dev);
			input_report_key(rmi4_data->input_dev,
					KEY_BB10_SWIPE_COMMIT, 0);
			input_sync(rmi4_data->input_dev);
			emit_fast_commit = true;
		}
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
	}

	if (irq_masked) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_enabled)
			enable_irq(rmi4_data->irq);
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		irq_masked = false;
	}

	synaptics_rmi4_drain_attn(rmi4_data);

	dev_info(rmi4_data->pdev->dev.parent,
			"BB10 live swipe handoff emitted (fingers_on_2d=%d fast_commit=%d)\n",
			rmi4_data->fingers_on_2d ? 1 : 0,
			emit_fast_commit ? 1 : 0);

out_unmask:
	if (irq_masked) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_enabled)
			enable_irq(rmi4_data->irq);
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
	}
	mutex_unlock(&rmi4_data->input_dev->mutex);
}

static int synaptics_rmi4_int_enable(struct synaptics_rmi4_data *rmi4_data,
		bool enable)
{
	int retval = 0;
	unsigned char ii;
	unsigned char zero = 0x00;
	unsigned char *intr_mask;
	unsigned short intr_addr;

	intr_mask = rmi4_data->intr_mask;

	for (ii = 0; ii < rmi4_data->num_of_intr_regs; ii++) {
		if (intr_mask[ii] != 0x00) {
			intr_addr = rmi4_data->f01_ctrl_base_addr + 1 + ii;
			if (enable) {
				retval = synaptics_rmi4_reg_write(rmi4_data,
						intr_addr,
						&(intr_mask[ii]),
						sizeof(intr_mask[ii]));
				if (retval < 0) {
					dev_err(rmi4_data->pdev->dev.parent,
						"%s: Failed to write interrupt mask\n",
						__func__);
					return retval;
				}
			} else {
				retval = synaptics_rmi4_reg_write(rmi4_data,
						intr_addr,
						&zero,
						sizeof(zero));
				if (retval < 0) {
					dev_err(rmi4_data->pdev->dev.parent,
						"%s: Failed to zero interrupt mask\n",
						__func__);
					return retval;
				}
			}
		}
	}

	if (retval > 0)
		retval = 0;
	return retval;
}

static int synaptics_rmi4_irq_enable_ext(struct synaptics_rmi4_data *rmi4_data,
		bool enable, bool attn_only, bool reset_locked)
{
	int retval = 0;
	bool need_reinit = false;

	if (attn_only) {
		retval = synaptics_rmi4_int_enable(rmi4_data, enable);
		return retval;
	}

	mutex_lock(&rmi4_data->rmi4_irq_mutex);
	if (enable) {
		unsigned char intr_data[MAX_INTR_REGISTERS + 1];
		struct synaptics_rmi4_f01_device_status status;
		unsigned short read_len;
		int reg_ret;

		if (rmi4_data->irq_enabled) {
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			return retval;
		}

		retval = synaptics_rmi4_int_enable(rmi4_data, false);
		if (retval < 0) {
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			return retval;
		}

		/*
		 * Clear latched F01 status / interrupt registers directly via
		 * I2C (rmi4_io_ctrl_mutex only) before request_irq() so
		 * rmi4_irq_mutex never nests rmi4_reset_mutex. Defer any
		 * unconfigured controller reinit until after rmi4_irq_mutex
		 * is released.
		 */
		read_len = min_t(unsigned short,
				rmi4_data->num_of_intr_regs,
				MAX_INTR_REGISTERS) + 1;
		reg_ret = synaptics_rmi4_reg_read(rmi4_data,
				rmi4_data->f01_data_base_addr,
				intr_data,
				read_len);
		if (reg_ret < 0) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to read interrupt status (%d)\n",
					__func__, reg_ret);
		} else {
			status.data[0] = intr_data[0];
			need_reinit = (status.unconfigured &&
					!status.flash_prog &&
					!READ_ONCE(rmi4_data->oem_lpwg_armed));
		}

		retval = request_irq(rmi4_data->irq,
				synaptics_rmi4_irq, IRQF_TRIGGER_FALLING,
				PLATFORM_DRIVER_NAME, rmi4_data);
		if (retval < 0) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to create irq thread(%d)\n",
					__func__, retval);
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			return retval;
		}

		retval = synaptics_rmi4_int_enable(rmi4_data, true);
		if (retval < 0) {
			free_irq(rmi4_data->irq, rmi4_data);
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			return retval;
		}

		rmi4_data->irq_enabled = true;
	} else {
		if (rmi4_data->irq_enabled) {
			if (rmi4_data->irq_wake_enabled) {
				disable_irq_wake(rmi4_data->irq);
				rmi4_data->irq_wake_enabled = false;
			}
			disable_irq(rmi4_data->irq);
			free_irq(rmi4_data->irq, rmi4_data);
			rmi4_data->irq_enabled = false;
		}
	}
	mutex_unlock(&rmi4_data->rmi4_irq_mutex);

	if (need_reinit) {
		int reinit_ret;

		dev_info(rmi4_data->pdev->dev.parent,
				"%s: Reconfiguring controller\n", __func__);
		if (reset_locked)
			reinit_ret = synaptics_rmi4_reinit_device_locked(
					rmi4_data);
		else
			reinit_ret = synaptics_rmi4_reinit_device(rmi4_data);
		if (reinit_ret < 0) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to reinit device (%d)\n",
					__func__, reinit_ret);
		}
	}

	return retval;
}

static int synaptics_rmi4_irq_enable(struct synaptics_rmi4_data *rmi4_data,
		bool enable, bool attn_only)
{
	return synaptics_rmi4_irq_enable_ext(rmi4_data, enable, attn_only,
			false);
}

static void synaptics_rmi4_set_intr_mask(struct synaptics_rmi4_fn *fhandler,
		struct synaptics_rmi4_fn_desc *fd,
		unsigned int intr_count)
{
	unsigned char ii;
	unsigned char intr_offset;

	fhandler->intr_reg_num = (intr_count + 7) / 8;
	if (fhandler->intr_reg_num != 0)
		fhandler->intr_reg_num -= 1;

	/* Set an enable bit for each data source */
	intr_offset = intr_count % 8;
	fhandler->intr_mask = 0;
	for (ii = intr_offset;
			ii < ((fd->intr_src_count & MASK_3BIT) +
			intr_offset);
			ii++)
		fhandler->intr_mask |= 1 << ii;

	return;
}

static int synaptics_rmi4_f01_init(struct synaptics_rmi4_data *rmi4_data,
		struct synaptics_rmi4_fn *fhandler,
		struct synaptics_rmi4_fn_desc *fd,
		unsigned int intr_count)
{
	fhandler->fn_number = fd->fn_number;
	fhandler->num_of_data_sources = fd->intr_src_count;
	fhandler->data = NULL;
	fhandler->extra = NULL;

	synaptics_rmi4_set_intr_mask(fhandler, fd, intr_count);

	rmi4_data->f01_query_base_addr = fd->query_base_addr;
	rmi4_data->f01_ctrl_base_addr = fd->ctrl_base_addr;
	rmi4_data->f01_data_base_addr = fd->data_base_addr;
	rmi4_data->f01_cmd_base_addr = fd->cmd_base_addr;

	return 0;
}

static int synaptics_rmi4_f11_init(struct synaptics_rmi4_data *rmi4_data,
		struct synaptics_rmi4_fn *fhandler,
		struct synaptics_rmi4_fn_desc *fd,
		unsigned int intr_count)
{
	int retval;
	unsigned char offset;
	unsigned char fingers_supported;
	struct synaptics_rmi4_f11_extra_data *extra_data;
	struct synaptics_rmi4_f11_query_0_5 query_0_5;
	struct synaptics_rmi4_f11_query_7_8 query_7_8;
	struct synaptics_rmi4_f11_query_9 query_9;
	struct synaptics_rmi4_f11_query_12 query_12;
	struct synaptics_rmi4_f11_query_27 query_27;
	struct synaptics_rmi4_f11_ctrl_6_9 control_6_9;

	fhandler->fn_number = fd->fn_number;
	fhandler->num_of_data_sources = fd->intr_src_count;
	fhandler->extra = kmalloc(sizeof(*extra_data), GFP_KERNEL);
	if (!fhandler->extra) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Fail to alloc extra data\n",
				__func__);
		return -ENOMEM;
	}
	extra_data = (struct synaptics_rmi4_f11_extra_data *)fhandler->extra;

	retval = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.query_base,
			query_0_5.data,
			sizeof(query_0_5.data));
	if (retval < 0)
		return retval;

	/* Maximum number of fingers supported */
	if (query_0_5.num_of_fingers <= 4)
		fhandler->num_of_data_points = query_0_5.num_of_fingers + 1;
	else if (query_0_5.num_of_fingers == 5)
		fhandler->num_of_data_points = 10;

	rmi4_data->num_of_fingers = fhandler->num_of_data_points;

	retval = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.ctrl_base + 6,
			control_6_9.data,
			sizeof(control_6_9.data));
	if (retval < 0)
		return retval;

	/* Maximum x and y */
	rmi4_data->sensor_max_x = control_6_9.sensor_max_x_pos_7_0 |
			(control_6_9.sensor_max_x_pos_11_8 << 8);
	rmi4_data->sensor_max_y = control_6_9.sensor_max_y_pos_7_0 |
			(control_6_9.sensor_max_y_pos_11_8 << 8);
	dev_dbg(rmi4_data->pdev->dev.parent,
			"%s: Function %02x max x = %d max y = %d\n",
			__func__, fhandler->fn_number,
			rmi4_data->sensor_max_x,
			rmi4_data->sensor_max_y);

	rmi4_data->max_touch_width = MAX_F11_TOUCH_WIDTH;

	synaptics_rmi4_set_intr_mask(fhandler, fd, intr_count);

	fhandler->data = NULL;

	offset = sizeof(query_0_5.data);

	/* query 6 */
	if (query_0_5.has_rel)
		offset += 1;

	/* queries 7 8 */
	if (query_0_5.has_gestures) {
		retval = synaptics_rmi4_reg_read(rmi4_data,
				fhandler->full_addr.query_base + offset,
				query_7_8.data,
				sizeof(query_7_8.data));
		if (retval < 0)
			return retval;

		offset += sizeof(query_7_8.data);
	}

	/* query 9 */
	if (query_0_5.has_query_9) {
		retval = synaptics_rmi4_reg_read(rmi4_data,
				fhandler->full_addr.query_base + offset,
				query_9.data,
				sizeof(query_9.data));
		if (retval < 0)
			return retval;

		offset += sizeof(query_9.data);
	}

	/* query 10 */
	if (query_0_5.has_gestures && query_7_8.has_touch_shapes)
		offset += 1;

	/* query 11 */
	if (query_0_5.has_query_11)
		offset += 1;

	/* query 12 */
	if (query_0_5.has_query_12) {
		retval = synaptics_rmi4_reg_read(rmi4_data,
				fhandler->full_addr.query_base + offset,
				query_12.data,
				sizeof(query_12.data));
		if (retval < 0)
			return retval;

		offset += sizeof(query_12.data);
	}

	/* query 13 */
	if (query_0_5.has_jitter_filter)
		offset += 1;

	/* query 14 */
	if (query_0_5.has_query_12 && query_12.has_general_information_2)
		offset += 1;

	/* queries 15 16 17 18 19 20 21 22 23 24 25 26*/
	if (query_0_5.has_query_12 && query_12.has_physical_properties)
		offset += 12;

	/* query 27 */
	if (query_0_5.has_query_27) {
		retval = synaptics_rmi4_reg_read(rmi4_data,
				fhandler->full_addr.query_base + offset,
				query_27.data,
				sizeof(query_27.data));
		if (retval < 0)
			return retval;

		rmi4_data->f11_wakeup_gesture = query_27.has_wakeup_gesture;
	}

	if (!rmi4_data->f11_wakeup_gesture)
		return retval;

	/* data 0 */
	fingers_supported = fhandler->num_of_data_points;
	offset = (fingers_supported + 3) / 4;

	/* data 1 2 3 4 5 */
	offset += 5 * fingers_supported;

	/* data 6 7 */
	if (query_0_5.has_rel)
		offset += 2 * fingers_supported;

	/* data 8 */
	if (query_0_5.has_gestures && query_7_8.data[0])
		offset += 1;

	/* data 9 */
	if (query_0_5.has_gestures && (query_7_8.data[0] || query_7_8.data[1]))
		offset += 1;

	/* data 10 */
	if (query_0_5.has_gestures &&
			(query_7_8.has_pinch || query_7_8.has_flick))
		offset += 1;

	/* data 11 12 */
	if (query_0_5.has_gestures &&
			(query_7_8.has_flick || query_7_8.has_rotate))
		offset += 2;

	/* data 13 */
	if (query_0_5.has_gestures && query_7_8.has_touch_shapes)
		offset += (fingers_supported + 3) / 4;

	/* data 14 15 */
	if (query_0_5.has_gestures &&
			(query_7_8.has_scroll_zones ||
			query_7_8.has_multi_finger_scroll ||
			query_7_8.has_chiral_scroll))
		offset += 2;

	/* data 16 17 */
	if (query_0_5.has_gestures &&
			(query_7_8.has_scroll_zones &&
			query_7_8.individual_scroll_zones))
		offset += 2;

	/* data 18 19 20 21 22 23 24 25 26 27 */
	if (query_0_5.has_query_9 && query_9.has_contact_geometry)
		offset += 10 * fingers_supported;

	/* data 28 */
	if (query_0_5.has_bending_correction ||
			query_0_5.has_large_object_suppression)
		offset += 1;

	/* data 29 30 31 */
	if (query_0_5.has_query_9 && query_9.has_pen_hover_discrimination)
		offset += 3;

	/* data 32 */
	if (query_0_5.has_query_12 &&
			query_12.has_small_object_detection_tuning)
		offset += 1;

	/* data 33 34 */
	if (query_0_5.has_query_27 && query_27.f11_query27_b0)
		offset += 2;

	/* data 35 */
	if (query_0_5.has_query_12 && query_12.has_8bit_w)
		offset += fingers_supported;

	/* data 36 */
	if (query_0_5.has_bending_correction)
		offset += 1;

	/* data 37 */
	if (query_0_5.has_query_27 && query_27.has_data_37)
		offset += 1;

	/* data 38 */
	if (query_0_5.has_query_27 && query_27.has_wakeup_gesture)
		extra_data->data38_offset = offset;

	return retval;
}

static int synaptics_rmi4_f12_restore_ctrl18(
		struct synaptics_rmi4_data *rmi4_data)
{
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if ? rmi4_data->hw_if->board_data : NULL;
	int retval;

	if (!bdata || bdata->touchpad || !rmi4_data->oem_tddi_lpwg ||
			!rmi4_data->f12_ctrl18_valid ||
			!rmi4_data->f12_orig_ctrl18_valid ||
			!rmi4_data->f12_ctrl18_modified ||
			!rmi4_data->f12_ctrl18_size)
		return 0;

	dev_dbg(rmi4_data->pdev->dev.parent,
			"%s: Restoring F12_CTRL_18 (0x%04x, len=%u)\n",
			__func__, rmi4_data->f12_ctrl18_addr,
			rmi4_data->f12_ctrl18_size);
	retval = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->f12_ctrl18_addr,
			rmi4_data->orig_ctrl18,
			rmi4_data->f12_ctrl18_size);
	if (retval < 0)
		return retval;

	rmi4_data->f12_ctrl18_modified = false;
	return 0;
}

static void synaptics_rmi4_f12_probe_ctrl18(
		struct synaptics_rmi4_data *rmi4_data,
		const struct synaptics_rmi4_fn *fhandler,
		const struct synaptics_rmi4_f12_query_5 *query_5,
		unsigned char size_of_query_5)
{
	static const unsigned char passport_nvm_roi_sig[BB10_F12_CTRL18_ROI_SIG_LEN] = {
		0x1f, 0x01,	/* Xmin = 287 */
		0xda, 0x02,	/* Ymin = 730 */
		0x82, 0x04,	/* Xmax = 1154 */
		0xa0, 0x05,	/* Ymax = 1440 */
		0x05,		/* dist = 5 */
		0x02,		/* spd = 2 */
	};
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if ? rmi4_data->hw_if->board_data : NULL;
	struct device *dev = rmi4_data->pdev->dev.parent;
	unsigned char *q6_buf = NULL;
	unsigned int q6_len;
	unsigned int off = 0;
	unsigned int reg;
	unsigned int max_reg;
	unsigned int ctrl8_size = 0;
	unsigned int ctrl18_size = 0;
	unsigned int ctrl20_size = 0;
	unsigned int match_count = 0;
	unsigned int match_off = 0;
	unsigned int i;
	int ret;

	if (!bdata || bdata->touchpad || !rmi4_data->oem_tddi_lpwg ||
			bdata->swap_axes || bdata->x_flip || bdata->y_flip)
		return;

	if (size_of_query_5 < 4 || !query_5->ctrl18_is_present ||
			!query_5->size_of_query6)
		return;

	q6_len = query_5->size_of_query6;
	q6_buf = kmalloc(q6_len, GFP_KERNEL);
	if (!q6_buf)
		return;

	ret = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.query_base + 6,
			q6_buf, q6_len);
	if (ret < 0) {
		dev_warn(dev, "%s: Failed to read F12_QUERY6 (%d)\n",
				__func__, ret);
		goto out_free;
	}

	max_reg = (size_of_query_5 - 1) * 8;
	for (reg = 0; reg < max_reg && reg <= 20; reg++) {
		unsigned int reg_size;
		unsigned char sub_byte;

		if (!(query_5->data[1 + (reg / 8)] & (1U << (reg % 8))))
			continue;

		if (off >= q6_len) {
			dev_warn(dev, "BB10 OEM LPWG: F12_QUERY6 truncated at reg %u (off=%u len=%u)\n",
					reg, off, q6_len);
			goto out_free;
		}
		reg_size = q6_buf[off++];
		if (reg_size == 0) {
			if (off + 2 > q6_len) {
				dev_warn(dev, "BB10 OEM LPWG: F12_QUERY6 truncated 16-bit size at reg %u\n",
						reg);
				goto out_free;
			}
			reg_size = (unsigned int)q6_buf[off] |
					((unsigned int)q6_buf[off + 1] << 8);
			off += 2;
		}
		if (reg_size == 0) {
			if (off + 4 > q6_len) {
				dev_warn(dev, "BB10 OEM LPWG: F12_QUERY6 truncated 32-bit size at reg %u\n",
						reg);
				goto out_free;
			}
			reg_size = (unsigned int)q6_buf[off] |
					((unsigned int)q6_buf[off + 1] << 8) |
					((unsigned int)q6_buf[off + 2] << 16) |
					((unsigned int)q6_buf[off + 3] << 24);
			off += 4;
		}

		do {
			if (off >= q6_len) {
				dev_warn(dev, "BB10 OEM LPWG: F12_QUERY6 truncated subpacket at reg %u\n",
						reg);
				goto out_free;
			}
			sub_byte = q6_buf[off++];
		} while (sub_byte & 0x80);

		if (reg == 8)
			ctrl8_size = reg_size;
		else if (reg == 18)
			ctrl18_size = reg_size;
		else if (reg == 20)
			ctrl20_size = reg_size;
	}

	if (ctrl8_size < sizeof(struct synaptics_rmi4_f12_ctrl_8) ||
			ctrl8_size > 24 ||
			(query_5->ctrl20_is_present &&
			 (ctrl20_size < 3 || ctrl20_size > 8)) ||
			ctrl18_size < BB10_F12_CTRL18_ROI_SIG_LEN ||
			ctrl18_size > SYNAPTICS_F12_CTRL18_MAX_LEN) {
		dev_info(dev,
				"BB10 OEM LPWG: F12_QUERY6 sizes unexpected (c8=%u c18=%u c20=%u), skipping HW CTRL18 ROI\n",
				ctrl8_size, ctrl18_size, ctrl20_size);
		goto out_free;
	}

	ret = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f12_ctrl18_addr,
			rmi4_data->orig_ctrl18,
			ctrl18_size);
	if (ret < 0) {
		dev_warn(dev, "%s: Failed to read F12_CTRL18 (%d)\n",
				__func__, ret);
		goto out_free;
	}

	for (i = 0; i <= ctrl18_size - BB10_F12_CTRL18_ROI_SIG_LEN; i++) {
		if (!memcmp(&rmi4_data->orig_ctrl18[i], passport_nvm_roi_sig,
				BB10_F12_CTRL18_ROI_SIG_LEN)) {
			match_count++;
			match_off = i;
		}
	}

	if (match_count != 1) {
		dev_info(dev,
				"BB10 OEM LPWG: F12_CTRL18 OEM ROI signature not matched (size=%u matches=%u), using kernel F51 gate only\n",
				ctrl18_size, match_count);
		goto out_free;
	}

	rmi4_data->f12_ctrl18_size = (unsigned char)ctrl18_size;
	rmi4_data->f12_ctrl18_roi_offset = (unsigned char)match_off;
	rmi4_data->f12_orig_ctrl18_valid = true;
	rmi4_data->f12_ctrl18_modified = false;
	dev_info(dev,
			"BB10 OEM LPWG: F12_CTRL18 verified (addr=0x%04x size=%u roi_off=%u)\n",
			rmi4_data->f12_ctrl18_addr,
			rmi4_data->f12_ctrl18_size,
			rmi4_data->f12_ctrl18_roi_offset);

out_free:
	kfree(q6_buf);
}

static int synaptics_rmi4_f12_restore_ctrl20(
		struct synaptics_rmi4_data *rmi4_data)
{
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if ? rmi4_data->hw_if->board_data : NULL;
	unsigned char ctrl20_data[3] = { 0x01, 0x01, 0x00 };
	int retval;

	if (!bdata || bdata->touchpad || !rmi4_data->f12_ctrl20_valid)
		return 0;

	dev_dbg(rmi4_data->pdev->dev.parent,
			"%s: Restoring F12_CTRL_20 (0x%04x)\n",
			__func__, rmi4_data->f12_ctrl20_addr);
	retval = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->f12_ctrl20_addr,
			ctrl20_data,
			sizeof(ctrl20_data));
	if (retval < 0)
		return retval;

	return 0;
}

static int synaptics_rmi4_f12_set_enables(struct synaptics_rmi4_data *rmi4_data,
		unsigned short ctrl28)
{
	int retval;

	if (ctrl28)
		rmi4_data->ctrl_28_address = ctrl28;

	retval = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->ctrl_28_address,
			&rmi4_data->report_enable,
			sizeof(rmi4_data->report_enable));
	if (retval < 0)
		return retval;

	return retval;
}

static int synaptics_rmi4_f12_init(struct synaptics_rmi4_data *rmi4_data,
		struct synaptics_rmi4_fn *fhandler,
		struct synaptics_rmi4_fn_desc *fd,
		unsigned int intr_count)
{
	int retval;
	unsigned char size_of_2d_data;
	unsigned char size_of_query8;
	unsigned char ctrl_8_offset;
	unsigned char ctrl_11_offset;
	unsigned char ctrl_18_offset;
	unsigned char ctrl_20_offset;
	unsigned char ctrl_23_offset;
	unsigned char ctrl_27_offset;
	unsigned char ctrl_28_offset;
	unsigned char ctrl_36_offset = 0;
	unsigned char num_of_fingers;
	struct synaptics_rmi4_f12_extra_data *extra_data;
	unsigned char size_of_query_5;
	struct synaptics_rmi4_f12_query_5 query_5 = { { {0} } };
	struct synaptics_rmi4_f12_query_8 query_8 = { { {0} } };
	struct synaptics_rmi4_f12_ctrl_8 ctrl_8;
	struct synaptics_rmi4_f12_ctrl_23 ctrl_23;
	uint16_t pitch_of_rx_q4_12, pitch_of_tx_q4_12;

	unsigned char ctrl_20_data[3] = {1, 1, 0};

	fhandler->fn_number = fd->fn_number;
	fhandler->num_of_data_sources = fd->intr_src_count;
	fhandler->extra = kmalloc(sizeof(*extra_data), GFP_KERNEL);
	if (!fhandler->extra) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Fail to alloc extra data\n",
				__func__);
		return -ENOMEM;
	}
	extra_data = (struct synaptics_rmi4_f12_extra_data *)fhandler->extra;
	size_of_2d_data = sizeof(struct synaptics_rmi4_f12_finger_data);

	retval = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.query_base + 4,
			&size_of_query_5,
			sizeof(size_of_query_5));
	if (retval < 0)
		return retval;

	if (size_of_query_5 > sizeof(query_5.data))
		size_of_query_5 = sizeof(query_5.data);

	retval = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.query_base + 5,
			query_5.data,
			size_of_query_5);
	if (retval < 0)
		return retval;

	ctrl_8_offset = query_5.ctrl0_is_present +
			query_5.ctrl1_is_present +
			query_5.ctrl2_is_present +
			query_5.ctrl3_is_present +
			query_5.ctrl4_is_present +
			query_5.ctrl5_is_present +
			query_5.ctrl6_is_present +
			query_5.ctrl7_is_present;

	ctrl_11_offset = ctrl_8_offset +
			query_5.ctrl8_is_present +
			query_5.ctrl9_is_present +
			query_5.ctrl10_is_present;

	ctrl_18_offset = ctrl_11_offset +
			query_5.ctrl11_is_present +
			query_5.ctrl12_is_present +
			query_5.ctrl13_is_present +
			query_5.ctrl14_is_present +
			query_5.ctrl15_is_present +
			query_5.ctrl16_is_present +
			query_5.ctrl17_is_present;

	ctrl_20_offset = ctrl_18_offset +
			query_5.ctrl18_is_present +
			query_5.ctrl19_is_present;

	ctrl_23_offset = ctrl_20_offset +
			query_5.ctrl20_is_present +
			query_5.ctrl21_is_present +
			query_5.ctrl22_is_present;

	ctrl_27_offset = ctrl_23_offset +
			query_5.ctrl23_is_present +
			query_5.ctrl24_is_present +
			query_5.ctrl25_is_present +
			query_5.ctrl26_is_present;

	ctrl_28_offset = ctrl_23_offset +
			query_5.ctrl23_is_present +
			query_5.ctrl24_is_present +
			query_5.ctrl25_is_present +
			query_5.ctrl26_is_present +
			query_5.ctrl27_is_present;

	if ((size_of_query_5 > 5) && query_5.ctrl36_is_present) {
		ctrl_36_offset = ctrl_28_offset +
				query_5.ctrl28_is_present +
				query_5.ctrl29_is_present +
				query_5.ctrl30_is_present +
				query_5.ctrl31_is_present +
				query_5.ctrl32_is_present +
				query_5.ctrl33_is_present +
				query_5.ctrl34_is_present +
				query_5.ctrl35_is_present;
	}
	extra_data->ctrl36_offset = ctrl_36_offset;

	retval = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.ctrl_base + ctrl_23_offset,
			ctrl_23.data,
			sizeof(ctrl_23.data));
	if (retval < 0)
		return retval;

	/* Maximum number of fingers supported */
	fhandler->num_of_data_points = min_t(unsigned char,
			ctrl_23.max_reported_objects,
			F12_FINGERS_TO_SUPPORT); //10

	num_of_fingers = fhandler->num_of_data_points;
	rmi4_data->num_of_fingers = num_of_fingers;

	retval = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.query_base + 7,
			&size_of_query8,
			sizeof(size_of_query8));
	if (retval < 0)
		return retval;

	if (size_of_query8 > sizeof(query_8.data))
		size_of_query8 = sizeof(query_8.data);

	retval = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.query_base + 8,
			query_8.data,
			size_of_query8);
	if (retval < 0)
		return retval;

	/* Determine the presence of the Data0 register */
	extra_data->data1_offset = query_8.data0_is_present;

	if ((size_of_query8 >= 3) && (query_8.data13_is_present)) {
		extra_data->data13_offset = query_8.data0_is_present +
				query_8.data1_is_present +
				query_8.data2_is_present +
				query_8.data3_is_present +
				query_8.data4_is_present +
				query_8.data5_is_present +
				query_8.data6_is_present +
				query_8.data7_is_present +
				query_8.data8_is_present +
				query_8.data9_is_present +
				query_8.data10_is_present +
				query_8.data11_is_present +
				query_8.data12_is_present;
	}

	if ((size_of_query8 >= 3) && (query_8.data15_is_present)) {
		extra_data->data15_offset = query_8.data0_is_present +
				query_8.data1_is_present +
				query_8.data2_is_present +
				query_8.data3_is_present +
				query_8.data4_is_present +
				query_8.data5_is_present +
				query_8.data6_is_present +
				query_8.data7_is_present +
				query_8.data8_is_present +
				query_8.data9_is_present +
				query_8.data10_is_present +
				query_8.data11_is_present +
				query_8.data12_is_present +
				query_8.data13_is_present +
				query_8.data14_is_present;
		extra_data->data15_size = (num_of_fingers + 7) / 8;
	} else {
		extra_data->data15_size = 0;
	}

	rmi4_data->report_enable = RPT_DEFAULT;
#ifdef REPORT_2D_Z
	rmi4_data->report_enable |= RPT_Z;
#endif
#ifdef REPORT_2D_W
	rmi4_data->report_enable |= (RPT_WX | RPT_WY);
#endif

	if (query_5.ctrl20_is_present) {
		dev_dbg(rmi4_data->pdev->dev.parent,
			"%s: Writing to F12_CTRL_20\n",
			__func__);
		retval = synaptics_rmi4_reg_write(rmi4_data,
				fhandler->full_addr.ctrl_base + ctrl_20_offset,
				ctrl_20_data,
				sizeof(ctrl_20_data));
		if (retval < 0)
			return retval;

		rmi4_data->f12_ctrl20_addr =
				fhandler->full_addr.ctrl_base + ctrl_20_offset;
		rmi4_data->f12_ctrl20_valid = true;
	}

	retval = synaptics_rmi4_f12_set_enables(rmi4_data,
			fhandler->full_addr.ctrl_base + ctrl_28_offset);
	if (retval < 0)
		return retval;

	retval = synaptics_rmi4_reg_read(rmi4_data,
			fhandler->full_addr.ctrl_base + ctrl_8_offset,
			ctrl_8.data,
			sizeof(ctrl_8.data));

	extra_data->ctrl8_offset = ctrl_8_offset;

	if (retval < 0)
		return retval;

	/* Maximum x and y */
	rmi4_data->sensor_max_x =
			((unsigned short)ctrl_8.max_x_coord_lsb << 0) |
			((unsigned short)ctrl_8.max_x_coord_msb << 8);
	rmi4_data->sensor_max_y =
			((unsigned short)ctrl_8.max_y_coord_lsb << 0) |
			((unsigned short)ctrl_8.max_y_coord_msb << 8);
	dev_dbg(rmi4_data->pdev->dev.parent,
			"%s: Function %02x max x = %d max y = %d\n",
			__func__, fhandler->fn_number,
			rmi4_data->sensor_max_x,
			rmi4_data->sensor_max_y);

	/* pitch x and y  - in Q4.12 fixed-point format */
	pitch_of_rx_q4_12 = (((unsigned short)ctrl_8.rx_pitch_lsb << 0) |
				  ((unsigned short)ctrl_8.rx_pitch_msb << 8));
	pitch_of_tx_q4_12 = (((unsigned short)ctrl_8.tx_pitch_lsb << 0) |
				  ((unsigned short)ctrl_8.tx_pitch_msb << 8));

	rmi4_data->num_of_rx = ctrl_8.num_of_rx;
	rmi4_data->num_of_tx = ctrl_8.num_of_tx;

	/* pitch x and y  - decode Q4.12 fixed-point format */
	rmi4_data->max_touch_width = max((rmi4_data->num_of_rx * pitch_of_rx_q4_12)/4096,
					 (rmi4_data->num_of_tx * pitch_of_tx_q4_12)/4096);

	if (query_5.ctrl18_is_present) {
		rmi4_data->f12_ctrl18_addr =
				fhandler->full_addr.ctrl_base + ctrl_18_offset;
		rmi4_data->f12_ctrl18_valid = true;
		synaptics_rmi4_f12_probe_ctrl18(rmi4_data, fhandler,
				&query_5, size_of_query_5);
	}

	rmi4_data->f12_wakeup_gesture = query_5.ctrl27_is_present;
	if (rmi4_data->f12_wakeup_gesture) {
		extra_data->ctrl20_offset = ctrl_20_offset;
		extra_data->ctrl27_offset = ctrl_27_offset;
		extra_data->data4_offset = query_8.data0_is_present +
				query_8.data1_is_present +
				query_8.data2_is_present +
				query_8.data3_is_present;
		rmi4_data->f12_ctrl27_addr =
				fhandler->full_addr.ctrl_base + ctrl_27_offset;
		rmi4_data->f12_ctrl27_valid = true;
		if (synaptics_rmi4_reg_read(rmi4_data,
				rmi4_data->f12_ctrl27_addr,
				&rmi4_data->orig_ctrl27,
				sizeof(rmi4_data->orig_ctrl27)) >= 0)
			rmi4_data->f12_orig_ctrl27_valid = true;
		if (query_8.data4_is_present) {
			rmi4_data->f12_data4_addr =
					fhandler->full_addr.data_base +
					extra_data->data4_offset;
			rmi4_data->f12_data4_valid = true;
		}
	}

	if (!rmi4_data->hw_if->board_data->touchpad) {
		dev_dbg(rmi4_data->pdev->dev.parent,
				"%s: F12 max=%dx%d c18=0x%04x(v=%d) c20=0x%04x(v=%d) c27=0x%04x(v=%d) d4=0x%04x(v=%d)\n",
				__func__,
				rmi4_data->sensor_max_x, rmi4_data->sensor_max_y,
				rmi4_data->f12_ctrl18_addr,
				rmi4_data->f12_ctrl18_valid ? 1 : 0,
				rmi4_data->f12_ctrl20_addr,
				rmi4_data->f12_ctrl20_valid ? 1 : 0,
				rmi4_data->f12_ctrl27_addr,
				rmi4_data->f12_ctrl27_valid ? 1 : 0,
				rmi4_data->f12_data4_addr,
				rmi4_data->f12_data4_valid ? 1 : 0);
	}

	synaptics_rmi4_set_intr_mask(fhandler, fd, intr_count);

	/* Allocate memory for finger data storage space */
	fhandler->data_size = num_of_fingers * size_of_2d_data;
	fhandler->data = kmalloc(fhandler->data_size, GFP_KERNEL);

	return retval;
}

static void synaptics_rmi4_empty_fn_list(struct synaptics_rmi4_data *rmi4_data)
{
	struct synaptics_rmi4_fn *fhandler;
	struct synaptics_rmi4_fn *fhandler_temp;
	struct synaptics_rmi4_device_info *rmi;

	rmi = &(rmi4_data->rmi4_mod_info);

	if (!list_empty(&rmi->support_fn_list)) {
		list_for_each_entry_safe(fhandler,
				fhandler_temp,
				&rmi->support_fn_list,
				link) {
			kfree(fhandler->extra);
			kfree(fhandler->data);
			list_del(&fhandler->link);
			kfree(fhandler);
		}
	}
	INIT_LIST_HEAD(&rmi->support_fn_list);

	return;
}

static int synaptics_rmi4_check_status(struct synaptics_rmi4_data *rmi4_data,
		bool *was_in_bl_mode)
{
	int retval;
	int timeout = CHECK_STATUS_TIMEOUT_MS;
	unsigned char intr_status;
	struct synaptics_rmi4_f01_device_status status;

	dev_dbg(rmi4_data->pdev->dev.parent, "%s: Checking status\n", __func__);

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_data_base_addr,
			status.data,
			sizeof(status.data));
	if (retval < 0)
		return retval;

	while (status.status_code == STATUS_CRC_IN_PROGRESS) {
		if (timeout > 0)
			msleep(20);
		else
			return -EBUSY;

		retval = synaptics_rmi4_reg_read(rmi4_data,
				rmi4_data->f01_data_base_addr,
				status.data,
				sizeof(status.data));
		if (retval < 0)
			return retval;

		timeout -= 20;
	}

	if (timeout != CHECK_STATUS_TIMEOUT_MS)
		*was_in_bl_mode = true;

	if (status.flash_prog == 1) {
		rmi4_data->flash_prog_mode = true;
		dev_info(rmi4_data->pdev->dev.parent,
			"%s: In flash prog mode, status = 0x%02x\n",
			__func__,
			status.status_code);
	} else {
		rmi4_data->flash_prog_mode = false;
	}

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_data_base_addr + 1,
			&intr_status,
			sizeof(intr_status));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to read interrupt status\n",
				__func__);
		return retval;
	}

	return 0;
}

static int synaptics_rmi4_set_configured(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	unsigned char device_ctrl;

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_ctrl_base_addr,
			&device_ctrl,
			sizeof(device_ctrl));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to set configured\n",
				__func__);
		return retval;
	}

	if (!rmi4_data->lp_gesture_active)
		rmi4_data->no_sleep_setting = device_ctrl & NO_SLEEP_ON;
	device_ctrl |= CONFIGURED;

	retval = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->f01_ctrl_base_addr,
			&device_ctrl,
			sizeof(device_ctrl));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to set configured\n",
				__func__);
	}

	return retval;
}

static int synaptics_rmi4_alloc_fh(struct synaptics_rmi4_fn **fhandler,
		struct synaptics_rmi4_fn_desc *rmi_fd, int page_number)
{
	*fhandler = kmalloc(sizeof(**fhandler), GFP_KERNEL);
	if (!(*fhandler))
		return -ENOMEM;

	(*fhandler)->full_addr.data_base =
			(rmi_fd->data_base_addr |
			(page_number << 8));
	(*fhandler)->full_addr.ctrl_base =
			(rmi_fd->ctrl_base_addr |
			(page_number << 8));
	(*fhandler)->full_addr.cmd_base =
			(rmi_fd->cmd_base_addr |
			(page_number << 8));
	(*fhandler)->full_addr.query_base =
			(rmi_fd->query_base_addr |
			(page_number << 8));

	return 0;
}

static int synaptics_rmi4_query_device(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	unsigned char page_number;
	unsigned char intr_count;
	unsigned char f01_query[F01_STD_QUERY_LEN];
	unsigned short pdt_entry_addr;
	bool f01found;
	bool was_in_bl_mode;
	struct synaptics_rmi4_fn_desc rmi_fd;
	struct synaptics_rmi4_fn *fhandler;
	struct synaptics_rmi4_device_info *rmi;
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if ? rmi4_data->hw_if->board_data : NULL;

	/*
	 * Unconditionally invalidate cached F01 Doze and F12 register metadata
	 * at the very entry before any flash_prog_mode jump or early return.
	 */
	rmi4_data->f01_doze_valid = false;
	rmi4_data->f01_has_adj_doze = false;
	rmi4_data->f12_ctrl18_valid = false;
	rmi4_data->f12_orig_ctrl18_valid = false;
	rmi4_data->f12_ctrl18_modified = false;
	rmi4_data->f12_ctrl18_size = 0;
	rmi4_data->f12_ctrl18_roi_offset = 0;
	rmi4_data->f12_ctrl20_valid = false;
	rmi4_data->f12_ctrl27_valid = false;
	rmi4_data->f12_orig_ctrl27_valid = false;
	rmi4_data->f12_data4_valid = false;

	rmi = &(rmi4_data->rmi4_mod_info);

rescan_pdt:
	f01found = false;
	was_in_bl_mode = false;
	intr_count = 0;
	rmi4_data->f12_ctrl18_valid = false;
	rmi4_data->f12_orig_ctrl18_valid = false;
	rmi4_data->f12_ctrl18_modified = false;
	rmi4_data->f12_ctrl18_size = 0;
	rmi4_data->f12_ctrl18_roi_offset = 0;
	rmi4_data->f12_ctrl20_valid = false;
	rmi4_data->f12_ctrl27_valid = false;
	rmi4_data->f12_orig_ctrl27_valid = false;
	rmi4_data->f12_data4_valid = false;
	INIT_LIST_HEAD(&rmi->support_fn_list);

	/* Scan the page description tables of the pages to service */
	for (page_number = 0; page_number < PAGES_TO_SERVICE; page_number++) {
		for (pdt_entry_addr = PDT_START; pdt_entry_addr > PDT_END;
				pdt_entry_addr -= PDT_ENTRY_SIZE) {
			pdt_entry_addr |= (page_number << 8);

			retval = synaptics_rmi4_reg_read(rmi4_data,
					pdt_entry_addr,
					(unsigned char *)&rmi_fd,
					sizeof(rmi_fd));
			if (retval < 0)
				return retval;

			pdt_entry_addr &= ~(MASK_8BIT << 8);

			fhandler = NULL;

			if (rmi_fd.fn_number == 0) {
				break;
			}

			dev_dbg(rmi4_data->pdev->dev.parent,
					"%s: F%02x found (page %d)\n",
					__func__, rmi_fd.fn_number,
					page_number);

			switch (rmi_fd.fn_number) {
			case SYNAPTICS_RMI4_F01:
				if (rmi_fd.intr_src_count == 0)
					break;

				f01found = true;

				retval = synaptics_rmi4_alloc_fh(&fhandler,
						&rmi_fd, page_number);
				if (retval < 0) {
					dev_err(rmi4_data->pdev->dev.parent,
							"%s: Failed to alloc for F%d\n",
							__func__,
							rmi_fd.fn_number);
					return retval;
				}

				retval = synaptics_rmi4_f01_init(rmi4_data,
						fhandler, &rmi_fd, intr_count);
				if (retval < 0)
					return retval;

				retval = synaptics_rmi4_check_status(rmi4_data,
						&was_in_bl_mode);
				if (retval < 0) {
					dev_err(rmi4_data->pdev->dev.parent,
							"%s: Failed to check status\n",
							__func__);
					return retval;
				}

				if (was_in_bl_mode) {
					kfree(fhandler);
					fhandler = NULL;
					goto rescan_pdt;
				}

				if (rmi4_data->flash_prog_mode)
					goto flash_prog_mode;

				break;
			case SYNAPTICS_RMI4_F11:
				if (rmi_fd.intr_src_count == 0)
					break;

				retval = synaptics_rmi4_alloc_fh(&fhandler,
						&rmi_fd, page_number);
				if (retval < 0) {
					dev_err(rmi4_data->pdev->dev.parent,
							"%s: Failed to alloc for F%d\n",
							__func__,
							rmi_fd.fn_number);
					return retval;
				}

				retval = synaptics_rmi4_f11_init(rmi4_data,
						fhandler, &rmi_fd, intr_count);
				if (retval < 0)
					return retval;
				break;
			case SYNAPTICS_RMI4_F12:
				if (rmi_fd.intr_src_count == 0)
					break;

				retval = synaptics_rmi4_alloc_fh(&fhandler,
						&rmi_fd, page_number);
				if (retval < 0) {
					dev_err(rmi4_data->pdev->dev.parent,
							"%s: Failed to alloc for F%d\n",
							__func__,
							rmi_fd.fn_number);
					return retval;
				}

				retval = synaptics_rmi4_f12_init(rmi4_data,
						fhandler, &rmi_fd, intr_count);
				if (retval < 0)
					return retval;
				break;
			}

			/* Accumulate the interrupt count */
			intr_count += (rmi_fd.intr_src_count & MASK_3BIT);

			if (fhandler && rmi_fd.intr_src_count) {
				list_add_tail(&fhandler->link,
						&rmi->support_fn_list);
			}
		}
	}

	if (!f01found) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to find F01\n",
				__func__);
		return -EINVAL;
	}

flash_prog_mode:
	rmi4_data->num_of_intr_regs = (intr_count + 7) / 8;
	dev_dbg(rmi4_data->pdev->dev.parent,
			"%s: Number of interrupt registers = %d\n",
			__func__, rmi4_data->num_of_intr_regs);

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_query_base_addr,
			f01_query,
			sizeof(f01_query));
	if (retval < 0)
		return retval;

	/* RMI Version 4.0 currently supported */
	rmi->version_major = 4;
	rmi->version_minor = 0;

	rmi->manufacturer_id = f01_query[0];
	rmi->product_props = f01_query[1];
	rmi->product_info[0] = f01_query[2] & MASK_7BIT;
	rmi->product_info[1] = f01_query[3] & MASK_7BIT;
	rmi->date_code[0] = f01_query[4] & MASK_5BIT;
	rmi->date_code[1] = f01_query[5] & MASK_4BIT;
	rmi->date_code[2] = f01_query[6] & MASK_5BIT;
	rmi->tester_id = ((f01_query[7] & MASK_7BIT) << 8) |
			(f01_query[8] & MASK_7BIT);
	rmi->serial_number = ((f01_query[9] & MASK_7BIT) << 8) |
			(f01_query[10] & MASK_7BIT);
	memcpy(rmi->product_id_string, &f01_query[11], 10);

	if (rmi->manufacturer_id != 1) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Non-Synaptics device found, manufacturer ID = %d\n",
				__func__, rmi->manufacturer_id);
	}

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_query_base_addr + F01_BUID_ID_OFFSET,
			rmi->build_id,
			sizeof(rmi->build_id));
	if (retval < 0)
		return retval;

	rmi4_data->firmware_id = (unsigned int)rmi->build_id[0] +
			(unsigned int)rmi->build_id[1] * 0x100 +
			(unsigned int)rmi->build_id[2] * 0x10000;

	memset(rmi4_data->intr_mask, 0x00, sizeof(rmi4_data->intr_mask));

	/*
	 * Map out the interrupt bit masks for the interrupt sources
	 * from the registered function handlers.
	 */
	if (!list_empty(&rmi->support_fn_list)) {
		list_for_each_entry(fhandler, &rmi->support_fn_list, link) {
			if (fhandler->num_of_data_sources) {
				rmi4_data->intr_mask[fhandler->intr_reg_num] |=
						fhandler->intr_mask;
			}
		}
	}

	retval = synaptics_rmi4_set_configured(rmi4_data);
	if (retval < 0)
		return retval;

	/* Discover F01 Adjustable Doze interval address & NVM default for OEM LPWG */
	if (!rmi4_data->flash_prog_mode && bdata && !bdata->touchpad) {
		bool has_adj_doze = !!(f01_query[1] & F01_QRY1_HAS_ADJ_DOZE);

		if (has_adj_doze) {
			unsigned short doze_addr =
					rmi4_data->f01_ctrl_base_addr + 1 +
					rmi4_data->num_of_intr_regs;
			unsigned char orig_int = 0;

			if (synaptics_rmi4_reg_read(rmi4_data, doze_addr,
					&orig_int, sizeof(orig_int)) >= 0) {
				rmi4_data->f01_doze_interval_addr = doze_addr;
				rmi4_data->orig_doze_interval = orig_int;
				rmi4_data->f01_has_adj_doze = true;
				rmi4_data->f01_doze_valid = true;
			}
		}
	}

	return 0;
}

static int synaptics_rmi4_gpio_setup(int gpio, bool config, int dir, int state)
{
	int retval = 0;
	unsigned char buf[16];

	if (config) {
		snprintf(buf, PAGE_SIZE, "dsx_gpio_%u\n", gpio);

		retval = gpio_request(gpio, buf);
		if (retval) {
			pr_err("%s: Failed to get gpio %d (code: %d)",
					__func__, gpio, retval);
			return retval;
		}

		if (dir == 0)
			retval = gpio_direction_input(gpio);
		else
			retval = gpio_direction_output(gpio, state);
		if (retval) {
			pr_err("%s: Failed to set gpio %d direction",
					__func__, gpio);
			return retval;
		}
	} else {
		gpio_free(gpio);
	}

	return retval;
}

static void synaptics_rmi4_set_params(struct synaptics_rmi4_data *rmi4_data)
{
	struct synaptics_rmi4_device_info *rmi;

	rmi = &(rmi4_data->rmi4_mod_info);

	dev_dbg(rmi4_data->pdev->dev.parent,"%s: x=%d y=%d ma=%d mi=%d nf=%d\n",
				__func__, rmi4_data->sensor_max_x, rmi4_data->sensor_max_y,
				rmi4_data->max_touch_width, rmi4_data->max_touch_width,
				rmi4_data->num_of_fingers);

	/*
	 * Set fuzz and flat to 0 since jitter filtering is now handled
	 * by the One Euro filter in the driver instead of the input layer.
	 */
	input_set_abs_params(rmi4_data->input_dev,
			ABS_MT_POSITION_X, 0,
			rmi4_data->sensor_max_x, 0, 0);
	input_set_abs_params(rmi4_data->input_dev,
			ABS_MT_POSITION_Y, 0,
			rmi4_data->sensor_max_y, 0, 0);

	/* Initialize filter state for all fingers */
	memset(rmi4_data->finger_filter, 0, sizeof(rmi4_data->finger_filter));
#ifdef REPORT_2D_W
	input_set_abs_params(rmi4_data->input_dev,
			ABS_MT_TOUCH_MAJOR, 0,
			rmi4_data->max_touch_width, 0, 0);
	input_set_abs_params(rmi4_data->input_dev,
			ABS_MT_TOUCH_MINOR, 0,
			rmi4_data->max_touch_width, 0, 0);
#endif
#ifdef REPORT_2D_Z
	input_set_abs_params(rmi4_data->input_dev,
			ABS_MT_PRESSURE, 0,
			MAX_Z, 0, 0);
#endif

	input_mt_init_slots(rmi4_data->input_dev,
			rmi4_data->num_of_fingers,0);//aaron

	return;
}

static int synaptics_rmi4_set_input_dev(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	int temp;
	struct synaptics_dsx_board_data *bdata =
				rmi4_data->hw_if->board_data;

	rmi4_data->input_dev = input_allocate_device();
	if (rmi4_data->input_dev == NULL) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to allocate input device\n",
				__func__);
		retval = -ENOMEM;
		goto err_input_device;
	}

	retval = synaptics_rmi4_query_device(rmi4_data);
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to query device\n",
				__func__);
		goto err_query_device;
	}

	rmi4_data->input_dev->name = bdata->input_dev_name;
	rmi4_data->input_dev->phys = INPUT_PHYS_NAME;
	rmi4_data->input_dev->id.product = SYNAPTICS_DSX_DRIVER_PRODUCT;
	rmi4_data->input_dev->id.version = SYNAPTICS_DSX_DRIVER_VERSION;
	rmi4_data->input_dev->dev.parent = rmi4_data->pdev->dev.parent;
	input_set_drvdata(rmi4_data->input_dev, rmi4_data);

	set_bit(EV_SYN, rmi4_data->input_dev->evbit);
	set_bit(EV_KEY, rmi4_data->input_dev->evbit);
	set_bit(EV_ABS, rmi4_data->input_dev->evbit);
	set_bit(BTN_TOUCH, rmi4_data->input_dev->keybit);
	set_bit(BTN_TOOL_FINGER, rmi4_data->input_dev->keybit);
	if (synaptics_rmi4_supports_f12_dt2w(rmi4_data))
		input_set_capability(rmi4_data->input_dev, EV_KEY, KEY_WAKEUP);
	if (bdata->touchpad) {
		set_bit(INPUT_PROP_POINTER, rmi4_data->input_dev->propbit);
	} else {
		set_bit(INPUT_PROP_DIRECT, rmi4_data->input_dev->propbit);
		input_set_capability(rmi4_data->input_dev, EV_KEY,
				KEY_BB10_SWIPE_WAKE);
		input_set_capability(rmi4_data->input_dev, EV_KEY,
				KEY_BB10_SWIPE_COMMIT);
	}

	if (bdata->swap_axes) {
		temp = rmi4_data->sensor_max_x;
		rmi4_data->sensor_max_x = rmi4_data->sensor_max_y;
		rmi4_data->sensor_max_y = temp;
	}

	synaptics_rmi4_set_params(rmi4_data);

	retval = input_register_device(rmi4_data->input_dev);
	if (retval) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to register input device\n",
				__func__);
		goto err_register_input;
	}

	return 0;

err_register_input:
err_query_device:
	synaptics_rmi4_empty_fn_list(rmi4_data);
	input_free_device(rmi4_data->input_dev);

err_input_device:
	return retval;
}

static int synaptics_rmi4_set_gpio(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;

	retval = synaptics_rmi4_gpio_setup(
			bdata->irq_gpio,
			true, 0, 0);
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to configure attention GPIO\n",
				__func__);
		goto err_gpio_irq;
	}

	if (bdata->power_gpio >= 0) {
		retval = synaptics_rmi4_gpio_setup(
				bdata->power_gpio,
				true, 1, !bdata->power_on_state);
		if (retval < 0) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to configure power GPIO\n",
					__func__);
			goto err_gpio_power;
		}
	}

	if (bdata->reset_gpio >= 0) {
		retval = synaptics_rmi4_gpio_setup(
				bdata->reset_gpio,
				true, 1, !bdata->reset_on_state);
		if (retval < 0) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to configure reset GPIO\n",
					__func__);
			goto err_gpio_reset;
		}
	}

	if (bdata->power_gpio >= 0) {
		gpio_set_value(bdata->power_gpio, bdata->power_on_state);
		msleep(bdata->power_delay_ms);
	}

	if (bdata->reset_gpio >= 0) {
		gpio_set_value(bdata->reset_gpio, bdata->reset_on_state);
		msleep(bdata->reset_active_ms);
		gpio_set_value(bdata->reset_gpio, !bdata->reset_on_state);
		msleep(bdata->reset_delay_ms);
	}

	return 0;

err_gpio_reset:
	if (bdata->power_gpio >= 0)
		synaptics_rmi4_gpio_setup(bdata->power_gpio, false, 0, 0);

err_gpio_power:
	synaptics_rmi4_gpio_setup(bdata->irq_gpio, false, 0, 0);

err_gpio_irq:
	return retval;
}

static int synaptics_rmi4_get_reg(struct synaptics_rmi4_data *rmi4_data,
		bool get)
{
	int retval;
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;

	if (!get) {
		retval = 0;
		goto regulator_put;
	}

	if ((bdata->pwr_reg_name != NULL) && (*bdata->pwr_reg_name != 0)) {
		rmi4_data->pwr_reg = regulator_get(rmi4_data->pdev->dev.parent,
				bdata->pwr_reg_name);
		if (IS_ERR(rmi4_data->pwr_reg)) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to get power regulator\n",
					__func__);
			retval = PTR_ERR(rmi4_data->pwr_reg);
			goto regulator_put;
		}
	}

	if ((bdata->bus_reg_name != NULL) && (*bdata->bus_reg_name != 0)) {
		rmi4_data->bus_reg = regulator_get(rmi4_data->pdev->dev.parent,
				bdata->bus_reg_name);
		if (IS_ERR(rmi4_data->bus_reg)) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to get bus pullup regulator\n",
					__func__);
			retval = PTR_ERR(rmi4_data->bus_reg);
			goto regulator_put;
		}
	}

	return 0;

regulator_put:
	if (rmi4_data->pwr_reg) {
		regulator_put(rmi4_data->pwr_reg);
		rmi4_data->pwr_reg = NULL;
	}

	if (rmi4_data->bus_reg) {
		regulator_put(rmi4_data->bus_reg);
		rmi4_data->bus_reg = NULL;
	}

	return retval;
}

static int synaptics_rmi4_enable_reg(struct synaptics_rmi4_data *rmi4_data,
		bool enable)
{
	int retval;
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;

	if (!enable) {
		retval = 0;
		goto disable_pwr_reg;
	}

	if (rmi4_data->bus_reg) {
		retval = regulator_enable(rmi4_data->bus_reg);
		if (retval < 0) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to enable bus pullup regulator\n",
					__func__);
			goto exit;
		}
	}

	if (rmi4_data->pwr_reg) {
		retval = regulator_enable(rmi4_data->pwr_reg);
		if (retval < 0) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to enable power regulator\n",
					__func__);
			goto disable_bus_reg;
		}
		msleep(bdata->power_delay_ms);
	}

	return 0;

disable_pwr_reg:
	if (rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
		regulator_disable(rmi4_data->pwr_reg);
		rmi4_data->pwr_reg_disabled = true;
	}

disable_bus_reg:
	if (rmi4_data->bus_reg)
		regulator_disable(rmi4_data->bus_reg);

exit:
	return retval;
}

static int synaptics_rmi4_free_fingers(struct synaptics_rmi4_data *rmi4_data)
{
	unsigned char ii;

	mutex_lock(&(rmi4_data->rmi4_report_mutex));

	for (ii = 0; ii < rmi4_data->num_of_fingers; ii++) {
		input_mt_slot(rmi4_data->input_dev, ii);
		input_mt_report_slot_state(rmi4_data->input_dev,
				MT_TOOL_FINGER, 0);
		/* Reset filter state for this finger */
		reset_finger_filter(&rmi4_data->finger_filter[ii]);
	}

	input_report_key(rmi4_data->input_dev,
			BTN_TOUCH, 0);
	input_report_key(rmi4_data->input_dev,
			BTN_TOOL_FINGER, 0);
	input_sync(rmi4_data->input_dev);

	mutex_unlock(&(rmi4_data->rmi4_report_mutex));

	rmi4_data->fingers_on_2d = false;
	rmi4_data->f12_active_slots = 0;

	return 0;
}

static int synaptics_rmi4_sw_reset(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	unsigned char command = 0x01;

	retval = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->f01_cmd_base_addr,
			&command,
			sizeof(command));
	if (retval < 0)
		return retval;

	msleep(rmi4_data->hw_if->board_data->reset_delay_ms);

	if (rmi4_data->hw_if->ui_hw_init) {
		retval = rmi4_data->hw_if->ui_hw_init(rmi4_data);
		if (retval < 0)
			return retval;
	}

	return 0;
}

/* Caller must hold rmi4_data->rmi4_reset_mutex. */
static int synaptics_rmi4_reinit_device_locked(
		struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	struct synaptics_rmi4_fn *fhandler;
	struct synaptics_rmi4_exp_fhandler *exp_fhandler;
	struct synaptics_rmi4_device_info *rmi;

	rmi = &(rmi4_data->rmi4_mod_info);

	mutex_lock(&rmi4_data->rmi4_io_ctrl_mutex);
	rmi4_data->current_page = MASK_8BIT;
	mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);

	if (rmi4_data->suspend) {
		mutex_lock(&rmi4_data->rmi4_report_mutex);
		synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
	} else {
		synaptics_rmi4_free_fingers(rmi4_data);
	}

	if (!list_empty(&rmi->support_fn_list)) {
		list_for_each_entry(fhandler, &rmi->support_fn_list, link) {
			if (fhandler->fn_number == SYNAPTICS_RMI4_F12) {
				retval = synaptics_rmi4_f12_restore_ctrl18(
						rmi4_data);
				if (retval < 0)
					goto exit;
				retval = synaptics_rmi4_f12_restore_ctrl20(
						rmi4_data);
				if (retval < 0)
					goto exit;
				retval = synaptics_rmi4_f12_set_enables(rmi4_data, 0);
				if (retval < 0)
					goto exit;
				break;
			}
		}
	}

	retval = synaptics_rmi4_int_enable(rmi4_data, true);
	if (retval < 0)
		goto exit;

	mutex_lock(&rmi4_data->exp_data.mutex);
	if (!list_empty(&rmi4_data->exp_data.list)) {
		list_for_each_entry(exp_fhandler, &rmi4_data->exp_data.list, link)
			if (exp_fhandler->exp_fn->reinit != NULL)
				exp_fhandler->exp_fn->reinit(rmi4_data);
	}
	mutex_unlock(&rmi4_data->exp_data.mutex);

	if (!rmi4_data->hw_if->board_data->touchpad) {
		printk("%s:mdss_fb_send_panel_dead\n",__func__);
		//mdss_fb_send_panel_dead(0);
	}

	retval = synaptics_rmi4_set_configured(rmi4_data);
#ifdef CONFIG_PM
	if (retval >= 0 && READ_ONCE(rmi4_data->suspend) &&
			READ_ONCE(rmi4_data->enable_wakeup_gesture)) {
		retval = synaptics_rmi4_wakeup_gesture_locked(rmi4_data, true);
	}
#endif
exit:
	return retval;
}

static int synaptics_rmi4_reinit_device(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;

	mutex_lock(&rmi4_data->rmi4_reset_mutex);
	retval = synaptics_rmi4_reinit_device_locked(rmi4_data);
	mutex_unlock(&rmi4_data->rmi4_reset_mutex);

	return retval;
}

static int synaptics_rmi4_reset_device(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	int temp;
	struct synaptics_rmi4_exp_fhandler *exp_fhandler;
	const struct synaptics_dsx_board_data *bdata =
				rmi4_data->hw_if->board_data;

	if (!rmi4_data->input_dev)
		return -ENODEV;

	cancel_delayed_work_sync(&rmi4_data->lp_handoff_work);

	mutex_lock(&rmi4_data->input_dev->mutex);
	if (READ_ONCE(rmi4_data->shutting_down) || rmi4_data->suspend ||
			rmi4_data->pwr_reg_disabled ||
			rmi4_data->panel_cold_powered_down ||
			synaptics_rmi4_wait_pm_resume(rmi4_data, 1500) < 0) {
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return -EBUSY;
	}

	/*
	 * Quiesce IRQ and flush irq_work BEFORE acquiring rmi4_reset_mutex so
	 * an in-flight irq_work -> reinit_device() cannot deadlock on
	 * rmi4_reset_mutex and no worker can traverse support_fn_list during
	 * synaptics_rmi4_empty_fn_list().
	 */
	synaptics_rmi4_irq_enable(rmi4_data, false, false);
	cancel_work_sync(&rmi4_data->irq_work);

	mutex_lock(&(rmi4_data->rmi4_reset_mutex));

	rmi4_data->f01_doze_valid = false;
	rmi4_data->f01_has_adj_doze = false;
	rmi4_data->f12_ctrl18_valid = false;
	rmi4_data->f12_orig_ctrl18_valid = false;
	rmi4_data->f12_ctrl18_modified = false;
	rmi4_data->f12_ctrl18_size = 0;
	rmi4_data->f12_ctrl18_roi_offset = 0;
	rmi4_data->f12_ctrl20_valid = false;
	rmi4_data->f12_ctrl27_valid = false;
	rmi4_data->f12_orig_ctrl27_valid = false;
	rmi4_data->f12_data4_valid = false;

	mutex_lock(&rmi4_data->rmi4_io_ctrl_mutex);
	rmi4_data->current_page = MASK_8BIT;
	mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);

	retval = synaptics_rmi4_sw_reset(rmi4_data);
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to issue reset command\n",
				__func__);
		mutex_unlock(&(rmi4_data->rmi4_reset_mutex));
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return retval;
	}
	WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);

	synaptics_rmi4_free_fingers(rmi4_data);

	synaptics_rmi4_empty_fn_list(rmi4_data);

	retval = synaptics_rmi4_query_device(rmi4_data);
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to query device\n",
				__func__);
		mutex_unlock(&(rmi4_data->rmi4_reset_mutex));
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return retval;
	}

	if (bdata->swap_axes) {
		temp = rmi4_data->sensor_max_x;
		rmi4_data->sensor_max_x = rmi4_data->sensor_max_y;
		rmi4_data->sensor_max_y = temp;
	}

	if (bdata->max_y_for_2d >= 0)
		rmi4_data->sensor_max_y = bdata->max_y_for_2d;

	synaptics_rmi4_set_params(rmi4_data);

	mutex_lock(&rmi4_data->exp_data.mutex);
	if (!list_empty(&rmi4_data->exp_data.list)) {
		list_for_each_entry(exp_fhandler, &rmi4_data->exp_data.list, link)
			if (exp_fhandler->exp_fn->reset != NULL)
				exp_fhandler->exp_fn->reset(rmi4_data);
	}
	mutex_unlock(&rmi4_data->exp_data.mutex);

	synaptics_rmi4_irq_enable_ext(rmi4_data, true, false, true);

	if (!rmi4_data->hw_if->board_data->touchpad) {
		printk("%s:mdss_fb_send_panel_dead\n",__func__);
		//mdss_fb_send_panel_dead(0);
	}

	mutex_unlock(&(rmi4_data->rmi4_reset_mutex));
	mutex_unlock(&rmi4_data->input_dev->mutex);

	return 0;
}

static void synaptics_rmi4_exp_fn_work(struct work_struct *work)
{
	struct synaptics_rmi4_exp_fhandler *exp_fhandler;
	struct synaptics_rmi4_exp_fhandler *exp_fhandler_temp;
	struct synaptics_rmi4_exp_fn_data *exp_data =
		container_of((struct delayed_work *) work,
		struct synaptics_rmi4_exp_fn_data, work);
	struct synaptics_rmi4_data *rmi4_data = exp_data->rmi4_data;

	mutex_lock(&rmi4_data->exp_data.mutex);
	if (!list_empty(&rmi4_data->exp_data.list)) {
		list_for_each_entry_safe(exp_fhandler,
				exp_fhandler_temp,
				&rmi4_data->exp_data.list,
				link) {
			if ((exp_fhandler->exp_fn->init != NULL) &&
					exp_fhandler->insert) {
				exp_fhandler->exp_fn->init(rmi4_data);
				exp_fhandler->insert = false;
			} else if ((exp_fhandler->exp_fn->remove != NULL) &&
					exp_fhandler->remove) {
				exp_fhandler->exp_fn->remove(rmi4_data);
				list_del(&exp_fhandler->link);
				kfree(exp_fhandler);
			}
		}
	}
	mutex_unlock(&rmi4_data->exp_data.mutex);

	return;
}

void synaptics_rmi4_new_function(struct synaptics_rmi4_data *rmi4_data,
		struct synaptics_rmi4_exp_fn *exp_fn,
		bool insert)
{
	struct synaptics_rmi4_exp_fhandler *exp_fhandler;

	if (!rmi4_data->exp_data.initialized) {
		mutex_init(&rmi4_data->exp_data.mutex);
		INIT_LIST_HEAD(&rmi4_data->exp_data.list);
		rmi4_data->exp_data.initialized = true;
	}

	mutex_lock(&rmi4_data->exp_data.mutex);
	if (insert) {
		exp_fhandler = kzalloc(sizeof(*exp_fhandler), GFP_KERNEL);
		if (!exp_fhandler) {
			dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to alloc mem for expansion function\n",
				__func__);
			mutex_unlock(&rmi4_data->exp_data.mutex);
			return;
		}
		exp_fhandler->exp_fn = exp_fn;
		exp_fhandler->insert = true;
		exp_fhandler->remove = false;
		list_add_tail(&exp_fhandler->link, &rmi4_data->exp_data.list);
	} else if (!list_empty(&rmi4_data->exp_data.list)) {
		list_for_each_entry(exp_fhandler, &rmi4_data->exp_data.list, link) {
			if (exp_fhandler->exp_fn->fn_type == exp_fn->fn_type) {
				exp_fhandler->insert = false;
				exp_fhandler->remove = true;
				goto exit;
			}
		}
	}

exit:
	mutex_unlock(&rmi4_data->exp_data.mutex);

	if (rmi4_data->exp_data.queue_work) {
		queue_delayed_work(rmi4_data->exp_data.workqueue,
				&rmi4_data->exp_data.work,
				msecs_to_jiffies(EXP_FN_WORK_DELAY_MS));
	}

	return;
}
EXPORT_SYMBOL(synaptics_rmi4_new_function);

static int synaptics_rmi4_probe(struct platform_device *pdev)
{
	int retval;
	int attr_count;
	struct synaptics_rmi4_data *rmi4_data;
	const struct synaptics_dsx_hw_interface *hw_if;
	const struct synaptics_dsx_board_data *bdata;

	dev_err(&pdev->dev, "%s: enter\n",__func__);
	hw_if = pdev->dev.platform_data;
	if (!hw_if) {
		dev_err(&pdev->dev,
				"%s: No hardware interface found\n",
				__func__);
		return -EINVAL;
	}

	bdata = hw_if->board_data;
	if (!bdata) {
		dev_err(&pdev->dev,
				"%s: No board data found\n",
				__func__);
		return -EINVAL;
	}

	rmi4_data = kzalloc(sizeof(*rmi4_data), GFP_KERNEL);
	if (!rmi4_data) {
		dev_err(&pdev->dev,
				"%s: Failed to alloc mem for rmi4_data\n",
				__func__);
		return -ENOMEM;
	}

	rmi4_data->pdev = pdev;
	rmi4_data->current_page = MASK_8BIT;
	rmi4_data->hw_if = hw_if;
	rmi4_data->suspend = false;
	rmi4_data->oem_tddi_lpwg = !bdata->touchpad &&
			((synaptics_rmi4_panel_oem_reset(-1) != -ENODEV) ||
			 (bdata->input_dev_name &&
			  !strcmp(bdata->input_dev_name, "touch_display")));
	rmi4_data->swipe_wakeup_enable = false;
	rmi4_data->swipe_standby_active = rmi4_data->oem_tddi_lpwg;
	rmi4_data->lp_gesture_active = false;
	rmi4_data->lp_handoff_hold = false;
	rmi4_data->lp_handoff_had_finger = false;
	rmi4_data->lp_handoff_fast_commit = false;
	rmi4_data->irq_wake_enabled = false;
	rmi4_data->pwr_reg_disabled = false;
	rmi4_data->pm_suspended = false;
	init_completion(&rmi4_data->pm_resume_cmpl);
	complete_all(&rmi4_data->pm_resume_cmpl);
	rmi4_data->irq_enabled = false;
	rmi4_data->fingers_on_2d = false;

	rmi4_data->reset_device = synaptics_rmi4_reset_device;
	rmi4_data->irq_enable = synaptics_rmi4_irq_enable;

	/*
	 * Lock hierarchy (outermost -> innermost):
	 * standby_ctrl_mutex -> input_dev->mutex -> rmi4_power_mutex ->
	 * rmi4_reset_mutex ->
	 * { rmi4_irq_mutex, rmi4_report_mutex, exp_data.mutex } ->
	 * rmi4_io_ctrl_mutex
	 */
	mutex_init(&(rmi4_data->rmi4_reset_mutex));
	mutex_init(&(rmi4_data->rmi4_report_mutex));
	mutex_init(&(rmi4_data->rmi4_io_ctrl_mutex));
	mutex_init(&(rmi4_data->rmi4_power_mutex));
	mutex_init(&(rmi4_data->rmi4_irq_mutex));
	mutex_init(&rmi4_data->standby_ctrl_mutex);

	platform_set_drvdata(pdev, rmi4_data);

	retval = synaptics_rmi4_get_reg(rmi4_data, true);
	if (retval < 0) {
		dev_err(&pdev->dev,
				"%s: Failed to get regulators\n",
				__func__);
		goto err_get_reg;
	}

	if (rmi4_data->pwr_reg) {
		if (regulator_is_enabled(rmi4_data->pwr_reg))
		{
			dev_dbg(&pdev->dev,
				"%s: pwr regulator already on, delete reset gpio\n",
				__func__);
			rmi4_data->hw_if->board_data->reset_gpio = -1;
		}
	}

	retval = synaptics_rmi4_enable_reg(rmi4_data, true);
	if (retval < 0) {
		dev_err(&pdev->dev,
				"%s: Failed to enable regulators\n",
				__func__);
		goto err_enable_reg;
	}

	retval = synaptics_rmi4_set_gpio(rmi4_data);
	if (retval < 0) {
		dev_err(&pdev->dev,
				"%s: Failed to set up GPIO's\n",
				__func__);
		goto err_set_gpio;
	}

	if (hw_if->ui_hw_init) {
		retval = hw_if->ui_hw_init(rmi4_data);
		if (retval < 0) {
			dev_err(&pdev->dev,
					"%s: Failed to initialize hardware interface\n",
					__func__);
			goto err_ui_hw_init;
		}
	}

	retval = synaptics_rmi4_set_input_dev(rmi4_data);
	if (retval < 0) {
		dev_err(&pdev->dev,
				"%s: Failed to set up input device\n",
				__func__);
		goto err_set_input_dev;
	}

	dev_info(rmi4_data->pdev->dev.parent,
			"%s: product=%s fw_id=%u max_xy=%dx%d f12_lpwg=%d f11_lpwg=%d\n",
			__func__, rmi4_data->rmi4_mod_info.product_id_string,
			rmi4_data->firmware_id,
			rmi4_data->sensor_max_x, rmi4_data->sensor_max_y,
			rmi4_data->f12_wakeup_gesture ? 1 : 0,
			rmi4_data->f11_wakeup_gesture ? 1 : 0);

	if (!rmi4_data->exp_data.initialized) {
		mutex_init(&rmi4_data->exp_data.mutex);
		INIT_LIST_HEAD(&rmi4_data->exp_data.list);
		rmi4_data->exp_data.initialized = true;
	}

	rmi4_data->irq = gpio_to_irq(bdata->irq_gpio);

	rmi4_data->workqueue = alloc_workqueue("background_workqueue",
				(WQ_HIGHPRI | WQ_UNBOUND | WQ_MEM_RECLAIM), 1);

	INIT_WORK(&rmi4_data->irq_work,
			synaptics_rmi4_irq_work);
	INIT_DELAYED_WORK(&rmi4_data->lp_handoff_work,
			synaptics_rmi4_lp_handoff_work);

	retval = synaptics_rmi4_irq_enable(rmi4_data, true, false);
	if (retval < 0) {
		dev_err(&pdev->dev,
				"%s: Failed to enable attention interrupt\n",
				__func__);
		goto err_enable_irq;
	}

	/* register a handler to listen about interested input events */
	rmi4_data->ignore_touch = false;

	for (attr_count = 0; attr_count < ARRAY_SIZE(attrs); attr_count++) {
		retval = device_create_file(&rmi4_data->input_dev->dev,
				&attrs[attr_count]);
		if (retval < 0) {
			dev_err(&pdev->dev,
					"%s: Failed to create sysfs attributes\n",
					__func__);
			goto err_sysfs;
		}
	}

	if (synaptics_rmi4_supports_f12_dt2w(rmi4_data)) {
		device_init_wakeup(&pdev->dev, true);
		retval = device_create_file(&pdev->dev,
				&dev_attr_wake_gesture);
		if (retval < 0) {
			dev_err(&pdev->dev,
					"%s: Failed to create wake_gesture\n",
					__func__);
			device_init_wakeup(&pdev->dev, false);
			goto err_sysfs;
		}
		rmi4_data->dt2w_sysfs_registered = true;
	}

	retval = device_create_file(rmi4_data->pdev->dev.parent,
			&dev_attr_parent_swipe_wakeup_enable);
	if (retval < 0) {
		dev_err(&pdev->dev,
				"%s: Failed to create parent swipe_wakeup_enable\n",
				__func__);
		goto err_parent_sysfs;
	}

	retval = device_create_file(rmi4_data->pdev->dev.parent,
			&dev_attr_parent_swipe_standby_active);
	if (retval < 0) {
		dev_err(&pdev->dev,
				"%s: Failed to create parent swipe_standby_active\n",
				__func__);
		goto err_parent_standby_sysfs;
	}

	if (!bdata->touchpad) {
		device_init_wakeup(rmi4_data->pdev->dev.parent, true);
		rmi4_data->reboot_nb.notifier_call =
				synaptics_rmi4_reboot_notifier;
		if (register_reboot_notifier(&rmi4_data->reboot_nb) == 0)
			rmi4_data->reboot_nb_registered = true;
		else
			dev_warn(rmi4_data->pdev->dev.parent,
					"%s: Failed to register reboot notifier\n",
					__func__);
	}

	rmi4_data->exp_data.workqueue = create_singlethread_workqueue("dsx_exp_workqueue");
	INIT_DELAYED_WORK(&rmi4_data->exp_data.work, synaptics_rmi4_exp_fn_work);
	rmi4_data->exp_data.rmi4_data = rmi4_data;
	rmi4_data->exp_data.queue_work = true;
	queue_delayed_work(rmi4_data->exp_data.workqueue, &rmi4_data->exp_data.work, 0);

#ifdef CONFIG_TOUCHSCREEN_SYNAPTICS_DSX_FW_UPDATE
	synaptics_rmi4_fw_update_module_init(rmi4_data);
#endif

#if defined(CONFIG_PM) && IS_ENABLED(CONFIG_DRM_MEDIATEK) && \
	IS_ENABLED(CONFIG_DRM_MEDIATEK_V2)
	if (!bdata->touchpad && rmi4_data->oem_tddi_lpwg &&
			mtk_panel_tch_power_reg(synaptics_rmi4_panel_power_cb,
					rmi4_data) == 0)
		rmi4_data->panel_power_cb_registered = true;
#endif

	mutex_lock(&g_tpd_cb_mutex);
	g_rmi4_data = rmi4_data;
	mutex_unlock(&g_tpd_cb_mutex);
	tpd_load_status = 1;
	return retval;

err_parent_standby_sysfs:
	device_remove_file(rmi4_data->pdev->dev.parent,
			&dev_attr_parent_swipe_wakeup_enable);
err_parent_sysfs:
	if (rmi4_data->dt2w_sysfs_registered) {
		device_remove_file(&pdev->dev, &dev_attr_wake_gesture);
		device_init_wakeup(&pdev->dev, false);
		rmi4_data->dt2w_sysfs_registered = false;
	}
err_sysfs:
	for (attr_count--; attr_count >= 0; attr_count--) {
		device_remove_file(&rmi4_data->input_dev->dev,
				&attrs[attr_count]);
	}

	synaptics_rmi4_irq_enable(rmi4_data, false, false);

err_enable_irq:
	cancel_delayed_work_sync(&rmi4_data->lp_handoff_work);
	cancel_work_sync(&rmi4_data->irq_work);
	if (rmi4_data->workqueue)
		destroy_workqueue(rmi4_data->workqueue);

	synaptics_rmi4_empty_fn_list(rmi4_data);
	input_unregister_device(rmi4_data->input_dev);
	rmi4_data->input_dev = NULL;

err_set_input_dev:
	synaptics_rmi4_gpio_setup(bdata->irq_gpio, false, 0, 0);

	if (bdata->reset_gpio >= 0) {
		synaptics_rmi4_gpio_setup(bdata->reset_gpio, false, 0, 0);
	}

	if (bdata->power_gpio >= 0) {
		dev_dbg(&pdev->dev,
				"%s: Disabling power gpio(%d)\n",
				__func__, !bdata->power_on_state);
		gpio_set_value(bdata->power_gpio, !bdata->power_on_state);
		synaptics_rmi4_gpio_setup(bdata->power_gpio, false, 0, 0);
	}

err_ui_hw_init:
err_set_gpio:
	synaptics_rmi4_enable_reg(rmi4_data, false);

err_enable_reg:
	synaptics_rmi4_get_reg(rmi4_data, false);

err_get_reg:
	platform_set_drvdata(pdev, NULL);
	kfree(rmi4_data);

	return retval;
}

static int synaptics_rmi4_remove(struct platform_device *pdev)
{
	int attr_count;
	struct synaptics_rmi4_data *rmi4_data = platform_get_drvdata(pdev);
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;

	WRITE_ONCE(rmi4_data->shutting_down, true);
	mutex_lock(&g_tpd_cb_mutex);
	if (g_rmi4_data == rmi4_data)
		g_rmi4_data = NULL;
	mutex_unlock(&g_tpd_cb_mutex);

#if defined(CONFIG_PM) && IS_ENABLED(CONFIG_DRM_MEDIATEK) && \
	IS_ENABLED(CONFIG_DRM_MEDIATEK_V2)
	if (rmi4_data->panel_power_cb_registered) {
		mtk_panel_tch_power_reg(NULL, NULL);
		rmi4_data->panel_power_cb_registered = false;
	}
#endif

#ifdef CONFIG_TOUCHSCREEN_SYNAPTICS_DSX_FW_UPDATE
	synaptics_rmi4_fw_update_module_remove(rmi4_data);
#endif

	device_remove_file(rmi4_data->pdev->dev.parent,
			&dev_attr_parent_swipe_standby_active);
	device_remove_file(rmi4_data->pdev->dev.parent,
			&dev_attr_parent_swipe_wakeup_enable);

	for (attr_count = 0; attr_count < ARRAY_SIZE(attrs); attr_count++) {
		device_remove_file(&rmi4_data->input_dev->dev,
				&attrs[attr_count]);
	}

	if (rmi4_data->dt2w_sysfs_registered)
		device_remove_file(&pdev->dev, &dev_attr_wake_gesture);

	if (rmi4_data->reboot_nb_registered) {
		unregister_reboot_notifier(&rmi4_data->reboot_nb);
		rmi4_data->reboot_nb_registered = false;
	}

	if (!bdata->touchpad)
		synaptics_rmi4_prepare_shutdown(rmi4_data, "remove");

	mutex_lock(&rmi4_data->rmi4_report_mutex);
	WRITE_ONCE(rmi4_data->lp_handoff_hold, false);
	rmi4_data->lp_handoff_had_finger = false;
	mutex_unlock(&rmi4_data->rmi4_report_mutex);
	cancel_delayed_work_sync(&rmi4_data->lp_handoff_work);

	cancel_delayed_work_sync(&rmi4_data->exp_data.work);
	flush_workqueue(rmi4_data->exp_data.workqueue);
	destroy_workqueue(rmi4_data->exp_data.workqueue);
	synaptics_rmi4_irq_enable(rmi4_data, false, false);
	cancel_work_sync(&rmi4_data->irq_work);
	if (rmi4_data->dt2w_sysfs_registered) {
		device_init_wakeup(&pdev->dev, false);
		rmi4_data->dt2w_sysfs_registered = false;
	}
	if (!bdata->touchpad)
		device_init_wakeup(rmi4_data->pdev->dev.parent, false);
	if (rmi4_data->workqueue)
		destroy_workqueue(rmi4_data->workqueue);

	synaptics_rmi4_empty_fn_list(rmi4_data);
	input_unregister_device(rmi4_data->input_dev);
	rmi4_data->input_dev = NULL;

	synaptics_rmi4_gpio_setup(bdata->irq_gpio, false, 0, 0);

	if (bdata->reset_gpio >= 0)
		synaptics_rmi4_gpio_setup(bdata->reset_gpio, false, 0, 0);

	if (bdata->power_gpio >= 0)
		synaptics_rmi4_gpio_setup(bdata->power_gpio, false, 0, 0);

	synaptics_rmi4_enable_reg(rmi4_data, false);
	synaptics_rmi4_get_reg(rmi4_data, false);

	platform_set_drvdata(pdev, NULL);
	kfree(rmi4_data);

	return 0;
}

#ifdef CONFIG_PM
static int synaptics_rmi4_sensor_sleep(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	unsigned char device_ctrl;

	dev_dbg(rmi4_data->pdev->dev.parent, "%s\n", __func__);

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_ctrl_base_addr,
			&device_ctrl,
			sizeof(device_ctrl));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to enter sleep mode\n",
				__func__);
		rmi4_data->sensor_sleep = false;
		return retval;
	}

	device_ctrl = (device_ctrl & ~MASK_3BIT);
	device_ctrl = (device_ctrl | NO_SLEEP_OFF | SENSOR_SLEEP);

	retval = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->f01_ctrl_base_addr,
			&device_ctrl,
			sizeof(device_ctrl));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to enter sleep mode\n",
				__func__);
		rmi4_data->sensor_sleep = false;
		return retval;
	}

	rmi4_data->sensor_sleep = true;

	return retval;
}

static int synaptics_rmi4_sensor_wake(struct synaptics_rmi4_data *rmi4_data)
{
	int retval;
	unsigned char device_ctrl;
	unsigned char no_sleep_setting = rmi4_data->no_sleep_setting;

	dev_info(rmi4_data->pdev->dev.parent,
		"%s: Waking sensor\n",
		__func__);

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f01_ctrl_base_addr,
			&device_ctrl,
			sizeof(device_ctrl));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to wake from sleep mode\n",
				__func__);
		rmi4_data->sensor_sleep = true;
		return retval;
	}

	device_ctrl = (device_ctrl & ~MASK_3BIT);
	device_ctrl = (device_ctrl | no_sleep_setting | NORMAL_OPERATION);

	retval = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->f01_ctrl_base_addr,
			&device_ctrl,
			sizeof(device_ctrl));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to wake from sleep mode\n",
				__func__);
		rmi4_data->sensor_sleep = true;
		return retval;
	}

	rmi4_data->sensor_sleep = false;

	return 0;
}

/* Caller must hold rmi4_data->rmi4_reset_mutex. */
static int synaptics_rmi4_wakeup_gesture_locked(
		struct synaptics_rmi4_data *rmi4_data, bool enable)
{
	int retval;
	int c27_ret = -EINVAL;
	bool was_hw_active = READ_ONCE(rmi4_data->f12_dt2w_hw_active);
	unsigned char reporting_control[3];
	unsigned char gesture_enable = F12_DOUBLE_TAP_WAKEUP;

	if (!rmi4_data->f12_ctrl20_valid || !rmi4_data->f12_ctrl27_valid)
		return -ENODEV;

	if (enable) {
		retval = synaptics_rmi4_reg_write(rmi4_data,
				rmi4_data->f12_ctrl27_addr,
				&gesture_enable,
				sizeof(gesture_enable));
		if (retval < 0) {
			dev_err(rmi4_data->pdev->dev.parent,
					"%s: Failed to enable double tap (%d)\n",
					__func__, retval);
			return retval;
		}
		WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, true);
	}

	retval = synaptics_rmi4_reg_read(rmi4_data,
			rmi4_data->f12_ctrl20_addr,
			reporting_control,
			sizeof(reporting_control));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to read reporting mode (%d)\n",
				__func__, retval);
		goto err_restore_ctrl27;
	}

	reporting_control[2] = enable ? F12_WAKEUP_GESTURE_MODE :
			F12_CONTINUOUS_MODE;

	retval = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->f12_ctrl20_addr,
			reporting_control,
			sizeof(reporting_control));
	if (retval < 0) {
		dev_err(rmi4_data->pdev->dev.parent,
				"%s: Failed to change reporting mode (%d)\n",
				__func__, retval);
		goto err_restore_ctrl27;
	}

	if (!enable) {
		if (rmi4_data->f12_orig_ctrl27_valid) {
			c27_ret = synaptics_rmi4_reg_write(rmi4_data,
					rmi4_data->f12_ctrl27_addr,
					&rmi4_data->orig_ctrl27,
					sizeof(rmi4_data->orig_ctrl27));
			if (c27_ret < 0) {
				dev_warn(rmi4_data->pdev->dev.parent,
						"%s: Failed to restore F12_CTRL27 (%d)\n",
						__func__, c27_ret);
				return c27_ret;
			}
		}
		WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);
	}

	return 0;

err_restore_ctrl27:
	if (enable) {
		if (rmi4_data->f12_orig_ctrl27_valid) {
			c27_ret = synaptics_rmi4_reg_write(rmi4_data,
					rmi4_data->f12_ctrl27_addr,
					&rmi4_data->orig_ctrl27,
					sizeof(rmi4_data->orig_ctrl27));
		}
		if (!was_hw_active && rmi4_data->f12_orig_ctrl27_valid &&
				c27_ret >= 0)
			WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);
	}
	return retval;
}

static int synaptics_rmi4_wakeup_gesture(struct synaptics_rmi4_data *rmi4_data,
		bool enable)
{
	int retval;

	mutex_lock(&rmi4_data->rmi4_reset_mutex);
	retval = synaptics_rmi4_wakeup_gesture_locked(rmi4_data, enable);
	mutex_unlock(&rmi4_data->rmi4_reset_mutex);

	return retval;
}

/*
 * Arm BlackBerry Passport OEM hardware LPWG on S3320T without MIPI 0x11.
 * Caller must hold rmi4_data->input_dev->mutex and rmi4_data->suspend must be
 * true. Leaves R63419 DDIC in cold reset (zero 0x11 power overhead) while
 * S3320T runs chip-internal bottom-bezel LPWG (Page4[0x56] != 0x00).
 */
static int synaptics_rmi4_arm_oem_lpwg_locked(
		struct synaptics_rmi4_data *rmi4_data, bool after_sleep_in)
{
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;
	struct device *dev = rmi4_data->pdev->dev.parent;
	unsigned char f01_d0 = 0;
	unsigned char f01_ctrl0 = BB10_LPWG_F01_CTRL0_ACTIVE;
	unsigned char ctrl20[3] = { 0 };
	unsigned char p4_56 = 0;
	unsigned char dummy = 0;
	unsigned short hw_x_min = 0, hw_y_min = 0, hw_x_max = 0, hw_y_max = 0;
	bool ctrl18_applied = false;
	bool reset_asserted = false;
	int ret = 0;

	/*
	 * Serialize resume_early() behind the entire arm sequence, including
	 * PM-resume waits and regulator delays. Paired with smp_load_acquire()
	 * in synaptics_rmi4_resume_early().
	 */
	WRITE_ONCE(rmi4_data->oem_lpwg_arming, true);

	if (READ_ONCE(rmi4_data->shutting_down) ||
			system_state != SYSTEM_RUNNING) {
		ret = 0;
		goto err_rollback_reg;
	}

	ret = synaptics_rmi4_wait_pm_resume(rmi4_data, 1500);
	if (ret < 0)
		goto err_rollback_reg;

	if (rmi4_data->pwr_reg && rmi4_data->pwr_reg_disabled) {
		ret = regulator_enable(rmi4_data->pwr_reg);
		if (ret < 0) {
			dev_warn(dev, "BB10 OEM LPWG: regulator_enable failed (%d)\n",
					ret);
			goto err_rollback_reg;
		}
		rmi4_data->pwr_reg_disabled = false;
		msleep(bdata->power_delay_ms);
	}

	/* OEM DCDC discharge delay after lcm_unprepare() MIPI 0x10 + DSI off */
	if (after_sleep_in)
		msleep(51);

	if (READ_ONCE(rmi4_data->shutting_down) ||
			system_state != SYSTEM_RUNNING) {
		ret = 0;
		goto err_rollback_reg;
	}

	ret = synaptics_rmi4_panel_oem_reset(MTK_PANEL_OEM_RST_LOW);
	if (ret < 0)
		goto err_rollback_reg;
	if (bdata->reset_gpio >= 0) {
		gpio_set_value(bdata->reset_gpio, bdata->reset_on_state);
		reset_asserted = true;
	}
	msleep(15);

	/* Release GPIO 85 & GPIO 152 WITHOUT sending MIPI 0x11 to DDIC */
	ret = synaptics_rmi4_panel_oem_reset(MTK_PANEL_OEM_RST_RELEASE_LPWG);
	if (ret < 0)
		goto err_rollback_low;
	if (bdata->reset_gpio >= 0) {
		gpio_set_value(bdata->reset_gpio, !bdata->reset_on_state);
		reset_asserted = false;
	}
	msleep(63);
	rmi4_data->f12_ctrl18_modified = false;

	rmi4_data->current_page = MASK_8BIT;
	ret = synaptics_oem_probe_i2c_once(rmi4_data,
			rmi4_data->f01_data_base_addr, &f01_d0);
	if (ret < 0) {
		msleep(50);
		ret = synaptics_oem_probe_i2c_once(rmi4_data,
				rmi4_data->f01_data_base_addr, &f01_d0);
	}
	if (ret < 0) {
		dev_warn(dev, "BB10 OEM LPWG: S3320T probe failed (%d)\n", ret);
		goto err_rollback_low;
	}

	if (!rmi4_data->f12_ctrl20_valid || !rmi4_data->f12_data4_valid) {
		dev_warn(dev, "BB10 OEM LPWG: F12 LPWG metadata unavailable\n");
		ret = -ENODEV;
		goto err_rollback_sleep;
	}

	ret = synaptics_rmi4_reg_read(rmi4_data, rmi4_data->f12_ctrl20_addr,
			ctrl20, sizeof(ctrl20));
	if (ret < 0)
		goto err_rollback_sleep;

	/*
	 * Program Passport OEM hardware LPWG registers. When F12_CTRL18 layout
	 * was verified against F12_QUERY6 + OEM NVM signature at init, tighten
	 * the hardware detection ROI (strictly inside OEM NVM bounds) before
	 * enabling LPWG so off-zone touches never wake the AP; retain OEM
	 * dist/spd bytes and F12_CTRL27 (0x07 swipe-up).
	 */
	if (rmi4_data->f12_ctrl18_valid && rmi4_data->f12_orig_ctrl18_valid &&
			rmi4_data->f12_ctrl18_size <=
				SYNAPTICS_F12_CTRL18_MAX_LEN &&
			rmi4_data->f12_ctrl18_size >=
				rmi4_data->f12_ctrl18_roi_offset +
				BB10_F12_CTRL18_ROI_SIG_LEN &&
			rmi4_data->sensor_max_x > 0 &&
			rmi4_data->sensor_max_y > 0) {
		unsigned char ctrl18[SYNAPTICS_F12_CTRL18_MAX_LEN];
		unsigned char roi_off = rmi4_data->f12_ctrl18_roi_offset;
		unsigned short orig_x_min, orig_y_min, orig_x_max, orig_y_max;
		int start_x_min = 0, start_x_max = 0, y_start_min = 0;
		int hw_y_min_pct = clamp(READ_ONCE(lpwg_hw_roi_y_min_pct),
				50, 65);
		int x_margin = (rmi4_data->sensor_max_x *
				BB10_LPWG_HW_ROI_X_MARGIN_PCT) / 100;
		int fast_commit_dy = (rmi4_data->sensor_max_y *
				BB10_LPWG_FAST_COMMIT_DIST_PCT) / 100;
		int min_headroom = max_t(int, BB10_LPWG_HW_ROI_MIN_HEIGHT_PX,
				fast_commit_dy +
				BB10_LPWG_HW_ROI_FAST_COMMIT_PAD_PX);
		int max_y0;
		int x0, x1, y0, y1;

		memcpy(ctrl18, rmi4_data->orig_ctrl18,
				rmi4_data->f12_ctrl18_size);
		batohs(&orig_x_min, &ctrl18[roi_off + 0]);
		batohs(&orig_y_min, &ctrl18[roi_off + 2]);
		batohs(&orig_x_max, &ctrl18[roi_off + 4]);
		batohs(&orig_y_max, &ctrl18[roi_off + 6]);

		synaptics_rmi4_get_lpwg_start_bounds(rmi4_data,
				&start_x_min, &start_x_max, &y_start_min);
		x0 = clamp_t(int, start_x_min - x_margin,
				orig_x_min, orig_x_max);
		x1 = clamp_t(int, start_x_max + x_margin,
				orig_x_min, orig_x_max);
		y1 = orig_y_max;
		max_y0 = max_t(int, orig_y_min,
				min_t(int, y1 - min_headroom,
					y_start_min - min_headroom));
		y0 = clamp_t(int,
				(rmi4_data->sensor_max_y * hw_y_min_pct) / 100,
				orig_y_min, max_y0);

		if (x1 - x0 >= BB10_LPWG_HW_ROI_MIN_WIDTH_PX &&
				y1 - y0 >= BB10_LPWG_HW_ROI_MIN_HEIGHT_PX) {
			hw_x_min = (unsigned short)x0;
			hw_y_min = (unsigned short)y0;
			hw_x_max = (unsigned short)x1;
			hw_y_max = (unsigned short)y1;
			hstoba(&ctrl18[roi_off + 0], hw_x_min);
			hstoba(&ctrl18[roi_off + 2], hw_y_min);
			hstoba(&ctrl18[roi_off + 4], hw_x_max);
			hstoba(&ctrl18[roi_off + 6], hw_y_max);
			ret = synaptics_rmi4_reg_write(rmi4_data,
					rmi4_data->f12_ctrl18_addr,
					ctrl18, rmi4_data->f12_ctrl18_size);
			if (ret < 0)
				goto err_rollback_sleep;
			rmi4_data->f12_ctrl18_modified = true;
			ctrl18_applied = true;
		}
	}

	if (rmi4_data->f01_doze_valid && rmi4_data->f01_has_adj_doze) {
		unsigned char snooze = BB10_LPWG_F01_SNOOZE_INTERVAL;

		ret = synaptics_rmi4_reg_write(rmi4_data,
				rmi4_data->f01_doze_interval_addr, &snooze, 1);
		if (ret < 0)
			goto err_rollback_sleep;
	}

	ctrl20[2] = (ctrl20[2] & ~0x03) | 0x02;
	ret = synaptics_rmi4_reg_write(rmi4_data, rmi4_data->f12_ctrl20_addr,
			ctrl20, sizeof(ctrl20));
	if (ret < 0)
		goto err_rollback_sleep;

	ret = synaptics_rmi4_reg_write(rmi4_data, rmi4_data->f01_ctrl_base_addr,
			&f01_ctrl0, 1);
	if (ret < 0)
		goto err_rollback_sleep;

	msleep(250);

	/* Verify chip entered hardware LPWG (Page4[0x56] != 0x00) */
	ret = synaptics_rmi4_reg_read(rmi4_data, 0x0456, &p4_56, 1);
	if (ret >= 0 && p4_56 == 0x00) {
		msleep(50);
		ret = synaptics_rmi4_reg_read(rmi4_data, 0x0456, &p4_56, 1);
	}
	/* Switch back to Page 0 */
	synaptics_rmi4_reg_read(rmi4_data, rmi4_data->f01_data_base_addr,
			&dummy, 1);
	if (ret < 0 || p4_56 == 0x00) {
		dev_warn(dev, "BB10 OEM LPWG: Page4[0x56] verify failed (ret=%d val=0x%02x)\n",
				ret, p4_56);
		ret = ret < 0 ? ret : -EIO;
		goto err_rollback_sleep;
	}

	mutex_lock(&rmi4_data->rmi4_report_mutex);
	synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
	WRITE_ONCE(rmi4_data->oem_lpwg_armed, true);
	WRITE_ONCE(rmi4_data->lp_gesture_active, true);
	mutex_unlock(&rmi4_data->rmi4_report_mutex);

	ret = synaptics_rmi4_irq_enable(rmi4_data, true, false);
	if (ret < 0)
		goto err_rollback_armed;

	mutex_lock(&rmi4_data->rmi4_irq_mutex);
	if (rmi4_data->irq_enabled && !rmi4_data->irq_wake_enabled) {
		if (enable_irq_wake(rmi4_data->irq) == 0)
			rmi4_data->irq_wake_enabled = true;
		else
			dev_warn(dev, "BB10 OEM LPWG: enable_irq_wake failed\n");
	}
	mutex_unlock(&rmi4_data->rmi4_irq_mutex);

	rmi4_data->sensor_sleep = false;
	smp_store_release(&rmi4_data->oem_lpwg_arming, false);
	if (ctrl18_applied) {
		dev_info(dev,
				"BB10 OEM LPWG armed (f01_d0=0x%02x p4_56=0x%02x irq_wake=%d gpio9=%d c18=x[%u..%u] y[%u..%u])\n",
				f01_d0, p4_56,
				rmi4_data->irq_wake_enabled ? 1 : 0,
				gpio_get_value(bdata->irq_gpio),
				hw_x_min, hw_x_max, hw_y_min, hw_y_max);
	} else {
		dev_info(dev,
				"BB10 OEM LPWG armed (f01_d0=0x%02x p4_56=0x%02x irq_wake=%d gpio9=%d c18=nvm)\n",
				f01_d0, p4_56,
				rmi4_data->irq_wake_enabled ? 1 : 0,
				gpio_get_value(bdata->irq_gpio));
	}
	return 0;

err_rollback_armed:
	mutex_lock(&rmi4_data->rmi4_report_mutex);
	synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
	WRITE_ONCE(rmi4_data->oem_lpwg_armed, false);
	WRITE_ONCE(rmi4_data->lp_gesture_active, false);
	mutex_unlock(&rmi4_data->rmi4_report_mutex);
	synaptics_rmi4_irq_enable(rmi4_data, false, false);
	cancel_work_sync(&rmi4_data->irq_work);
err_rollback_sleep:
	synaptics_rmi4_f12_restore_ctrl18(rmi4_data);
	synaptics_rmi4_sensor_sleep(rmi4_data);
err_rollback_low:
	if (reset_asserted && bdata->reset_gpio >= 0)
		gpio_set_value(bdata->reset_gpio, !bdata->reset_on_state);
	if (synaptics_rmi4_panel_oem_reset(MTK_PANEL_OEM_RST_LOW) == 0)
		rmi4_data->f12_ctrl18_modified = false;
err_rollback_reg:
	smp_store_release(&rmi4_data->oem_lpwg_arming, false);
	if (rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
		regulator_disable(rmi4_data->pwr_reg);
		rmi4_data->pwr_reg_disabled = true;
	}
	if (ret < 0)
		dev_warn(dev, "BB10 OEM LPWG arm failed (%d), rolled back cleanly\n",
				ret);
	return ret;
}

static void synaptics_rmi4_invalidate_page(
		struct synaptics_rmi4_data *rmi4_data)
{
	mutex_lock(&rmi4_data->rmi4_io_ctrl_mutex);
	rmi4_data->current_page = MASK_8BIT;
	mutex_unlock(&rmi4_data->rmi4_io_ctrl_mutex);
}

static int synaptics_rmi4_hard_clear_lpwg_locked(
		struct synaptics_rmi4_data *rmi4_data,
		bool release_full)
{
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;
	int ret;

	/*
	 * Assert both DDIC (GPIO 85) and touch MCU (GPIO 152) resets together
	 * for 15 ms so any lingering S3320T hardware LPWG state is cleared
	 * before releasing GPIO 152 (never leave GPIO 152 held low).
	 * Abort immediately if the panel is busy/prepared (-EBUSY).
	 */
	ret = synaptics_rmi4_panel_oem_reset(MTK_PANEL_OEM_RST_LOW);
	if (ret < 0) {
		dev_warn(rmi4_data->pdev->dev.parent,
				"%s: panel reset low rejected (%d), skipping GPIO 152 pulse\n",
				__func__, ret);
		return ret;
	}
	if (bdata->reset_gpio >= 0)
		gpio_set_value(bdata->reset_gpio, bdata->reset_on_state);
	msleep(15);
	if (bdata->reset_gpio >= 0)
		gpio_set_value(bdata->reset_gpio, !bdata->reset_on_state);
	synaptics_rmi4_invalidate_page(rmi4_data);
	rmi4_data->f12_ctrl18_modified = false;
	if (release_full)
		ret = synaptics_rmi4_panel_oem_reset(
				MTK_PANEL_OEM_RST_RELEASE_FULL);
	else
		msleep(15);
	return ret;
}

static int synaptics_rmi4_write_exit_lpwg_regs(
		struct synaptics_rmi4_data *rmi4_data)
{
	unsigned char ctrl20[3];
	unsigned char f01_ctrl0 = BB10_LPWG_F01_CTRL0_ACTIVE;
	int ret;

	synaptics_rmi4_invalidate_page(rmi4_data);
	if (rmi4_data->f12_ctrl20_valid) {
		ret = synaptics_rmi4_reg_read(rmi4_data,
				rmi4_data->f12_ctrl20_addr,
				ctrl20, sizeof(ctrl20));
		if (ret < 0)
			return ret;
		ctrl20[2] &= ~0x03;
		ret = synaptics_rmi4_reg_write(rmi4_data,
				rmi4_data->f12_ctrl20_addr,
				ctrl20, sizeof(ctrl20));
		if (ret < 0)
			return ret;
	}

	ret = synaptics_rmi4_reg_write(rmi4_data,
			rmi4_data->f01_ctrl_base_addr, &f01_ctrl0, 1);
	return (ret < 0) ? ret : 0;
}

static int synaptics_rmi4_exit_oem_lpwg_locked(
		struct synaptics_rmi4_data *rmi4_data,
		unsigned char *p4_56_init_out,
		unsigned char *p4_56_final_out,
		int *polls_out,
		unsigned int max_polls,
		bool wait_pre_0x11_delay)
{
	unsigned char p4_56_init = 0xff, p4_56 = 0xff;
	unsigned char dummy = 0;
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	unsigned int polls;
	bool exit_regs_written;
	bool exited = false;
	int i2c_errs = 0;
	int total_i2c_errs = 0;
	int rd_ret;

	synaptics_rmi4_invalidate_page(rmi4_data);
	if (synaptics_rmi4_reg_read(rmi4_data, 0x0456, &p4_56_init, 1) < 0) {
		p4_56_init = 0xff;
		total_i2c_errs++;
	}

	exit_regs_written = (synaptics_rmi4_write_exit_lpwg_regs(rmi4_data) == 0);
	if (!exit_regs_written) {
		total_i2c_errs++;
		if (!time_after(jiffies, deadline) && total_i2c_errs < 4) {
			msleep(10);
			exit_regs_written =
					(synaptics_rmi4_write_exit_lpwg_regs(
							rmi4_data) == 0);
			if (!exit_regs_written)
				total_i2c_errs++;
		}
	}

	for (polls = 0; polls < max_polls; polls++) {
		if (time_after(jiffies, deadline) || total_i2c_errs >= 4)
			break;

		if (!exit_regs_written) {
			exit_regs_written =
					(synaptics_rmi4_write_exit_lpwg_regs(
							rmi4_data) == 0);
			if (!exit_regs_written) {
				total_i2c_errs++;
				msleep(8);
				continue;
			}
			i2c_errs = 0;
		}

		p4_56 = 0xff;
		rd_ret = synaptics_rmi4_reg_read(rmi4_data, 0x0456, &p4_56, 1);
		if (rd_ret >= 0) {
			i2c_errs = 0;
			if (p4_56 == 0x00) {
				exited = true;
				break;
			}
		} else {
			synaptics_rmi4_invalidate_page(rmi4_data);
			i2c_errs++;
			total_i2c_errs++;
			if (i2c_errs >= 2 && total_i2c_errs < 4)
				exit_regs_written = false;
			if (total_i2c_errs >= 4)
				break;
		}
		msleep(8);
	}

	/* Switch back to Page 0 when chip responded cleanly */
	if (exited)
		synaptics_rmi4_reg_read(rmi4_data, rmi4_data->f01_data_base_addr,
				&dummy, 1);

	if (wait_pre_0x11_delay && exited)
		msleep(36);

	if (p4_56_init_out)
		*p4_56_init_out = p4_56_init;
	if (p4_56_final_out)
		*p4_56_final_out = exited ? 0x00 : p4_56;
	if (polls_out)
		*polls_out = (int)polls;

	return exited ? 0 : -ETIMEDOUT;
}

static int synaptics_rmi4_suspend(struct device *dev)
{
	bool want_oem_lpwg;
	bool want_dt2w;
	bool was_dt2w;
	bool dt2w_armed = false;
	bool irq_masked = false;
	bool aborted_early_resume = false;
	unsigned char intr_status[MAX_INTR_REGISTERS + 1];
	unsigned short read_len;
	struct synaptics_rmi4_exp_fhandler *exp_fhandler;
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&rmi4_data->lp_handoff_work);

	mutex_lock(&rmi4_data->input_dev->mutex);

	if (rmi4_data->stay_awake)
		goto exit;

	if (rmi4_data->panel_cold_powered_down) {
		const struct synaptics_dsx_board_data *bdata =
				rmi4_data->hw_if->board_data;

		/*
		 * Touch is still marked cold-powered-down after an aborted or
		 * PM-timeout cold recovery: keep TP_RST asserted low, do NOT
		 * pull shared power_gpio (GPIO 27) low because panel bias
		 * rails (GPIO 157/158) and MIPI DSI may still be active until
		 * mtk_output_dsi_disable() runs, avoid I2C traffic, clear
		 * stale LPWG state, and let synaptics_rmi4_resume() restore
		 * touch cleanly on next wake.
		 */
		if (bdata->reset_gpio >= 0)
			gpio_set_value(bdata->reset_gpio,
					bdata->reset_on_state);
		mutex_lock(&rmi4_data->rmi4_report_mutex);
		WRITE_ONCE(rmi4_data->lp_handoff_hold, false);
		rmi4_data->lp_handoff_had_finger = false;
		rmi4_data->lp_handoff_fast_commit = false;
		synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
		WRITE_ONCE(rmi4_data->lp_gesture_active, false);
		WRITE_ONCE(rmi4_data->oem_lpwg_armed, false);
		rmi4_data->oem_lpwg_exited_early = false;
		rmi4_data->oem_lpwg_pending = false;
		WRITE_ONCE(rmi4_data->enable_wakeup_gesture, false);
		WRITE_ONCE(rmi4_data->suspend, true);
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		synaptics_rmi4_free_fingers(rmi4_data);
		goto exit;
	}

	was_dt2w = READ_ONCE(rmi4_data->enable_wakeup_gesture);
	if (rmi4_data->suspend) {
		if (!rmi4_data->oem_lpwg_exited_early &&
				!rmi4_data->lp_gesture_active &&
				!rmi4_data->oem_lpwg_armed &&
				!was_dt2w &&
				(rmi4_data->sensor_sleep ||
				 rmi4_data->pwr_reg_disabled))
			goto exit;
		aborted_early_resume = true;
	}

	cancel_delayed_work(&rmi4_data->lp_handoff_work);

	want_oem_lpwg = rmi4_data->oem_tddi_lpwg &&
			synaptics_rmi4_is_gesture_effective(rmi4_data);
	want_dt2w = !want_oem_lpwg &&
			!READ_ONCE(rmi4_data->shutting_down) &&
			system_state == SYSTEM_RUNNING &&
			synaptics_rmi4_supports_f12_dt2w(rmi4_data) &&
			READ_ONCE(rmi4_data->wakeup_gesture_en);

	if (rmi4_data->f12_ctrl18_modified && !rmi4_data->pwr_reg_disabled) {
		if (synaptics_rmi4_f12_restore_ctrl18(rmi4_data) < 0)
			dev_warn(dev, "BB10 OEM LPWG: failed to restore F12_CTRL18 on suspend\n");
	}

	if (rmi4_data->oem_lpwg_exited_early && !want_oem_lpwg) {
		synaptics_rmi4_f12_set_enables(rmi4_data,
				rmi4_data->ctrl_28_address);
		synaptics_rmi4_f12_restore_ctrl20(rmi4_data);
		if (rmi4_data->f01_doze_valid &&
				rmi4_data->f01_has_adj_doze) {
			synaptics_rmi4_reg_write(rmi4_data,
					rmi4_data->f01_doze_interval_addr,
					&rmi4_data->orig_doze_interval,
					sizeof(rmi4_data->orig_doze_interval));
		}
	}

	if (want_dt2w) {
		if (!rmi4_data->irq_enabled &&
				synaptics_rmi4_irq_enable(rmi4_data, true,
						false) < 0) {
			want_dt2w = false;
		}
	}

	if (want_dt2w) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_enabled) {
			disable_irq(rmi4_data->irq);
			irq_masked = true;
		}
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		if (irq_masked)
			flush_work(&rmi4_data->irq_work);

		if (synaptics_rmi4_wakeup_gesture(rmi4_data, true) == 0) {
			read_len = min_t(unsigned short,
					rmi4_data->num_of_intr_regs,
					MAX_INTR_REGISTERS) + 1;
			synaptics_rmi4_reg_read(rmi4_data,
					rmi4_data->f01_data_base_addr,
					intr_status, read_len);
			mutex_lock(&rmi4_data->rmi4_irq_mutex);
			if (rmi4_data->irq_enabled &&
					!rmi4_data->irq_wake_enabled) {
				if (enable_irq_wake(rmi4_data->irq) == 0) {
					rmi4_data->irq_wake_enabled = true;
				} else {
					dev_warn(dev,
							"%s: enable_irq_wake failed, falling back to sleep\n",
							__func__);
				}
			}
			dt2w_armed = rmi4_data->irq_enabled &&
					rmi4_data->irq_wake_enabled;
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			if (!dt2w_armed) {
				synaptics_rmi4_wakeup_gesture(rmi4_data, false);
				was_dt2w = false;
			}
		}
		if (!dt2w_armed && irq_masked) {
			mutex_lock(&rmi4_data->rmi4_irq_mutex);
			if (rmi4_data->irq_enabled)
				enable_irq(rmi4_data->irq);
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			irq_masked = false;
		}
	}

	if (!dt2w_armed) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_wake_enabled) {
			disable_irq_wake(rmi4_data->irq);
			rmi4_data->irq_wake_enabled = false;
		}
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		synaptics_rmi4_irq_enable(rmi4_data, false, false);
		cancel_work_sync(&rmi4_data->irq_work);
		if (was_dt2w) {
			if (synaptics_rmi4_wakeup_gesture(rmi4_data, false) < 0)
				synaptics_rmi4_f12_restore_ctrl20(rmi4_data);
		}
		synaptics_rmi4_sensor_sleep(rmi4_data);
	}

	mutex_lock(&rmi4_data->rmi4_report_mutex);
	WRITE_ONCE(rmi4_data->lp_handoff_hold, false);
	rmi4_data->lp_handoff_had_finger = false;
	rmi4_data->lp_handoff_fast_commit = false;
	synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
	WRITE_ONCE(rmi4_data->lp_gesture_active, false);
	WRITE_ONCE(rmi4_data->oem_lpwg_armed, false);
	rmi4_data->oem_lpwg_exited_early = false;
	rmi4_data->oem_lpwg_pending = want_oem_lpwg;
	WRITE_ONCE(rmi4_data->enable_wakeup_gesture, dt2w_armed);
	WRITE_ONCE(rmi4_data->suspend, true);
	mutex_unlock(&rmi4_data->rmi4_report_mutex);

	if (dt2w_armed) {
		if (irq_masked) {
			mutex_lock(&rmi4_data->rmi4_irq_mutex);
			if (rmi4_data->irq_enabled)
				enable_irq(rmi4_data->irq);
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			irq_masked = false;
		}
		synaptics_rmi4_drain_attn(rmi4_data);
	}

	if (!aborted_early_resume) {
		synaptics_rmi4_free_fingers(rmi4_data);

		mutex_lock(&rmi4_data->exp_data.mutex);
		if (!list_empty(&rmi4_data->exp_data.list)) {
			list_for_each_entry(exp_fhandler,
					&rmi4_data->exp_data.list, link)
				if (exp_fhandler->exp_fn->suspend != NULL)
					exp_fhandler->exp_fn->suspend(
							rmi4_data);
		}
		mutex_unlock(&rmi4_data->exp_data.mutex);
	}

	if (!want_oem_lpwg && !dt2w_armed &&
			rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
		regulator_disable(rmi4_data->pwr_reg);
		rmi4_data->pwr_reg_disabled = true;
		WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);
	}

	dev_info(dev, "Synaptic suspend complete (oem_lpwg_pending=%d dt2w=%d aborted_early=%d)\n",
			want_oem_lpwg ? 1 : 0, dt2w_armed ? 1 : 0,
			aborted_early_resume ? 1 : 0);
exit:
	if (irq_masked) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_enabled)
			enable_irq(rmi4_data->irq);
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
	}
	mutex_unlock(&rmi4_data->input_dev->mutex);
	return 0;
}

static int synaptics_rmi4_suspend_post(struct device *dev)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;
	int ret = 0;

	if (bdata->touchpad)
		return 0;

	mutex_lock(&rmi4_data->input_dev->mutex);
	if (!rmi4_data->suspend || rmi4_data->stay_awake ||
			rmi4_data->panel_cold_powered_down ||
			!rmi4_data->oem_lpwg_pending) {
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return 0;
	}
	rmi4_data->oem_lpwg_pending = false;

	if (!synaptics_rmi4_is_gesture_effective(rmi4_data)) {
		if (rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
			regulator_disable(rmi4_data->pwr_reg);
			rmi4_data->pwr_reg_disabled = true;
		}
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return 0;
	}

	ret = synaptics_rmi4_arm_oem_lpwg_locked(rmi4_data, true);
	mutex_unlock(&rmi4_data->input_dev->mutex);
	return ret;
}

static int synaptics_rmi4_resume_early(struct device *dev)
{
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;
	unsigned char p4_56_init = 0xff, p4_56 = 0xff;
	unsigned long start_jiffies;
	int polls = 0;
	int exit_ret;

	if (bdata->touchpad || (!smp_load_acquire(&rmi4_data->oem_lpwg_arming) &&
			!smp_load_acquire(&rmi4_data->oem_lpwg_armed)))
		return 0;

	mutex_lock(&rmi4_data->input_dev->mutex);
	if (!READ_ONCE(rmi4_data->oem_lpwg_armed) ||
			rmi4_data->panel_cold_powered_down) {
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return 0;
	}

	if (synaptics_rmi4_wait_pm_resume(rmi4_data, 1500) < 0) {
		synaptics_rmi4_irq_enable(rmi4_data, false, false);
		cancel_work_sync(&rmi4_data->irq_work);
		dev_warn(dev,
				"BB10 OEM LPWG PM resume timed out, hard-clearing TDDI for full reset\n");
		synaptics_rmi4_hard_clear_lpwg_locked(rmi4_data, true);
		mutex_lock(&rmi4_data->rmi4_report_mutex);
		synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
		WRITE_ONCE(rmi4_data->oem_lpwg_armed, false);
		WRITE_ONCE(rmi4_data->lp_gesture_active, false);
		rmi4_data->oem_lpwg_exited_early = false;
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		mutex_unlock(&rmi4_data->input_dev->mutex);
		return -EBUSY;
	}

	synaptics_rmi4_irq_enable(rmi4_data, false, false);
	cancel_work_sync(&rmi4_data->irq_work);

	start_jiffies = jiffies;
	exit_ret = synaptics_rmi4_exit_oem_lpwg_locked(rmi4_data,
			&p4_56_init, &p4_56, &polls, 125, true);

	if (exit_ret < 0) {
		dev_warn(dev,
				"BB10 OEM LPWG exit timed out (p4_56: 0x%02x->0x%02x in %u ms, polls=%d), hard-clearing TDDI for full reset\n",
				p4_56_init, p4_56,
				jiffies_to_msecs(jiffies - start_jiffies),
				polls);
		synaptics_rmi4_hard_clear_lpwg_locked(rmi4_data, true);
	}

	mutex_lock(&rmi4_data->rmi4_report_mutex);
	WRITE_ONCE(rmi4_data->oem_lpwg_armed, false);
	if (exit_ret < 0) {
		synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
		WRITE_ONCE(rmi4_data->lp_gesture_active, false);
		rmi4_data->oem_lpwg_exited_early = false;
	} else {
		rmi4_data->oem_lpwg_exited_early = true;
	}
	mutex_unlock(&rmi4_data->rmi4_report_mutex);

	if (exit_ret == 0) {
		dev_info(dev,
				"BB10 OEM LPWG exit before 0x11 (p4_56: 0x%02x->0x%02x in %u ms, polls=%d)\n",
				p4_56_init, p4_56,
				jiffies_to_msecs(jiffies - start_jiffies),
				polls);
	}

	mutex_unlock(&rmi4_data->input_dev->mutex);
	return 0;
}

static int synaptics_rmi4_resume(struct device *dev)
{
	int retval;
	bool irq_masked = false;
	bool handoff_live_swipe = false;
	bool fast_commit_ready = false;
	struct synaptics_rmi4_exp_fhandler *exp_fhandler;
	struct synaptics_rmi4_data *rmi4_data = dev_get_drvdata(dev);
	const struct synaptics_dsx_board_data *bdata =
			rmi4_data->hw_if->board_data;

	mutex_lock(&rmi4_data->input_dev->mutex);

	if (READ_ONCE(rmi4_data->shutting_down) ||
			system_state != SYSTEM_RUNNING)
		goto exit;

	if (!rmi4_data->suspend)
		goto exit;

	if (rmi4_data->stay_awake)
		goto exit;

	cancel_delayed_work(&rmi4_data->lp_handoff_work);

	if (synaptics_rmi4_wait_pm_resume(rmi4_data, 1500) < 0)
		goto exit;

	if (READ_ONCE(rmi4_data->shutting_down) ||
			system_state != SYSTEM_RUNNING)
		goto exit;

	if (rmi4_data->panel_cold_powered_down) {
		if (!rmi4_data->panel_cold_rail_on ||
				!rmi4_data->panel_cold_pwr_up_deferred) {
			/*
			 * Either panel rails (GPIO 157/158) and shared VDDIO
			 * (GPIO 27) are still off, or a cold power-cycle is
			 * actively in progress before MTK_PANEL_TCH_PWR_UP:
			 * never release TP_RST or touch I2C here. Only finish
			 * deferred touch bring-up after MTK_PANEL_TCH_PWR_UP
			 * has explicitly deferred due to PM resume timeout.
			 */
			dev_warn(dev,
					"%s: deferring touch resume during cold power-down (rail_on=%d deferred=%d)\n",
					__func__,
					rmi4_data->panel_cold_rail_on ? 1 : 0,
					rmi4_data->panel_cold_pwr_up_deferred ? 1 : 0);
			goto exit;
		}
		if (bdata->reset_gpio >= 0) {
			gpio_set_value(bdata->reset_gpio,
					bdata->reset_on_state);
			msleep(20);
			gpio_set_value(bdata->reset_gpio,
					!bdata->reset_on_state);
			msleep(bdata->reset_delay_ms);
		}
		synaptics_rmi4_invalidate_page(rmi4_data);
		if (rmi4_data->hw_if->ui_hw_init)
			rmi4_data->hw_if->ui_hw_init(rmi4_data);
		rmi4_data->panel_cold_rail_on = false;
		rmi4_data->panel_cold_pwr_up_deferred = false;
		rmi4_data->panel_cold_powered_down = false;
		synaptics_rmi4_reinit_device(rmi4_data);
	}

	if (bdata->reset_gpio >= 0)
		gpio_set_value(bdata->reset_gpio, !bdata->reset_on_state);

	mutex_lock(&rmi4_data->rmi4_irq_mutex);
	if (rmi4_data->irq_wake_enabled) {
		disable_irq_wake(rmi4_data->irq);
		rmi4_data->irq_wake_enabled = false;
	}
	if (rmi4_data->irq_enabled) {
		disable_irq(rmi4_data->irq);
		irq_masked = true;
	}
	mutex_unlock(&rmi4_data->rmi4_irq_mutex);

	if (irq_masked)
		flush_work(&rmi4_data->irq_work);

	if (READ_ONCE(rmi4_data->enable_wakeup_gesture) ||
			READ_ONCE(rmi4_data->f12_dt2w_hw_active)) {
		retval = synaptics_rmi4_wakeup_gesture(rmi4_data, false);
		mutex_lock(&rmi4_data->rmi4_report_mutex);
		WRITE_ONCE(rmi4_data->enable_wakeup_gesture, false);
		WRITE_ONCE(rmi4_data->suspend, false);
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		if (retval < 0) {
			retval = synaptics_rmi4_f12_restore_ctrl20(rmi4_data);
			if (retval >= 0 && rmi4_data->f12_ctrl27_valid &&
					rmi4_data->f12_orig_ctrl27_valid) {
				retval = synaptics_rmi4_reg_write(rmi4_data,
						rmi4_data->f12_ctrl27_addr,
						&rmi4_data->orig_ctrl27,
						sizeof(rmi4_data->orig_ctrl27));
			}
			if (retval >= 0)
				WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);
		}
		if (retval < 0) {
			dev_warn(dev,
					"%s: DT2W exit failed (%d), resetting controller\n",
					__func__, retval);
			mutex_lock(&rmi4_data->rmi4_reset_mutex);
			if (synaptics_rmi4_sw_reset(rmi4_data) == 0) {
				WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);
				synaptics_rmi4_reinit_device_locked(rmi4_data);
			}
			mutex_unlock(&rmi4_data->rmi4_reset_mutex);
		}
		synaptics_rmi4_sensor_wake(rmi4_data);
		if (irq_masked) {
			mutex_lock(&rmi4_data->rmi4_irq_mutex);
			if (rmi4_data->irq_enabled)
				enable_irq(rmi4_data->irq);
			mutex_unlock(&rmi4_data->rmi4_irq_mutex);
			irq_masked = false;
		}
		synaptics_rmi4_irq_enable(rmi4_data, true, false);
		synaptics_rmi4_drain_attn(rmi4_data);
		goto resume_exp;
	}

	if (rmi4_data->pwr_reg && rmi4_data->pwr_reg_disabled) {
		retval = regulator_enable(rmi4_data->pwr_reg);
		if (retval < 0) {
			dev_err(dev, "%s: Failed to enable regulator\n",
				__func__);
			goto exit;
		}
		rmi4_data->pwr_reg_disabled = false;

		msleep(bdata->power_delay_ms);
		rmi4_data->current_page = MASK_8BIT;
		if (rmi4_data->hw_if->ui_hw_init)
			rmi4_data->hw_if->ui_hw_init(rmi4_data);
	}

	rmi4_data->current_page = MASK_8BIT;
	if (rmi4_data->oem_lpwg_exited_early ||
			READ_ONCE(rmi4_data->oem_lpwg_armed) ||
			rmi4_data->lp_gesture_active ||
			rmi4_data->f12_ctrl18_modified) {
		if (rmi4_data->oem_lpwg_exited_early ||
				READ_ONCE(rmi4_data->oem_lpwg_armed) ||
				rmi4_data->lp_gesture_active) {
			synaptics_rmi4_f12_set_enables(rmi4_data,
					rmi4_data->ctrl_28_address);
			synaptics_rmi4_f12_restore_ctrl20(rmi4_data);
			if (rmi4_data->f01_doze_valid &&
					rmi4_data->f01_has_adj_doze) {
				synaptics_rmi4_reg_write(rmi4_data,
						rmi4_data->f01_doze_interval_addr,
						&rmi4_data->orig_doze_interval,
						sizeof(rmi4_data->orig_doze_interval));
			}
			rmi4_data->oem_lpwg_exited_early = false;
		}
		if (synaptics_rmi4_f12_restore_ctrl18(rmi4_data) < 0)
			dev_warn(dev, "BB10 OEM LPWG: failed to restore F12_CTRL18 on resume\n");
	}
	rmi4_data->oem_lpwg_pending = false;
	WRITE_ONCE(rmi4_data->oem_lpwg_armed, false);
	synaptics_rmi4_sensor_wake(rmi4_data);

	mutex_lock(&rmi4_data->rmi4_report_mutex);
	handoff_live_swipe = rmi4_data->lp_gesture_active &&
			rmi4_data->oem_lpwg_woke_by_gesture &&
			time_before_eq(jiffies,
				rmi4_data->gesture_wake_jiffies +
				msecs_to_jiffies(BB10_LPWG_HANDOFF_MAX_AGE_MS));
	fast_commit_ready = handoff_live_swipe &&
			rmi4_data->oem_lpwg_fast_commit_ready;
	if (handoff_live_swipe) {
		rmi4_data->ignore_touch = false;
		WRITE_ONCE(rmi4_data->lp_handoff_hold, true);
		rmi4_data->lp_handoff_had_finger = true;
		rmi4_data->lp_handoff_fast_commit = fast_commit_ready;
		rmi4_data->lp_handoff_traj_poisoned = false;
		rmi4_data->lp_handoff_traj_frozen = false;
		rmi4_data->fingers_on_2d = false;
	} else {
		WRITE_ONCE(rmi4_data->lp_handoff_hold, false);
		rmi4_data->lp_handoff_had_finger = false;
		rmi4_data->lp_handoff_fast_commit = false;
		synaptics_rmi4_reset_lpwg_traj_locked(rmi4_data);
	}
	rmi4_data->oem_lpwg_woke_by_gesture = false;
	rmi4_data->gesture_wake_sent = false;
	rmi4_data->gesture_wake_jiffies = 0;
	WRITE_ONCE(rmi4_data->lp_gesture_active, false);
	WRITE_ONCE(rmi4_data->suspend, false);
	mutex_unlock(&rmi4_data->rmi4_report_mutex);

	if (irq_masked) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_enabled)
			enable_irq(rmi4_data->irq);
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		irq_masked = false;
	}

	synaptics_rmi4_irq_enable(rmi4_data, true, false);
	synaptics_rmi4_drain_attn(rmi4_data);

	if (handoff_live_swipe) {
		schedule_delayed_work(&rmi4_data->lp_handoff_work,
				msecs_to_jiffies(BB10_SWIPE_HANDOFF_DELAY_MS));
	}

resume_exp:
	mutex_lock(&rmi4_data->exp_data.mutex);
	if (!list_empty(&rmi4_data->exp_data.list)) {
		list_for_each_entry(exp_fhandler, &rmi4_data->exp_data.list, link)
			if (exp_fhandler->exp_fn->resume != NULL)
				exp_fhandler->exp_fn->resume(rmi4_data);
	}
	mutex_unlock(&rmi4_data->exp_data.mutex);

	dev_info(dev,
			"Synaptic resume complete (handoff=%d hold=%d fast=%d fingers=%d)\n",
			handoff_live_swipe ? 1 : 0,
			rmi4_data->lp_handoff_hold ? 1 : 0,
			fast_commit_ready ? 1 : 0,
			rmi4_data->fingers_on_2d ? 1 : 0);
exit:
	if (irq_masked) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_enabled)
			enable_irq(rmi4_data->irq);
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
	}
	mutex_unlock(&rmi4_data->input_dev->mutex);
	return 0;
}

static const struct dev_pm_ops synaptics_rmi4_dev_pm_ops = {
	.suspend = synaptics_rmi4_suspend,
	.resume  = synaptics_rmi4_resume,
};

#if IS_ENABLED(CONFIG_DRM_MEDIATEK) && IS_ENABLED(CONFIG_DRM_MEDIATEK_V2)
static int synaptics_rmi4_panel_power_cb(void *ctx,
		enum mtk_panel_tch_power_event event)
{
	struct synaptics_rmi4_data *rmi4_data = ctx;
	const struct synaptics_dsx_board_data *bdata;
	int retval = 0;

	if (!rmi4_data || !rmi4_data->input_dev || !rmi4_data->hw_if ||
			!rmi4_data->hw_if->board_data)
		return -ENODEV;

	bdata = rmi4_data->hw_if->board_data;
	if (bdata->touchpad || !rmi4_data->oem_tddi_lpwg)
		return 0;

	if (event == MTK_PANEL_TCH_SHUTDOWN_QUIESCE)
		WRITE_ONCE(rmi4_data->shutting_down, true);

	cancel_delayed_work_sync(&rmi4_data->lp_handoff_work);

	mutex_lock(&rmi4_data->input_dev->mutex);
	cancel_delayed_work(&rmi4_data->lp_handoff_work);

	switch (event) {
	case MTK_PANEL_TCH_QUIESCE:
		if (rmi4_data->stay_awake) {
			dev_warn(rmi4_data->pdev->dev.parent,
					"%s: stay_awake active (fw update), rejecting quiesce\n",
					__func__);
			retval = -EBUSY;
			break;
		}
		fallthrough;
	case MTK_PANEL_TCH_SHUTDOWN_QUIESCE:
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_wake_enabled) {
			disable_irq_wake(rmi4_data->irq);
			rmi4_data->irq_wake_enabled = false;
		}
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);

		synaptics_rmi4_irq_enable(rmi4_data, false, false);
		cancel_work_sync(&rmi4_data->irq_work);

		if (!rmi4_data->suspend)
			synaptics_rmi4_free_fingers(rmi4_data);

		mutex_lock(&rmi4_data->rmi4_report_mutex);
		WRITE_ONCE(rmi4_data->lp_handoff_hold, false);
		rmi4_data->lp_handoff_had_finger = false;
		rmi4_data->lp_handoff_fast_commit = false;
		synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
		WRITE_ONCE(rmi4_data->lp_gesture_active, false);
		WRITE_ONCE(rmi4_data->oem_lpwg_armed, false);
		rmi4_data->oem_lpwg_exited_early = false;
		rmi4_data->oem_lpwg_pending = false;
		mutex_unlock(&rmi4_data->rmi4_report_mutex);

		/*
		 * Assert TP_RST low while keeping shared GPIO 27 HIGH until
		 * panel bias rails (GPIO 158/157) are turned off first.
		 */
		if (bdata->reset_gpio >= 0)
			gpio_set_value(bdata->reset_gpio,
					bdata->reset_on_state);
		synaptics_rmi4_invalidate_page(rmi4_data);
		rmi4_data->f12_ctrl18_modified = false;
		rmi4_data->sensor_sleep = false;
		if (!rmi4_data->panel_cold_powered_down)
			rmi4_data->panel_cold_rail_on = true;
		rmi4_data->panel_cold_pwr_up_deferred = false;
		rmi4_data->panel_cold_powered_down = true;
		if (event == MTK_PANEL_TCH_SHUTDOWN_QUIESCE)
			rmi4_data->shutdown_quiesced = true;
		dev_info(rmi4_data->pdev->dev.parent,
				"%s: touch quiesced (event=%d suspend=%d TP_RST=0)\n",
				__func__, event, rmi4_data->suspend ? 1 : 0);
		break;

	case MTK_PANEL_TCH_RAIL_OFF:
		if (bdata->reset_gpio >= 0)
			gpio_set_value(bdata->reset_gpio,
					bdata->reset_on_state);
		if (bdata->power_gpio >= 0)
			gpio_set_value(bdata->power_gpio,
					!bdata->power_on_state);
		if (rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
			regulator_disable(rmi4_data->pwr_reg);
			rmi4_data->pwr_reg_disabled = true;
		}
		rmi4_data->panel_cold_rail_on = false;
		rmi4_data->panel_cold_pwr_up_deferred = false;
		rmi4_data->panel_cold_powered_down = true;
		dev_info(rmi4_data->pdev->dev.parent,
				"%s: shared touch/panel rail powered off\n",
				__func__);
		break;

	case MTK_PANEL_TCH_RAIL_ON:
		if (!rmi4_data->panel_cold_powered_down)
			break;
		if (READ_ONCE(rmi4_data->shutting_down)) {
			retval = -ESHUTDOWN;
			break;
		}
		if (bdata->reset_gpio >= 0)
			gpio_set_value(bdata->reset_gpio,
					bdata->reset_on_state);
		rmi4_data->panel_cold_pwr_up_deferred = false;
		if (rmi4_data->panel_cold_rail_on)
			break;
		if (rmi4_data->pwr_reg && rmi4_data->pwr_reg_disabled) {
			retval = regulator_enable(rmi4_data->pwr_reg);
			if (retval < 0) {
				dev_err(rmi4_data->pdev->dev.parent,
						"%s: Failed to re-enable pwr_reg (%d)\n",
						__func__, retval);
				break;
			}
			rmi4_data->pwr_reg_disabled = false;
			msleep(bdata->power_delay_ms);
		}
		if (bdata->power_gpio >= 0) {
			gpio_set_value(bdata->power_gpio,
					bdata->power_on_state);
			msleep(bdata->power_delay_ms);
		}
		rmi4_data->panel_cold_rail_on = true;
		dev_info(rmi4_data->pdev->dev.parent,
				"%s: shared touch/panel rail re-enabled (TP_RST held low)\n",
				__func__);
		break;

	case MTK_PANEL_TCH_PWR_UP:
		if (!rmi4_data->panel_cold_powered_down)
			break;
		if (READ_ONCE(rmi4_data->shutting_down)) {
			dev_info(rmi4_data->pdev->dev.parent,
					"%s: skipping touch power-up during shutdown\n",
					__func__);
			break;
		}
		if (synaptics_rmi4_wait_pm_resume(rmi4_data, 1500) < 0) {
			rmi4_data->panel_cold_pwr_up_deferred = true;
			retval = -ETIMEDOUT;
			dev_warn(rmi4_data->pdev->dev.parent,
					"%s: PM resume timed out, keeping TP_RST low\n",
					__func__);
			break;
		}
		if (!rmi4_data->panel_cold_rail_on) {
			if (rmi4_data->pwr_reg && rmi4_data->pwr_reg_disabled) {
				retval = regulator_enable(rmi4_data->pwr_reg);
				if (retval < 0) {
					dev_err(rmi4_data->pdev->dev.parent,
							"%s: Failed to re-enable pwr_reg (%d)\n",
							__func__, retval);
					break;
				}
				rmi4_data->pwr_reg_disabled = false;
				msleep(bdata->power_delay_ms);
			}
			if (bdata->power_gpio >= 0) {
				gpio_set_value(bdata->power_gpio,
						bdata->power_on_state);
				msleep(bdata->power_delay_ms);
			}
			rmi4_data->panel_cold_rail_on = true;
		}
		if (bdata->reset_gpio >= 0) {
			gpio_set_value(bdata->reset_gpio,
					!bdata->reset_on_state);
			msleep(bdata->reset_delay_ms);
		}
		synaptics_rmi4_invalidate_page(rmi4_data);
		if (rmi4_data->hw_if->ui_hw_init)
			rmi4_data->hw_if->ui_hw_init(rmi4_data);

		rmi4_data->panel_cold_rail_on = false;
		rmi4_data->panel_cold_pwr_up_deferred = false;
		rmi4_data->panel_cold_powered_down = false;
		retval = synaptics_rmi4_reinit_device(rmi4_data);
		if (retval < 0) {
			dev_warn(rmi4_data->pdev->dev.parent,
					"%s: touch reinit after cold recovery failed (%d)\n",
					__func__, retval);
		}
		if (!rmi4_data->suspend) {
			synaptics_rmi4_sensor_wake(rmi4_data);
			synaptics_rmi4_irq_enable(rmi4_data, true, false);
			synaptics_rmi4_drain_attn(rmi4_data);
		}
		dev_info(rmi4_data->pdev->dev.parent,
				"%s: touch restored after cold recovery (suspend=%d ret=%d)\n",
				__func__, rmi4_data->suspend ? 1 : 0, retval);
		break;

	default:
		retval = -EINVAL;
		break;
	}

	mutex_unlock(&rmi4_data->input_dev->mutex);
	return retval;
}
#endif
#endif

static void synaptics_rmi4_prepare_shutdown(
		struct synaptics_rmi4_data *rmi4_data, const char *reason)
{
	const struct synaptics_dsx_board_data *bdata;
#ifdef CONFIG_PM
	bool was_armed = false;
	bool was_pending = false;
	bool was_exited_early = false;
	bool was_suspended = false;
	unsigned char p4_56_init = 0xff, p4_56 = 0xff;
	int polls = 0;
#endif

	if (!rmi4_data || !rmi4_data->input_dev || !rmi4_data->hw_if ||
			!rmi4_data->hw_if->board_data)
		return;

	bdata = rmi4_data->hw_if->board_data;
	if (bdata->touchpad)
		return;

	/*
	 * Mark shutdown immediately before taking locks so any in-flight
	 * suspend_post() aborts before releasing GPIO 85 / arming OEM LPWG,
	 * and mtk_drm_shutdown() -> lcm_unprepare() never re-arms LPWG.
	 */
	WRITE_ONCE(rmi4_data->shutting_down, true);

#ifdef CONFIG_PM
	mutex_lock(&rmi4_data->standby_ctrl_mutex);
	mutex_lock(&rmi4_data->input_dev->mutex);

	if (rmi4_data->shutdown_quiesced ||
			rmi4_data->panel_cold_powered_down) {
		rmi4_data->shutdown_quiesced = true;
		goto out_unlock;
	}

	cancel_delayed_work(&rmi4_data->lp_handoff_work);
	was_pending = rmi4_data->oem_lpwg_pending;
	rmi4_data->oem_lpwg_pending = false;
	was_suspended = rmi4_data->suspend;
	was_armed = READ_ONCE(rmi4_data->oem_lpwg_armed);
	was_exited_early = rmi4_data->oem_lpwg_exited_early;

	if (READ_ONCE(rmi4_data->enable_wakeup_gesture) ||
			READ_ONCE(rmi4_data->f12_dt2w_hw_active)) {
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_wake_enabled) {
			disable_irq_wake(rmi4_data->irq);
			rmi4_data->irq_wake_enabled = false;
		}
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);
		synaptics_rmi4_irq_enable(rmi4_data, false, false);
		cancel_work_sync(&rmi4_data->irq_work);
		if (synaptics_rmi4_wait_pm_resume(rmi4_data, 1500) == 0) {
			if (synaptics_rmi4_wakeup_gesture(rmi4_data, false) < 0)
				synaptics_rmi4_f12_restore_ctrl20(rmi4_data);
			synaptics_rmi4_sensor_sleep(rmi4_data);
		}
		mutex_lock(&rmi4_data->rmi4_report_mutex);
		WRITE_ONCE(rmi4_data->enable_wakeup_gesture, false);
		mutex_unlock(&rmi4_data->rmi4_report_mutex);
		if (rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
			regulator_disable(rmi4_data->pwr_reg);
			rmi4_data->pwr_reg_disabled = true;
			WRITE_ONCE(rmi4_data->f12_dt2w_hw_active, false);
		}
	}

	if (was_armed) {
		int pm_ret;
		int exit_ret = -EBUSY;
		int rst_ret;

		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_wake_enabled) {
			disable_irq_wake(rmi4_data->irq);
			rmi4_data->irq_wake_enabled = false;
		}
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);

		synaptics_rmi4_irq_enable(rmi4_data, false, false);
		cancel_work_sync(&rmi4_data->irq_work);

		/*
		 * Keep oem_lpwg_armed true until hardware disarm and dual
		 * reset complete so resume_early() cannot race lcm_prepare().
		 */
		pm_ret = synaptics_rmi4_wait_pm_resume(rmi4_data, 1500);
		if (pm_ret == 0) {
			exit_ret = synaptics_rmi4_exit_oem_lpwg_locked(rmi4_data,
					&p4_56_init, &p4_56, &polls, 125, true);
			if (exit_ret == 0) {
				synaptics_rmi4_f12_restore_ctrl18(rmi4_data);
				if (rmi4_data->f01_doze_valid &&
						rmi4_data->f01_has_adj_doze) {
					synaptics_rmi4_reg_write(rmi4_data,
							rmi4_data->f01_doze_interval_addr,
							&rmi4_data->orig_doze_interval,
							sizeof(rmi4_data->orig_doze_interval));
				}
				synaptics_rmi4_sensor_sleep(rmi4_data);
				msleep(15);
			}
		}

		rst_ret = synaptics_rmi4_hard_clear_lpwg_locked(rmi4_data,
				false);

		if (rst_ret == 0 && rmi4_data->pwr_reg &&
				!rmi4_data->pwr_reg_disabled) {
			regulator_disable(rmi4_data->pwr_reg);
			rmi4_data->pwr_reg_disabled = true;
		}

		mutex_lock(&rmi4_data->rmi4_report_mutex);
		synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
		WRITE_ONCE(rmi4_data->lp_gesture_active, false);
		rmi4_data->oem_lpwg_exited_early = false;
		smp_store_release(&rmi4_data->oem_lpwg_armed, false);
		mutex_unlock(&rmi4_data->rmi4_report_mutex);

		dev_info(rmi4_data->pdev->dev.parent,
				"BB10 OEM LPWG disarmed for %s (pm=%d exit=%d rst=%d p4_56: 0x%02x->0x%02x polls=%d)\n",
				reason, pm_ret, exit_ret, rst_ret,
				p4_56_init, p4_56, polls);
	} else if (was_suspended && was_exited_early) {
		int rst_ret;

		rst_ret = synaptics_rmi4_hard_clear_lpwg_locked(rmi4_data,
				false);

		mutex_lock(&rmi4_data->rmi4_report_mutex);
		synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
		WRITE_ONCE(rmi4_data->lp_gesture_active, false);
		rmi4_data->oem_lpwg_exited_early = false;
		mutex_unlock(&rmi4_data->rmi4_report_mutex);

		if (rst_ret == 0 && rmi4_data->pwr_reg &&
				!rmi4_data->pwr_reg_disabled) {
			regulator_disable(rmi4_data->pwr_reg);
			rmi4_data->pwr_reg_disabled = true;
		}
	} else if (was_suspended && was_pending &&
			rmi4_data->pwr_reg && !rmi4_data->pwr_reg_disabled) {
		regulator_disable(rmi4_data->pwr_reg);
		rmi4_data->pwr_reg_disabled = true;
	} else if (!was_suspended) {
		/*
		 * Awake reboot/shutdown: quiesce S3320T (disable IRQ/wake,
		 * cancel irq_work, enter F01 sleep, free fingers) before
		 * mtk_drm_shutdown() -> lcm_unprepare() / lcm_shutdown_rails()
		 * runs. Leave GPIO 27/152 cut to lcm_shutdown_rails() AFTER
		 * DSI D-PHY powers off and GPIO 158/157 drop.
		 */
		mutex_lock(&rmi4_data->rmi4_irq_mutex);
		if (rmi4_data->irq_wake_enabled) {
			disable_irq_wake(rmi4_data->irq);
			rmi4_data->irq_wake_enabled = false;
		}
		mutex_unlock(&rmi4_data->rmi4_irq_mutex);

		synaptics_rmi4_irq_enable(rmi4_data, false, false);
		cancel_work_sync(&rmi4_data->irq_work);

		if (!rmi4_data->pwr_reg_disabled && !rmi4_data->sensor_sleep &&
				synaptics_rmi4_wait_pm_resume(rmi4_data,
						1500) == 0) {
			synaptics_rmi4_sensor_sleep(rmi4_data);
		}
		synaptics_rmi4_free_fingers(rmi4_data);

		mutex_lock(&rmi4_data->rmi4_report_mutex);
		WRITE_ONCE(rmi4_data->lp_handoff_hold, false);
		rmi4_data->lp_handoff_had_finger = false;
		rmi4_data->lp_handoff_fast_commit = false;
		synaptics_rmi4_reset_lpwg_state_locked(rmi4_data);
		WRITE_ONCE(rmi4_data->lp_gesture_active, false);
		rmi4_data->oem_lpwg_exited_early = false;
		mutex_unlock(&rmi4_data->rmi4_report_mutex);

		dev_info(rmi4_data->pdev->dev.parent,
				"S3320T touch quiesced for awake %s\n", reason);
	}

	rmi4_data->shutdown_quiesced = true;

out_unlock:
	mutex_unlock(&rmi4_data->input_dev->mutex);
	mutex_unlock(&rmi4_data->standby_ctrl_mutex);
#endif
}

static int synaptics_rmi4_reboot_notifier(struct notifier_block *nb,
		unsigned long action, void *data)
{
	struct synaptics_rmi4_data *rmi4_data =
			container_of(nb, struct synaptics_rmi4_data, reboot_nb);

	synaptics_rmi4_prepare_shutdown(rmi4_data, "reboot");
	return NOTIFY_DONE;
}

static void synaptics_rmi4_shutdown(struct platform_device *pdev)
{
	struct synaptics_rmi4_data *rmi4_data = platform_get_drvdata(pdev);

	synaptics_rmi4_prepare_shutdown(rmi4_data, "shutdown");
}

static struct platform_driver synaptics_rmi4_driver = {
	.driver = {
		.name = PLATFORM_DRIVER_NAME,
		.owner = THIS_MODULE,
#ifdef CONFIG_PM
		//.pm = &synaptics_rmi4_dev_pm_ops,
#endif
	},
	.probe = synaptics_rmi4_probe,
	.remove = synaptics_rmi4_remove,
	.shutdown = synaptics_rmi4_shutdown,
};

static bool synaptics_bus_registered;
static bool synaptics_pdrv_registered;

static int synaptics_dsx_tpd_local_init(void)
{
	int retval;

	if (!synaptics_bus_registered) {
		retval = synaptics_rmi4_bus_init();
		if (retval)
			return retval;
		synaptics_bus_registered = true;
	}

	if (!synaptics_pdrv_registered) {
		retval = platform_driver_register(&synaptics_rmi4_driver);
		if (retval) {
			synaptics_rmi4_bus_exit();
			synaptics_bus_registered = false;
			return retval;
		}
		synaptics_pdrv_registered = true;
	}
	return 0;
}

static void synaptics_dsx_tpd_suspend(struct device *dev)
{
#ifdef CONFIG_PM
	mutex_lock(&g_tpd_cb_mutex);
	if (g_rmi4_data && !READ_ONCE(g_rmi4_data->shutting_down))
		synaptics_rmi4_suspend(&g_rmi4_data->pdev->dev);
	mutex_unlock(&g_tpd_cb_mutex);
#endif
}

static void synaptics_dsx_tpd_suspend_post(struct device *dev)
{
#ifdef CONFIG_PM
	mutex_lock(&g_tpd_cb_mutex);
	if (g_rmi4_data && !READ_ONCE(g_rmi4_data->shutting_down))
		synaptics_rmi4_suspend_post(&g_rmi4_data->pdev->dev);
	mutex_unlock(&g_tpd_cb_mutex);
#endif
}

static void synaptics_dsx_tpd_resume_early(struct device *dev)
{
#ifdef CONFIG_PM
	mutex_lock(&g_tpd_cb_mutex);
	if (g_rmi4_data && !READ_ONCE(g_rmi4_data->shutting_down))
		synaptics_rmi4_resume_early(&g_rmi4_data->pdev->dev);
	mutex_unlock(&g_tpd_cb_mutex);
#endif
}

static void synaptics_dsx_tpd_resume(struct device *dev)
{
#ifdef CONFIG_PM
	mutex_lock(&g_tpd_cb_mutex);
	if (g_rmi4_data && !READ_ONCE(g_rmi4_data->shutting_down))
		synaptics_rmi4_resume(&g_rmi4_data->pdev->dev);
	mutex_unlock(&g_tpd_cb_mutex);
#endif
}

static unsigned char synaptics_dsx_fw_version[50];
static char *synaptics_dsx_get_tp_firmware_version(void)
{
	mutex_lock(&g_tpd_cb_mutex);
	if (g_rmi4_data)
		snprintf(synaptics_dsx_fw_version, sizeof(synaptics_dsx_fw_version),
			 "%u", g_rmi4_data->firmware_id);
	else
		snprintf(synaptics_dsx_fw_version, sizeof(synaptics_dsx_fw_version),
			 "unknown");
	mutex_unlock(&g_tpd_cb_mutex);

	return synaptics_dsx_fw_version;
}

struct tpd_driver_t synaptics_dsx_mtk_driver = {
	.tpd_device_name = "synaptics_dsx",
	.tpd_local_init = synaptics_dsx_tpd_local_init,
	.suspend = synaptics_dsx_tpd_suspend,
	.suspend_post = synaptics_dsx_tpd_suspend_post,
	.resume_early = synaptics_dsx_tpd_resume_early,
	.resume = synaptics_dsx_tpd_resume,
	.tpd_have_button = 0,
	.get_tp_firmware_version = synaptics_dsx_get_tp_firmware_version,
};

int synaptics_dsx_module_init(void)
{
	tpd_get_dts_info();
	if (tpd_driver_add(&synaptics_dsx_mtk_driver) < 0) {
		pr_err("Fail to add synaptics_dsx tpd driver\n");
		return -ENODEV;
	}
	return 0;
}

void synaptics_dsx_module_exit(void)
{
	if (synaptics_pdrv_registered) {
		platform_driver_unregister(&synaptics_rmi4_driver);
		synaptics_pdrv_registered = false;
	}
	if (synaptics_bus_registered) {
		synaptics_rmi4_bus_exit();
		synaptics_bus_registered = false;
	}
	tpd_driver_remove(&synaptics_dsx_mtk_driver);
}
