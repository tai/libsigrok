/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2026 Taisuke Yamada <tai@users.noreply.github.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef LIBSIGROK_HARDWARE_WCA_MINI_PROTOCOL_H
#define LIBSIGROK_HARDWARE_WCA_MINI_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <libusb.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"

#define LOG_PREFIX "wca-mini"

#define WCA_MINI_VID			0x0dbc
#define WCA_MINI_PID			0x0006

#define WCA_MINI_SAMPLERATE		102400
#define WCA_MINI_NUM_CHANNELS		6
#define WCA_MINI_SG_CHANNEL		6

#define WCA_MINI_AI_EP			0x82
#define WCA_MINI_AI_XFER_SIZE		262144
#define WCA_MINI_AI_RECORD_SIZE		32
#define WCA_MINI_AI_NUM_XFERS		4
#define WCA_MINI_AI_DROP_RECORDS	64
#define WCA_MINI_AI_MAX_CLUSTER_DEV	131072
#define WCA_MINI_REORDER_WINDOW		32768
#define WCA_MINI_FLUSH_BATCH		4096

#define WCA_MINI_SG_EP			0x08
#define WCA_MINI_SG_XFER_SIZE		65532
#define WCA_MINI_SG_CHUNK_SAMPLES	10922
#define WCA_MINI_SG_NUM_XFERS		2

#define WCA_MINI_SG_CAL_OFFSET		0.00010800000000010802
#define WCA_MINI_SG_CAL_GAIN		(-3.2979587671707604e-07)
#define WCA_MINI_SG_CODE_MIN		(-8388608)
#define WCA_MINI_SG_CODE_MAX		8388607

#define WCA_MINI_CAL_ROWS		4	/* 0.141, 1.414, 14.142, EXT_20V */
#define WCA_MINI_CAL_COLS		6	/* ch1..4, EXT, MIC */

enum wca_mini_coupling {
	WCA_MINI_COUPLING_AC = 0,
	WCA_MINI_COUPLING_DC,
	WCA_MINI_COUPLING_ICP,
};

enum wca_mini_waveform {
	WCA_MINI_WAVE_SINE = 0,
	WCA_MINI_WAVE_SQUARE,
	WCA_MINI_WAVE_TRIANGLE,
	WCA_MINI_WAVE_SAWTOOTH,
	WCA_MINI_WAVE_DC,
	WCA_MINI_WAVE_NOISE,
};

struct wca_mini_cal {
	gboolean valid;
	double gain[WCA_MINI_CAL_ROWS][WCA_MINI_CAL_COLS];
	double offset[WCA_MINI_CAL_ROWS][WCA_MINI_CAL_COLS];
};

struct wca_mini_raw_rec {
	uint32_t counter;
	int32_t val[WCA_MINI_NUM_CHANNELS];
};

struct wca_mini_rec {
	uint64_t ext;
	int32_t val[WCA_MINI_NUM_CHANNELS];
};

struct dev_context;

struct wca_mini_sg_slot {
	struct dev_context *devc;
	int index;
	gboolean active;
};

struct dev_context {
	struct sr_usb_dev_inst *usb;
	struct sr_channel *ch[WCA_MINI_NUM_CHANNELS + 1];
	gboolean opened;
	struct wca_mini_cal cal;

	/* Software input configuration. */
	int range_idx[4];		/* 0=0.141, 1=1.414, 2=14.142 */
	int coupling_idx[4];		/* AC / DC / ICP */
	int ext_coupling_idx;		/* AC / DC */
	double dc_offset[WCA_MINI_NUM_CHANNELS];
	int mic_volume;
	gboolean hpf[3];

	/* Front-end state last written to hardware. */
	int cur_range_idx[4];
	int cur_coupling_idx[4];
	int cur_ext_coupling_idx;
	uint16_t cur_ac;
	uint16_t cur_dc;
	uint16_t cur_icp;
	uint16_t cur_mask4060;
	uint16_t cur_ext;
	uint8_t cur_volume;

	/* Signal generator configuration. */
	gboolean sg_enabled;
	int sg_waveform;
	double sg_freq;
	double sg_amp;
	double sg_offset;
	double sg_phase_deg;
	double sg_duty;

	/* Host-side analog trigger configuration. */
	int trig_source;	/* 0=none, 1..6=ch1..4/EXT/MIC */
	int trig_slope;		/* 0=rising, 1=falling */
	double trig_level;
	uint64_t capture_ratio;	/* pre-trigger percentage, 0..100 */

	/* Acquisition state. */
	struct sr_sw_limits limits;
	gboolean continuous;
	gboolean acq_active;
	gboolean acq_stopping;
	gboolean acq_finishing;
	gboolean source_added;
	gboolean ai_started;
	gboolean sg_started;
	gboolean sg_only;
	gboolean xfer_error;

	/* Trigger streaming state. */
	gboolean trig_enabled;
	gboolean trig_fired;
	gboolean trig_have_prev;
	double trig_prev;
	struct wca_mini_rec *trig_pre;
	guint trig_pre_cap;
	guint trig_pre_head;
	guint trig_pre_fill;

	/* Analog input streaming. */
	struct libusb_transfer *in_xfers[WCA_MINI_AI_NUM_XFERS];
	uint8_t *in_bufs[WCA_MINI_AI_NUM_XFERS];
	gboolean in_active[WCA_MINI_AI_NUM_XFERS];
	int in_pending;
	GArray *pending;
	gboolean pending_sorted;
	gboolean have_anchor;
	uint64_t anchor_ext;
	gboolean have_emitted;
	uint64_t last_emitted_ext;
	uint64_t max_ext;
	gboolean first_block;

	/* Signal generator streaming. */
	struct libusb_transfer *out_xfers[WCA_MINI_SG_NUM_XFERS];
	uint8_t *out_bufs[WCA_MINI_SG_NUM_XFERS];
	struct wca_mini_sg_slot sg_slots[WCA_MINI_SG_NUM_XFERS];
	int out_pending;
	uint64_t sg_generated;
	uint64_t sg_played;
	uint64_t sg_target;
	double sg_phase;
	GRand *rng;
};

/* Control and register access. */
SR_PRIV int wca_mini_ctrl_out(struct dev_context *devc, uint8_t bm,
			      uint8_t breq, uint16_t wval, uint16_t widx,
			      const uint8_t *data, uint16_t len);
SR_PRIV int wca_mini_ctrl_in(struct dev_context *devc, uint8_t bm,
			     uint8_t breq, uint16_t wval, uint16_t widx,
			     uint8_t *data, uint16_t len);
SR_PRIV int wca_mini_read_status(struct dev_context *devc, uint8_t status[4]);
SR_PRIV int wca_mini_read_reg(struct dev_context *devc, uint16_t addr,
			      uint16_t *val);
SR_PRIV int wca_mini_write_reg(struct dev_context *devc, uint16_t addr,
			       uint16_t val);
SR_PRIV int wca_mini_i2c_write(struct dev_context *devc, uint16_t widx,
			       const uint8_t *data, uint16_t len);
SR_PRIV int wca_mini_read_mic_volume(struct dev_context *devc, int *volume);
SR_PRIV int wca_mini_set_output_state(struct dev_context *devc,
				      gboolean enable);
SR_PRIV int wca_mini_start_acq(struct dev_context *devc);
SR_PRIV int wca_mini_stop_acq(struct dev_context *devc);
SR_PRIV int wca_mini_is_initialized(struct dev_context *devc,
				    gboolean *initialized);
SR_PRIV int wca_mini_init_sequence(struct dev_context *devc);
SR_PRIV void wca_mini_mark_baseline(struct dev_context *devc);
SR_PRIV int wca_mini_apply_default_regs(struct dev_context *devc);
SR_PRIV int wca_mini_apply_input_config(struct dev_context *devc);
SR_PRIV int wca_mini_apply_hpf(struct dev_context *devc);
SR_PRIV int wca_mini_load_calibration(struct dev_context *devc);

/* Acquisition glue. */
SR_PRIV int wca_mini_prepare_ai(struct dev_context *devc);
SR_PRIV int wca_mini_submit_ai(struct dev_context *devc);
SR_PRIV void wca_mini_cancel_ai(struct dev_context *devc);
SR_PRIV void wca_mini_free_ai(struct dev_context *devc);
SR_PRIV void wca_mini_reset_ai_state(struct dev_context *devc);
SR_PRIV int wca_mini_process_pending(const struct sr_dev_inst *sdi,
				     gboolean final);
SR_PRIV int wca_mini_prepare_trigger(struct dev_context *devc);
SR_PRIV void wca_mini_free_trigger(struct dev_context *devc);

SR_PRIV int wca_mini_prepare_sg(struct dev_context *devc);
SR_PRIV int wca_mini_submit_sg(struct dev_context *devc);
SR_PRIV void wca_mini_cancel_sg(struct dev_context *devc);
SR_PRIV void wca_mini_free_sg(struct dev_context *devc);
SR_PRIV void wca_mini_stop_sg_idle(struct dev_context *devc);
SR_PRIV void wca_mini_fill_sg_chunk(struct dev_context *devc, uint8_t *buf,
				    size_t samples);
SR_PRIV void wca_mini_fill_ao_idle(uint8_t *buf, size_t samples);

#endif
