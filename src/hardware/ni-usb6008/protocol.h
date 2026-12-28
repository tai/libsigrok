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

#ifndef LIBSIGROK_HARDWARE_NI_USB6008_PROTOCOL_H
#define LIBSIGROK_HARDWARE_NI_USB6008_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <libusb.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"

#define LOG_PREFIX "ni-usb6008"

#define NI_USB6008_VID			0x3923
#define NI_USB6008_PID			0x717a
#define NI_USB6009_PID			0x717b

#define NI_USB6008_NUM_CHANNELS		8
#define NI_USB6008_NUM_DIFF_CHANNELS	4
#define NI_USB6008_EP_CMD_OUT		0x01
#define NI_USB6008_EP_CTRL_IN		0x81
#define NI_USB6008_EP_AI_IN		0x82

#define NI_USB6008_HW_AGGREGATE_RATE	20000ULL
#define NI_USB6008_MAX_RESPONSE_BYTES	4096
#define NI_USB6008_MAX_SAMPLES_PER_REQ	1024

#define NI_USB6008_CMD_TIMEOUT_MS	1000
#define NI_USB6008_AI_TIMEOUT_MS	5000

#define NI_USB6008_ACK_LEN		12
#define NI_USB6008_MAX_PACKET_LEN	64

enum ni_usb6008_mode {
	NI_USB6008_MODE_RSE = 0,
	NI_USB6008_MODE_DIFF = 1,
};

/* Differential input ranges, in millivolts full scale (+/-). */
#define NI_USB6008_NUM_RANGES		8
extern const int ni_usb6008_range_mv[NI_USB6008_NUM_RANGES];

struct dev_context {
	struct sr_usb_dev_inst *usb;
	struct sr_channel *ch[NI_USB6008_NUM_CHANNELS];
	gboolean opened;
	gboolean kernel_detached;
	gboolean is_6009;

	int device_mode;		/* enum ni_usb6008_mode */
	uint64_t samplerate;		/* 0 = automatic (native) */
	int range_idx;			/* index into ni_usb6008_range_mv */
	gboolean continuous;

	struct sr_sw_limits limits;

	/* Acquisition state. */
	gboolean acq_active;
	gboolean acq_stopping;
	gboolean acq_finishing;
	gboolean source_added;
	gboolean ai_started;
	gboolean xfer_pending;
	gboolean xfer_done;
	int xfer_status;
	int xfer_actual;
	int zlp_count;

	int active_count;
	int active_ch[NI_USB6008_NUM_CHANNELS];
	int active_mode[NI_USB6008_NUM_CHANNELS];
	double active_range;
	int range_mv;
	uint64_t decim;
	uint64_t rate;
	uint64_t chunk_rows;
	size_t chunk_bytes;

	uint64_t hw_row_index;
	uint64_t next_emit_hw;

	struct libusb_transfer *ai_xfer;
	uint8_t *ai_buf;
};

SR_PRIV int ni_usb6008_rate_to_decim(int nch, uint64_t requested,
				     uint64_t *decim, uint64_t *actual_rate);
SR_PRIV int ni_usb6008_write_command(struct dev_context *devc,
				     const uint8_t *buf, size_t len);
SR_PRIV int ni_usb6008_read_response(struct dev_context *devc,
				     uint8_t *buf, size_t bufsize,
				     size_t *actual);
SR_PRIV int ni_usb6008_exec_ack(struct dev_context *devc,
				const uint8_t *packet, size_t len,
				const char *what);
SR_PRIV int ni_usb6008_send_ai_setup(struct dev_context *devc,
				     const int *channels, const int *modes,
				     int nch, int range_mv);
SR_PRIV int ni_usb6008_send_teardown(struct dev_context *devc);
SR_PRIV int ni_usb6008_send_sample_request(struct dev_context *devc,
					   uint32_t count);
SR_PRIV int ni_usb6008_submit_ai_transfer(struct dev_context *devc);
SR_PRIV int ni_usb6008_process_ai_transfer(const struct sr_dev_inst *sdi);
SR_PRIV double ni_usb6008_raw_to_volts(const struct dev_context *devc,
				      uint16_t raw);

#endif
