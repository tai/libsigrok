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

#include <config.h>
#include <inttypes.h>
#include <math.h>
#include <string.h>
#include <libusb.h>
#include "protocol.h"

static const uint32_t scanopts[] = {
	SR_CONF_CONN,
};

static const uint32_t drvopts[] = {
	SR_CONF_OSCILLOSCOPE,
};

static const uint32_t devopts[] = {
	SR_CONF_CONN | SR_CONF_GET,
	SR_CONF_DEVICE_MODE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_SAMPLERATE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_RANGE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_MSEC | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_CONTINUOUS | SR_CONF_GET | SR_CONF_SET,
};

static const char *channel_names[] = {
	"AI0", "AI1", "AI2", "AI3", "AI4", "AI5", "AI6", "AI7",
};

static const char *device_modes[] = {
	"RSE", "DIFF",
};

static const char *range_values[] = {
	"20", "10", "5", "4", "2.5", "2", "1.25", "1",
};

static const char *rse_range_values[] = {
	"10",
};

/*
 * Candidate user-visible sample rates.  The hardware produces one row every
 * 50 us * nch (aggregate 20 kS/s); the active rate must be an integer
 * decimation of that row rate (within rounding to whole Hz).  The actual
 * list is filtered for the currently enabled channel count in config_list().
 */
static const uint64_t samplerate_candidates[] = {
	1, 2, 4, 5, 8, 10, 16, 20, 25, 40, 50, 80, 100, 125, 200, 250, 333,
	500, 625, 1000, 1250, 2000, 2500, 3333, 4000, 5000, 6667, 10000,
	20000,
};

static int enabled_channel_count(const struct dev_context *devc)
{
	int i, n = 0;

	for (i = 0; i < NI_USB6008_NUM_CHANNELS; i++) {
		if (devc->ch[i] && devc->ch[i]->enabled)
			n++;
	}
	/* No channel selected yet (or all disabled): use the 8-channel rate. */
	return n ? n : NI_USB6008_NUM_CHANNELS;
}

static int mode_idx_from_gvariant(GVariant *data)
{
	const char *s;

	if (!data || !g_variant_is_of_type(data, G_VARIANT_TYPE_STRING))
		return -1;
	s = g_variant_get_string(data, NULL);
	if (!g_ascii_strcasecmp(s, "rse") ||
	    !g_ascii_strcasecmp(s, "se") ||
	    !g_ascii_strcasecmp(s, "single-ended") ||
	    !g_ascii_strcasecmp(s, "single_ended"))
		return NI_USB6008_MODE_RSE;
	if (!g_ascii_strcasecmp(s, "diff") ||
	    !g_ascii_strcasecmp(s, "differential"))
		return NI_USB6008_MODE_DIFF;
	return -1;
}

static int current_native_rate(const struct dev_context *devc,
			       uint64_t *rate)
{
	return ni_usb6008_rate_to_decim(enabled_channel_count(devc), 0,
					NULL, rate);
}

static int config_get(uint32_t key, GVariant **data,
		      const struct sr_dev_inst *sdi,
		      const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t rate;

	if (!sdi || !sdi->priv || cg)
		return SR_ERR_ARG;
	devc = sdi->priv;

	switch (key) {
	case SR_CONF_CONN:
		*data = g_variant_new_string(sdi->connection_id ?: "");
		break;
	case SR_CONF_DEVICE_MODE:
		*data = g_variant_new_string(device_modes[devc->device_mode]);
		break;
	case SR_CONF_SAMPLERATE:
		if (devc->samplerate) {
			rate = devc->samplerate;
		} else if (current_native_rate(devc, &rate) != SR_OK) {
			rate = 0;
		}
		*data = g_variant_new_uint64(rate);
		break;
	case SR_CONF_RANGE:
		if (devc->device_mode == NI_USB6008_MODE_RSE)
			*data = g_variant_new_string(rse_range_values[0]);
		else
			*data = g_variant_new_string(
				range_values[devc->range_idx]);
		break;
	case SR_CONF_LIMIT_SAMPLES:
	case SR_CONF_LIMIT_MSEC:
		return sr_sw_limits_config_get(&devc->limits, key, data);
	case SR_CONF_CONTINUOUS:
		*data = g_variant_new_boolean(devc->continuous);
		break;
	default:
		return SR_ERR_NA;
	}
	return SR_OK;
}

static int config_set(uint32_t key, GVariant *data,
		      const struct sr_dev_inst *sdi,
		      const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t rate;
	int idx;

	if (!sdi || !sdi->priv || cg)
		return SR_ERR_ARG;
	devc = sdi->priv;
	if (devc->acq_active)
		return SR_ERR;

	switch (key) {
	case SR_CONF_DEVICE_MODE:
		idx = mode_idx_from_gvariant(data);
		if (idx < 0)
			return SR_ERR_ARG;
		devc->device_mode = idx;
		if (idx == NI_USB6008_MODE_RSE)
			devc->range_idx = 1;	/* RSE is fixed +/-10 V */
		break;
	case SR_CONF_SAMPLERATE:
		rate = g_variant_get_uint64(data);
		if (rate < 1 || rate > NI_USB6008_HW_AGGREGATE_RATE)
			return SR_ERR_ARG;
		devc->samplerate = rate;
		break;
	case SR_CONF_RANGE:
		idx = std_str_idx(data, ARRAY_AND_SIZE(range_values));
		if (idx < 0)
			return SR_ERR_ARG;
		if (devc->device_mode == NI_USB6008_MODE_RSE && idx != 1) {
			sr_err("RSE mode only supports the +/-10 V range.");
			return SR_ERR_ARG;
		}
		devc->range_idx = idx;
		break;
	case SR_CONF_LIMIT_SAMPLES:
	case SR_CONF_LIMIT_MSEC:
		return sr_sw_limits_config_set(&devc->limits, key, data);
	case SR_CONF_CONTINUOUS:
		devc->continuous = g_variant_get_boolean(data);
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_channel_set(const struct sr_dev_inst *sdi,
			      struct sr_channel *ch, unsigned int changes)
{
	(void)sdi;
	(void)ch;
	(void)changes;
	return SR_OK;
}

static int config_list(uint32_t key, GVariant **data,
		       const struct sr_dev_inst *sdi,
		       const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t valid[ARRAY_SIZE(samplerate_candidates) + 1];
	uint64_t native = 0;
	unsigned int i, n = 0;

	if (cg)
		return SR_ERR_NA;

	switch (key) {
	case SR_CONF_SCAN_OPTIONS:
	case SR_CONF_DEVICE_OPTIONS:
		return STD_CONFIG_LIST(key, data, sdi, cg, scanopts,
				       drvopts, devopts);
	default:
		break;
	}
	if (!sdi || !sdi->priv)
		return SR_ERR_ARG;
	devc = sdi->priv;

	switch (key) {
	case SR_CONF_DEVICE_MODE:
		*data = g_variant_new_strv(ARRAY_AND_SIZE(device_modes));
		break;
	case SR_CONF_SAMPLERATE:
		(void)current_native_rate(devc, &native);
		for (i = 0; i < ARRAY_SIZE(samplerate_candidates); i++) {
			uint64_t decim, actual;

			if (ni_usb6008_rate_to_decim(
				    enabled_channel_count(devc),
				    samplerate_candidates[i],
				    &decim, &actual) == SR_OK)
				valid[n++] = actual;
		}
		if (native) {
			gboolean found = FALSE;

			for (i = 0; i < n; i++) {
				if (valid[i] == native) {
					found = TRUE;
					break;
				}
			}
			if (!found)
				valid[n++] = native;
		}
		/* Keep the list ascending for consistent UI ordering. */
		for (i = 1; i < n; i++) {
			uint64_t v = valid[i];
			unsigned int j = i;

			while (j > 0 && valid[j - 1] > v) {
				valid[j] = valid[j - 1];
				j--;
			}
			valid[j] = v;
		}
		*data = std_gvar_samplerates(valid, n);
		break;
	case SR_CONF_RANGE:
		if (devc->device_mode == NI_USB6008_MODE_RSE)
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(rse_range_values));
		else
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(range_values));
		break;
	default:
		return SR_ERR_NA;
	}
	return SR_OK;
}

static GSList *scan(struct sr_dev_driver *di, GSList *options)
{
	struct drv_context *drvc = di->context;
	struct sr_config *src;
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	struct libusb_device_descriptor des;
	libusb_device **devlist;
	GSList *devices = NULL, *l, *conn_devices = NULL;
	const char *conn = NULL;
	int i, ret;

	for (l = options; l; l = l->next) {
		src = l->data;
		if (src->key == SR_CONF_CONN)
			conn = g_variant_get_string(src->data, NULL);
	}

	if (conn) {
		conn_devices = sr_usb_find(drvc->sr_ctx->libusb_ctx, conn);
		if (!conn_devices)
			return std_scan_complete(di, NULL);
	}

	if (libusb_get_device_list(drvc->sr_ctx->libusb_ctx, &devlist) < 0)
		goto out;

	for (i = 0; devlist[i]; i++) {
		uint8_t bus, addr;
		gboolean is_6009;
		char serial[64];
		libusb_device_handle *hdl = NULL;
		int ci;

		if (libusb_get_device_descriptor(devlist[i], &des) < 0)
			continue;
		if (des.idVendor != NI_USB6008_VID ||
		    (des.idProduct != NI_USB6008_PID &&
		     des.idProduct != NI_USB6009_PID))
			continue;

		is_6009 = des.idProduct == NI_USB6009_PID;
		bus = libusb_get_bus_number(devlist[i]);
		addr = libusb_get_device_address(devlist[i]);
		if (conn) {
			gboolean found = FALSE;

			for (l = conn_devices; l; l = l->next) {
				struct sr_usb_dev_inst *w = l->data;

				if (w->bus == bus && w->address == addr) {
					found = TRUE;
					break;
				}
			}
			if (!found)
				continue;
		}

		sdi = g_malloc0(sizeof(*sdi));
		sdi->status = SR_ST_INACTIVE;
		sdi->inst_type = SR_INST_USB;
		sdi->vendor = g_strdup("National Instruments");
		sdi->model = g_strdup(is_6009 ? "USB-6009" : "USB-6008");
		sdi->connection_id = g_strdup_printf("d:%u/%u", bus, addr);

		serial[0] = '\0';
		ret = libusb_open(devlist[i], &hdl);
		if (ret == 0 && hdl) {
			ret = libusb_get_string_descriptor_ascii(
				hdl, des.iSerialNumber,
				(unsigned char *)serial, sizeof(serial));
			libusb_close(hdl);
			if (ret > 0)
				sdi->serial_num = g_strdup(serial);
		}

		usb = sr_usb_dev_inst_new(bus, addr, NULL);
		sdi->conn = usb;

		devc = g_malloc0(sizeof(*devc));
		devc->usb = usb;
		devc->is_6009 = is_6009;
		devc->device_mode = NI_USB6008_MODE_RSE;
		devc->samplerate = 0;	/* automatic native rate */
		devc->range_idx = 1;	/* +/-10 V */
		devc->continuous = TRUE;
		sr_sw_limits_init(&devc->limits);

		for (ci = 0; ci < NI_USB6008_NUM_CHANNELS; ci++) {
			struct sr_channel *ch;

			ch = sr_channel_new(sdi, ci, SR_CHANNEL_ANALOG, TRUE,
					    channel_names[ci]);
			devc->ch[ci] = ch;
		}
		sdi->priv = devc;
		devices = g_slist_append(devices, sdi);
	}
	libusb_free_device_list(devlist, 1);

out:
	g_slist_free_full(conn_devices,
			  (GDestroyNotify)sr_usb_dev_inst_free);
	return std_scan_complete(di, devices);
}

static int dev_open(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	struct sr_usb_dev_inst *usb = sdi->conn;
	struct drv_context *drvc = sdi->driver->context;
	int ret;

	if (devc->opened)
		return SR_OK;

	devc->usb = usb;
	ret = sr_usb_open(drvc->sr_ctx->libusb_ctx, usb);
	if (ret != SR_OK)
		return ret;

	ret = libusb_kernel_driver_active(usb->devhdl, 0);
	if (ret == 1) {
		ret = libusb_detach_kernel_driver(usb->devhdl, 0);
		if (ret == 0)
			devc->kernel_detached = TRUE;
	}
	ret = libusb_claim_interface(usb->devhdl, 0);
	if (ret != 0) {
		sr_err("Failed to claim NI USB-6008 interface 0: %s.",
		       libusb_error_name(ret));
		if (devc->kernel_detached) {
			(void)libusb_attach_kernel_driver(usb->devhdl, 0);
			devc->kernel_detached = FALSE;
		}
		sr_usb_close(usb);
		return SR_ERR;
	}
	devc->opened = TRUE;
	return SR_OK;
}

static void ni_usb6008_finish(const struct sr_dev_inst *sdi,
			      gboolean send_end)
{
	struct dev_context *devc = sdi->priv;
	struct drv_context *drvc = sdi->driver->context;

	devc->acq_stopping = TRUE;
	devc->acq_active = FALSE;

	if (devc->ai_xfer && devc->xfer_pending) {
		int ret = libusb_cancel_transfer(devc->ai_xfer);
		int64_t deadline;

		if (ret != 0 && ret != LIBUSB_ERROR_NOT_FOUND)
			sr_dbg("Could not cancel AI transfer: %s.",
			       libusb_error_name(ret));
		deadline = g_get_monotonic_time() + 2 * G_USEC_PER_SEC;
		while (devc->xfer_pending &&
		       g_get_monotonic_time() < deadline) {
			struct timeval tv = { .tv_sec = 0, .tv_usec = 20000 };
			int r = libusb_handle_events_timeout(
				drvc->sr_ctx->libusb_ctx, &tv);

			if (r < 0)
				break;
		}
		if (devc->xfer_pending)
			sr_err("Timed out cancelling AI transfer; "
			       "leaving transfer allocated.");
	}

	if (!devc->xfer_pending) {
		if (devc->ai_xfer) {
			libusb_free_transfer(devc->ai_xfer);
			devc->ai_xfer = NULL;
		}
		g_free(devc->ai_buf);
		devc->ai_buf = NULL;
	}
	devc->xfer_done = FALSE;

	if (devc->ai_started) {
		(void)ni_usb6008_send_teardown(devc);
		devc->ai_started = FALSE;
	}
	if (devc->source_added) {
		usb_source_remove(sdi->session, drvc->sr_ctx);
		devc->source_added = FALSE;
	}
	if (send_end)
		std_session_send_df_end(sdi);

	devc->acq_finishing = FALSE;
	devc->acq_stopping = FALSE;
}

static int dev_close(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	struct sr_usb_dev_inst *usb = sdi->conn;

	if (!devc->opened)
		return SR_OK;

	if (devc->acq_active || devc->source_added || devc->ai_xfer)
		ni_usb6008_finish(sdi, FALSE);

	libusb_release_interface(usb->devhdl, 0);
	if (devc->kernel_detached) {
		(void)libusb_attach_kernel_driver(usb->devhdl, 0);
		devc->kernel_detached = FALSE;
	}
	sr_usb_close(usb);
	devc->opened = FALSE;
	return SR_OK;
}

static int ni_usb6008_poll(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi = cb_data;
	struct dev_context *devc = sdi->priv;
	struct sr_dev_driver *di = sdi->driver;
	struct drv_context *drvc = di->context;
	int ret;

	(void)fd;
	(void)revents;

	if (!devc->acq_active)
		return G_SOURCE_REMOVE;

	if (devc->acq_stopping) {
		if (!devc->acq_finishing) {
			devc->acq_finishing = TRUE;
			ni_usb6008_finish(sdi, TRUE);
		}
		return G_SOURCE_REMOVE;
	}

	if (devc->xfer_pending) {
		struct timeval tv = { .tv_sec = 0, .tv_usec = 0 };

		ret = libusb_handle_events_timeout(drvc->sr_ctx->libusb_ctx,
						   &tv);
		if (ret < 0) {
			sr_err("USB event handling failed: %s.",
			       libusb_error_name(ret));
			devc->acq_stopping = TRUE;
		}
	}

	if (devc->xfer_done && !devc->acq_stopping) {
		devc->xfer_done = FALSE;
		/*
		 * The firmware terminates every AI bulk response with a
		 * zero-length packet.  When a following sample request is
		 * already in flight, the first transfer often completes with
		 * that ZLP; resubmit for the actual data without issuing
		 * another sample request.
		 */
		if (devc->xfer_status == LIBUSB_TRANSFER_COMPLETED &&
		    devc->xfer_actual == 0) {
			devc->zlp_count++;
			if (devc->zlp_count > 4) {
				sr_err("Too many zero-length AI transfers.");
				devc->acq_stopping = TRUE;
			} else {
				ret = ni_usb6008_submit_ai_transfer(devc);
				if (ret != SR_OK) {
					sr_err("Failed to resubmit AI transfer.");
					devc->acq_stopping = TRUE;
				}
			}
		} else {
			devc->zlp_count = 0;
			ret = ni_usb6008_process_ai_transfer(sdi);
			if (ret != SR_OK) {
				sr_err("Analog input acquisition failed.");
				devc->acq_stopping = TRUE;
			} else if (sr_sw_limits_check(&devc->limits)) {
				devc->acq_stopping = TRUE;
			}

			if (!devc->acq_stopping) {
				ret = ni_usb6008_send_sample_request(
					devc, (uint32_t)devc->chunk_rows);
				if (ret == SR_OK)
					ret = ni_usb6008_submit_ai_transfer(devc);
				if (ret != SR_OK) {
					sr_err("Failed to queue next AI batch.");
					devc->acq_stopping = TRUE;
				}
			}
		}
	}

	if (devc->acq_stopping) {
		if (!devc->acq_finishing) {
			devc->acq_finishing = TRUE;
			ni_usb6008_finish(sdi, TRUE);
		}
		return G_SOURCE_REMOVE;
	}
	return G_SOURCE_CONTINUE;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	struct sr_dev_driver *di = sdi->driver;
	struct drv_context *drvc = di->context;
	uint64_t decim, rate;
	int nch = 0, i, ret;

	if (!devc->opened)
		return SR_ERR_DEV_CLOSED;
	if (devc->acq_active)
		return SR_ERR;

	for (i = 0; i < NI_USB6008_NUM_CHANNELS; i++) {
		if (devc->ch[i] && devc->ch[i]->enabled)
			devc->active_ch[nch++] = i;
	}
	if (nch == 0) {
		sr_err("At least one analog input channel must be enabled.");
		return SR_ERR_ARG;
	}
	if (devc->device_mode == NI_USB6008_MODE_DIFF) {
		for (i = 0; i < nch; i++) {
			if (devc->active_ch[i] >= NI_USB6008_NUM_DIFF_CHANNELS) {
				sr_err("DIFF mode supports only AI0..AI3 "
				       "(differential pairs AI0-AI4 .. "
				       "AI3-AI7).");
				return SR_ERR_ARG;
			}
		}
		if (devc->range_idx < 0 ||
		    devc->range_idx >= NI_USB6008_NUM_RANGES)
			return SR_ERR_ARG;
		devc->range_mv = ni_usb6008_range_mv[devc->range_idx];
	} else {
		devc->range_mv = 10000;
	}
	devc->active_range = devc->range_mv / 1000.0;

	for (i = 0; i < nch; i++) {
		devc->active_mode[i] =
			devc->device_mode == NI_USB6008_MODE_RSE ? 0x02 : 0x00;
	}
	devc->active_count = nch;

	ret = ni_usb6008_rate_to_decim(nch, devc->samplerate,
				       &decim, &rate);
	if (ret != SR_OK) {
		uint64_t native = 0;

		(void)ni_usb6008_rate_to_decim(nch, 0, NULL, &native);
		sr_err("Requested sample rate %" PRIu64 " Hz is not an "
		       "integer decimation of the %.3f Hz hardware row rate "
		       "for %d channel%s (native %" PRIu64 " Hz).",
		       devc->samplerate,
		       (double)NI_USB6008_HW_AGGREGATE_RATE / nch,
		       nch, nch == 1 ? "" : "s", native);
		return SR_ERR_ARG;
	}
	devc->decim = decim;
	devc->rate = rate;

	devc->chunk_rows = NI_USB6008_MAX_RESPONSE_BYTES /
			   (2u * (uint64_t)nch);
	if (devc->chunk_rows > NI_USB6008_MAX_SAMPLES_PER_REQ)
		devc->chunk_rows = NI_USB6008_MAX_SAMPLES_PER_REQ;
	if (devc->chunk_rows < 1) {
		sr_err("Too many channels for one sample request.");
		return SR_ERR_ARG;
	}
	devc->chunk_bytes = 2u * (size_t)nch * (size_t)devc->chunk_rows;

	devc->ai_xfer = libusb_alloc_transfer(0);
	devc->ai_buf = g_try_malloc(devc->chunk_bytes);
	if (!devc->ai_xfer || !devc->ai_buf) {
		sr_err("Failed to allocate AI transfer resources.");
		if (devc->ai_xfer) {
			libusb_free_transfer(devc->ai_xfer);
			devc->ai_xfer = NULL;
		}
		g_free(devc->ai_buf);
		devc->ai_buf = NULL;
		return SR_ERR_MALLOC;
	}

	ret = ni_usb6008_send_ai_setup(devc, devc->active_ch,
				       devc->active_mode, nch,
				       devc->range_mv);
	if (ret != SR_OK) {
		sr_err("Failed to configure analog inputs.");
		libusb_free_transfer(devc->ai_xfer);
		devc->ai_xfer = NULL;
		g_free(devc->ai_buf);
		devc->ai_buf = NULL;
		return ret;
	}
	devc->ai_started = TRUE;

	devc->xfer_pending = FALSE;
	devc->xfer_done = FALSE;
	devc->zlp_count = 0;
	devc->acq_stopping = FALSE;
	devc->acq_finishing = FALSE;
	devc->acq_active = TRUE;
	devc->hw_row_index = 0;
	devc->next_emit_hw = 0;
	sr_sw_limits_acquisition_start(&devc->limits);

	ret = ni_usb6008_send_sample_request(devc,
					     (uint32_t)devc->chunk_rows);
	if (ret != SR_OK) {
		ni_usb6008_finish(sdi, FALSE);
		return ret;
	}
	ret = ni_usb6008_submit_ai_transfer(devc);
	if (ret != SR_OK) {
		ni_usb6008_finish(sdi, FALSE);
		return ret;
	}

	ret = std_session_send_df_header(sdi);
	if (ret != SR_OK) {
		ni_usb6008_finish(sdi, FALSE);
		return ret;
	}
	ret = sr_session_send_meta(sdi, SR_CONF_SAMPLERATE,
				   g_variant_new_uint64(devc->rate));
	if (ret != SR_OK) {
		ni_usb6008_finish(sdi, TRUE);
		return ret;
	}
	ret = usb_source_add(sdi->session, drvc->sr_ctx, 5,
			     ni_usb6008_poll, (gpointer)(uintptr_t)sdi);
	if (ret != SR_OK) {
		sr_err("Failed to add USB event source.");
		ni_usb6008_finish(sdi, TRUE);
		return ret;
	}
	devc->source_added = TRUE;

	sr_info("Acquiring %d channel%s (%s, +/-%g V) at %" PRIu64 " Hz "
		"(hardware row rate %.3f Hz, decimation %" PRIu64 "), "
		"%s.",
		nch, nch == 1 ? "" : "s",
		devc->device_mode == NI_USB6008_MODE_RSE ? "RSE" : "DIFF",
		devc->active_range, devc->rate,
		(double)NI_USB6008_HW_AGGREGATE_RATE / nch,
		devc->decim,
		devc->limits.limit_samples ? "sample-limited" : "unlimited");
	return SR_OK;
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;

	if (!devc->acq_active)
		return SR_OK;
	devc->acq_stopping = TRUE;
	return SR_OK;
}

static struct sr_dev_driver ni_usb6008_driver_info = {
	.name = "ni-usb6008",
	.longname = "National Instruments USB-6008/6009",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = std_dev_clear,
	.config_get = config_get,
	.config_set = config_set,
	.config_channel_set = config_channel_set,
	.config_list = config_list,
	.dev_open = dev_open,
	.dev_close = dev_close,
	.dev_acquisition_start = dev_acquisition_start,
	.dev_acquisition_stop = dev_acquisition_stop,
	.context = NULL,
};
SR_REGISTER_DEV_DRIVER(ni_usb6008_driver_info);
