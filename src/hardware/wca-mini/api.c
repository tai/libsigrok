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
#include <math.h>
#include <string.h>
#include <libusb.h>
#include "protocol.h"

static const uint32_t scanopts[] = {
	SR_CONF_CONN,
};

static const uint32_t drvopts[] = {
	SR_CONF_OSCILLOSCOPE,
	SR_CONF_SIGNAL_GENERATOR,
};

static const uint32_t devopts[] = {
	SR_CONF_CONN | SR_CONF_GET,
	SR_CONF_SAMPLERATE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_MSEC | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_CONTINUOUS | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_CAPTURE_RATIO | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_TRIGGER_SOURCE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_SLOPE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_LEVEL | SR_CONF_GET | SR_CONF_SET,
};

static const uint32_t devopts_cg_bnc[] = {
	SR_CONF_RANGE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_COUPLING | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_OFFSET | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_FILTER | SR_CONF_GET | SR_CONF_SET,
};

static const uint32_t devopts_cg_ext[] = {
	SR_CONF_RANGE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_COUPLING | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_OFFSET | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_FILTER | SR_CONF_GET | SR_CONF_SET,
};

static const uint32_t devopts_cg_mic[] = {
	SR_CONF_VOLUME | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_FILTER | SR_CONF_GET | SR_CONF_SET,
};

static const uint32_t devopts_cg_sg[] = {
	SR_CONF_ENABLED | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_PATTERN_MODE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_OUTPUT_FREQUENCY | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_AMPLITUDE | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_OFFSET | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_PHASE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_DUTY_CYCLE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
};

static const uint64_t samplerates[] = {
	WCA_MINI_SAMPLERATE,
};

static const char *channel_names[] = {
	"ch1", "ch2", "ch3", "ch4", "EXT", "MIC", "OUT",
};

static const char *range_values[] = {
	"0.141", "1.414", "14.142",
};

static const char *ext_range_values[] = {
	"20",
};

static const char *bnc_coupling_values[] = {
	"AC", "DC", "ICP",
};

static const char *ext_coupling_values[] = {
	"AC", "DC",
};

static const char *waveform_values[] = {
	"sine", "square", "triangle", "sawtooth", "dc", "white",
};

static const char *trigger_source_values[] = {
	"none", "ch1", "ch2", "ch3", "ch4", "EXT", "MIC",
};

static const char *trigger_slope_values[] = {
	"r", "f",
};

enum wca_group_type {
	WCA_GRP_BNC,
	WCA_GRP_EXT,
	WCA_GRP_MIC,
	WCA_GRP_SG,
};

/* Returns -1 for global (cg == NULL), 0..3 for ch1..ch4, 4 EXT, 5 MIC,
 * 6 SG, -2 for an unknown group. */
static int wca_group_index(const struct sr_channel_group *cg)
{
	if (!cg)
		return -1;
	if (!strcmp(cg->name, "ch1"))
		return 0;
	if (!strcmp(cg->name, "ch2"))
		return 1;
	if (!strcmp(cg->name, "ch3"))
		return 2;
	if (!strcmp(cg->name, "ch4"))
		return 3;
	if (!strcmp(cg->name, "EXT"))
		return 4;
	if (!strcmp(cg->name, "MIC"))
		return 5;
	if (!strcmp(cg->name, "SG"))
		return 6;
	return -2;
}

static enum wca_group_type wca_group_type(const struct sr_channel_group *cg)
{
	int idx = wca_group_index(cg);

	if (idx == 6)
		return WCA_GRP_SG;
	if (idx == 5)
		return WCA_GRP_MIC;
	if (idx == 4)
		return WCA_GRP_EXT;
	return WCA_GRP_BNC;
}

static int wca_str_idx_ci(GVariant *data, const char *const *values,
			  unsigned int n)
{
	const char *s;
	unsigned int i;

	if (!data || !g_variant_is_of_type(data, G_VARIANT_TYPE_STRING))
		return -1;
	s = g_variant_get_string(data, NULL);
	for (i = 0; i < n; i++) {
		if (!g_ascii_strcasecmp(s, values[i]))
			return (int)i;
	}
	return -1;
}

/* Accept wca-shell coupling spellings while storing the hardware state. */
static int wca_trigger_slope_idx(GVariant *data)
{
	const char *s;

	if (!data || !g_variant_is_of_type(data, G_VARIANT_TYPE_STRING))
		return -1;
	s = g_variant_get_string(data, NULL);
	if (!g_ascii_strcasecmp(s, "r") ||
	    !g_ascii_strcasecmp(s, "rising") ||
	    !g_ascii_strcasecmp(s, "rise") ||
	    !g_ascii_strcasecmp(s, "up") || !strcmp(s, "+"))
		return 0;
	if (!g_ascii_strcasecmp(s, "f") ||
	    !g_ascii_strcasecmp(s, "falling") ||
	    !g_ascii_strcasecmp(s, "fall") ||
	    !g_ascii_strcasecmp(s, "down") || !strcmp(s, "-"))
		return 1;
	return wca_str_idx_ci(data, trigger_slope_values,
			      ARRAY_SIZE(trigger_slope_values));
}

static int wca_coupling_idx_ci(GVariant *data, const char *const *values,
			       unsigned int n)
{
	const char *s;
	unsigned int i;

	if (!data || !g_variant_is_of_type(data, G_VARIANT_TYPE_STRING))
		return -1;
	s = g_variant_get_string(data, NULL);
	if (!g_ascii_strcasecmp(s, "DC_OFFSET") ||
	    !g_ascii_strcasecmp(s, "DCOFFSET")) {
		for (i = 0; i < n; i++) {
			if (!g_ascii_strcasecmp(values[i], "DC"))
				return (int)i;
		}
	}
	if (!g_ascii_strcasecmp(s, "ICP2MA")) {
		for (i = 0; i < n; i++) {
			if (!g_ascii_strcasecmp(values[i], "ICP"))
				return (int)i;
		}
	}
	return wca_str_idx_ci(data, values, n);
}

static void wca_clear_helper(struct dev_context *devc)
{
	if (!devc)
		return;
	if (devc->pending) {
		g_array_free(devc->pending, TRUE);
		devc->pending = NULL;
	}
	if (devc->rng) {
		g_rand_free(devc->rng);
		devc->rng = NULL;
	}
	wca_mini_free_trigger(devc);
	wca_mini_free_ai(devc);
	wca_mini_free_sg(devc);
}

static int dev_clear(const struct sr_dev_driver *di)
{
	return std_dev_clear_with_callback(di,
			(std_dev_clear_callback)wca_clear_helper);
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
	int i;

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
		struct sr_channel *ch;
		struct sr_channel_group *cg;
		int ci;

		if (libusb_get_device_descriptor(devlist[i], &des) < 0)
			continue;
		if (des.idVendor != WCA_MINI_VID ||
		    des.idProduct != WCA_MINI_PID)
			continue;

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
		sdi->vendor = g_strdup("A&D");
		sdi->model = g_strdup("AD3661 WCA mini");
		sdi->connection_id = g_strdup_printf("d:%u/%u", bus, addr);

		usb = sr_usb_dev_inst_new(bus, addr, NULL);
		sdi->conn = usb;

		devc = g_malloc0(sizeof(*devc));
		devc->usb = usb;
		devc->pending = g_array_new(FALSE, FALSE,
					    sizeof(struct wca_mini_rec));
		devc->pending_sorted = TRUE;
		devc->rng = g_rand_new();
		devc->first_block = TRUE;
		devc->in_pending = 0;
		devc->out_pending = 0;
		sr_sw_limits_init(&devc->limits);

		for (ci = 0; ci < 4; ci++) {
			devc->range_idx[ci] = 1;
			devc->coupling_idx[ci] = WCA_MINI_COUPLING_AC;
		}
		devc->ext_coupling_idx = WCA_MINI_COUPLING_AC;
		devc->mic_volume = 0x4f;
		devc->sg_enabled = FALSE;
		devc->sg_waveform = WCA_MINI_WAVE_SINE;
		devc->sg_freq = 1000.0;
		devc->sg_amp = 1.0;
		devc->sg_offset = 0.0;
		devc->sg_phase_deg = 0.0;
		devc->sg_duty = 0.5;
		devc->trig_source = 0;
		devc->trig_slope = 0;
		devc->trig_level = 0.0;
		devc->capture_ratio = 25;
		wca_mini_mark_baseline(devc);
		(void)wca_mini_load_calibration(devc);

		for (ci = 0; ci < WCA_MINI_NUM_CHANNELS; ci++) {
			ch = sr_channel_new(sdi, ci, SR_CHANNEL_ANALOG, TRUE,
					    channel_names[ci]);
			devc->ch[ci] = ch;
			cg = sr_channel_group_new(sdi, channel_names[ci], NULL);
			cg->channels = g_slist_append(cg->channels, ch);
		}
		ch = sr_channel_new(sdi, WCA_MINI_SG_CHANNEL,
				    SR_CHANNEL_ANALOG, FALSE, "OUT");
		devc->ch[WCA_MINI_SG_CHANNEL] = ch;
		cg = sr_channel_group_new(sdi, "SG", NULL);
		cg->channels = g_slist_append(cg->channels, ch);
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
	gboolean initialized = FALSE;
	int ret;

	if (devc->opened)
		return SR_OK;

	devc->usb = usb;
	ret = sr_usb_open(drvc->sr_ctx->libusb_ctx, usb);
	if (ret != SR_OK)
		return ret;

	ret = libusb_claim_interface(usb->devhdl, 0);
	if (ret != 0) {
		sr_err("Failed to claim WCAmini interface 0: %s.",
		       libusb_error_name(ret));
		sr_usb_close(usb);
		return SR_ERR;
	}

	devc->opened = TRUE;
	(void)wca_mini_load_calibration(devc);

	if (wca_mini_is_initialized(devc, &initialized) == SR_OK)
		sr_dbg("WCAmini reports initialized=%s.",
		       initialized ? "yes" : "no");

	ret = wca_mini_init_sequence(devc);
	if (ret != SR_OK) {
		sr_err("Failed to initialize WCAmini front-end.");
		devc->opened = FALSE;
		libusb_release_interface(usb->devhdl, 0);
		sr_usb_close(usb);
		return ret;
	}

	/* Sync the software MIC volume with what the device retained. */
	{
		int volume = -1;

		if (wca_mini_read_mic_volume(devc, &volume) == SR_OK) {
			devc->mic_volume = volume;
			devc->cur_volume = (uint8_t)volume;
		} else {
			devc->mic_volume = devc->cur_volume;
		}
	}

	ret = wca_mini_apply_input_config(devc);
	if (ret != SR_OK) {
		sr_err("Failed to apply input configuration.");
		devc->opened = FALSE;
		libusb_release_interface(usb->devhdl, 0);
		sr_usb_close(usb);
		return ret;
	}

	return SR_OK;
}

static void wca_mini_finish(const struct sr_dev_inst *sdi, gboolean send_end)
{
	struct dev_context *devc = sdi->priv;
	struct drv_context *drvc = sdi->driver->context;
	int64_t deadline;

	if (!devc->acq_active &&
	    !devc->source_added &&
	    !devc->in_pending && !devc->out_pending)
		return;

	devc->acq_stopping = TRUE;
	devc->acq_active = FALSE;

	wca_mini_cancel_ai(devc);
	wca_mini_cancel_sg(devc);

	deadline = g_get_monotonic_time() + 1000 * 1000;
	while ((devc->in_pending > 0 || devc->out_pending > 0) &&
	       g_get_monotonic_time() < deadline) {
		struct timeval tv = { .tv_sec = 0, .tv_usec = 20 * 1000 };
		int r = libusb_handle_events_timeout(drvc->sr_ctx->libusb_ctx,
						     &tv);

		if (r < 0)
			break;
	}

	if (devc->ai_started) {
		(void)wca_mini_stop_acq(devc);
		devc->ai_started = FALSE;
	}
	if (devc->sg_started) {
		wca_mini_stop_sg_idle(devc);
		devc->sg_started = FALSE;
	}

	if (send_end) {
		(void)wca_mini_process_pending(sdi, TRUE);
		if (devc->source_added) {
			usb_source_remove(sdi->session, drvc->sr_ctx);
			devc->source_added = FALSE;
		}
		std_session_send_df_end(sdi);
	} else if (devc->source_added) {
		usb_source_remove(sdi->session, drvc->sr_ctx);
		devc->source_added = FALSE;
	}

	wca_mini_free_ai(devc);
	wca_mini_free_sg(devc);
	wca_mini_reset_ai_state(devc);
	devc->sg_only = FALSE;
	devc->xfer_error = FALSE;
	devc->acq_stopping = FALSE;
	devc->acq_finishing = FALSE;
}

static int dev_close(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	struct sr_usb_dev_inst *usb = sdi->conn;

	if (!devc->opened)
		return SR_OK;

	if (devc->acq_active)
		wca_mini_finish(sdi, FALSE);
	else if (devc->source_added) {
		struct drv_context *drvc = sdi->driver->context;

		usb_source_remove(sdi->session, drvc->sr_ctx);
		devc->source_added = FALSE;
	}

	wca_mini_free_ai(devc);
	wca_mini_free_sg(devc);
	libusb_release_interface(usb->devhdl, 0);
	sr_usb_close(usb);
	devc->opened = FALSE;
	return SR_OK;
}

static int config_get(uint32_t key, GVariant **data,
		      const struct sr_dev_inst *sdi,
		      const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	int idx;

	if (!sdi || !sdi->priv)
		return SR_ERR_ARG;
	devc = sdi->priv;
	idx = wca_group_index(cg);

	if (idx < 0) {
		switch (key) {
		case SR_CONF_CONN:
			*data = g_variant_new_string(sdi->connection_id ?: "");
			break;
		case SR_CONF_SAMPLERATE:
			*data = g_variant_new_uint64(WCA_MINI_SAMPLERATE);
			break;
		case SR_CONF_LIMIT_SAMPLES:
		case SR_CONF_LIMIT_MSEC:
			return sr_sw_limits_config_get(&devc->limits, key,
						       data);
		case SR_CONF_CONTINUOUS:
			*data = g_variant_new_boolean(devc->continuous);
			break;
		case SR_CONF_CAPTURE_RATIO:
			*data = g_variant_new_uint64(devc->capture_ratio);
			break;
		case SR_CONF_TRIGGER_SOURCE:
			*data = g_variant_new_string(
				trigger_source_values[devc->trig_source]);
			break;
		case SR_CONF_TRIGGER_SLOPE:
			*data = g_variant_new_string(
				trigger_slope_values[devc->trig_slope]);
			break;
		case SR_CONF_TRIGGER_LEVEL:
			*data = g_variant_new_double(devc->trig_level);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (idx >= 0 && idx <= 3) {
		switch (key) {
		case SR_CONF_RANGE:
			*data = g_variant_new_string(range_values[devc->range_idx[idx]]);
			break;
		case SR_CONF_COUPLING:
			*data = g_variant_new_string(bnc_coupling_values[devc->coupling_idx[idx]]);
			break;
		case SR_CONF_OFFSET:
			*data = g_variant_new_double(devc->dc_offset[idx]);
			break;
		case SR_CONF_FILTER:
			*data = g_variant_new_boolean(devc->hpf[idx < 2 ? 0 : 1]);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (idx == 4) {
		switch (key) {
		case SR_CONF_RANGE:
			*data = g_variant_new_string(ext_range_values[0]);
			break;
		case SR_CONF_COUPLING:
			*data = g_variant_new_string(
				ext_coupling_values[devc->ext_coupling_idx]);
			break;
		case SR_CONF_OFFSET:
			*data = g_variant_new_double(devc->dc_offset[4]);
			break;
		case SR_CONF_FILTER:
			*data = g_variant_new_boolean(devc->hpf[2]);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (idx == 5) {
		switch (key) {
		case SR_CONF_VOLUME:
			*data = g_variant_new_uint64(devc->mic_volume);
			break;
		case SR_CONF_FILTER:
			*data = g_variant_new_boolean(devc->hpf[2]);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (idx == 6) {
		switch (key) {
		case SR_CONF_ENABLED:
			*data = g_variant_new_boolean(devc->sg_enabled);
			break;
		case SR_CONF_PATTERN_MODE:
			*data = g_variant_new_string(
				waveform_values[devc->sg_waveform]);
			break;
		case SR_CONF_OUTPUT_FREQUENCY:
			*data = g_variant_new_double(devc->sg_freq);
			break;
		case SR_CONF_AMPLITUDE:
			*data = g_variant_new_double(devc->sg_amp);
			break;
		case SR_CONF_OFFSET:
			*data = g_variant_new_double(devc->sg_offset);
			break;
		case SR_CONF_PHASE:
			*data = g_variant_new_double(devc->sg_phase_deg);
			break;
		case SR_CONF_DUTY_CYCLE:
			*data = g_variant_new_double(devc->sg_duty);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	return SR_ERR_ARG;
}

static int config_set(uint32_t key, GVariant *data,
		      const struct sr_dev_inst *sdi,
		      const struct sr_channel_group *cg)
{
	struct dev_context *devc = sdi->priv;
	int idx, ret;
	double d;

	if (!sdi || !sdi->priv)
		return SR_ERR_ARG;
	if (devc->acq_active)
		return SR_ERR;

	idx = wca_group_index(cg);
	if (idx < 0) {
		switch (key) {
		case SR_CONF_SAMPLERATE:
			if (std_u64_idx(data, ARRAY_AND_SIZE(samplerates)) < 0)
				return SR_ERR_ARG;
			break;
		case SR_CONF_LIMIT_SAMPLES:
		case SR_CONF_LIMIT_MSEC:
			return sr_sw_limits_config_set(&devc->limits, key,
						       data);
		case SR_CONF_CONTINUOUS:
			devc->continuous = g_variant_get_boolean(data);
			break;
		case SR_CONF_CAPTURE_RATIO: {
			uint64_t ratio = g_variant_get_uint64(data);

			if (ratio > 100)
				return SR_ERR_ARG;
			devc->capture_ratio = ratio;
			break;
		}
		case SR_CONF_TRIGGER_SOURCE:
			ret = wca_str_idx_ci(data, trigger_source_values,
				ARRAY_SIZE(trigger_source_values));
			if (ret < 0)
				return SR_ERR_ARG;
			devc->trig_source = ret;
			break;
		case SR_CONF_TRIGGER_SLOPE:
			ret = wca_trigger_slope_idx(data);
			if (ret < 0)
				return SR_ERR_ARG;
			devc->trig_slope = ret;
			break;
		case SR_CONF_TRIGGER_LEVEL:
			d = g_variant_get_double(data);
			if (!isfinite(d))
				return SR_ERR_ARG;
			devc->trig_level = d;
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (idx >= 0 && idx <= 3) {
		switch (key) {
		case SR_CONF_RANGE:
			ret = wca_str_idx_ci(data,
				(const char *const *)range_values,
				ARRAY_SIZE(range_values));
			if (ret < 0)
				return SR_ERR_ARG;
			devc->range_idx[idx] = ret;
			if (devc->opened)
				return wca_mini_apply_input_config(devc);
			break;
		case SR_CONF_COUPLING:
			ret = wca_coupling_idx_ci(data,
				(const char *const *)bnc_coupling_values,
				ARRAY_SIZE(bnc_coupling_values));
			if (ret < 0)
				return SR_ERR_ARG;
			devc->coupling_idx[idx] = ret;
			if (devc->opened)
				return wca_mini_apply_input_config(devc);
			break;
		case SR_CONF_OFFSET:
			d = g_variant_get_double(data);
			if (!isfinite(d) || fabs(d) > 100.0)
				return SR_ERR_ARG;
			devc->dc_offset[idx] = d;
			break;
		case SR_CONF_FILTER:
			devc->hpf[idx < 2 ? 0 : 1] =
				g_variant_get_boolean(data);
			if (devc->opened)
				return wca_mini_apply_hpf(devc);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (idx == 4) {
		switch (key) {
		case SR_CONF_RANGE:
			if (wca_str_idx_ci(data,
					(const char *const *)ext_range_values,
					ARRAY_SIZE(ext_range_values)) < 0)
				return SR_ERR_ARG;
			break;
		case SR_CONF_COUPLING:
			ret = wca_coupling_idx_ci(data,
				(const char *const *)ext_coupling_values,
				ARRAY_SIZE(ext_coupling_values));
			if (ret < 0)
				return SR_ERR_ARG;
			devc->ext_coupling_idx = ret;
			if (devc->opened)
				return wca_mini_apply_input_config(devc);
			break;
		case SR_CONF_OFFSET:
			d = g_variant_get_double(data);
			if (!isfinite(d) || fabs(d) > 100.0)
				return SR_ERR_ARG;
			devc->dc_offset[4] = d;
			break;
		case SR_CONF_FILTER:
			devc->hpf[2] = g_variant_get_boolean(data);
			if (devc->opened)
				return wca_mini_apply_hpf(devc);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (idx == 5) {
		switch (key) {
		case SR_CONF_VOLUME: {
			uint64_t v = g_variant_get_uint64(data);

			if (v > 100)
				return SR_ERR_ARG;
			devc->mic_volume = (int)v;
			if (devc->opened)
				return wca_mini_apply_input_config(devc);
			break;
		}
		case SR_CONF_FILTER:
			devc->hpf[2] = g_variant_get_boolean(data);
			if (devc->opened)
				return wca_mini_apply_hpf(devc);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (idx == 6) {
		switch (key) {
		case SR_CONF_ENABLED:
			devc->sg_enabled = g_variant_get_boolean(data);
			break;
		case SR_CONF_PATTERN_MODE:
			ret = wca_str_idx_ci(data,
				(const char *const *)waveform_values,
				ARRAY_SIZE(waveform_values));
			if (ret < 0 &&
			    g_variant_is_of_type(data, G_VARIANT_TYPE_STRING) &&
			    !g_ascii_strcasecmp(
				    g_variant_get_string(data, NULL), "noise"))
				ret = WCA_MINI_WAVE_NOISE;
			if (ret < 0)
				return SR_ERR_ARG;
			devc->sg_waveform = ret;
			break;
		case SR_CONF_OUTPUT_FREQUENCY:
			d = g_variant_get_double(data);
			if (!isfinite(d) || d <= 0.0 ||
			    d > WCA_MINI_SAMPLERATE / 2.0)
				return SR_ERR_ARG;
			devc->sg_freq = d;
			break;
		case SR_CONF_AMPLITUDE:
			d = g_variant_get_double(data);
			if (!isfinite(d) || d < 0.0 || d > 2.5)
				return SR_ERR_ARG;
			devc->sg_amp = d;
			break;
		case SR_CONF_OFFSET:
			d = g_variant_get_double(data);
			if (!isfinite(d) || d < -2.5 || d > 2.5)
				return SR_ERR_ARG;
			devc->sg_offset = d;
			break;
		case SR_CONF_PHASE:
			d = g_variant_get_double(data);
			if (!isfinite(d) || d < -360.0 || d > 360.0)
				return SR_ERR_ARG;
			devc->sg_phase_deg = d;
			break;
		case SR_CONF_DUTY_CYCLE:
			d = g_variant_get_double(data);
			if (!isfinite(d) || d <= 0.0 || d > 1.0)
				return SR_ERR_ARG;
			devc->sg_duty = d;
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	return SR_ERR_ARG;
}

static int config_channel_set(const struct sr_dev_inst *sdi,
			      struct sr_channel *ch, unsigned int changes)
{
	(void)sdi;
	(void)ch;
	(void)changes;
	return SR_OK;
}

static int config_commit(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	int ret;

	if (!devc->opened)
		return SR_ERR_DEV_CLOSED;
	if (devc->acq_active)
		return SR_ERR;

	ret = wca_mini_apply_input_config(devc);
	if (ret != SR_OK)
		return ret;
	return wca_mini_apply_hpf(devc);
}

static int config_list(uint32_t key, GVariant **data,
		       const struct sr_dev_inst *sdi,
		       const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	int idx;

	if (!cg) {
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
		case SR_CONF_SAMPLERATE:
			*data = std_gvar_samplerates(ARRAY_AND_SIZE(samplerates));
			break;
		case SR_CONF_TRIGGER_SOURCE:
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(trigger_source_values));
			break;
		case SR_CONF_TRIGGER_SLOPE:
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(trigger_slope_values));
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (!sdi || !sdi->priv)
		return SR_ERR_ARG;
	idx = wca_group_index(cg);
	if (idx == -2)
		return SR_ERR_ARG;
	(void)devc;

	switch (key) {
	case SR_CONF_DEVICE_OPTIONS:
		if (idx >= 0 && idx <= 3)
			*data = std_gvar_array_u32(
				ARRAY_AND_SIZE(devopts_cg_bnc));
		else if (idx == 4)
			*data = std_gvar_array_u32(
				ARRAY_AND_SIZE(devopts_cg_ext));
		else if (idx == 5)
			*data = std_gvar_array_u32(
				ARRAY_AND_SIZE(devopts_cg_mic));
		else
			*data = std_gvar_array_u32(
				ARRAY_AND_SIZE(devopts_cg_sg));
		return SR_OK;
	}

	switch (wca_group_type(cg)) {
	case WCA_GRP_BNC:
		switch (key) {
		case SR_CONF_RANGE:
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(range_values));
			return SR_OK;
		case SR_CONF_COUPLING:
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(bnc_coupling_values));
			return SR_OK;
		default:
			break;
		}
		break;
	case WCA_GRP_EXT:
		switch (key) {
		case SR_CONF_RANGE:
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(ext_range_values));
			return SR_OK;
		case SR_CONF_COUPLING:
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(ext_coupling_values));
			return SR_OK;
		default:
			break;
		}
		break;
	case WCA_GRP_MIC:
		break;
	case WCA_GRP_SG:
	{
		static const double fspec[3] = { 0.001, 51200.0, 0.001 };
		static const double pspec[3] = { -360.0, 360.0, 0.01 };
		static const double dspec[3] = { 0.001, 1.0, 0.001 };

		switch (key) {
		case SR_CONF_PATTERN_MODE:
			*data = g_variant_new_strv(
				ARRAY_AND_SIZE(waveform_values));
			return SR_OK;
		case SR_CONF_OUTPUT_FREQUENCY:
			*data = std_gvar_min_max_step_array(fspec);
			return SR_OK;
		case SR_CONF_PHASE:
			*data = std_gvar_min_max_step_array(pspec);
			return SR_OK;
		case SR_CONF_DUTY_CYCLE:
			*data = std_gvar_min_max_step_array(dspec);
			return SR_OK;
		default:
			break;
		}
		break;
	}
	}

	return SR_ERR_NA;
}

static int wca_poll(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi = cb_data;
	struct dev_context *devc = sdi->priv;
	struct sr_dev_driver *di = sdi->driver;
	struct drv_context *drvc = di->context;
	struct timeval tv = { .tv_sec = 0, .tv_usec = 0 };
	int ret;

	(void)fd;
	(void)revents;

	if (!devc->acq_active)
		return G_SOURCE_REMOVE;

	ret = libusb_handle_events_timeout(drvc->sr_ctx->libusb_ctx, &tv);
	if (ret < 0) {
		sr_err("USB event handling failed: %s.",
		       libusb_error_name(ret));
		devc->xfer_error = TRUE;
	}
	if (devc->xfer_error)
		devc->acq_stopping = TRUE;

	if (!devc->acq_stopping) {
		if (devc->sg_only) {
			if (sr_sw_limits_check(&devc->limits))
				devc->acq_stopping = TRUE;
			else if (devc->sg_target &&
				 devc->sg_generated >= devc->sg_target &&
				 devc->out_pending == 0 &&
				 devc->sg_played >= devc->sg_target)
				devc->acq_stopping = TRUE;
		} else if (devc->ai_started) {
			(void)wca_mini_process_pending(sdi, FALSE);
			if (sr_sw_limits_check(&devc->limits))
				devc->acq_stopping = TRUE;
		}
	}

	if (devc->acq_stopping) {
		if (!devc->acq_finishing) {
			devc->acq_finishing = TRUE;
			wca_mini_finish(sdi, TRUE);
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
	gboolean ai_enabled = FALSE, sg_enabled;
	gboolean header_sent = FALSE;
	uint16_t reg;
	int i, ret;

	if (!devc->opened)
		return SR_ERR_DEV_CLOSED;

	ret = wca_mini_apply_input_config(devc);
	if (ret != SR_OK)
		return ret;
	ret = wca_mini_apply_hpf(devc);
	if (ret != SR_OK)
		return ret;

	for (i = 0; i < WCA_MINI_NUM_CHANNELS; i++) {
		if (devc->ch[i] && devc->ch[i]->enabled)
			ai_enabled = TRUE;
	}
	sg_enabled = devc->sg_enabled;
	if (!ai_enabled && !sg_enabled) {
		sr_err("No enabled input channels and signal generator disabled.");
		return SR_ERR_ARG;
	}

	if (sg_enabled) {
		ret = wca_mini_read_reg(devc, 0x40d0, &reg);
		if (ret != SR_OK)
			return ret;
		if ((reg & 0x0003) != 0x0003) {
			ret = wca_mini_write_reg(devc, 0x40d0, reg | 0x0003);
			if (ret != SR_OK)
				return ret;
		}
	}

	sr_sw_limits_acquisition_start(&devc->limits);
	devc->acq_stopping = FALSE;
	devc->acq_finishing = FALSE;
	devc->xfer_error = FALSE;
	devc->ai_started = FALSE;
	devc->sg_started = FALSE;
	devc->sg_only = sg_enabled && !ai_enabled;
	devc->source_added = FALSE;
	devc->acq_active = TRUE;

	if (ai_enabled) {
		wca_mini_reset_ai_state(devc);
		ret = wca_mini_prepare_ai(devc);
		if (ret != SR_OK)
			goto err;
		ret = wca_mini_prepare_trigger(devc);
		if (ret != SR_OK)
			goto err;
	}
	if (sg_enabled) {
		ret = wca_mini_prepare_sg(devc);
		if (ret != SR_OK)
			goto err;
	}

	if (ai_enabled) {
		ret = wca_mini_start_acq(devc);
		if (ret != SR_OK)
			goto err;
		devc->ai_started = TRUE;
		ret = wca_mini_submit_ai(devc);
		if (ret != SR_OK)
			goto err;
	}
	if (sg_enabled) {
		devc->sg_started = TRUE;
		ret = wca_mini_submit_sg(devc);
		if (ret != SR_OK)
			goto err;
	}

	ret = std_session_send_df_header(sdi);
	if (ret != SR_OK)
		goto err;
	header_sent = TRUE;
	ret = sr_session_send_meta(sdi, SR_CONF_SAMPLERATE,
				   g_variant_new_uint64(WCA_MINI_SAMPLERATE));
	if (ret != SR_OK)
		goto err;

	ret = usb_source_add(sdi->session, drvc->sr_ctx, 5,
			     wca_poll, (gpointer)(uintptr_t)sdi);
	if (ret != SR_OK)
		goto err;
	devc->source_added = TRUE;

	sr_info("WCAmini acquisition started (%s%s) at %d S/s.",
		ai_enabled ? "AI" : "", ai_enabled && sg_enabled ? "+SG" :
		(sg_enabled && !ai_enabled ? "SG" : ""),
		WCA_MINI_SAMPLERATE);
	return SR_OK;

err:
	wca_mini_finish(sdi, header_sent);
	return ret;
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;

	if (!devc->acq_active)
		return SR_OK;
	devc->acq_stopping = TRUE;
	return SR_OK;
}

static struct sr_dev_driver wca_mini_driver_info = {
	.name = "wca-mini",
	.longname = "A&D WCAmini (AD3661)",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = dev_clear,
	.config_get = config_get,
	.config_set = config_set,
	.config_channel_set = config_channel_set,
	.config_commit = config_commit,
	.config_list = config_list,
	.dev_open = dev_open,
	.dev_close = dev_close,
	.dev_acquisition_start = dev_acquisition_start,
	.dev_acquisition_stop = dev_acquisition_stop,
	.context = NULL,
};
SR_REGISTER_DEV_DRIVER(wca_mini_driver_info);
