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
#include <ftdi.h>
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
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_SAMPLERATE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_SOURCE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_SLOPE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_LEVEL | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_TEST_MODE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
};

static const uint32_t devopts_cg[] = {
	SR_CONF_VDIV | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_COUPLING | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_PROBE_FACTOR | SR_CONF_GET | SR_CONF_SET,
};

static const char *channel_names[] = {
	"A", "B",
};

static const char *trigger_sources[] = {
	"Auto", "A", "B", "EXT",
};

static const char *trigger_slopes[] = {
	"Rising", "Falling",
};

static const char *coupling_values[] = {
	"DC", "AC",
};

static const char *test_modes[] = {
	"Normal", "Test Sawtooth",
};

static const char *device_modes[] = {
	"Oscilloscope", "Data Logger",
};

static const uint64_t logger_samplerates[] = {
	SR_KHZ(100), SR_KHZ(10), SR_KHZ(1), SR_HZ(100), SR_HZ(10), SR_HZ(1),
};

static const char *firmware_names[] = {
	"ds1m12a_1k.rbf",
	"ds1m12a_2k.rbf",
	"ds1m12a_4k.rbf",
	"ds1m12a_8k.rbf",
	"DDL1M12.rbf",
};

static const char *size_keys[] = {
	"1k", "2k", "4k", "8k", "log1m",
};

static struct sr_dev_driver ds1m12_driver_info;

static void ds1m12_dev_clear_cb(struct dev_context *devc)
{
	if (!devc)
		return;
	g_free(devc->serial);
	devc->serial = NULL;
	g_free(devc->raw_buf);
	devc->raw_buf = NULL;
	if (devc->ddl_rx)
		g_byte_array_free(devc->ddl_rx, TRUE);
	if (devc->ddl_pending)
		g_byte_array_free(devc->ddl_pending, TRUE);
	devc->ddl_rx = NULL;
	devc->ddl_pending = NULL;
	g_mutex_clear(&devc->ddl_lock);
	devc->opened = FALSE;
}

static int ds1m12_dev_clear(const struct sr_dev_driver *di)
{
	return std_dev_clear_with_callback(di,
					   (std_dev_clear_callback)ds1m12_dev_clear_cb);
}

static gboolean ds1m12_conn_matches(const char *conn, const char *serial,
				    const char *connection_id)
{
	if (!conn || !*conn)
		return TRUE;
	if (serial && strstr(serial, conn))
		return TRUE;
	if (connection_id && strstr(connection_id, conn))
		return TRUE;
	return FALSE;
}

static GSList *scan(struct sr_dev_driver *di, GSList *options)
{
	struct drv_context *drvc = di->context;
	struct ftdi_context *ftdic;
	struct ftdi_device_list *devlist = NULL, *curdev;
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	GSList *devices = NULL;
	const char *conn = NULL;
	char vendor[64], model[64], serial[64];
	unsigned int idx = 0;
	int ret;

	for (GSList *l = options; l; l = l->next) {
		struct sr_config *src = l->data;
		if (src->key == SR_CONF_CONN)
			conn = g_variant_get_string(src->data, NULL);
	}

	ftdic = ftdi_new();
	if (!ftdic)
		return NULL;
	ret = ftdi_usb_find_all(ftdic, &devlist, DS1M12_USB_VID, DS1M12_USB_PID);
	if (ret < 0) {
		sr_err("Failed to enumerate FTDI devices (%d): %s", ret,
		       ftdi_get_error_string(ftdic));
		ftdi_free(ftdic);
		return NULL;
	}

	for (curdev = devlist; curdev; curdev = curdev->next, idx++) {
		char connection_id[64];

		memset(vendor, 0, sizeof(vendor));
		memset(model, 0, sizeof(model));
		memset(serial, 0, sizeof(serial));
		ret = ftdi_usb_get_strings(ftdic, curdev->dev,
					   vendor, sizeof(vendor),
					   model, sizeof(model),
					   serial, sizeof(serial));
		if (ret == -9)
			serial[0] = '\0';
		else if (ret < 0) {
			sr_dbg("Failed to read FTDI strings (%d): %s", ret,
			       ftdi_get_error_string(ftdic));
			vendor[0] = model[0] = serial[0] = '\0';
		}

		g_snprintf(connection_id, sizeof(connection_id), "d:%u/%u",
			   libusb_get_bus_number(curdev->dev),
			   libusb_get_device_address(curdev->dev));
		if (!ds1m12_conn_matches(conn, serial, connection_id))
			continue;

		sdi = g_malloc0(sizeof(struct sr_dev_inst));
		sdi->status = SR_ST_INACTIVE;
		sdi->vendor = g_strdup(vendor[0] ? vendor : "USB Instruments");
		sdi->model = g_strdup(model[0] ? model : "DS1M12A");
		sdi->serial_num = serial[0] ? g_strdup(serial) : NULL;
		sdi->connection_id = g_strdup(connection_id);

		devc = g_malloc0(sizeof(struct dev_context));
		devc->serial = serial[0] ? g_strdup(serial) : NULL;
		devc->usb_index = idx;
		devc->samplerate = ds1m12_samplerates[0];
		devc->interval_idx = 0;
		devc->limit_samples = 1024;
		devc->trigger_source = DS1M12_TRIGGER_AUTO;
		devc->trigger_slope = 0;
		devc->trigger_level = 0.0;
		devc->test_mode = FALSE;
		devc->device_mode = DS1M12_MODE_SCOPE;
		devc->ddl_interval_us = 1000;
		devc->ddl_pending_low = -1;
		g_mutex_init(&devc->ddl_lock);
		devc->ddl_rx = g_byte_array_new();
		devc->ddl_pending = g_byte_array_new();
		for (int i = 0; i < DS1M12_NUM_CHANNELS; i++) {
			devc->ch[i].gain_idx = 4; /* 2 mV/bit */
			devc->ch[i].ac_coupling = FALSE;
			devc->ch[i].active = TRUE;
			devc->ch[i].probe_factor = 1;
		}
		sdi->priv = devc;

		for (int i = 0; i < DS1M12_NUM_CHANNELS; i++) {
			struct sr_channel *ch;
			struct sr_channel_group *cg;

			ch = sr_channel_new(sdi, i, SR_CHANNEL_ANALOG, TRUE,
					    channel_names[i]);
			cg = sr_channel_group_new(sdi, channel_names[i], NULL);
			cg->channels = g_slist_append(cg->channels, ch);
		}

		devices = g_slist_append(devices, sdi);
	}

	ftdi_list_free(&devlist);
	ftdi_free(ftdic);
	(void)drvc;

	return std_scan_complete(di, devices);
}

static int ds1m12_ftdi_check(int ret, struct ftdi_context *ctx,
			     const char *what)
{
	if (ret >= 0)
		return SR_OK;
	sr_err("%s failed: %s", what, ftdi_get_error_string(ctx));
	return SR_ERR;
}

static int dev_open(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	int ret;

	if (devc->opened)
		return SR_OK;

	ret = ds1m12_ftdi_open(devc, INTERFACE_B, &devc->fb, 100, 2000);
	if (ret != SR_OK)
		return ret;
	ret = ds1m12_read_calibration(devc);
	if (ret != SR_OK)
		goto err;

	ret = ds1m12_ftdi_open(devc, INTERFACE_A, &devc->fa, 100, 2000);
	if (ret != SR_OK)
		goto err;

	/* Channel B: FIFO interface, 10 ms latency timer. */
	if (ds1m12_ftdi_check(ftdi_usb_reset(devc->fb), devc->fb,
			      "ftdi_usb_reset(B)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_usb_reset(devc->fb), devc->fb,
			      "ftdi_usb_reset(B)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_set_latency_timer(devc->fb, 10), devc->fb,
			      "ftdi_set_latency_timer(B)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_tcioflush(devc->fb), devc->fb,
			      "ftdi_tcioflush(B)") != SR_OK)
		goto err;

	/* Channel A: MPSSE interface for FPGA configuration. */
	if (ds1m12_ftdi_check(ftdi_usb_reset(devc->fa), devc->fa,
			      "ftdi_usb_reset(A)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_usb_reset(devc->fa), devc->fa,
			      "ftdi_usb_reset(A)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_set_latency_timer(devc->fa, 1), devc->fa,
			      "ftdi_set_latency_timer(A)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_set_bitmode(devc->fa, 0x00, BITMODE_MPSSE),
			      devc->fa, "ftdi_set_bitmode(MPSSE)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_usb_reset(devc->fa), devc->fa,
			      "ftdi_usb_reset(A)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_usb_reset(devc->fa), devc->fa,
			      "ftdi_usb_reset(A)") != SR_OK)
		goto err;
	if (ds1m12_ftdi_check(ftdi_tcioflush(devc->fa), devc->fa,
			      "ftdi_tcioflush(A)") != SR_OK)
		goto err;
	g_usleep(10000);
	devc->a_ready = FALSE;
	ret = ds1m12_cha_sync(devc);
	if (ret != SR_OK)
		goto err;
	devc->a_ready = TRUE;

	devc->opened = TRUE;
	devc->programmed_size[0] = '\0';
	return SR_OK;

err:
	ds1m12_ftdi_close(&devc->fa);
	ds1m12_ftdi_close(&devc->fb);
	devc->a_ready = FALSE;
	return ret;
}

static int dev_close(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;

	if (devc->ddl_thread) {
		g_atomic_int_set((gint *)&devc->ddl_thread_stop, TRUE);
		g_thread_join(devc->ddl_thread);
		devc->ddl_thread = NULL;
	}
	devc->acq_active = FALSE;
	ds1m12_ftdi_close(&devc->fa);
	ds1m12_ftdi_close(&devc->fb);
	devc->opened = FALSE;
	devc->a_ready = FALSE;
	devc->programmed_size[0] = '\0';

	return SR_OK;
}

static int ds1m12_group_channel_idx(const struct sr_dev_inst *sdi,
				    const struct sr_channel_group *cg)
{
	GSList *l;
	struct sr_channel *ch;

	if (!cg)
		return -1;
	l = g_slist_find(sdi->channel_groups, cg);
	if (!l)
		return -1;
	if (!cg->channels || !cg->channels->data)
		return -1;
	ch = cg->channels->data;
	if (ch->index >= DS1M12_NUM_CHANNELS)
		return -1;
	return ch->index;
}

static int config_get(uint32_t key, GVariant **data,
		      const struct sr_dev_inst *sdi,
		      const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	int ci;

	if (!sdi)
		return SR_ERR_ARG;
	devc = sdi->priv;
	ci = ds1m12_group_channel_idx(sdi, cg);

	if (!cg) {
		switch (key) {
		case SR_CONF_CONN:
			*data = g_variant_new_string(sdi->connection_id ?: "");
			break;
		case SR_CONF_SAMPLERATE:
			*data = g_variant_new_uint64(devc->samplerate);
			break;
		case SR_CONF_DEVICE_MODE:
			*data = g_variant_new_string(
				device_modes[devc->device_mode]);
			break;
		case SR_CONF_LIMIT_SAMPLES:
			*data = g_variant_new_uint64(devc->limit_samples);
			break;
		case SR_CONF_TRIGGER_SOURCE:
			*data = g_variant_new_string(
				trigger_sources[devc->trigger_source]);
			break;
		case SR_CONF_TRIGGER_SLOPE:
			*data = g_variant_new_string(
				trigger_slopes[devc->trigger_slope]);
			break;
		case SR_CONF_TRIGGER_LEVEL:
			*data = g_variant_new_double(devc->trigger_level);
			break;
		case SR_CONF_TEST_MODE:
			*data = g_variant_new_string(
				test_modes[devc->test_mode ? 1 : 0]);
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (ci < 0)
		return SR_ERR_ARG;
	switch (key) {
	case SR_CONF_VDIV: {
		const uint64_t *vd = ds1m12_vdivs[devc->ch[ci].gain_idx];
		*data = g_variant_new("(tt)", vd[0], vd[1]);
		break;
	}
	case SR_CONF_COUPLING:
		*data = g_variant_new_string(devc->ch[ci].ac_coupling ?
					     "AC" : "DC");
		break;
	case SR_CONF_PROBE_FACTOR:
		*data = g_variant_new_uint64(devc->ch[ci].probe_factor);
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
	int ci, idx;
	uint64_t u64;
	double dbl;

	devc = sdi->priv;
	ci = ds1m12_group_channel_idx(sdi, cg);

	if (!cg) {
		switch (key) {
		case SR_CONF_DEVICE_MODE:
			if ((idx = std_str_idx(data,
					       ARRAY_AND_SIZE(device_modes))) < 0)
				return SR_ERR_ARG;
			devc->device_mode = idx;
			if (idx == DS1M12_MODE_LOGGER) {
				u64 = devc->samplerate;
				if (u64 < 1 || u64 > 100000)
					u64 = 1000;
				{
					uint32_t iv = (uint32_t)((1000000ULL +
								  u64 / 2) / u64);
					if (iv < DS1M12_DDL_MIN_INTERVAL_US)
						iv = DS1M12_DDL_MIN_INTERVAL_US;
					if (iv > DS1M12_DDL_MAX_INTERVAL_US)
						iv = DS1M12_DDL_MAX_INTERVAL_US;
					devc->ddl_interval_us = iv;
					devc->samplerate = 1000000 / iv;
				}
			} else {
				GVariant *cur = g_variant_new_uint64(devc->samplerate);
				idx = std_u64_idx(cur,
						  ARRAY_AND_SIZE(ds1m12_samplerates));
				g_variant_unref(cur);
				if (idx < 0) {
					devc->interval_idx = 0;
					devc->samplerate = ds1m12_samplerates[0];
				} else {
					devc->interval_idx = idx;
				}
			}
			break;
		case SR_CONF_SAMPLERATE:
			if (devc->device_mode == DS1M12_MODE_LOGGER) {
				uint64_t rate = g_variant_get_uint64(data);
				uint32_t iv;
				if (rate < 1 || rate > 100000)
					return SR_ERR_ARG;
				iv = (uint32_t)((1000000ULL + rate / 2) / rate);
				if (iv < DS1M12_DDL_MIN_INTERVAL_US)
					iv = DS1M12_DDL_MIN_INTERVAL_US;
				if (iv > DS1M12_DDL_MAX_INTERVAL_US)
					iv = DS1M12_DDL_MAX_INTERVAL_US;
				devc->ddl_interval_us = iv;
				devc->samplerate = 1000000 / iv;
			} else {
				if ((idx = std_u64_idx(data,
						       ARRAY_AND_SIZE(ds1m12_samplerates))) < 0)
					return SR_ERR_ARG;
				devc->interval_idx = idx;
				devc->samplerate = ds1m12_samplerates[idx];
			}
			break;
		case SR_CONF_LIMIT_SAMPLES:
			u64 = g_variant_get_uint64(data);
			if (devc->device_mode == DS1M12_MODE_LOGGER) {
				devc->limit_samples = u64;
				break;
			}
			if (u64 == 0 || u64 > DS1M12_MAX_SAMPLES)
				return SR_ERR_ARG;
			if (u64 <= 1024)
				devc->limit_samples = 1024;
			else if (u64 <= 2048)
				devc->limit_samples = 2048;
			else if (u64 <= 4096)
				devc->limit_samples = 4096;
			else
				devc->limit_samples = 8192;
			break;
		case SR_CONF_TRIGGER_SOURCE:
			if ((idx = std_str_idx(data,
					       ARRAY_AND_SIZE(trigger_sources))) < 0)
				return SR_ERR_ARG;
			devc->trigger_source = idx;
			break;
		case SR_CONF_TRIGGER_SLOPE:
			if ((idx = std_str_idx(data,
					       ARRAY_AND_SIZE(trigger_slopes))) < 0)
				return SR_ERR_ARG;
			devc->trigger_slope = idx;
			break;
		case SR_CONF_TRIGGER_LEVEL:
			dbl = g_variant_get_double(data);
			if (!isfinite(dbl) || dbl < -500.0 || dbl > 500.0)
				return SR_ERR_ARG;
			devc->trigger_level = dbl;
			break;
		case SR_CONF_TEST_MODE:
			if ((idx = std_str_idx(data,
					       ARRAY_AND_SIZE(test_modes))) < 0)
				return SR_ERR_ARG;
			devc->test_mode = idx ? TRUE : FALSE;
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	if (ci < 0)
		return SR_ERR_ARG;
	switch (key) {
	case SR_CONF_VDIV:
		if ((idx = std_u64_tuple_idx(data,
					     (const uint64_t (*)[2])ds1m12_vdivs,
					     DS1M12_NUM_GAINS)) < 0)
			return SR_ERR_ARG;
		devc->ch[ci].gain_idx = idx;
		break;
	case SR_CONF_COUPLING:
		if ((idx = std_str_idx(data, ARRAY_AND_SIZE(coupling_values))) < 0)
			return SR_ERR_ARG;
		devc->ch[ci].ac_coupling = idx ? TRUE : FALSE;
		break;
	case SR_CONF_PROBE_FACTOR:
		u64 = g_variant_get_uint64(data);
		if (u64 == 0 || u64 > 10000)
			return SR_ERR_ARG;
		devc->ch[ci].probe_factor = u64;
		break;
	default:
		return SR_ERR_NA;
	}
	return SR_OK;
}

static int config_channel_set(const struct sr_dev_inst *sdi,
			      struct sr_channel *ch, unsigned int changes)
{
	struct dev_context *devc = sdi->priv;

	if (!(changes & SR_CHANNEL_SET_ENABLED))
		return SR_OK;
	if (!ch || ch->index >= DS1M12_NUM_CHANNELS)
		return SR_ERR_ARG;
	devc->ch[ch->index].active = ch->enabled;
	return SR_OK;
}

static int config_list(uint32_t key, GVariant **data,
		       const struct sr_dev_inst *sdi,
		       const struct sr_channel_group *cg)
{
	if (!cg) {
		switch (key) {
		case SR_CONF_SCAN_OPTIONS:
		case SR_CONF_DEVICE_OPTIONS:
			return STD_CONFIG_LIST(key, data, sdi, cg, scanopts,
					       drvopts, devopts);
		case SR_CONF_DEVICE_MODE:
			*data = g_variant_new_strv(ARRAY_AND_SIZE(device_modes));
			break;
		case SR_CONF_SAMPLERATE:
			if (sdi && ((struct dev_context *)sdi->priv)->device_mode ==
			    DS1M12_MODE_LOGGER)
				*data = std_gvar_samplerates(
					ARRAY_AND_SIZE(logger_samplerates));
			else
				*data = std_gvar_samplerates(
					ARRAY_AND_SIZE(ds1m12_samplerates));
			break;
		case SR_CONF_TRIGGER_SOURCE:
			*data = g_variant_new_strv(ARRAY_AND_SIZE(trigger_sources));
			break;
		case SR_CONF_TRIGGER_SLOPE:
			*data = g_variant_new_strv(ARRAY_AND_SIZE(trigger_slopes));
			break;
		case SR_CONF_TEST_MODE:
			*data = g_variant_new_strv(ARRAY_AND_SIZE(test_modes));
			break;
		default:
			return SR_ERR_NA;
		}
		return SR_OK;
	}

	switch (key) {
	case SR_CONF_DEVICE_OPTIONS:
		*data = std_gvar_array_u32(ARRAY_AND_SIZE(devopts_cg));
		break;
	case SR_CONF_VDIV:
		*data = std_gvar_tuple_array((const uint64_t (*)[2])ds1m12_vdivs,
					     DS1M12_NUM_GAINS);
		break;
	case SR_CONF_COUPLING:
		*data = g_variant_new_strv(ARRAY_AND_SIZE(coupling_values));
		break;
	default:
		return SR_ERR_NA;
	}
	return SR_OK;
}

static uint8_t *ds1m12_load_blob(const struct sr_dev_inst *sdi,
				 const char *name, size_t *size)
{
	const char *dir;
	struct drv_context *drvc;
	gchar *contents = NULL;
	gsize len = 0;

	*size = 0;
	dir = g_getenv("DS1M12_FIRMWARE_DIR");
	if (dir && *dir) {
		char *path = g_build_filename(dir, name, NULL);
		if (g_file_get_contents(path, &contents, &len, NULL)) {
			g_free(path);
			*size = len;
			return (uint8_t *)contents;
		}
		sr_dbg("Could not read %s, trying libsigrok resource paths.", path);
		g_free(path);
	}

	drvc = (struct drv_context *)sdi->driver->context;
	if (!drvc || !drvc->sr_ctx) {
		sr_err("Driver context is not initialized.");
		return NULL;
	}
	return (uint8_t *)sr_resource_load(drvc->sr_ctx, SR_RESOURCE_FIRMWARE,
					   name, size,
					   DS1M12_FIRMWARE_MAX_SIZE);
}

static int ds1m12_ensure_programmed(const struct sr_dev_inst *sdi,
				    uint32_t size_index)
{
	struct dev_context *devc = sdi->priv;
	const char *name;
	uint8_t *blob;
	size_t len;
	gboolean programmed = FALSE;
	int ret;

	if (size_index >= ARRAY_SIZE(firmware_names))
		return SR_ERR_ARG;
	name = firmware_names[size_index];

	if (strcmp(devc->programmed_size, size_keys[size_index]) == 0) {
		ret = ds1m12_is_programmed(devc, &programmed);
		if (ret == SR_OK && programmed) {
			sr_dbg("Gateware '%s' already programmed.", name);
			return SR_OK;
		}
	}

	blob = ds1m12_load_blob(sdi, name, &len);
	if (!blob) {
		sr_err("DS1M12 gateware '%s' was not found. Place the user-supplied "
		       ".rbf blob in ~/.local/share/sigrok-firmware/ (or set "
		       "SIGROK_FIRMWARE_DIR or DS1M12_FIRMWARE_DIR).", name);
		return SR_ERR;
	}
	ret = ds1m12_program_firmware(devc, blob, len, name);
	g_free(blob);
	if (ret != SR_OK)
		return ret;
	g_strlcpy(devc->programmed_size, size_keys[size_index],
		  sizeof(devc->programmed_size));
	return SR_OK;
}

static struct sr_channel *ds1m12_get_channel(const struct sr_dev_inst *sdi,
					     int index)
{
	for (GSList *l = sdi->channels; l; l = l->next) {
		struct sr_channel *ch = l->data;
		if (ch->index == index)
			return ch;
	}
	return NULL;
}

static void ds1m12_send_channel_samples(const struct sr_dev_inst *sdi,
					int ci, const uint16_t *raw,
					uint32_t n)
{
	struct dev_context *devc = sdi->priv;
	struct sr_channel *ch = ds1m12_get_channel(sdi, ci);
	struct sr_datafeed_packet packet;
	struct sr_datafeed_analog analog;
	struct sr_analog_encoding encoding;
	struct sr_analog_meaning meaning;
	struct sr_analog_spec spec;
	float *volts;
	gboolean max_clip = FALSE, min_clip = FALSE;
	uint32_t i;

	if (!n || !ch || !ch->enabled)
		return;
	volts = g_try_new(float, n);
	if (!volts) {
		sr_err("Failed to allocate analog sample buffer.");
		return;
	}
	for (i = 0; i < n; i++)
		volts[i] = ds1m12_raw_to_volts(devc, ci, raw[i],
					       &max_clip, &min_clip);
	if (max_clip || min_clip)
		sr_dbg("Channel %c clipped (max=%d min=%d).", ci ? 'B' : 'A',
		       max_clip, min_clip);

	sr_analog_init(&analog, &encoding, &meaning, &spec, 6);
	meaning.mq = SR_MQ_VOLTAGE;
	meaning.unit = SR_UNIT_VOLT;
	meaning.mqflags = devc->ch[ci].ac_coupling ?
			  SR_MQFLAG_AC : SR_MQFLAG_DC;
	meaning.channels = g_slist_append(NULL, ch);
	analog.num_samples = n;
	analog.data = volts;

	packet.type = SR_DF_ANALOG;
	packet.payload = &analog;
	if (sr_session_send(sdi, &packet) != SR_OK)
		sr_err("Failed to send analog data for channel %s.", ch->name);
	g_slist_free(meaning.channels);
	g_free(volts);
}

static void ds1m12_send_analog_data(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	uint32_t n = devc->raw_need / 4;
	uint16_t *raw_a, *raw_b;
	int ci;

	raw_a = g_try_new(uint16_t, n);
	raw_b = g_try_new(uint16_t, n);
	if (!raw_a || !raw_b) {
		sr_err("Failed to allocate sample decode buffers.");
		g_free(raw_a);
		g_free(raw_b);
		return;
	}
	ds1m12_decode_buffer(devc->raw_buf, n, raw_a, raw_b);

	for (ci = 0; ci < DS1M12_NUM_CHANNELS; ci++)
		ds1m12_send_channel_samples(sdi, ci,
					    ci == 0 ? raw_a : raw_b, n);

	g_free(raw_a);
	g_free(raw_b);
}

static int ds1m12_scope_poll(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi = cb_data;
	struct dev_context *devc = sdi->priv;
	int ret, got;
	unsigned int rounds;

	(void)fd;
	(void)revents;

	if (!devc->acq_active || !devc->raw_buf)
		return FALSE;

	for (rounds = 0; rounds < 4 && devc->raw_got < devc->raw_need; rounds++) {
		size_t want = devc->raw_need - devc->raw_got;
		if (want > devc->read_chunk_size)
			want = devc->read_chunk_size;
		got = 0;
		ret = ds1m12_read_b(devc, devc->raw_buf + devc->raw_got,
				    want, devc->read_timeout_ms, &got);
		if (ret != SR_OK) {
			sr_err("USB read failed during acquisition.");
			sr_dev_acquisition_stop(sdi);
			return FALSE;
		}
		if (got <= 0)
			break;
		devc->raw_got += (size_t)got;
	}

	if (devc->raw_got >= devc->raw_need) {
		uint8_t status;

		if (ds1m12_read_status(devc, &status) == SR_OK) {
			if (status & 0x02)
				sr_warn("Channel A ground fuse is blown.");
			if (status & 0x04)
				sr_warn("Channel B ground fuse is blown.");
			if (status & 0x08)
				sr_warn("External trigger ground fuse is blown.");
		} else {
			sr_dbg("Could not read fuse status after capture.");
		}
		ds1m12_send_analog_data(sdi);
		sr_dev_acquisition_stop(sdi);
		return FALSE;
	}

	if (g_get_monotonic_time() > devc->acq_deadline_us) {
		sr_err("Timed out waiting for trigger/sample data (got %zu of %zu bytes). "
		       "Trigger conditions may not have been met.",
		       devc->raw_got, devc->raw_need);
		sr_dev_acquisition_stop(sdi);
		return FALSE;
	}

	return TRUE;
}

static gpointer ds1m12_ddl_reader_thread(gpointer data)
{
	struct sr_dev_inst *sdi = data;
	struct dev_context *devc = sdi->priv;
	uint8_t buf[4096];

	while (!g_atomic_int_get((gint *)&devc->ddl_thread_stop)) {
		size_t want = devc->read_chunk_size;
		int got = 0, ret;

		if (want > sizeof(buf))
			want = sizeof(buf);
		ret = ds1m12_read_b(devc, buf, want, 100, &got);
		if (ret != SR_OK) {
			g_mutex_lock(&devc->ddl_lock);
			devc->ddl_thread_error = TRUE;
			g_mutex_unlock(&devc->ddl_lock);
			break;
		}
		if (got > 0) {
			g_mutex_lock(&devc->ddl_lock);
			g_byte_array_append(devc->ddl_rx, buf, got);
			g_mutex_unlock(&devc->ddl_lock);
		}
	}
	return NULL;
}

static int ds1m12_logger_poll(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi = cb_data;
	struct dev_context *devc = sdi->priv;
	GArray *raws[2];
	gboolean err;
	size_t idx;
	int low;
	uint32_t ci;

	(void)fd;
	(void)revents;
	if (!devc->acq_active)
		return FALSE;

	g_mutex_lock(&devc->ddl_lock);
	if (devc->ddl_rx->len) {
		g_byte_array_append(devc->ddl_pending, devc->ddl_rx->data,
				    devc->ddl_rx->len);
		g_byte_array_set_size(devc->ddl_rx, 0);
	}
	err = devc->ddl_thread_error;
	g_mutex_unlock(&devc->ddl_lock);
	if (err) {
		sr_err("USB read error during data-logger streaming.");
		sr_dev_acquisition_stop(sdi);
		return FALSE;
	}

	raws[0] = g_array_new(FALSE, FALSE, sizeof(uint16_t));
	raws[1] = g_array_new(FALSE, FALSE, sizeof(uint16_t));
	idx = 0;
	low = devc->ddl_pending_low;
	while (idx < devc->ddl_pending->len) {
		uint8_t byte = devc->ddl_pending->data[idx];

		if (byte & 0x80) {
			uint16_t raw;
			int ch_idx;
			idx++;
			if (low < 0)
				continue;
			raw = ((uint16_t)(byte & 0x3f) << 6) |
			      (uint16_t)(low & 0x3f);
			ch_idx = (low & 0x40) ? 1 : 0;
			if (byte & 0x40)
				sr_spew("DDL sample flagged missing on channel %c.",
					ch_idx ? 'B' : 'A');
			g_array_append_val(raws[ch_idx], raw);
			low = -1;
		} else {
			low = byte;
			idx++;
		}
	}
	if (idx > 0)
		g_byte_array_remove_range(devc->ddl_pending, 0, (guint)idx);
	devc->ddl_pending_low = low;

	for (ci = 0; ci < DS1M12_NUM_CHANNELS; ci++) {
		uint32_t avail = raws[ci]->len;
		uint32_t sendn = avail;
		uint64_t limit = devc->limit_samples;

		if (!devc->ch[ci].active || avail == 0)
			continue;
		if (limit > 0) {
			if (devc->ddl_sent[ci] >= limit)
				sendn = 0;
			else if (devc->ddl_sent[ci] + sendn > limit)
				sendn = (uint32_t)(limit - devc->ddl_sent[ci]);
		}
		if (sendn) {
			ds1m12_send_channel_samples(sdi, (int)ci,
						    (uint16_t *)raws[ci]->data,
						    sendn);
			devc->ddl_sent[ci] += sendn;
		}
	}
	g_array_free(raws[0], TRUE);
	g_array_free(raws[1], TRUE);

	if (devc->limit_samples > 0) {
		gboolean done = TRUE;
		for (ci = 0; ci < DS1M12_NUM_CHANNELS; ci++) {
			if (devc->ch[ci].active &&
			    devc->ddl_sent[ci] < devc->limit_samples)
				done = FALSE;
		}
		if (done) {
			sr_info("Data-logger sample limit reached.");
			sr_dev_acquisition_stop(sdi);
			return FALSE;
		}
	}
	return TRUE;
}

static int ds1m12_poll(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi = cb_data;
	struct dev_context *devc = sdi->priv;

	if (devc->device_mode == DS1M12_MODE_LOGGER)
		return ds1m12_logger_poll(fd, revents, cb_data);
	return ds1m12_scope_poll(fd, revents, cb_data);
}

static int ds1m12_start_logger(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	uint8_t pkt[15], status, clear[3];
	uint32_t active = 0;
	int ret;
	double rate, chunk;
	uint32_t multiple;

	for (int i = 0; i < DS1M12_NUM_CHANNELS; i++) {
		if (devc->ch[i].active)
			active++;
		if (devc->ch[i].gain_idx >= 7) {
			sr_err("Data Logger supports gains 0.1..10 mV/bit only.");
			return SR_ERR_ARG;
		}
	}
	if (!active) {
		sr_err("At least one analog channel must be enabled.");
		return SR_ERR_ARG;
	}

	ret = ds1m12_build_ddl_start_packet(devc, pkt);
	if (ret != SR_OK)
		return ret;

	ret = ds1m12_ensure_programmed(sdi, 4);
	if (ret != SR_OK)
		return ret;

	ds1m12_b_sync(devc);
	ds1m12_ddl_state_command(FALSE, FALSE, FALSE, clear);
	ret = ds1m12_uart_write_b(devc, clear, sizeof(clear));
	if (ret != SR_OK) {
		sr_err("Failed to clear DDL state.");
		return ret;
	}
	g_usleep(5000);
	ret = ds1m12_read_status(devc, &status);
	if (ret != SR_OK) {
		sr_err("No DDL status byte from the DS1M12.");
		return ret;
	}
	if ((status & 0xb0) != 0xb0) {
		sr_err("Unexpected DDL status byte 0x%02x (expected 0xB0 bits; "
		       "is DDL1M12.rbf loaded?).", status);
		return SR_ERR;
	}
	if (devc->ch[0].active && (status & 0x02)) {
		sr_err("Channel A ground fuse is blown.");
		return SR_ERR;
	}
	if (devc->ch[1].active && (status & 0x04)) {
		sr_err("Channel B ground fuse is blown.");
		return SR_ERR;
	}

	ret = ds1m12_uart_write_b(devc, pkt, sizeof(pkt));
	if (ret != SR_OK) {
		sr_err("Failed to send DDL start configuration.");
		return ret;
	}

	rate = (2.0 * active) / (devc->ddl_interval_us * 1e-6);
	chunk = rate * 0.006;
	multiple = 2 * active;
	if (chunk > 4096)
		chunk = 4096;
	if (chunk < multiple)
		chunk = multiple;
	if (multiple > 1)
		chunk -= (uint32_t)chunk % multiple;
	devc->read_chunk_size = (size_t)chunk;
	devc->read_timeout_ms = 100;

	g_mutex_lock(&devc->ddl_lock);
	g_byte_array_set_size(devc->ddl_rx, 0);
	g_mutex_unlock(&devc->ddl_lock);
	g_byte_array_set_size(devc->ddl_pending, 0);
	devc->ddl_pending_low = -1;
	devc->ddl_sent[0] = devc->ddl_sent[1] = 0;
	devc->ddl_thread_stop = FALSE;
	devc->ddl_thread_error = FALSE;
	devc->acq_active = TRUE;

	devc->ddl_thread = g_thread_new("ds1m12-ddl",
					ds1m12_ddl_reader_thread, (gpointer)sdi);
	std_session_send_df_header(sdi);
	sr_session_send_meta(sdi, SR_CONF_SAMPLERATE,
			     g_variant_new_uint64(devc->samplerate));
	sr_session_source_add(sdi->session, -1, 0, 5, ds1m12_poll,
			      (void *)sdi);
	sr_info("Data Logger streaming at %" PRIu64 " Hz (interval %u us)%s.",
		devc->samplerate, devc->ddl_interval_us,
		devc->limit_samples ? "" : ", unlimited");
	return SR_OK;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	struct ds1m12_scan_packet pkt;
	int ret;
	uint64_t capture_us, timeout_us;
	int active = 0;

	if (!devc->opened)
		return SR_ERR;

	if (devc->device_mode == DS1M12_MODE_LOGGER)
		return ds1m12_start_logger(sdi);

	for (int i = 0; i < DS1M12_NUM_CHANNELS; i++)
		if (devc->ch[i].active)
			active++;
	if (!active) {
		sr_err("At least one analog channel must be enabled.");
		return SR_ERR_ARG;
	}

	ds1m12_build_scan_packet(devc, &pkt);

	ret = ds1m12_ensure_programmed(sdi, pkt.size_index);
	if (ret != SR_OK)
		return ret;

	ds1m12_b_sync(devc);
	ret = ds1m12_uart_write_b(devc, pkt.config, pkt.config_len);
	if (ret != SR_OK) {
		sr_err("Failed to send scan configuration.");
		return ret;
	}
	g_usleep(20000);
	ret = ds1m12_uart_write_b(devc, pkt.arm, sizeof(pkt.arm));
	if (ret != SR_OK) {
		sr_err("Failed to arm scan.");
		return ret;
	}

	devc->raw_need = (size_t)pkt.max_samples * 4;
	devc->raw_got = 0;
	g_free(devc->raw_buf);
	devc->raw_buf = g_try_malloc(devc->raw_need);
	if (!devc->raw_buf) {
		sr_err("Failed to allocate raw capture buffer.");
		return SR_ERR_MALLOC;
	}

	capture_us = (uint64_t)pkt.max_samples * pkt.interval_us;
	timeout_us = capture_us * 2 + 1000000;
	if (timeout_us < 2000000)
		timeout_us = 2000000;
	devc->acq_deadline_us = g_get_monotonic_time() + timeout_us;

	/*
	 * Read in ~12 ms chunks with a timeout longer than the FTDI latency
	 * timer and at least two sample periods, as in the reference driver.
	 * A transfer timeout that is too short makes libftdi discard data at
	 * slow sample intervals.
	 */
	{
		uint64_t chunk = (uint64_t)(4.0 / (pkt.interval_us * 1e-6) * 0.012);
		if (chunk < 4)
			chunk = 4;
		if (chunk > 4096)
			chunk = 4096;
		chunk -= chunk % 4;
		if (chunk < 4)
			chunk = 4;
		devc->read_chunk_size = (size_t)chunk;
		devc->read_timeout_ms = 100;
		if (pkt.interval_us / 1000 * 2 + 50 > 100)
			devc->read_timeout_ms = (int)(pkt.interval_us / 1000 * 2 + 50);
	}

	devc->acq_active = TRUE;
	std_session_send_df_header(sdi);
	sr_session_send_meta(sdi, SR_CONF_SAMPLERATE,
			     g_variant_new_uint64(devc->samplerate));
	sr_session_source_add(sdi->session, -1, 0, 5, ds1m12_poll,
			      (void *)sdi);

	sr_info("Acquiring %u samples/ch at %" PRIu64 " Hz (interval %u us, trigger %s).",
		pkt.max_samples, devc->samplerate, pkt.interval_us,
		trigger_sources[devc->trigger_source]);

	return SR_OK;
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;

	if (!devc->acq_active)
		return SR_OK;
	devc->acq_active = FALSE;
	sr_session_source_remove(sdi->session, -1);

	if (devc->device_mode == DS1M12_MODE_LOGGER) {
		uint8_t stop[3];

		g_atomic_int_set((gint *)&devc->ddl_thread_stop, TRUE);
		if (devc->ddl_thread) {
			g_thread_join(devc->ddl_thread);
			devc->ddl_thread = NULL;
		}
		ds1m12_ddl_state_command(FALSE, FALSE, FALSE, stop);
		for (int i = 0; i < 2; i++) {
			ds1m12_uart_write_b(devc, stop, sizeof(stop));
			g_usleep(20000);
			ds1m12_drain_b(devc, 20);
		}
		g_mutex_lock(&devc->ddl_lock);
		g_byte_array_set_size(devc->ddl_rx, 0);
		g_mutex_unlock(&devc->ddl_lock);
		g_byte_array_set_size(devc->ddl_pending, 0);
		devc->ddl_pending_low = -1;
	} else {
		g_free(devc->raw_buf);
		devc->raw_buf = NULL;
		devc->raw_got = 0;
		devc->raw_need = 0;
	}
	std_session_send_df_end(sdi);
	return SR_OK;
}

static struct sr_dev_driver ds1m12_driver_info = {
	.name = "ds1m12",
	.longname = "USB Instruments DS1M12A",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = ds1m12_dev_clear,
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
SR_REGISTER_DEV_DRIVER(ds1m12_driver_info);
