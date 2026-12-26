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

const uint64_t ds1m12_samplerates[DS1M12_NUM_INTERVALS] = {
	SR_MHZ(1), SR_KHZ(500), SR_KHZ(250), SR_KHZ(100), SR_KHZ(50),
	SR_KHZ(25), SR_KHZ(10), SR_KHZ(5), SR_HZ(2500), SR_HZ(1000),
	SR_HZ(500), SR_HZ(250), SR_HZ(100), SR_HZ(50), SR_HZ(25),
};

const uint32_t ds1m12_intervals_us[DS1M12_NUM_INTERVALS] = {
	1, 2, 4, 10, 20, 40, 100, 200, 400, 1000, 2000, 4000, 10000,
	20000, 40000,
};

const uint64_t ds1m12_gain_uv_per_bit[DS1M12_NUM_GAINS] = {
	100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000,
};

const int ds1m12_gain_pga_codes[DS1M12_NUM_GAINS] = {
	7, 6, 5, 4, 3, 2, 1, 1, 1,
};

/* 4096 codes / 8 vertical divisions. */
const uint64_t ds1m12_vdivs[DS1M12_NUM_GAINS][2] = {
	{ 256, 5000 },		/* 51.2 mV/div */
	{ 512, 5000 },		/* 102.4 mV/div */
	{ 256, 1000 },		/* 256 mV/div */
	{ 512, 1000 },		/* 512 mV/div */
	{ 1024, 1000 },		/* 1.024 V/div */
	{ 2560, 1000 },		/* 2.56 V/div */
	{ 5120, 1000 },		/* 5.12 V/div */
	{ 10240, 1000 },	/* 10.24 V/div */
	{ 25600, 1000 },	/* 25.6 V/div */
};

static int ds1m12_round_ratio(double a, double b)
{
	double q, rem;

	q = a / b;
	rem = fmod(a, b);
	if (q >= 0.0) {
		if (rem > 0.5 * b)
			q += 1.0;
	} else {
		if (rem < -0.5 * b)
			q -= 1.0;
	}
	return (int)q;
}

static int32_t ds1m12_s32(int64_t v)
{
	return (int32_t)(uint32_t)v;
}

static int ds1m12_clamp_int(int v, int lo, int hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return v;
}

int ds1m12_ftdi_open(struct dev_context *devc, enum ftdi_interface iface,
		     struct ftdi_context **out, int read_timeout_ms,
		     int write_timeout_ms)
{
	struct ftdi_context *ctx;
	const char *serial;
	int ret, index;

	ctx = ftdi_new();
	if (!ctx) {
		sr_err("Failed to allocate libftdi context.");
		return SR_ERR_MALLOC;
	}

	ret = ftdi_set_interface(ctx, iface);
	if (ret != 0) {
		sr_err("ftdi_set_interface failed (%d): %s", ret,
		       ftdi_get_error_string(ctx));
		ftdi_free(ctx);
		return SR_ERR;
	}

	serial = (devc->serial && devc->serial[0]) ? devc->serial : NULL;
	index = serial ? 0 : devc->usb_index;
	ret = ftdi_usb_open_desc_index(ctx, DS1M12_USB_VID, DS1M12_USB_PID,
				       NULL, serial, index);
	if (ret != 0) {
		sr_err("Cannot open DS1M12 FTDI interface %s (%04x:%04x): %s",
		       iface == INTERFACE_B ? "B" : "A",
		       DS1M12_USB_VID, DS1M12_USB_PID,
		       ftdi_get_error_string(ctx));
		ftdi_free(ctx);
		return SR_ERR;
	}

	ctx->usb_read_timeout = read_timeout_ms;
	ctx->usb_write_timeout = write_timeout_ms;
	*out = ctx;

	return SR_OK;
}

void ds1m12_ftdi_close(struct ftdi_context **ctx)
{
	if (!ctx || !*ctx)
		return;
	ftdi_usb_close(*ctx);
	ftdi_free(*ctx);
	*ctx = NULL;
}

static int ds1m12_write(struct ftdi_context *ctx, const uint8_t *data, size_t len)
{
	size_t off;
	int r;

	off = 0;
	while (off < len) {
		r = ftdi_write_data(ctx, data + off, (int)(len - off));
		if (r < 0) {
			sr_dbg("ftdi_write_data failed (%d): %s", r,
			       ftdi_get_error_string(ctx));
			return SR_ERR_IO;
		}
		if (r == 0) {
			g_usleep(1000);
			continue;
		}
		off += (size_t)r;
	}
	return SR_OK;
}

int ds1m12_read_b(struct dev_context *devc, uint8_t *buf, size_t len,
		  int timeout_ms, int *got)
{
	int r, prev_timeout;

	if (got)
		*got = 0;
	if (!devc->fb)
		return SR_ERR;

	prev_timeout = devc->fb->usb_read_timeout;
	devc->fb->usb_read_timeout = timeout_ms;
	r = ftdi_read_data(devc->fb, buf, (int)len);
	devc->fb->usb_read_timeout = prev_timeout;
	if (r < 0) {
		if (r == LIBUSB_ERROR_TIMEOUT) {
			if (got)
				*got = 0;
			return SR_OK;
		}
		{
			const char *err = ftdi_get_error_string(devc->fb);
			if (err && (strstr(err, "time") || strstr(err, "Time"))) {
				if (got)
					*got = 0;
				return SR_OK;
			}
		}
		sr_dbg("ftdi_read_data failed (%d): %s", r,
		       ftdi_get_error_string(devc->fb));
		return SR_ERR_IO;
	}
	if (got)
		*got = r;
	return SR_OK;
}

int ds1m12_drain_b(struct dev_context *devc, int timeout_ms)
{
	uint8_t tmp[4096];
	int i, got, ret;

	for (i = 0; i < 64; i++) {
		ret = ds1m12_read_b(devc, tmp, sizeof(tmp), timeout_ms, &got);
		if (ret != SR_OK)
			return ret;
		if (got <= 0)
			break;
	}
	return SR_OK;
}

int ds1m12_uart_write_b(struct dev_context *devc, const uint8_t *data,
			size_t len)
{
	return ds1m12_write(devc->fb, data, len);
}

int ds1m12_read_eeprom_ua(struct dev_context *devc, uint8_t ua[128])
{
	unsigned int i;
	unsigned short word;
	int ret;

	if (!devc->fb)
		return SR_ERR;

	for (i = 0; i < DS1M12_EEPROM_UA_WORDS; i++) {
		ret = ftdi_read_eeprom_location(devc->fb,
						DS1M12_EEPROM_UA_START_WORD + i, &word);
		if (ret != 0) {
			sr_err("Failed to read EEPROM word %u: %s",
			       DS1M12_EEPROM_UA_START_WORD + i,
			       ftdi_get_error_string(devc->fb));
			return SR_ERR;
		}
		ua[2 * i] = word & 0xff;
		ua[2 * i + 1] = (word >> 8) & 0xff;
	}
	return SR_OK;
}

int ds1m12_read_calibration(struct dev_context *devc)
{
	uint8_t ua[128];
	uint16_t words[54];
	unsigned int i, ci, gi;
	int ret;

	ret = ds1m12_read_eeprom_ua(devc, ua);
	if (ret != SR_OK)
		return ret;

	for (i = 0; i < 54; i++)
		words[i] = ua[2 * i] | (ua[2 * i + 1] << 8);

	if (words[0] == 0x0000 || words[0] == 0xffff) {
		sr_err("EEPROM calibration area looks unprogrammed (word0=0x%04x).",
		       words[0]);
		return SR_ERR;
	}

	for (ci = 0; ci < DS1M12_NUM_CHANNELS; ci++) {
		for (gi = 0; gi < DS1M12_NUM_GAINS; gi++) {
			devc->cal.ch[ci][gi].offset = words[ci * 18 + gi * 2];
			devc->cal.ch[ci][gi].span = words[ci * 18 + gi * 2 + 1];
			if (devc->cal.ch[ci][gi].span == 0) {
				sr_err("EEPROM calibration has zero span for ch %c gain %u.",
				       ci ? 'B' : 'A', gi + 1);
				return SR_ERR;
			}
		}
	}
	for (i = 0; i < 4; i++)
		devc->cal.fg[i] = words[50 + i];
	if (devc->cal.fg[2] == 0 || devc->cal.fg[3] == 0) {
		sr_err("EEPROM function-generator calibration is invalid.");
		return SR_ERR;
	}

	sr_dbg("Calibration read from EEPROM (serial %s).",
	       devc->serial ? devc->serial : "(none)");
	return SR_OK;
}

static int ds1m12_cha_read_status(struct dev_context *devc, uint8_t *status)
{
	static const uint8_t cmd[] = { 0x81, 0x87 };
	uint8_t buf[64];
	unsigned int i;
	int64_t deadline;
	int ret;

	if (!devc->fa)
		return SR_ERR;

	/* Drain channel A. */
	for (i = 0; i < 32; i++) {
		int prev = devc->fa->usb_read_timeout;
		int r;
		devc->fa->usb_read_timeout = 5;
		r = ftdi_read_data(devc->fa, buf, sizeof(buf));
		devc->fa->usb_read_timeout = prev;
		if (r <= 0)
			break;
	}

	ret = ds1m12_write(devc->fa, cmd, sizeof(cmd));
	if (ret != SR_OK)
		return ret;

	deadline = g_get_monotonic_time() + 500 * 1000;
	while (g_get_monotonic_time() < deadline) {
		int prev = devc->fa->usb_read_timeout;
		int r;
		devc->fa->usb_read_timeout = 20;
		r = ftdi_read_data(devc->fa, buf, 1);
		devc->fa->usb_read_timeout = prev;
		if (r > 0) {
			*status = buf[0];
			return SR_OK;
		}
		if (r < 0 && r != LIBUSB_ERROR_TIMEOUT) {
			const char *err = ftdi_get_error_string(devc->fa);
			if (!err || (!strstr(err, "time") && !strstr(err, "Time")))
				return SR_ERR_IO;
		}
	}
	return SR_ERR_TIMEOUT;
}

int ds1m12_cha_sync(struct dev_context *devc)
{
	uint8_t buf[256];
	int64_t deadline;
	int ret, got;
	unsigned int i, found;

	if (!devc->fa)
		return SR_ERR;

	/* Drain stale data quickly. */
	for (i = 0; i < 32; i++) {
		int prev = devc->fa->usb_read_timeout;
		int r;
		devc->fa->usb_read_timeout = 5;
		r = ftdi_read_data(devc->fa, buf, sizeof(buf));
		devc->fa->usb_read_timeout = prev;
		if (r <= 0)
			break;
	}

	deadline = g_get_monotonic_time() + 1000 * 1000;
	for (;;) {
		ret = ds1m12_write(devc->fa, (const uint8_t *)"\xaa", 1);
		if (ret != SR_OK)
			return ret;
		g_usleep(2000);
		got = 0;
		{
			int prev = devc->fa->usb_read_timeout;
			int r;
			devc->fa->usb_read_timeout = 20;
			r = ftdi_read_data(devc->fa, buf, sizeof(buf));
			devc->fa->usb_read_timeout = prev;
			if (r < 0 && r != LIBUSB_ERROR_TIMEOUT) {
				const char *err = ftdi_get_error_string(devc->fa);
				if (!err || (!strstr(err, "time") && !strstr(err, "Time")))
					return SR_ERR_IO;
			} else if (r > 0) {
				got = r;
			}
		}
		found = FALSE;
		for (i = 0; i < (unsigned int)got; i++) {
			if (buf[i] == 0xaa) {
				found = TRUE;
				break;
			}
		}
		if (found)
			break;
		if (g_get_monotonic_time() > deadline) {
			sr_err("No MPSSE sync response to 0xAA from channel A.");
			return SR_ERR_TIMEOUT;
		}
	}

	ret = ds1m12_write(devc->fa, (const uint8_t *)"\xab", 1);
	if (ret != SR_OK)
		return ret;

	deadline = g_get_monotonic_time() + 1000 * 1000;
	for (;;) {
		int prev = devc->fa->usb_read_timeout;
		int r;
		devc->fa->usb_read_timeout = 20;
		r = ftdi_read_data(devc->fa, buf, sizeof(buf));
		devc->fa->usb_read_timeout = prev;
		got = 0;
		if (r < 0 && r != LIBUSB_ERROR_TIMEOUT) {
			const char *err = ftdi_get_error_string(devc->fa);
			if (!err || (!strstr(err, "time") && !strstr(err, "Time")))
				return SR_ERR_IO;
		} else if (r > 0) {
			got = r;
		}
		for (i = 0; i < (unsigned int)got; i++) {
			if (buf[i] == 0xab)
				return SR_OK;
		}
		if (g_get_monotonic_time() > deadline) {
			sr_err("No MPSSE sync response to 0xAB from channel A.");
			return SR_ERR_TIMEOUT;
		}
	}
}

int ds1m12_is_programmed(struct dev_context *devc, gboolean *programmed)
{
	uint8_t status;
	int ret;

	if (!devc->a_ready) {
		ret = ds1m12_cha_sync(devc);
		if (ret != SR_OK)
			return ret;
		devc->a_ready = TRUE;
	}
	ret = ds1m12_cha_read_status(devc, &status);
	if (ret != SR_OK)
		return ret;
	*programmed = (status & 0x10) ? TRUE : FALSE;
	return SR_OK;
}

int ds1m12_program_firmware(struct dev_context *devc,
			    const uint8_t *data, size_t len,
			    const char *filename)
{
	static const uint8_t seq6[] = { 0x86, 0x00, 0x00, 0x80, 0x06, 0x87 };
	static const uint8_t seq9[] = { 0x80, 0x06, 0x87, 0x80, 0x02, 0x87,
					0x80, 0x06, 0x87 };
	uint8_t *buf;
	size_t off, chunk;
	uint8_t status;
	int ret;

	if (!data || len == 0) {
		sr_err("Firmware blob '%s' is empty.",
		       filename ? filename : "(unknown)");
		return SR_ERR;
	}
	if (len > DS1M12_FIRMWARE_MAX_SIZE) {
		sr_err("Refusing oversized firmware blob '%s'.", filename);
		return SR_ERR;
	}

	if (!devc->a_ready) {
		ret = ds1m12_cha_sync(devc);
		if (ret != SR_OK)
			return ret;
		devc->a_ready = TRUE;
	}

	ret = ds1m12_cha_sync(devc);
	if (ret != SR_OK)
		return ret;

	ret = ds1m12_write(devc->fa, seq6, sizeof(seq6));
	if (ret != SR_OK)
		return ret;
	g_usleep(20000);

	ftdi_usb_reset(devc->fa);
	ftdi_usb_reset(devc->fa);
	g_usleep(5000);

	ret = ds1m12_write(devc->fa, seq9, sizeof(seq9));
	if (ret != SR_OK)
		return ret;
	g_usleep(5000);

	(void)ds1m12_cha_read_status(devc, &status);

	off = 0;
	buf = g_try_malloc(0x4000 + 3);
	if (!buf)
		return SR_ERR_MALLOC;
	while (off < len) {
		chunk = len - off;
		if (chunk > 0x4000)
			chunk = 0x4000;
		buf[0] = 0x19;
		buf[1] = (chunk - 1) & 0xff;
		buf[2] = ((chunk - 1) >> 8) & 0xff;
		memcpy(buf + 3, data + off, chunk);
		ret = ds1m12_write(devc->fa, buf, chunk + 3);
		if (ret != SR_OK) {
			g_free(buf);
			return ret;
		}
		g_usleep(2000);
		(void)ds1m12_cha_read_status(devc, &status);
		off += chunk;
	}
	g_free(buf);

	ret = ds1m12_write(devc->fa, seq6, sizeof(seq6));
	if (ret != SR_OK)
		return ret;
	g_usleep(10000);

	ret = ds1m12_cha_read_status(devc, &status);
	if (ret != SR_OK)
		return ret;
	if (!(status & 0x10)) {
		sr_err("FPGA did not assert CONF_DONE after programming %s (status 0x%02x).",
		       filename ? filename : "(unknown)", status);
		return SR_ERR;
	}
	sr_info("Uploaded FPGA gateware '%s' (%zu bytes).", filename, len);
	return SR_OK;
}

void ds1m12_b_sync(struct dev_context *devc)
{
	static const uint8_t aa = 0xaa, ab = 0xab;
	uint8_t buf[256];
	int64_t deadline;
	int ret, got;
	unsigned int i, found;

	ret = ds1m12_drain_b(devc, 30);
	if (ret != SR_OK)
		sr_warn("Failed to drain channel B before handshake.");

	deadline = g_get_monotonic_time() + 1000 * 1000;
	for (;;) {
		ret = ds1m12_write(devc->fb, &aa, 1);
		if (ret != SR_OK)
			return;
		g_usleep(2000);
		got = 0;
		if (ds1m12_read_b(devc, buf, sizeof(buf), 100, &got) != SR_OK)
			return;
		found = FALSE;
		for (i = 0; i < (unsigned int)got; i++) {
			if (buf[i] == 0xaa) {
				found = TRUE;
				break;
			}
		}
		if (found)
			break;
		if (g_get_monotonic_time() > deadline) {
			sr_err("No 0xAA handshake echo from the DS1M12.");
			return;
		}
	}

	ret = ds1m12_write(devc->fb, &ab, 1);
	if (ret != SR_OK)
		return;
	deadline = g_get_monotonic_time() + 1000 * 1000;
	for (;;) {
		got = 0;
		if (ds1m12_read_b(devc, buf, sizeof(buf), 100, &got) != SR_OK)
			return;
		for (i = 0; i < (unsigned int)got; i++) {
			if (buf[i] == 0xab)
				return;
		}
		if (g_get_monotonic_time() > deadline) {
			sr_err("No 0xAB handshake echo from the DS1M12.");
			return;
		}
	}
}

int ds1m12_read_status(struct dev_context *devc, uint8_t *status)
{
	static const uint8_t cmd = 0xb0;
	int64_t deadline;
	int ret, got;
	uint8_t b;

	ret = ds1m12_write(devc->fb, &cmd, 1);
	if (ret != SR_OK)
		return ret;
	deadline = g_get_monotonic_time() + 1000 * 1000;
	while (g_get_monotonic_time() < deadline) {
		got = 0;
		ret = ds1m12_read_b(devc, &b, 1, 100, &got);
		if (ret != SR_OK)
			return ret;
		if (got > 0) {
			*status = b;
			return SR_OK;
		}
	}
	return SR_ERR_TIMEOUT;
}

void ds1m12_decode_buffer(const uint8_t *raw, uint32_t samples,
			  uint16_t *raw_a, uint16_t *raw_b)
{
	uint32_t i;
	uint8_t slots[4];
	unsigned int j;

	for (i = 0; i < samples; i++) {
		slots[0] = slots[1] = slots[2] = slots[3] = 0;
		for (j = 0; j < 4; j++) {
			uint8_t byte = raw[i * 4 + j];
			slots[byte >> 6] = byte & 0x3f;
		}
		raw_a[i] = ((uint16_t)slots[1] << 6) | slots[0];
		raw_b[i] = ((uint16_t)slots[3] << 6) | slots[2];
	}
}

float ds1m12_raw_to_volts(const struct dev_context *devc, int ci,
			  uint16_t raw, gboolean *max_clip,
			  gboolean *min_clip)
{
	const struct ds1m12_gain_cal *cal;
	const struct ds1m12_channel_config *ch;
	int64_t num, scaled, uv;

	cal = &devc->cal.ch[ci][devc->ch[ci].gain_idx];
	ch = &devc->ch[ci];
	if (raw == 0 && max_clip)
		*max_clip = TRUE;
	if (raw == 0xfff && min_clip)
		*min_clip = TRUE;
	num = ((int64_t)raw - (int64_t)cal->offset) * 4096;
	scaled = num / (int64_t)cal->span;
	uv = scaled * (int64_t)ds1m12_gain_uv_per_bit[devc->ch[ci].gain_idx];
	uv *= (int64_t)ch->probe_factor;
	return (float)((double)uv / 1000000.0);
}

static void ds1m12_trigger_prefix(const struct dev_context *devc,
				  uint8_t *buf, size_t *len)
{
	double level_mv;
	int64_t lvl_mv;
	const struct ds1m12_gain_cal *cal;
	uint64_t gain_uv;
	int t, t2, v, b1, b2;
	int64_t prod;
	uint32_t q, uv32;

	level_mv = devc->trigger_level * 1000.0;
	lvl_mv = (int64_t)llround(level_mv);

	if (devc->trigger_source == DS1M12_TRIGGER_EXT) {
		int fg1, n, val2;
		double ratio;

		fg1 = ds1m12_clamp_int((int)devc->cal.fg[1], 0, 0x3ff);
		if (lvl_mv < -3500)
			lvl_mv = -3500;
		if (lvl_mv > 3500)
			lvl_mv = 3500;
		ratio = (double)devc->cal.fg[2] / (double)devc->cal.fg[3];
		n = ds1m12_round_ratio((double)lvl_mv, ratio);
		val2 = ds1m12_clamp_int(0x1ff - n, 0, 0x3ff);
		buf[0] = 0x07;
		buf[1] = 0x80;
		buf[2] = 0x00;
		buf[3] = fg1 & 0x1f;
		buf[4] = (fg1 >> 5) & 0x1f;
		buf[5] = (val2 & 0x1f) | 0x80;
		buf[6] = ((val2 >> 5) & 0x1f) | 0xa0;
		*len = 7;
		return;
	}

	if (devc->trigger_source == DS1M12_TRIGGER_A) {
		cal = &devc->cal.ch[0][devc->ch[0].gain_idx];
		gain_uv = ds1m12_gain_uv_per_bit[devc->ch[0].gain_idx];
		t = ds1m12_round_ratio(level_mv * 1000.0, (double)gain_uv);
		prod = ds1m12_s32((int64_t)t * (int64_t)cal->span);
		t2 = ds1m12_round_ratio((double)prod, 4096.0);
	} else {
		cal = &devc->cal.ch[1][devc->ch[1].gain_idx];
		gain_uv = ds1m12_gain_uv_per_bit[devc->ch[1].gain_idx];
		uv32 = (uint32_t)(uint64_t)(lvl_mv * 1000);
		q = uv32 / (uint32_t)gain_uv;
		prod = ds1m12_s32((int64_t)(uint32_t)q * (int64_t)cal->span);
		t2 = ds1m12_round_ratio((double)prod, 4096.0);
	}
	v = (t2 + (int)cal->offset) >> 4;
	b1 = (v - 1 > 1 ? v - 1 : 1) & 0xff;
	b2 = (v > 2 ? v : 2) & 0xff;
	buf[0] = 0x01;
	buf[1] = (uint8_t)b1;
	buf[2] = (uint8_t)b2;
	*len = 3;
}

void ds1m12_build_scan_packet(const struct dev_context *devc,
			      struct ds1m12_scan_packet *pkt)
{
	uint8_t prefix[16];
	size_t plen, off;
	uint8_t ga, gb, flags, low, high, cfg;
	uint32_t delay, interval_us;
	int vi;

	memset(pkt, 0, sizeof(*pkt));
	off = 0;

	if (devc->trigger_source != DS1M12_TRIGGER_AUTO) {
		ds1m12_trigger_prefix(devc, prefix, &plen);
		memcpy(pkt->config + off, prefix, plen);
		off += plen;
	}

	if (devc->trigger_source == DS1M12_TRIGGER_AUTO) {
		pkt->config[off++] = 0x04;
		pkt->config[off++] = 0x00;
		pkt->config[off++] = 0x00;
	} else {
		int pw = 3;
		low = pw & 0xff;
		high = (pw >> 8) & 0x03;
		if (devc->trigger_source == DS1M12_TRIGGER_EXT) {
			cfg = (high | (devc->trigger_slope ? 0xe0 : 0xc0)) & 0xff;
		} else {
			cfg = (devc->trigger_source == DS1M12_TRIGGER_B) ? 0x08 : 0x00;
			cfg |= devc->trigger_slope ? 0x40 : 0x20;
			cfg = (cfg | high) & 0xff;
		}
		pkt->config[off++] = 0x04;
		pkt->config[off++] = low;
		pkt->config[off++] = cfg;
	}

	interval_us = ds1m12_intervals_us[devc->interval_idx];
	pkt->interval_us = interval_us;
	pkt->config[off++] = 0x02;
	pkt->config[off++] = interval_us & 0xff;
	pkt->config[off++] = (interval_us >> 8) & 0xff;

	ga = ((ds1m12_gain_pga_codes[devc->ch[0].gain_idx] & 0x07) | 0x08);
	gb = ((ds1m12_gain_pga_codes[devc->ch[1].gain_idx] & 0x07) | 0x08);
	pkt->config[off++] = 0x03;
	pkt->config[off++] = ga;
	pkt->config[off++] = gb;

	flags = (devc->trigger_source == DS1M12_TRIGGER_EXT) ? 0x80 : 0x00;
	if (!devc->ch[0].ac_coupling)
		flags |= 0x01;
	if (!devc->ch[1].ac_coupling)
		flags |= 0x02;
	if (!devc->ch[1].active)
		flags |= 0x08;
	if (!devc->ch[0].active)
		flags |= 0x10;
	/* Function generator is not controlled by this driver; keep it off. */
	flags |= 0x04;
	pkt->config[off++] = 0x00;
	pkt->config[off++] = flags;
	pkt->config[off++] = 0x9f;

	delay = 0;
	pkt->config[off++] = 0x05;
	pkt->config[off++] = delay & 0xff;
	pkt->config[off++] = (delay >> 8) & 0xff;

	pkt->config_len = off;

	pkt->arm[0] = devc->test_mode ? 0xc0 : 0x80;
	pkt->arm[1] = 0x00;
	pkt->arm[2] = 0x00;

	for (vi = 0; vi < 4; vi++) {
		uint32_t n = 1024U << vi;
		if (devc->limit_samples <= n) {
			pkt->size_index = vi;
			pkt->max_samples = n;
			break;
		}
		pkt->size_index = 3;
		pkt->max_samples = 8192;
	}
}

void ds1m12_ddl_state_command(gboolean active_a, gboolean active_b,
			      gboolean test_mode, uint8_t out[3])
{
	uint8_t low, high;

	low = active_a ? 0x08 : 0x18;
	high = active_a ? 0x38 : 0x18;
	if (active_b) {
		low &= ~0x08;
		high |= 0x40;
	}
	low |= 0x04;
	high |= 0x04;
	if (test_mode)
		high |= 0x80;
	out[0] = 0x00;
	out[1] = low;
	out[2] = high;
}

int ds1m12_build_ddl_start_packet(const struct dev_context *devc,
				  uint8_t pkt[15])
{
	uint32_t interval_us, p;
	uint8_t coupling, gain_a, gain_b;

	interval_us = devc->ddl_interval_us;
	if (interval_us < DS1M12_DDL_MIN_INTERVAL_US ||
	    interval_us > DS1M12_DDL_MAX_INTERVAL_US)
		return SR_ERR_ARG;
	if (devc->ch[0].gain_idx >= 7 || devc->ch[1].gain_idx >= 7)
		return SR_ERR_ARG;

	p = interval_us - 1;
	gain_a = (ds1m12_gain_pga_codes[devc->ch[0].gain_idx] & 0x07) | 0x08;
	gain_b = (ds1m12_gain_pga_codes[devc->ch[1].gain_idx] & 0x07) | 0x08;
	coupling = (devc->ch[0].ac_coupling ? 0 : 1) |
		   (devc->ch[1].ac_coupling ? 0 : 2);

	pkt[0] = 0x02;
	pkt[1] = p & 0xff;
	pkt[2] = (p >> 8) & 0xff;
	pkt[3] = 0x08;
	pkt[4] = (p >> 16) & 0xff;
	pkt[5] = (p >> 24) & 0xff;
	pkt[6] = 0x03;
	pkt[7] = gain_a;
	pkt[8] = gain_b;
	pkt[9] = 0x00;
	pkt[10] = coupling & 0xff;
	pkt[11] = 0x03;
	ds1m12_ddl_state_command(devc->ch[0].active, devc->ch[1].active,
				 devc->test_mode, pkt + 12);
	return SR_OK;
}
