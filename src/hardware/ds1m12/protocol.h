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

#ifndef LIBSIGROK_HARDWARE_DS1M12_PROTOCOL_H
#define LIBSIGROK_HARDWARE_DS1M12_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <ftdi.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"

#define LOG_PREFIX "ds1m12"

#define DS1M12_USB_VID			0x0403
#define DS1M12_USB_PID			0xfac2

#define DS1M12_EEPROM_UA_START_WORD	11
#define DS1M12_EEPROM_UA_WORDS		64

#define DS1M12_NUM_CHANNELS		2
#define DS1M12_NUM_GAINS		9
#define DS1M12_NUM_INTERVALS		15

#define DS1M12_MAX_SAMPLES		8192
#define DS1M12_MAX_RAW_BYTES		(DS1M12_MAX_SAMPLES * 4)
#define DS1M12_FIRMWARE_MAX_SIZE	(4 * 1024 * 1024)

#define DS1M12_MODE_SCOPE		0
#define DS1M12_MODE_LOGGER		1

#define DS1M12_DDL_MIN_INTERVAL_US	10U
#define DS1M12_DDL_MAX_INTERVAL_US	100000000U

struct ds1m12_gain_cal {
	uint16_t offset;
	uint16_t span;
};

struct ds1m12_calibration {
	struct ds1m12_gain_cal ch[DS1M12_NUM_CHANNELS][DS1M12_NUM_GAINS];
	uint16_t fg[4];
};

struct ds1m12_channel_config {
	int gain_idx;		/* 0..8, corresponding to 0.1..50 mV/bit */
	gboolean ac_coupling;
	gboolean active;
	uint64_t probe_factor;
};

enum ds1m12_trigger_source {
	DS1M12_TRIGGER_AUTO = 0,
	DS1M12_TRIGGER_A,
	DS1M12_TRIGGER_B,
	DS1M12_TRIGGER_EXT,
};

struct ds1m12_scan_packet {
	uint8_t config[32];
	size_t config_len;
	uint8_t arm[3];
	uint32_t interval_us;
	uint32_t max_samples;
	uint32_t size_index;	/* 0..3 for 1k/2k/4k/8k */
};

struct dev_context {
	struct ftdi_context *fa;
	struct ftdi_context *fb;
	char *serial;
	int usb_index;
	gboolean opened;
	gboolean a_ready;
	gboolean fa_ready;
	char programmed_size[8];

	struct ds1m12_calibration cal;

	uint64_t samplerate;
	int interval_idx;
	uint64_t limit_samples;
	int trigger_source;
	int trigger_slope;	/* 0 = rising/above, 1 = falling/below */
	double trigger_level;	/* volts */
	gboolean test_mode;
	int device_mode;	/* DS1M12_MODE_SCOPE or DS1M12_MODE_LOGGER */
	uint32_t ddl_interval_us;

	struct ds1m12_channel_config ch[DS1M12_NUM_CHANNELS];

	gboolean acq_active;
	uint8_t *raw_buf;
	size_t raw_got;
	size_t raw_need;
	size_t read_chunk_size;
	int read_timeout_ms;
	int64_t acq_deadline_us;

	/* DDL continuous streaming state. */
	GThread *ddl_thread;
	GMutex ddl_lock;
	GByteArray *ddl_rx;
	GByteArray *ddl_pending;
	int ddl_pending_low;
	gboolean ddl_thread_stop;
	gboolean ddl_thread_error;
	uint64_t ddl_sent[2];
};

/* Shared constants. */
extern const uint64_t ds1m12_samplerates[DS1M12_NUM_INTERVALS];
extern const uint32_t ds1m12_intervals_us[DS1M12_NUM_INTERVALS];
extern const uint64_t ds1m12_gain_uv_per_bit[DS1M12_NUM_GAINS];
extern const int ds1m12_gain_pga_codes[DS1M12_NUM_GAINS];
extern const uint64_t ds1m12_vdivs[DS1M12_NUM_GAINS][2];

SR_PRIV int ds1m12_ftdi_open(struct dev_context *devc, enum ftdi_interface iface,
			     struct ftdi_context **out, int read_timeout_ms,
			     int write_timeout_ms);
SR_PRIV void ds1m12_ftdi_close(struct ftdi_context **ctx);
SR_PRIV int ds1m12_read_calibration(struct dev_context *devc);
SR_PRIV int ds1m12_read_eeprom_ua(struct dev_context *devc, uint8_t ua[128]);

SR_PRIV int ds1m12_cha_sync(struct dev_context *devc);
SR_PRIV int ds1m12_is_programmed(struct dev_context *devc, gboolean *programmed);
SR_PRIV int ds1m12_program_firmware(struct dev_context *devc,
				    const uint8_t *data, size_t len,
				    const char *filename);
SR_PRIV void ds1m12_b_sync(struct dev_context *devc);
SR_PRIV int ds1m12_read_status(struct dev_context *devc, uint8_t *status);
SR_PRIV int ds1m12_drain_b(struct dev_context *devc, int timeout_ms);

SR_PRIV void ds1m12_build_scan_packet(const struct dev_context *devc,
				      struct ds1m12_scan_packet *pkt);
SR_PRIV int ds1m12_build_ddl_start_packet(const struct dev_context *devc,
					  uint8_t pkt[15]);
SR_PRIV void ds1m12_ddl_state_command(gboolean active_a, gboolean active_b,
				      gboolean test_mode, uint8_t out[3]);
SR_PRIV int ds1m12_uart_write_b(struct dev_context *devc,
				const uint8_t *data, size_t len);
SR_PRIV int ds1m12_read_b(struct dev_context *devc, uint8_t *buf,
			  size_t len, int timeout_ms, int *got);
SR_PRIV float ds1m12_raw_to_volts(const struct dev_context *devc, int ci,
				  uint16_t raw, gboolean *max_clip,
				  gboolean *min_clip);
SR_PRIV void ds1m12_decode_buffer(const uint8_t *raw, uint32_t samples,
				  uint16_t *raw_a, uint16_t *raw_b);

#endif
