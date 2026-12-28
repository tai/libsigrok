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
#include <string.h>
#include "protocol.h"

/*
 * National Instruments USB-6008/6009 wire protocol.  Command packets go to
 * bulk endpoint 0x01, short replies to 0x81, and analog input samples to
 * 0x82.  All fields are big-endian.  The packet layout and command sequence
 * were verified against hardware and the NIUSBMXB6008.bin firmware; see
 * README.md and the notes in Work/ni-usb6008/docs/PROTOCOL.md.
 */

const int ni_usb6008_range_mv[NI_USB6008_NUM_RANGES] = {
	20000, 10000, 5000, 4000, 2500, 2000, 1250, 1000,
};

static const uint8_t ack_body[6] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x02,
};

static void put_be16(uint8_t *p, uint16_t v)
{
	p[0] = v >> 8;
	p[1] = v & 0xff;
}

static uint16_t get_be16(const uint8_t *p)
{
	return ((uint16_t)p[0] << 8) | p[1];
}

/*
 * Build the verified control message:
 *
 *   00 01 <total:be16> <inner:be16>
 *   01 <opcode> 02 <subsystem> 00 00 <data...>
 *
 * total = 6 + message length, inner = 2 + message length.  Returns the
 * packet length, or 0 when the packet would not fit.
 */
static size_t build_control_packet(uint8_t *out, size_t out_size,
				   uint8_t opcode, uint8_t subsystem,
				   const uint8_t *data, size_t data_len,
				   gboolean zero_word)
{
	size_t msg_len = 4 + (zero_word ? 2 : 0) + data_len;
	size_t total = 6 + msg_len;
	size_t inner = 2 + msg_len;
	uint8_t *msg;

	if (total > out_size || total > 0xffff)
		return 0;
	out[0] = 0x00;
	out[1] = 0x01;
	put_be16(out + 2, (uint16_t)total);
	put_be16(out + 4, (uint16_t)inner);
	msg = out + 6;
	msg[0] = 0x01;
	msg[1] = opcode;
	msg[2] = 0x02;
	msg[3] = subsystem;
	if (zero_word) {
		msg[4] = 0x00;
		msg[5] = 0x00;
		msg += 2;
	}
	if (data_len)
		memcpy(msg + 4, data, data_len);
	return total;
}

SR_PRIV int ni_usb6008_rate_to_decim(int nch, uint64_t requested,
				     uint64_t *decim, uint64_t *actual_rate)
{
	uint64_t den, d, ad, actual;

	if (nch <= 0 || nch > NI_USB6008_NUM_CHANNELS)
		return SR_ERR_ARG;
	if (decim)
		*decim = 0;
	if (actual_rate)
		*actual_rate = 0;

	if (requested == 0) {
		d = 1;
	} else {
		if (requested > NI_USB6008_HW_AGGREGATE_RATE)
			return SR_ERR_ARG;
		den = (uint64_t)nch * requested;
		d = (NI_USB6008_HW_AGGREGATE_RATE + den / 2) / den;
		if (d < 1)
			d = 1;
		if (d > NI_USB6008_HW_AGGREGATE_RATE)
			return SR_ERR_ARG;
	}
	ad = (uint64_t)nch * d;
	actual = (NI_USB6008_HW_AGGREGATE_RATE + ad / 2) / ad;
	if (actual < 1)
		actual = 1;
	if (requested != 0 && actual != requested)
		return SR_ERR_ARG;
	if (decim)
		*decim = d;
	if (actual_rate)
		*actual_rate = actual;
	return SR_OK;
}

SR_PRIV int ni_usb6008_write_command(struct dev_context *devc,
				     const uint8_t *buf, size_t len)
{
	int ret, transferred = 0;

	if (!devc->usb || !devc->usb->devhdl)
		return SR_ERR_DEV_CLOSED;
	if (!buf || len == 0 || len > 0xffff)
		return SR_ERR_ARG;

	ret = libusb_bulk_transfer(devc->usb->devhdl,
				   NI_USB6008_EP_CMD_OUT,
				   (unsigned char *)buf, (int)len,
				   &transferred,
				   NI_USB6008_CMD_TIMEOUT_MS);
	if (ret != 0) {
		sr_err("Command write failed: %s.",
		       libusb_error_name(ret));
		return SR_ERR_IO;
	}
	if (transferred != (int)len) {
		sr_err("Short command write (%d of %zu bytes).",
		       transferred, len);
		return SR_ERR_IO;
	}
	return SR_OK;
}

SR_PRIV int ni_usb6008_read_response(struct dev_context *devc,
				     uint8_t *buf, size_t bufsize,
				     size_t *actual)
{
	int ret, n = 0;

	if (!devc->usb || !devc->usb->devhdl)
		return SR_ERR_DEV_CLOSED;
	if (!buf || bufsize == 0)
		return SR_ERR_ARG;

	ret = libusb_bulk_transfer(devc->usb->devhdl,
				   NI_USB6008_EP_CTRL_IN,
				   buf, (int)bufsize, &n,
				   NI_USB6008_CMD_TIMEOUT_MS);
	if (ret != 0) {
		sr_err("Command response read failed: %s.",
		       libusb_error_name(ret));
		return SR_ERR_IO;
	}
	if (n <= 0) {
		sr_err("Empty command response.");
		return SR_ERR_IO;
	}
	if (actual)
		*actual = (size_t)n;
	return SR_OK;
}

SR_PRIV int ni_usb6008_exec_ack(struct dev_context *devc,
				const uint8_t *packet, size_t len,
				const char *what)
{
	uint8_t resp[NI_USB6008_MAX_PACKET_LEN];
	size_t actual = 0, total, inner;
	int ret;

	ret = ni_usb6008_write_command(devc, packet, len);
	if (ret != SR_OK)
		return ret;
	ret = ni_usb6008_read_response(devc, resp, sizeof(resp), &actual);
	if (ret != SR_OK)
		return ret;

	if (actual < NI_USB6008_ACK_LEN ||
	    resp[0] != 0x00 || resp[1] != 0x01) {
		sr_err("%s: malformed response (len=%zu).", what, actual);
		return SR_ERR_IO;
	}
	total = get_be16(resp + 2);
	inner = get_be16(resp + 4);
	if (total < NI_USB6008_ACK_LEN || total > actual ||
	    inner != total - 4) {
		sr_err("%s: inconsistent response header "
		       "(total=%zu inner=%zu len=%zu).",
		       what, total, inner, actual);
		return SR_ERR_IO;
	}
	if (total != NI_USB6008_ACK_LEN ||
	    memcmp(resp + 6, ack_body, sizeof(ack_body)) != 0) {
		sr_err("%s failed: status=0x%02x.",
		       what, actual >= 12 ? resp[11] : 0);
		return SR_ERR_IO;
	}
	return SR_OK;
}

/* Build and send one AI configuration command and wait for its ACK. */
static int send_ai_cmd(struct dev_context *devc, uint8_t opcode,
		       const uint8_t *data, size_t data_len,
		       const char *what)
{
	uint8_t pkt[NI_USB6008_MAX_PACKET_LEN];
	size_t len;

	len = build_control_packet(pkt, sizeof(pkt), opcode, 0x02,
				   data, data_len, TRUE);
	if (!len) {
		sr_err("%s: command does not fit.", what);
		return SR_ERR_DATA;
	}
	return ni_usb6008_exec_ack(devc, pkt, len, what);
}

SR_PRIV int ni_usb6008_send_ai_setup(struct dev_context *devc,
				     const int *channels, const int *modes,
				     int nch, int range_mv)
{
	uint8_t data[16 + 2 * NI_USB6008_NUM_CHANNELS];
	size_t data_len;
	uint8_t pkt[NI_USB6008_MAX_PACKET_LEN];
	size_t len;
	int i, ret;

	if (nch < 1 || nch > NI_USB6008_NUM_CHANNELS)
		return SR_ERR_ARG;
	if (range_mv <= 0 || range_mv > 32767)
		return SR_ERR_ARG;

	/* 1. Channel list (0x0f / AI): 00 <2+2n> <channel:u16>... */
	data[0] = 0x00;
	data[1] = (uint8_t)(2 + 2 * nch);
	for (i = 0; i < nch; i++)
		put_be16(data + 2 + 2 * i, (uint16_t)channels[i]);
	data_len = (size_t)(2 + 2 * nch);
	ret = send_ai_cmd(devc, 0x0f, data, data_len,
			  "AI channel list");
	if (ret != SR_OK)
		return ret;

	/* 2. Mode vector (0x0e / AI): 00 <2+n> <mode...> */
	data[0] = 0x00;
	data[1] = (uint8_t)(2 + nch);
	for (i = 0; i < nch; i++)
		data[2 + i] = (uint8_t)modes[i];
	ret = send_ai_cmd(devc, 0x0e, data, (size_t)(2 + nch),
			  "AI mode vector");
	if (ret != SR_OK)
		return ret;

	/*
	 * 3. Range (0x10 / AI):
	 *    00 00 <max_mV:s16> ff ff <min_mV:s16> fd fd
	 *    <2+2n> <channel:u16>...
	 */
	data[0] = 0x00;
	data[1] = 0x00;
	put_be16(data + 2, (uint16_t)(int16_t)range_mv);
	data[4] = 0xff;
	data[5] = 0xff;
	put_be16(data + 6, (uint16_t)(int16_t)(-range_mv));
	data[8] = 0xfd;
	data[9] = 0xfd;
	put_be16(data + 10, (uint16_t)(2 + 2 * nch));
	for (i = 0; i < nch; i++)
		put_be16(data + 12 + 2 * i, (uint16_t)channels[i]);
	data_len = (size_t)(12 + 2 * nch);
	len = build_control_packet(pkt, sizeof(pkt), 0x10, 0x02,
				   data, data_len, TRUE);
	if (!len)
		return SR_ERR_DATA;
	return ni_usb6008_exec_ack(devc, pkt, len, "AI range");
}

SR_PRIV int ni_usb6008_send_teardown(struct dev_context *devc)
{
	static const struct {
		uint8_t opcode;
		uint8_t subsystem;
		const char *what;
	} cmds[] = {
		{ 0x0b, 0x00, "AI stop" },
		{ 0x0c, 0x00, "generic reset" },
		{ 0x0c, 0x03, "AID reset" },
		{ 0x0d, 0x00, "generic close" },
	};
	uint8_t pkt[NI_USB6008_MAX_PACKET_LEN];
	size_t len;
	size_t i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(cmds); i++) {
		len = build_control_packet(pkt, sizeof(pkt), cmds[i].opcode,
					   cmds[i].subsystem, NULL, 0, TRUE);
		if (!len)
			continue;
		ret = ni_usb6008_exec_ack(devc, pkt, len, cmds[i].what);
		if (ret != SR_OK) {
			sr_dbg("Teardown stopped after '%s'.", cmds[i].what);
			return ret;
		}
	}
	return SR_OK;
}

SR_PRIV int ni_usb6008_send_sample_request(struct dev_context *devc,
					   uint32_t count)
{
	uint8_t pkt[16];

	if (count == 0)
		return SR_ERR_ARG;
	/*
	 * Sample request message:
	 *   00 01 00 10 00 0c 00 14 02 03 00 00 <count_be32>
	 * Unlike normal control commands the first message byte is 0x00.
	 */
	pkt[0] = 0x00;
	pkt[1] = 0x01;
	put_be16(pkt + 2, 16);
	put_be16(pkt + 4, 12);
	pkt[6] = 0x00;
	pkt[7] = 0x14;
	pkt[8] = 0x02;
	pkt[9] = 0x03;
	pkt[10] = 0x00;
	pkt[11] = 0x00;
	pkt[12] = (count >> 24) & 0xff;
	pkt[13] = (count >> 16) & 0xff;
	pkt[14] = (count >> 8) & 0xff;
	pkt[15] = count & 0xff;
	return ni_usb6008_write_command(devc, pkt, sizeof(pkt));
}

static void LIBUSB_CALL ni_usb6008_ai_transfer_cb(struct libusb_transfer *xfer)
{
	struct dev_context *devc = xfer->user_data;

	devc->xfer_pending = FALSE;
	devc->xfer_status = xfer->status;
	devc->xfer_actual = xfer->actual_length;
	devc->xfer_done = TRUE;
}

SR_PRIV int ni_usb6008_submit_ai_transfer(struct dev_context *devc)
{
	int ret;

	if (!devc->usb || !devc->usb->devhdl)
		return SR_ERR_DEV_CLOSED;
	if (!devc->ai_xfer || !devc->ai_buf || devc->chunk_bytes == 0)
		return SR_ERR_ARG;
	if (devc->xfer_pending)
		return SR_ERR;

	devc->xfer_done = FALSE;
	devc->xfer_status = LIBUSB_TRANSFER_ERROR;
	devc->xfer_actual = 0;
	devc->xfer_pending = TRUE;
	libusb_fill_bulk_transfer(devc->ai_xfer, devc->usb->devhdl,
				  NI_USB6008_EP_AI_IN, devc->ai_buf,
				  (int)devc->chunk_bytes,
				  ni_usb6008_ai_transfer_cb, devc,
				  NI_USB6008_AI_TIMEOUT_MS);
	ret = libusb_submit_transfer(devc->ai_xfer);
	if (ret != 0) {
		devc->xfer_pending = FALSE;
		sr_err("Failed to submit AI transfer: %s.",
		       libusb_error_name(ret));
		return SR_ERR_IO;
	}
	return SR_OK;
}

SR_PRIV double ni_usb6008_raw_to_volts(const struct dev_context *devc,
				      uint16_t raw)
{
	if (devc->device_mode == NI_USB6008_MODE_RSE) {
		/* 0x8000 -> -10 V, 0xffff -> +10 V. */
		return ((double)raw - 0x8000) * (20.0 / 32767.0) - 10.0;
	}
	/* Differential offset-binary code; 0x8000 is 0 V. */
	return ((double)raw - 32768.0) * devc->active_range / 32768.0;
}

static int send_channel_data(const struct sr_dev_inst *sdi, int ai,
			     const float *vals, guint count)
{
	struct dev_context *devc = sdi->priv;
	struct sr_channel *ch = devc->ch[devc->active_ch[ai]];
	struct sr_datafeed_packet packet;
	struct sr_datafeed_analog analog;
	struct sr_analog_encoding encoding;
	struct sr_analog_meaning meaning;
	struct sr_analog_spec spec;
	int ret;

	sr_analog_init(&analog, &encoding, &meaning, &spec, 6);
	meaning.mq = SR_MQ_VOLTAGE;
	meaning.unit = SR_UNIT_VOLT;
	meaning.mqflags = SR_MQFLAG_DC;
	meaning.channels = g_slist_append(NULL, ch);
	analog.num_samples = count;
	analog.data = (void *)vals;

	packet.type = SR_DF_ANALOG;
	packet.payload = &analog;
	ret = sr_session_send(sdi, &packet);
	g_slist_free(meaning.channels);
	if (ret != SR_OK)
		sr_err("Failed to send analog data for %s.", ch->name);
	return ret;
}

SR_PRIV int ni_usb6008_process_ai_transfer(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	const uint8_t *buf = devc->ai_buf;
	int nch = devc->active_count;
	size_t frame_bytes, rows, r;
	uint64_t remaining = 0;
	gboolean exceeded = FALSE;
	guint emitted = 0;
	float *vals = NULL;
	int ai, ret;

	if (devc->xfer_status != LIBUSB_TRANSFER_COMPLETED) {
		sr_err("AI data transfer failed (libusb transfer status %d).",
		       devc->xfer_status);
		return SR_ERR_IO;
	}
	if (nch <= 0 || devc->xfer_actual <= 0) {
		sr_err("AI transfer returned %d bytes for %d channels.",
		       devc->xfer_actual, nch);
		return SR_ERR_IO;
	}
	frame_bytes = 2u * (size_t)nch;
	if (devc->xfer_actual % (int)frame_bytes != 0) {
		sr_err("AI transfer length %d is not a multiple of the "
		       "%zu-byte frame size.", devc->xfer_actual,
		       frame_bytes);
		return SR_ERR_IO;
	}
	rows = (size_t)devc->xfer_actual / frame_bytes;
	if (rows > devc->chunk_rows) {
		sr_err("AI transfer returned too many rows (%zu > %" PRIu64 ").",
		       rows, devc->chunk_rows);
		return SR_ERR_IO;
	}

	(void)sr_sw_limits_get_remain(&devc->limits, &remaining, NULL, NULL,
				      &exceeded);
	if (exceeded)
		return SR_OK;

	vals = g_try_new(float, (gsize)nch * rows);
	if (!vals) {
		sr_err("Failed to allocate analog decode buffer.");
		return SR_ERR_MALLOC;
	}

	for (r = 0; r < rows; r++) {
		if (devc->hw_row_index == devc->next_emit_hw) {
			if (remaining && emitted >= remaining)
				break;
			for (ai = 0; ai < nch; ai++) {
				size_t word = r * (size_t)nch +
					      (size_t)devc->active_ch[ai];
				uint16_t raw = ((uint16_t)buf[2 * word] << 8) |
					       (uint16_t)buf[2 * word + 1];

				vals[(size_t)ai * rows + emitted] =
					(float)ni_usb6008_raw_to_volts(devc, raw);
			}
			emitted++;
			devc->next_emit_hw += devc->decim;
		}
		devc->hw_row_index++;
	}

	for (ai = 0; ai < nch && emitted > 0; ai++) {
		ret = send_channel_data(sdi, ai,
					vals + (size_t)ai * rows, emitted);
		if (ret != SR_OK) {
			g_free(vals);
			return ret;
		}
	}
	g_free(vals);
	if (emitted > 0)
		sr_sw_limits_update_samples_read(&devc->limits, emitted);
	return SR_OK;
}
