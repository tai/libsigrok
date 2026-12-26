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
#include <stdlib.h>
#include <string.h>
#include <glib.h>
#include <glib/gstdio.h>
#include <libsigrok/libsigrok.h>
#include "protocol.h"
#include "replay_init.h"

#define WCA_MINI_CTRL_TIMEOUT_MS	2000
/* The analog front-end uses relays/muxes; give them time to settle. */
#define WCA_MINI_REG_DELAY_US		5000

/* -------------------------------------------------------------------------
 * USB control / register transport
 * ------------------------------------------------------------------------- */

static int wca_mini_ctrl_xfer(struct dev_context *devc, gboolean in,
			      uint8_t bm, uint8_t breq, uint16_t wval,
			      uint16_t widx, uint8_t *data, uint16_t len)
{
	struct sr_usb_dev_inst *usb = devc->usb;
	int attempt, ret;

	if (!usb || !usb->devhdl)
		return SR_ERR_DEV_CLOSED;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = libusb_control_transfer(usb->devhdl, bm, breq, wval,
					      widx, data, len,
					      WCA_MINI_CTRL_TIMEOUT_MS);
		if (ret >= 0) {
			if (ret != len) {
				sr_dbg("Short control transfer (got %d, want %u).",
				       ret, len);
				return SR_ERR_IO;
			}
			return SR_OK;
		}
		if (ret == LIBUSB_ERROR_NO_DEVICE)
			return SR_ERR_IO;
		sr_dbg("Control transfer failed (attempt %d): %s.",
		       attempt + 1, libusb_error_name(ret));
		g_usleep(5 * 1000);
	}

	(void)in;
	sr_err("USB control transfer 0x%02x/0x%02x failed: %s.",
	       bm, breq, libusb_error_name(ret));
	return SR_ERR_IO;
}

SR_PRIV int wca_mini_ctrl_out(struct dev_context *devc, uint8_t bm,
			      uint8_t breq, uint16_t wval, uint16_t widx,
			      const uint8_t *data, uint16_t len)
{
	uint8_t *buf = NULL;
	int ret;

	if (len) {
		buf = g_memdup2(data, len);
		if (!buf)
			return SR_ERR_MALLOC;
	}
	ret = wca_mini_ctrl_xfer(devc, FALSE, bm, breq, wval, widx,
				 buf, len);
	g_free(buf);
	return ret;
}

SR_PRIV int wca_mini_ctrl_in(struct dev_context *devc, uint8_t bm,
			     uint8_t breq, uint16_t wval, uint16_t widx,
			     uint8_t *data, uint16_t len)
{
	return wca_mini_ctrl_xfer(devc, TRUE, bm, breq, wval, widx,
				  data, len);
}

SR_PRIV int wca_mini_read_status(struct dev_context *devc, uint8_t status[4])
{
	return wca_mini_ctrl_in(devc, 0xc0, 0x00, 0, 0, status, 4);
}

SR_PRIV int wca_mini_read_reg(struct dev_context *devc, uint16_t addr,
			      uint16_t *val)
{
	uint8_t req[4], resp[4];
	int ret;

	req[0] = addr & 0xff;
	req[1] = addr >> 8;
	req[2] = 0;
	req[3] = 0;
	ret = wca_mini_ctrl_out(devc, 0x40, 0x03, 0, 0, req, 4);
	if (ret != SR_OK)
		return ret;
	ret = wca_mini_ctrl_in(devc, 0xc0, 0x04, 0, 0, resp, 4);
	if (ret != SR_OK)
		return ret;
	if (val)
		*val = resp[2] | (resp[3] << 8);
	return SR_OK;
}

SR_PRIV int wca_mini_write_reg(struct dev_context *devc, uint16_t addr,
			       uint16_t val)
{
	uint8_t req[4];

	req[0] = addr & 0xff;
	req[1] = addr >> 8;
	req[2] = val & 0xff;
	req[3] = val >> 8;
	return wca_mini_ctrl_out(devc, 0x40, 0x02, 0, 0, req, 4);
}

SR_PRIV int wca_mini_i2c_write(struct dev_context *devc, uint16_t widx,
			       const uint8_t *data, uint16_t len)
{
	int attempt, ret;

	for (attempt = 0; attempt < 5; attempt++) {
		ret = wca_mini_ctrl_out(devc, 0x40, 0x08, 0, widx,
					data, len);
		if (ret == SR_OK)
			return SR_OK;
		g_usleep(20 * 1000 * (attempt + 1));
	}
	sr_warn("I2C write to 0x%02x failed after retries.", widx);
	return ret;
}

SR_PRIV int wca_mini_read_mic_volume(struct dev_context *devc, int *volume)
{
	uint8_t resp[3];
	int attempt, ret;

	if (volume)
		*volume = -1;
	for (attempt = 0; attempt < 5; attempt++) {
		ret = wca_mini_ctrl_in(devc, 0xc0, 0x09, 0, 0x2c, resp, 3);
		if (ret == SR_OK && resp[0] == resp[1] &&
		    resp[1] == resp[2] && resp[0] <= 100) {
			if (volume)
				*volume = resp[0];
			return SR_OK;
		}
		g_usleep(20 * 1000 * (attempt + 1));
	}
	return SR_ERR_IO;
}

SR_PRIV int wca_mini_set_output_state(struct dev_context *devc,
				      gboolean enable)
{
	uint8_t req[4] = { 0xf0, 0x40, 0x00, 0x00 };
	uint8_t resp[4];
	uint8_t target[4] = { 0xf0, 0x40, enable ? 0x03 : 0x02, 0x00 };
	int ret;

	ret = wca_mini_ctrl_out(devc, 0x40, 0x03, 0, 0, req, 4);
	if (ret != SR_OK)
		return ret;
	ret = wca_mini_ctrl_in(devc, 0xc0, 0x04, 0, 0, resp, 4);
	if (ret != SR_OK)
		return ret;
	return wca_mini_ctrl_out(devc, 0x40, 0x02, 0, 0, target, 4);
}

SR_PRIV int wca_mini_start_acq(struct dev_context *devc)
{
	return wca_mini_set_output_state(devc, TRUE);
}

SR_PRIV int wca_mini_stop_acq(struct dev_context *devc)
{
	return wca_mini_set_output_state(devc, FALSE);
}

SR_PRIV int wca_mini_is_initialized(struct dev_context *devc,
				    gboolean *initialized)
{
	uint8_t status[4];
	uint16_t reg;
	int ret;

	*initialized = FALSE;
	ret = wca_mini_read_status(devc, status);
	if (ret != SR_OK)
		return ret;
	if (memcmp(status, "\x00\x01\x03\x00", 4) != 0)
		return SR_OK;
	ret = wca_mini_read_reg(devc, 0x40d0, &reg);
	if (ret != SR_OK)
		return ret;
	*initialized = (reg & 0x0003) == 0x0003;
	return SR_OK;
}

/* -------------------------------------------------------------------------
 * Front-end initialization / configuration
 * ------------------------------------------------------------------------- */

static int wca_mini_write_reg_delay(struct dev_context *devc,
				    uint16_t addr, uint16_t val)
{
	int ret = wca_mini_write_reg(devc, addr, val);

	if (ret == SR_OK)
		g_usleep(WCA_MINI_REG_DELAY_US);
	return ret;
}

/* Set the tracked hardware state to the baseline defaults. */
SR_PRIV void wca_mini_mark_baseline(struct dev_context *devc)
{
	int i;

	for (i = 0; i < 4; i++) {
		devc->cur_range_idx[i] = 1;
		devc->cur_coupling_idx[i] = WCA_MINI_COUPLING_AC;
	}
	devc->cur_ext_coupling_idx = WCA_MINI_COUPLING_AC;
	devc->cur_ac = 0x000f;
	devc->cur_dc = 0x0000;
	devc->cur_icp = 0x0000;
	devc->cur_mask4060 = 0x000f;
	devc->cur_ext = 0x0004;
	devc->cur_volume = 0x4f;	/* replay_all.txt ends with I2C 19004f */
}

SR_PRIV int wca_mini_apply_default_regs(struct dev_context *devc)
{
	static const uint16_t bits[4] = { 0x0008, 0x0004, 0x0002, 0x0001 };
	static const struct {
		uint16_t addr;
		uint16_t value;
	} extra[] = {
		{ 0x4070, 0x0000 },
		{ 0x4080, 0x0004 },
		{ 0x4090, 0x0000 },
		{ 0x40a0, 0x0002 },
		{ 0x40b0, 0x0002 },
		{ 0x40c0, 0x0002 },
		{ 0x40d0, 0x0003 },
		{ 0x40e0, 0x0000 },
		{ 0x4010, 0x000f },
		{ 0x4060, 0x000f },
	};
	uint16_t mask = 0;
	size_t i;
	int ret;

	/* Same analog-switch configuration as WCAPRO's default restore,
	 * with delays because these writes drive relays/muxes. */
	for (i = 0; i < 4; i++) {
		uint16_t addr = 0x4000 + i * 0x10;

		ret = wca_mini_write_reg_delay(devc, addr, 0);
		if (ret != SR_OK)
			return ret;
	}
	for (i = 0; i < 4; i++) {
		mask |= bits[i];
		ret = wca_mini_write_reg_delay(devc, 0x4040, 0x0002);
		if (ret != SR_OK)
			return ret;
		ret = wca_mini_write_reg_delay(devc, 0x4050, bits[i]);
		if (ret != SR_OK)
			return ret;
		ret = wca_mini_write_reg_delay(devc, 0x4050, 0x0000);
		if (ret != SR_OK)
			return ret;
		ret = wca_mini_write_reg_delay(devc, 0x4060, mask);
		if (ret != SR_OK)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(extra); i++) {
		ret = wca_mini_write_reg_delay(devc, extra[i].addr,
					       extra[i].value);
		if (ret != SR_OK)
			return ret;
	}

	wca_mini_mark_baseline(devc);
	return SR_OK;
}

SR_PRIV int wca_mini_init_sequence(struct dev_context *devc)
{
	size_t i;
	int ret, failures = 0;

	sr_info("Running WCAmini front-end initialization sequence.");

	for (i = 0; i < ARRAY_SIZE(wca_mini_init_reqs); i++) {
		const struct wca_mini_init_req *req = &wca_mini_init_reqs[i];

		if (req->bm_request_type & 0x80) {
			uint8_t buf[8] = { 0 };

			if (req->w_length > sizeof(buf)) {
				ret = SR_ERR_DATA;
			} else {
				ret = wca_mini_ctrl_in(devc,
					req->bm_request_type, req->b_request,
					req->w_value, req->w_index,
					buf, req->w_length);
			}
		} else {
			ret = wca_mini_ctrl_out(devc,
				req->bm_request_type, req->b_request,
				req->w_value, req->w_index,
				req->data, req->w_length);
		}
		if (ret != SR_OK)
			failures++;
	}

	sr_dbg("Initialization replay finished: %zu requests, %d failures.",
	       ARRAY_SIZE(wca_mini_init_reqs), failures);

	/* The replay ends in the "started" state; return to stopped. */
	(void)wca_mini_stop_acq(devc);
	g_usleep(10 * 1000);

	ret = wca_mini_apply_default_regs(devc);
	if (ret != SR_OK)
		return ret;

	if (devc->hpf[0] || devc->hpf[1] || devc->hpf[2])
		ret = wca_mini_apply_hpf(devc);

	return ret;
}

static void wca_mini_target_masks(const struct dev_context *devc,
				  uint16_t *ac, uint16_t *dc,
				  uint16_t *icp, uint16_t *mask4060,
				  uint16_t *ext)
{
	int i;

	*ac = *dc = *icp = *mask4060 = 0;
	for (i = 0; i < 4; i++) {
		uint16_t bit = 1 << (3 - i);

		switch (devc->coupling_idx[i]) {
		case WCA_MINI_COUPLING_AC:
			*ac |= bit;
			break;
		case WCA_MINI_COUPLING_DC:
			*dc |= bit;
			break;
		case WCA_MINI_COUPLING_ICP:
			*icp |= bit;
			break;
		}
		if (devc->range_idx[i] == 1)
			*mask4060 |= bit;
	}
	*ext = (devc->ext_coupling_idx == WCA_MINI_COUPLING_DC) ? 2 : 4;
}

SR_PRIV int wca_mini_apply_hpf(struct dev_context *devc)
{
	static const uint16_t hpf_regs[3] = { 0x40a0, 0x40b0, 0x40c0 };
	uint16_t orig[3], want[3];
	gboolean mismatch = FALSE;
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = wca_mini_read_reg(devc, hpf_regs[i], &orig[i]);
		if (ret != SR_OK)
			return SR_ERR_IO;
	}

	for (i = 0; i < 3; i++) {
		/* bit1 keeps the ADC pair powered; bit0 enables HPF. */
		want[i] = 0x0002 | (devc->hpf[i] ? 1 : 0);
		ret = wca_mini_write_reg_delay(devc, hpf_regs[i], want[i]);
		if (ret != SR_OK)
			goto rollback;
	}

	for (i = 0; i < 3; i++) {
		uint16_t got;

		ret = wca_mini_read_reg(devc, hpf_regs[i], &got);
		if (ret != SR_OK)
			goto rollback;
		if (got != want[i]) {
			sr_err("ADC pair HPF readback mismatch at 0x%04x: "
			       "expected 0x%04x, read 0x%04x.",
			       hpf_regs[i], want[i], got);
			mismatch = TRUE;
		}
	}
	if (!mismatch)
		return SR_OK;

rollback:
	for (i = 0; i < 3; i++) {
		ret = wca_mini_write_reg_delay(devc, hpf_regs[i], orig[i]);
		if (ret != SR_OK) {
			sr_err("Failed to restore ADC pair HPF register "
			       "0x%04x.", hpf_regs[i]);
			break;
		}
	}
	return SR_ERR_IO;
}

struct wca_input_desired {
	int range_idx[4];
	int coupling_idx[4];
	int ext_coupling_idx;
	int mic_volume;
};

static void wca_mini_save_desired(const struct dev_context *devc,
				  struct wca_input_desired *state)
{
	memcpy(state->range_idx, devc->range_idx, sizeof(state->range_idx));
	memcpy(state->coupling_idx, devc->coupling_idx,
	       sizeof(state->coupling_idx));
	state->ext_coupling_idx = devc->ext_coupling_idx;
	state->mic_volume = devc->mic_volume;
}

static void wca_mini_restore_desired(struct dev_context *devc,
				     const struct wca_input_desired *state)
{
	memcpy(devc->range_idx, state->range_idx, sizeof(devc->range_idx));
	memcpy(devc->coupling_idx, state->coupling_idx,
	       sizeof(devc->coupling_idx));
	devc->ext_coupling_idx = state->ext_coupling_idx;
	devc->mic_volume = state->mic_volume;
}

static int wca_mini_read_input_regs(struct dev_context *devc, uint16_t regs[7])
{
	static const uint16_t addrs[7] = {
		0x4000, 0x4010, 0x4020, 0x4030, 0x4060, 0x4080, 0x4090,
	};
	int i;

	for (i = 0; i < 7; i++) {
		if (wca_mini_read_reg(devc, addrs[i], &regs[i]) != SR_OK)
			return SR_ERR_IO;
	}
	return SR_OK;
}

static int wca_mini_apply_input_config_once(struct dev_context *devc,
					    gboolean verify, gboolean force)
{
	uint16_t t_ac, t_dc, t_icp, t_mask4060, t_ext;
	uint16_t regs[7];
	uint16_t changed, acdc_changed;
	gboolean range_changed, coupling_changed, ext_changed;
	gboolean volume_changed, hardware_changed, mismatch = FALSE;
	int cycles, ci, i, ret, hw_volume = -1;

	wca_mini_target_masks(devc, &t_ac, &t_dc, &t_icp, &t_mask4060,
			      &t_ext);

	/* Always use live hardware state, not just cached writes, so that
	 * external changes and partial writes are detected and corrected. */
	if (wca_mini_read_input_regs(devc, regs) != SR_OK)
		return SR_ERR_IO;
	if (wca_mini_read_mic_volume(devc, &hw_volume) != SR_OK)
		hw_volume = -1;

	devc->cur_icp = regs[0] & 0x000f;
	devc->cur_ac = regs[1] & 0x000f;
	devc->cur_dc = regs[2] & 0x000f;
	devc->cur_mask4060 = regs[4] & 0x000f;
	devc->cur_ext = regs[5];
	if (hw_volume >= 0)
		devc->cur_volume = (uint8_t)hw_volume;

	range_changed = FALSE;
	for (i = 0; i < 4; i++) {
		if (devc->range_idx[i] != devc->cur_range_idx[i])
			range_changed = TRUE;
	}
	if (t_mask4060 != devc->cur_mask4060)
		range_changed = TRUE;
	coupling_changed = (t_ac != devc->cur_ac) ||
			   (t_dc != devc->cur_dc) ||
			   (t_icp != devc->cur_icp);
	ext_changed = (t_ext != devc->cur_ext);
	volume_changed = ((uint8_t)devc->mic_volume != devc->cur_volume);
	hardware_changed = range_changed || coupling_changed || ext_changed;
	cycles = hardware_changed ? 2 : (volume_changed ? 1 : 0);
	if (force && cycles < 1)
		cycles = 1;
	if (cycles == 0) {
		for (i = 0; i < 4; i++) {
			devc->cur_range_idx[i] = devc->range_idx[i];
			devc->cur_coupling_idx[i] = devc->coupling_idx[i];
		}
		devc->cur_ext_coupling_idx = devc->ext_coupling_idx;
		return SR_OK;
	}

	changed = (t_ac ^ devc->cur_ac) | (t_dc ^ devc->cur_dc) |
		  (t_icp ^ devc->cur_icp);
	acdc_changed = (t_ac != devc->cur_ac) || (t_dc != devc->cur_dc);

	for (ci = 1; ci <= cycles; ci++) {
		uint16_t val, running, cleared_ac, cleared_dc;
		uint8_t vol[3] = { 0x19, 0x00, (uint8_t)devc->mic_volume };
		static const uint8_t i2c_0f_a[3] = { 0x18, 0x80, 0x90 };
		static const uint8_t i2c_0f_b[3] = { 0x19, 0x7f, 0x60 };

		for (i = 0x4000; i <= 0x4030; i += 0x10) {
			if (wca_mini_read_reg(devc, i, &val) != SR_OK)
				return SR_ERR_IO;
		}

		if (ci == 1 && acdc_changed) {
			cleared_ac = devc->cur_ac & ~changed & 0x000f;
			cleared_dc = devc->cur_dc & ~changed & 0x000f;

			if (wca_mini_write_reg_delay(devc, 0x4000, 0) != SR_OK ||
			    wca_mini_write_reg_delay(devc, 0x4010, cleared_ac) != SR_OK ||
			    wca_mini_write_reg_delay(devc, 0x4020, cleared_dc) != SR_OK ||
			    wca_mini_write_reg_delay(devc, 0x4030, 0) != SR_OK)
				return SR_ERR_IO;

			if (t_ac != cleared_ac) {
				if (wca_mini_write_reg_delay(devc, 0x4010, t_ac) != SR_OK ||
				    wca_mini_write_reg_delay(devc, 0x4000, 0) != SR_OK)
					return SR_ERR_IO;
			}
			if (t_dc != cleared_dc) {
				if (wca_mini_write_reg_delay(devc, 0x4020, t_dc) != SR_OK)
					return SR_ERR_IO;
			}
		}

		if (wca_mini_read_reg(devc, 0x4060, &val) != SR_OK)
			return SR_ERR_IO;

		running = (ci == 1) ? devc->cur_mask4060 : t_mask4060;
		for (i = 0; i < 4; i++) {
			uint16_t bit = 1 << (3 - i);
			uint16_t code = (devc->range_idx[i] == 0) ? 1 : 2;

			if (wca_mini_write_reg_delay(devc, 0x4040, code) != SR_OK ||
			    wca_mini_write_reg_delay(devc, 0x4050, bit) != SR_OK ||
			    wca_mini_write_reg_delay(devc, 0x4050, 0) != SR_OK)
				return SR_ERR_IO;
			if (devc->range_idx[i] == 1)
				running |= bit;
			else
				running &= ~bit;
			if (wca_mini_write_reg_delay(devc, 0x4060, running) != SR_OK)
				return SR_ERR_IO;
		}

		if (wca_mini_read_reg(devc, 0x4000, &val) != SR_OK)
			return SR_ERR_IO;
		if (ci == 1 && t_icp != devc->cur_icp) {
			if (wca_mini_write_reg_delay(devc, 0x4000, t_icp) != SR_OK)
				return SR_ERR_IO;
		}

		if (wca_mini_read_reg(devc, 0x4080, &val) != SR_OK)
			return SR_ERR_IO;
		if (ci == cycles && ext_changed) {
			if (wca_mini_write_reg_delay(devc, 0x4080, 0) != SR_OK ||
			    wca_mini_write_reg_delay(devc, 0x4080, t_ext) != SR_OK)
				return SR_ERR_IO;
		}
		if (wca_mini_read_reg(devc, 0x4080, &val) != SR_OK)
			return SR_ERR_IO;

		ret = wca_mini_i2c_write(devc, 0x0f, i2c_0f_a, 3);
		if (ret == SR_OK)
			ret = wca_mini_i2c_write(devc, 0x0f, i2c_0f_b, 3);
		if (ret == SR_OK)
			ret = wca_mini_i2c_write(devc, 0x2c, vol, 3);
		if (ret != SR_OK)
			return ret;

		if (wca_mini_read_reg(devc, 0x4090, &val) != SR_OK ||
		    wca_mini_write_reg_delay(devc, 0x4090, 0) != SR_OK ||
		    wca_mini_read_reg(devc, 0x4090, &val) != SR_OK)
			return SR_ERR_IO;
	}

	if (verify) {
		static const uint16_t addrs[7] = {
			0x4000, 0x4010, 0x4020, 0x4030,
			0x4060, 0x4080, 0x4090,
		};
		uint16_t expected[7];

		expected[0] = t_icp;
		expected[1] = t_ac;
		expected[2] = t_dc;
		expected[3] = 0;
		expected[4] = t_mask4060;
		expected[5] = t_ext;
		expected[6] = 0;

		if (wca_mini_read_input_regs(devc, regs) != SR_OK)
			return SR_ERR_IO;
		for (i = 0; i < 7; i++) {
			if (regs[i] != expected[i]) {
				sr_err("Input configuration verify failed at "
				       "0x%04x: expected 0x%04x, read 0x%04x.",
				       addrs[i], expected[i], regs[i]);
				mismatch = TRUE;
			}
		}
		if (volume_changed) {
			int vol = -1;

			if (wca_mini_read_mic_volume(devc, &vol) != SR_OK) {
				sr_warn("MIC volume readback unavailable; "
					"volume not verified.");
			} else if (vol != devc->mic_volume) {
				sr_err("MIC volume verify failed: expected %d, "
				       "read %d.", devc->mic_volume, vol);
				mismatch = TRUE;
			}
		}
		if (mismatch)
			return SR_ERR_IO;
	}

	for (i = 0; i < 4; i++) {
		devc->cur_range_idx[i] = devc->range_idx[i];
		devc->cur_coupling_idx[i] = devc->coupling_idx[i];
	}
	devc->cur_ext_coupling_idx = devc->ext_coupling_idx;
	devc->cur_ac = t_ac;
	devc->cur_dc = t_dc;
	devc->cur_icp = t_icp;
	devc->cur_mask4060 = t_mask4060;
	devc->cur_ext = t_ext;
	devc->cur_volume = (uint8_t)devc->mic_volume;

	return SR_OK;
}

SR_PRIV int wca_mini_apply_input_config(struct dev_context *devc)
{
	struct wca_input_desired old;
	int ret, rb;

	wca_mini_save_desired(devc, &old);
	ret = wca_mini_apply_input_config_once(devc, TRUE, FALSE);
	if (ret == SR_OK)
		return SR_OK;

	wca_mini_restore_desired(devc, &old);
	rb = wca_mini_apply_input_config_once(devc, FALSE, TRUE);
	if (rb == SR_OK)
		sr_warn("Input configuration failed; restored previous state.");
	else
		sr_err("Input configuration failed and rollback failed.");
	return ret;
}

/* -------------------------------------------------------------------------
 * Calibration JSON loading (with built-in defaults from dccal output)
 * ------------------------------------------------------------------------- */

static const double wca_default_gain[WCA_MINI_CAL_ROWS][WCA_MINI_CAL_COLS] = {
	{ -2.4279304190745645e-08, -2.4274390707823994e-08,
	  -2.432695507845483e-08, -2.4295131831534857e-08, 0.0, 0.0 },
	{ -2.426352779004423e-07, -2.4262331811389703e-07,
	  -2.432145110604427e-07, -2.429272760987913e-07, 0.0, 0.0 },
	{ -2.4283657294484684e-06, -2.42807089952223e-06,
	  -2.433682998229257e-06, -2.430730534096964e-06, 0.0, 0.0 },
	{ 0.0, 0.0, 0.0, 0.0, -3.835062610946081e-06, 0.0 },
};

static const double wca_default_offset[WCA_MINI_CAL_ROWS][WCA_MINI_CAL_COLS] = {
	{ -135951.5768994722, -130698.79337997627, -73007.1332596866,
	  -138944.6195736672, 0.0, 0.0 },
	{ -125793.02946097034, -96404.22177337087, 415194.7934467703,
	  -350723.75696739706, 0.0, 0.0 },
	{ -135980.81923139686, -130752.08567232377, -73014.48217199738,
	  -138967.6604520235, 0.0, 0.0 },
	{ 0.0, 0.0, 0.0, 0.0, -86289.0353704308, 0.0 },
};

static void wca_mini_set_default_cal(struct wca_mini_cal *cal)
{
	memcpy(cal->gain, wca_default_gain, sizeof(cal->gain));
	memcpy(cal->offset, wca_default_offset, sizeof(cal->offset));
	cal->valid = TRUE;
}

struct jparse {
	const char *p;
	const char *end;
};

static void jp_ws(struct jparse *jp)
{
	while (jp->p < jp->end && g_ascii_isspace(*jp->p))
		jp->p++;
}

static gboolean jp_char(struct jparse *jp, char c)
{
	jp_ws(jp);
	if (jp->p < jp->end && *jp->p == c) {
		jp->p++;
		return TRUE;
	}
	return FALSE;
}

static gboolean jp_string(struct jparse *jp, gchar **out)
{
	GString *s;

	jp_ws(jp);
	if (jp->p >= jp->end || *jp->p != '"')
		return FALSE;
	jp->p++;
	s = g_string_new(NULL);
	while (jp->p < jp->end) {
		char c = *jp->p++;

		if (c == '"') {
			*out = g_string_free(s, FALSE);
			return TRUE;
		}
		if (c == '\\') {
			if (jp->p >= jp->end) {
				g_string_free(s, TRUE);
				return FALSE;
			}
			c = *jp->p++;
			switch (c) {
			case '"': case '\\': case '/':
				g_string_append_c(s, c);
				break;
			case 'b': g_string_append_c(s, '\b'); break;
			case 'f': g_string_append_c(s, '\f'); break;
			case 'n': g_string_append_c(s, '\n'); break;
			case 'r': g_string_append_c(s, '\r'); break;
			case 't': g_string_append_c(s, '\t'); break;
			case 'u':
				if (jp->end - jp->p < 4) {
					g_string_free(s, TRUE);
					return FALSE;
				}
				jp->p += 4;
				g_string_append_c(s, '?');
				break;
			default:
				g_string_append_c(s, c);
				break;
			}
		} else {
			g_string_append_c(s, c);
		}
	}
	g_string_free(s, TRUE);
	return FALSE;
}

static gboolean jp_number(struct jparse *jp, double *out)
{
	char *endp;
	double v;

	jp_ws(jp);
	if (jp->p >= jp->end)
		return FALSE;
	v = g_ascii_strtod(jp->p, &endp);
	if (endp == jp->p || endp > jp->end)
		return FALSE;
	jp->p = endp;
	if (out)
		*out = v;
	return TRUE;
}

static gboolean jp_skip_value(struct jparse *jp)
{
	gchar *s;
	double d;

	jp_ws(jp);
	if (jp->p >= jp->end)
		return FALSE;
	switch (*jp->p) {
	case '"':
		return jp_string(jp, &s) ? (g_free(s), TRUE) : FALSE;
	case '{':
		jp->p++;
		if (jp_char(jp, '}'))
			return TRUE;
		for (;;) {
			if (!jp_string(jp, &s))
				return FALSE;
			g_free(s);
			if (!jp_char(jp, ':') || !jp_skip_value(jp))
				return FALSE;
			if (jp_char(jp, '}'))
				return TRUE;
			if (!jp_char(jp, ','))
				return FALSE;
		}
	case '[':
		jp->p++;
		if (jp_char(jp, ']'))
			return TRUE;
		for (;;) {
			if (!jp_skip_value(jp))
				return FALSE;
			if (jp_char(jp, ']'))
				return TRUE;
			if (!jp_char(jp, ','))
				return FALSE;
		}
	case 't':
		if (jp->end - jp->p >= 4 &&
		    !strncmp(jp->p, "true", 4)) {
			jp->p += 4;
			return TRUE;
		}
		return FALSE;
	case 'f':
		if (jp->end - jp->p >= 5 &&
		    !strncmp(jp->p, "false", 5)) {
			jp->p += 5;
			return TRUE;
		}
		return FALSE;
	case 'n':
		if (jp->end - jp->p >= 4 &&
		    !strncmp(jp->p, "null", 4)) {
			jp->p += 4;
			return TRUE;
		}
		return FALSE;
	default:
		return jp_number(jp, &d);
	}
}

static int cal_channel_from_name(const char *name)
{
	if (!name)
		return -1;
	if (!g_ascii_strcasecmp(name, "ch1") || !strcmp(name, "1"))
		return 0;
	if (!g_ascii_strcasecmp(name, "ch2") || !strcmp(name, "2"))
		return 1;
	if (!g_ascii_strcasecmp(name, "ch3") || !strcmp(name, "3"))
		return 2;
	if (!g_ascii_strcasecmp(name, "ch4") || !strcmp(name, "4"))
		return 3;
	if (!g_ascii_strcasecmp(name, "ext") ||
	    !g_ascii_strcasecmp(name, "aux") || !strcmp(name, "5"))
		return 4;
	if (!g_ascii_strcasecmp(name, "mic") || !strcmp(name, "6"))
		return 5;
	return -1;
}

static gboolean jp_parse_cal_row(struct jparse *jp, struct wca_mini_cal *cal,
				 int row)
{
	gchar *key, *cname = NULL;
	double chan_nr = 0.0, gain = 0.0, off = 0.0, off_avg = 0.0;
	gboolean have_chan_nr = FALSE, have_gain = FALSE;
	gboolean have_off = FALSE, have_off_avg = FALSE;

	if (!jp_char(jp, '{'))
		return FALSE;
	if (!jp_char(jp, '}')) {
		for (;;) {
			if (!jp_string(jp, &key) || !jp_char(jp, ':'))
				return FALSE;
			if (!strcmp(key, "channel")) {
				if (!jp_number(jp, &chan_nr)) {
					g_free(key);
					return FALSE;
				}
				have_chan_nr = TRUE;
			} else if (!strcmp(key, "channel_name")) {
				g_free(cname);
				if (!jp_string(jp, &cname)) {
					g_free(key);
					return FALSE;
				}
			} else if (!strcmp(key, "gain_cal_value_v_per_count") ||
				   !strcmp(key, "gain_cal_value")) {
				if (!jp_number(jp, &gain)) {
					g_free(key);
					return FALSE;
				}
				have_gain = TRUE;
			} else if (!strcmp(key, "offset_cal_value")) {
				if (!jp_number(jp, &off)) {
					g_free(key);
					return FALSE;
				}
				have_off = TRUE;
			} else if (!strcmp(key, "offset_avg")) {
				if (!jp_number(jp, &off_avg)) {
					g_free(key);
					return FALSE;
				}
				have_off_avg = TRUE;
			} else if (!jp_skip_value(jp)) {
				g_free(key);
				return FALSE;
			}
			g_free(key);
			if (jp_char(jp, '}'))
				break;
			if (!jp_char(jp, ','))
				return FALSE;
		}
	}

	if (have_chan_nr && chan_nr >= 1.0 && chan_nr <= 6.0) {
		int ch = (int)chan_nr - 1;

		if (!have_off && have_off_avg) {
			off = -off_avg;
			have_off = TRUE;
		}
		if (have_gain && have_off && ch >= 0 && ch < WCA_MINI_CAL_COLS) {
			if (row == 3) {
				if (ch == 4) {
					cal->gain[row][ch] = gain;
					cal->offset[row][ch] = off;
				}
			} else if (ch < 4) {
				cal->gain[row][ch] = gain;
				cal->offset[row][ch] = off;
			}
		}
	} else if (cname) {
		int ch = cal_channel_from_name(cname);

		if (!have_off && have_off_avg) {
			off = -off_avg;
			have_off = TRUE;
		}
		if (have_gain && have_off && ch >= 0 && ch < WCA_MINI_CAL_COLS) {
			if (row == 3) {
				if (ch == 4) {
					cal->gain[row][ch] = gain;
					cal->offset[row][ch] = off;
				}
			} else if (ch < 4) {
				cal->gain[row][ch] = gain;
				cal->offset[row][ch] = off;
			}
		}
	}
	g_free(cname);
	return TRUE;
}

static gboolean jp_parse_cal_array(struct jparse *jp,
				   struct wca_mini_cal *cal, int row)
{
	if (!jp_char(jp, '['))
		return FALSE;
	if (jp_char(jp, ']'))
		return TRUE;
	for (;;) {
		if (!jp_parse_cal_row(jp, cal, row))
			return FALSE;
		if (jp_char(jp, ']'))
			return TRUE;
		if (!jp_char(jp, ','))
			return FALSE;
	}
}

static gboolean jp_parse_cal_object(struct jparse *jp,
				    struct wca_mini_cal *cal)
{
	gchar *key;

	if (!jp_char(jp, '{'))
		return FALSE;
	if (!jp_char(jp, '}')) {
		for (;;) {
			int row = -1;

			if (!jp_string(jp, &key) || !jp_char(jp, ':'))
				return FALSE;
			if (!g_ascii_strcasecmp(key, "0.141"))
				row = 0;
			else if (!g_ascii_strcasecmp(key, "1.414"))
				row = 1;
			else if (!g_ascii_strcasecmp(key, "14.142"))
				row = 2;
			else if (!g_ascii_strcasecmp(key, "EXT_20V"))
				row = 3;
			if (row >= 0) {
				if (!jp_parse_cal_array(jp, cal, row)) {
					g_free(key);
					return FALSE;
				}
			} else if (!jp_skip_value(jp)) {
				g_free(key);
				return FALSE;
			}
			g_free(key);
			if (jp_char(jp, '}'))
				break;
			if (!jp_char(jp, ','))
				return FALSE;
		}
	}
	return TRUE;
}

static gboolean wca_mini_parse_cal_json(const char *text, gsize len,
					struct wca_mini_cal *cal)
{
	struct jparse jp = { .p = text, .end = text + len };
	gchar *key;
	gboolean saw_cal = FALSE;

	jp_ws(&jp);
	if (!jp_char(&jp, '{'))
		return FALSE;
	if (jp_char(&jp, '}'))
		return FALSE;
	for (;;) {
		if (!jp_string(&jp, &key) || !jp_char(&jp, ':'))
			return FALSE;
		if (!g_ascii_strcasecmp(key, "calibration")) {
			if (!jp_parse_cal_object(&jp, cal)) {
				g_free(key);
				return FALSE;
			}
			saw_cal = TRUE;
		} else if (!jp_skip_value(&jp)) {
			g_free(key);
			return FALSE;
		}
		g_free(key);
		if (jp_char(&jp, '}'))
			break;
		if (!jp_char(&jp, ','))
			return FALSE;
	}
	return saw_cal;
}

SR_PRIV int wca_mini_load_calibration(struct dev_context *devc)
{
	const char *env;
	gchar *path, *text = NULL;
	gsize len = 0;
	struct wca_mini_cal parsed;

	wca_mini_set_default_cal(&devc->cal);

	env = g_getenv("WCA_MINI_CALIBRATION");
	if (env && *env)
		path = g_strdup(env);
	else
		path = g_build_filename(g_get_user_config_dir(), "wca-mini",
					"calibration.json", NULL);

	if (!g_file_test(path, G_FILE_TEST_IS_REGULAR)) {
		sr_dbg("Calibration file %s not present; using built-in coefficients.",
		       path);
		g_free(path);
		return SR_OK;
	}

	if (!g_file_get_contents(path, &text, &len, NULL)) {
		sr_warn("Could not read calibration file %s; using built-in coefficients.",
			path);
		g_free(path);
		return SR_OK;
	}

	parsed = devc->cal;
	if (wca_mini_parse_cal_json(text, len, &parsed)) {
		devc->cal = parsed;
		sr_info("Loaded WCAmini calibration from %s.", path);
	} else {
		sr_warn("Failed to parse calibration file %s; using built-in coefficients.",
			path);
	}

	g_free(text);
	g_free(path);
	return SR_OK;
}

/* -------------------------------------------------------------------------
 * AI record parsing and reassembly
 * ------------------------------------------------------------------------- */

static inline uint32_t wca_dist24(uint32_t a, uint32_t b)
{
	uint32_t d = (a - b) & 0xffffff;

	return d > 0x800000 ? 0x1000000 - d : d;
}

static inline int64_t wca_delta24(uint32_t c, uint32_t ref)
{
	uint32_t d = (c - ref) & 0xffffff;

	return (d & 0x800000) ? (int64_t)d - 0x1000000 : (int64_t)d;
}

static void sort_u32(uint32_t *v, size_t n)
{
	size_t i, j;

	for (i = 1; i < n; i++) {
		uint32_t key = v[i];

		j = i;
		while (j > 0 && v[j - 1] > key) {
			v[j] = v[j - 1];
			j--;
		}
		v[j] = key;
	}
}

static int rec_ext_cmp(gconstpointer a, gconstpointer b)
{
	const struct wca_mini_rec *ra = a;
	const struct wca_mini_rec *rb = b;

	return (ra->ext > rb->ext) - (ra->ext < rb->ext);
}

static uint32_t wca_median64(uint32_t *v, size_t n)
{
	sort_u32(v, n);
	return v[n / 2];
}

static void wca_parse_ai_block(struct dev_context *devc, const uint8_t *data,
			       size_t len)
{
	static const uint8_t tags[6] = { 0x01, 0x02, 0x04, 0x08, 0x10, 0x20 };
	GArray *recs, *blk;
	guint i, n, start = 0;
	const uint8_t *p = data;
	const uint8_t *end = data + len;
	uint64_t med, first_kept = 0, last_kept = 0;
	gboolean any = FALSE;

	if (len < WCA_MINI_AI_RECORD_SIZE)
		return;

	recs = g_array_sized_new(FALSE, FALSE, sizeof(struct wca_mini_raw_rec),
				 8192);
	while (p + WCA_MINI_AI_RECORD_SIZE <= end) {
		const uint8_t *q = memchr(p, 0xff, (end - p) - 1);

		if (!q)
			break;
		if (q + WCA_MINI_AI_RECORD_SIZE > end)
			break;
		if (q[1] != 0xff) {
			p = q + 1;
			continue;
		}
		if (q[5] != tags[0] || q[9] != tags[1] ||
		    q[13] != tags[2] || q[17] != tags[3] ||
		    q[21] != tags[4] || q[25] != tags[5]) {
			p = q + 1;
			continue;
		}
		{
			struct wca_mini_raw_rec r;
			int j;

			for (j = 0; j < WCA_MINI_NUM_CHANNELS; j++) {
				const uint8_t *vp = q + 2 + 4 * j;
				uint32_t raw = vp[0] | (vp[1] << 8) |
					       (vp[2] << 16);

				if (raw & 0x800000)
					raw |= 0xff000000;
				r.val[j] = (int32_t)raw;
			}
			r.counter = q[28] | (q[29] << 8) | (q[30] << 16);
			g_array_append_val(recs, r);
		}
		p = q + WCA_MINI_AI_RECORD_SIZE;
	}

	n = recs->len;
	if (n == 0) {
		g_array_free(recs, TRUE);
		devc->first_block = FALSE;
		return;
	}

	if (n > WCA_MINI_AI_DROP_RECORDS) {
		gboolean drop = devc->first_block;

		if (!drop) {
			struct wca_mini_raw_rec *rr =
				(struct wca_mini_raw_rec *)recs->data;
			guint tail_len = n - WCA_MINI_AI_DROP_RECORDS;
			uint32_t ref =
				rr[WCA_MINI_AI_DROP_RECORDS + tail_len / 2].counter;
			uint32_t boundary =
				(rr[WCA_MINI_AI_DROP_RECORDS].counter -
				 rr[WCA_MINI_AI_DROP_RECORDS - 1].counter) &
				0xffffff;
			uint32_t dists[WCA_MINI_AI_DROP_RECORDS];
			guint k;

			for (k = 0; k < WCA_MINI_AI_DROP_RECORDS; k++)
				dists[k] = wca_dist24(rr[k].counter, ref);
			if (wca_median64(dists, WCA_MINI_AI_DROP_RECORDS) >
			    WCA_MINI_AI_MAX_CLUSTER_DEV ||
			    boundary > 4096)
				drop = TRUE;
		}
		if (drop)
			start = WCA_MINI_AI_DROP_RECORDS;
	}

	if (start >= n) {
		g_array_free(recs, TRUE);
		devc->first_block = FALSE;
		return;
	}

	{
		struct wca_mini_raw_rec *rr =
			(struct wca_mini_raw_rec *)recs->data;

		if (!devc->have_anchor) {
			devc->anchor_ext = rr[start].counter;
			devc->have_anchor = TRUE;
		}
	}

	blk = g_array_sized_new(FALSE, FALSE, sizeof(struct wca_mini_rec),
				n - start);
	{
		struct wca_mini_raw_rec *rr =
			(struct wca_mini_raw_rec *)recs->data;
		uint32_t anchor24 = (uint32_t)(devc->anchor_ext & 0xffffff);

		for (i = start; i < n; i++) {
			struct wca_mini_rec r;
			int64_t ext;

			ext = (int64_t)devc->anchor_ext +
			      wca_delta24(rr[i].counter, anchor24);
			if (ext < 0)
				continue;
			r.ext = (uint64_t)ext;
			memcpy(r.val, rr[i].val, sizeof(r.val));
			g_array_append_val(blk, r);
		}
	}

	if (blk->len == 0) {
		g_array_free(blk, TRUE);
		g_array_free(recs, TRUE);
		devc->first_block = FALSE;
		return;
	}

	g_array_sort(blk, rec_ext_cmp);
	med = g_array_index(blk, struct wca_mini_rec, blk->len / 2).ext;

	for (i = 0; i < blk->len; i++) {
		struct wca_mini_rec *r =
			&g_array_index(blk, struct wca_mini_rec, i);
		uint64_t diff = r->ext > med ? r->ext - med : med - r->ext;

		if (diff > WCA_MINI_AI_MAX_CLUSTER_DEV)
			continue;
		if (!any)
			first_kept = r->ext;
		last_kept = r->ext;
		any = TRUE;
	}

	if (any) {
		if (devc->pending->len > 0 && devc->pending_sorted) {
			struct wca_mini_rec *lp =
				&g_array_index(devc->pending,
					       struct wca_mini_rec,
					       devc->pending->len - 1);

			if (first_kept < lp->ext)
				devc->pending_sorted = FALSE;
		}

		for (i = 0; i < blk->len; i++) {
			struct wca_mini_rec *r =
				&g_array_index(blk, struct wca_mini_rec, i);
			uint64_t diff = r->ext > med ? r->ext - med : med - r->ext;

			if (diff > WCA_MINI_AI_MAX_CLUSTER_DEV)
				continue;
			g_array_append_val(devc->pending, *r);
		}

		if (last_kept > devc->anchor_ext)
			devc->anchor_ext = last_kept;
		if (last_kept > devc->max_ext)
			devc->max_ext = last_kept;
	}

	g_array_free(blk, TRUE);
	g_array_free(recs, TRUE);
	devc->first_block = FALSE;
}

static double wca_convert_value(const struct dev_context *devc, int ci,
				int32_t raw)
{
	double gain, offset;

	if (ci < 4) {
		int row = devc->range_idx[ci];

		gain = devc->cal.gain[row][ci];
		offset = devc->cal.offset[row][ci];
		return ((double)raw + offset) * gain - devc->dc_offset[ci];
	}
	if (ci == 4) {
		gain = devc->cal.gain[3][4];
		offset = devc->cal.offset[3][4];
		return ((double)raw + offset) * gain - devc->dc_offset[ci];
	}
	/* MIC has no calibration row; report raw signed 24-bit counts. */
	return (double)raw;
}

static void wca_send_batch(const struct sr_dev_inst *sdi,
			   const struct wca_mini_rec *batch, guint count)
{
	struct dev_context *devc = sdi->priv;
	int ci;

	for (ci = 0; ci < WCA_MINI_NUM_CHANNELS; ci++) {
		struct sr_channel *ch = devc->ch[ci];
		struct sr_datafeed_packet packet;
		struct sr_datafeed_analog analog;
		struct sr_analog_encoding encoding;
		struct sr_analog_meaning meaning;
		struct sr_analog_spec spec;
		float *vals;
		guint i;

		if (!ch || !ch->enabled)
			continue;
		vals = g_try_new(float, count);
		if (!vals) {
			sr_err("Failed to allocate analog sample buffer.");
			continue;
		}
		for (i = 0; i < count; i++)
			vals[i] = (float)wca_convert_value(devc, ci,
							   batch[i].val[ci]);

		if (ci == 5) {
			sr_analog_init(&analog, &encoding, &meaning, &spec, 0);
			meaning.mq = SR_MQ_VOLTAGE;
			meaning.unit = SR_UNIT_UNITLESS;
			meaning.mqflags = 0;
		} else {
			sr_analog_init(&analog, &encoding, &meaning, &spec, 6);
			meaning.mq = SR_MQ_VOLTAGE;
			meaning.unit = SR_UNIT_VOLT;
			if (ci < 4) {
				meaning.mqflags =
					devc->coupling_idx[ci] ==
					WCA_MINI_COUPLING_DC ?
					SR_MQFLAG_DC : SR_MQFLAG_AC;
			} else {
				meaning.mqflags =
					devc->ext_coupling_idx ==
					WCA_MINI_COUPLING_DC ?
					SR_MQFLAG_DC : SR_MQFLAG_AC;
			}
		}
		meaning.channels = g_slist_append(NULL, ch);
		analog.num_samples = count;
		analog.data = vals;

		packet.type = SR_DF_ANALOG;
		packet.payload = &analog;
		if (sr_session_send(sdi, &packet) != SR_OK)
			sr_err("Failed to send analog data for %s.", ch->name);
		g_slist_free(meaning.channels);
		g_free(vals);
	}
}

SR_PRIV void wca_mini_free_trigger(struct dev_context *devc)
{
	g_free(devc->trig_pre);
	devc->trig_pre = NULL;
	devc->trig_pre_cap = 0;
	devc->trig_pre_head = 0;
	devc->trig_pre_fill = 0;
	devc->trig_enabled = FALSE;
	devc->trig_fired = FALSE;
	devc->trig_have_prev = FALSE;
	devc->trig_prev = 0.0;
}

SR_PRIV int wca_mini_prepare_trigger(struct dev_context *devc)
{
	uint64_t total = 0, pre = 0;

	wca_mini_free_trigger(devc);
	if (devc->trig_source <= 0)
		return SR_OK;

	devc->trig_enabled = TRUE;
	if (devc->limits.limit_samples) {
		total = devc->limits.limit_samples;
	} else if (devc->limits.limit_msec) {
		total = (devc->limits.limit_msec *
			 (uint64_t)WCA_MINI_SAMPLERATE) / 1000000;
	}
	if (total && devc->capture_ratio) {
		pre = (total / 100) * devc->capture_ratio +
		      ((total % 100) * devc->capture_ratio) / 100;
		if (pre > G_MAXUINT / sizeof(struct wca_mini_rec))
			return SR_ERR_DATA;
		devc->trig_pre_cap = (guint)pre;
		if (devc->trig_pre_cap) {
			devc->trig_pre = g_try_new0(struct wca_mini_rec,
						    devc->trig_pre_cap);
			if (!devc->trig_pre) {
				wca_mini_free_trigger(devc);
				return SR_ERR_MALLOC;
			}
		}
	}
	return SR_OK;
}

static void wca_mini_send_records(const struct sr_dev_inst *sdi,
				  const struct wca_mini_rec *recs,
				  guint count)
{
	struct dev_context *devc = sdi->priv;

	if (!count)
		return;
	wca_send_batch(sdi, recs, count);
	sr_sw_limits_update_samples_read(&devc->limits, count);
}

static void wca_mini_trigger_push(struct dev_context *devc,
				  const struct wca_mini_rec *rec)
{
	if (!devc->trig_pre_cap || !devc->trig_pre)
		return;
	devc->trig_pre[devc->trig_pre_head] = *rec;
	devc->trig_pre_head++;
	if (devc->trig_pre_head >= devc->trig_pre_cap)
		devc->trig_pre_head = 0;
	if (devc->trig_pre_fill < devc->trig_pre_cap)
		devc->trig_pre_fill++;
}

static void wca_mini_trigger_emit_pre(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc = sdi->priv;
	guint first;

	if (!devc->trig_pre_cap || !devc->trig_pre || !devc->trig_pre_fill)
		return;
	if (devc->trig_pre_fill < devc->trig_pre_cap) {
		wca_mini_send_records(sdi, devc->trig_pre,
				      devc->trig_pre_fill);
		return;
	}
	first = devc->trig_pre_cap - devc->trig_pre_head;
	if (first)
		wca_mini_send_records(sdi, devc->trig_pre + devc->trig_pre_head,
				      first);
	if (devc->trig_pre_head)
		wca_mini_send_records(sdi, devc->trig_pre,
				      devc->trig_pre_head);
}

static void wca_mini_handle_records(const struct sr_dev_inst *sdi,
				    const struct wca_mini_rec *batch,
				    guint count, gboolean final)
{
	struct dev_context *devc = sdi->priv;
	int src;
	guint i;

	if (!count)
		return;
	(void)final;
	if (!devc->trig_enabled || devc->trig_fired) {
		wca_mini_send_records(sdi, batch, count);
		return;
	}

	src = devc->trig_source - 1;
	if (src < 0 || src >= WCA_MINI_NUM_CHANNELS) {
		devc->trig_enabled = FALSE;
		wca_mini_send_records(sdi, batch, count);
		return;
	}

	for (i = 0; i < count; i++) {
		const struct wca_mini_rec *rec = &batch[i];
		double cur = wca_convert_value(devc, src, rec->val[src]);
		gboolean crossing = FALSE;

		if (devc->trig_have_prev) {
			if (devc->trig_slope == 0) {
				crossing = (devc->trig_prev < devc->trig_level &&
					    cur >= devc->trig_level);
			} else {
				crossing = (devc->trig_prev > devc->trig_level &&
					    cur <= devc->trig_level);
			}
		}
		devc->trig_prev = cur;
		devc->trig_have_prev = TRUE;

		if (crossing &&
		    (devc->trig_pre_cap == 0 ||
		     devc->trig_pre_fill >= devc->trig_pre_cap)) {
			guint post = count - i;

			wca_mini_trigger_emit_pre(sdi);
			devc->trig_fired = TRUE;
			sr_info("WCAmini trigger fired on %s (%s, %.9g).",
				devc->ch[src] ? devc->ch[src]->name : "?",
				devc->trig_slope == 0 ? "rising" : "falling",
				devc->trig_level);
			(void)std_session_send_df_trigger(sdi);
			if (devc->limits.limit_samples) {
				uint64_t remain =
					devc->limits.limit_samples >
					devc->limits.samples_read ?
					devc->limits.limit_samples -
					devc->limits.samples_read : 0;

				if ((uint64_t)post > remain)
					post = (guint)remain;
			}
			if (post)
				wca_mini_send_records(sdi, &batch[i], post);
			return;
		}
		wca_mini_trigger_push(devc, rec);
	}
}

SR_PRIV int wca_mini_process_pending(const struct sr_dev_inst *sdi,
				     gboolean final)
{
	struct dev_context *devc = sdi->priv;
	struct wca_mini_rec *batch;
	uint64_t cutoff;
	guint pending_len;

	if (!devc->pending || devc->pending->len == 0)
		return SR_OK;

	if (!devc->pending_sorted) {
		g_array_sort(devc->pending, rec_ext_cmp);
		devc->pending_sorted = TRUE;
	}

	if (final) {
		cutoff = UINT64_MAX;
	} else if (devc->limits.limit_samples &&
		   devc->limits.samples_read < devc->limits.limit_samples &&
		   devc->pending->len >=
		   devc->limits.limit_samples - devc->limits.samples_read) {
		cutoff = UINT64_MAX;
	} else {
		if (devc->max_ext <= WCA_MINI_REORDER_WINDOW)
			return SR_OK;
		cutoff = devc->max_ext - WCA_MINI_REORDER_WINDOW;
	}

	batch = g_try_new(struct wca_mini_rec, WCA_MINI_FLUSH_BATCH);
	if (!batch)
		return SR_ERR_MALLOC;

	while (devc->pending->len > 0) {
		guint i, consumed = 0, count = 0;
		uint64_t remaining = 0;
		gboolean have_remaining = FALSE;
		guint plen = devc->pending->len;

		if (devc->limits.limit_samples) {
			if (devc->limits.samples_read >= devc->limits.limit_samples)
				break;
			remaining = devc->limits.limit_samples -
				    devc->limits.samples_read;
			have_remaining = TRUE;
		}

		for (i = 0; i < plen; i++) {
			struct wca_mini_rec *r =
				&g_array_index(devc->pending,
					       struct wca_mini_rec, i);

			if (!final && r->ext >= cutoff)
				break;
			consumed = i + 1;
			if (devc->have_emitted &&
			    r->ext <= devc->last_emitted_ext)
				continue;
			if (have_remaining && count >= remaining)
				break;
			batch[count++] = *r;
			if (count >= WCA_MINI_FLUSH_BATCH)
				break;
		}

		if (consumed > 0)
			g_array_remove_range(devc->pending, 0, consumed);

		if (count > 0) {
			wca_mini_handle_records(sdi, batch, count, final);
			devc->last_emitted_ext = batch[count - 1].ext;
			devc->have_emitted = TRUE;
		}

		pending_len = devc->pending->len;
		if (count == 0 && consumed == 0)
			break;
		if (pending_len == 0)
			break;
		if (have_remaining && count >= remaining)
			break;
		if (!final) {
			struct wca_mini_rec *nr =
				&g_array_index(devc->pending,
					       struct wca_mini_rec, 0);

			if (nr->ext >= cutoff)
				break;
		}
	}

	g_free(batch);
	return SR_OK;
}

SR_PRIV void wca_mini_reset_ai_state(struct dev_context *devc)
{
	wca_mini_free_trigger(devc);
	if (devc->pending)
		g_array_set_size(devc->pending, 0);
	devc->pending_sorted = TRUE;
	devc->have_anchor = FALSE;
	devc->anchor_ext = 0;
	devc->have_emitted = FALSE;
	devc->last_emitted_ext = 0;
	devc->max_ext = 0;
	devc->first_block = TRUE;
	devc->in_pending = 0;
	memset(devc->in_active, 0, sizeof(devc->in_active));
}

static void LIBUSB_CALL wca_ai_xfer_cb(struct libusb_transfer *xfer)
{
	struct dev_context *devc = xfer->user_data;
	int idx = -1;
	int i, ret;

	for (i = 0; i < WCA_MINI_AI_NUM_XFERS; i++) {
		if (devc->in_xfers[i] == xfer) {
			idx = i;
			break;
		}
	}

	if (xfer->status == LIBUSB_TRANSFER_COMPLETED) {
		if (xfer->actual_length >= WCA_MINI_AI_RECORD_SIZE &&
		    !devc->xfer_error)
			wca_parse_ai_block(devc, xfer->buffer,
					   xfer->actual_length);
		if (!devc->acq_stopping && devc->acq_active) {
			libusb_fill_bulk_transfer(xfer, devc->usb->devhdl,
				WCA_MINI_AI_EP, xfer->buffer,
				WCA_MINI_AI_XFER_SIZE, wca_ai_xfer_cb,
				devc, 0);
			ret = libusb_submit_transfer(xfer);
			if (ret == 0)
				return;
			sr_err("AI transfer resubmit failed: %s.",
			       libusb_error_name(ret));
			devc->xfer_error = TRUE;
		}
	} else if (xfer->status != LIBUSB_TRANSFER_CANCELLED) {
		sr_err("AI transfer failed: %s.",
		       libusb_error_name(xfer->status));
		devc->xfer_error = TRUE;
	}

	if (idx >= 0)
		devc->in_active[idx] = FALSE;
	if (devc->in_pending > 0)
		devc->in_pending--;
}

SR_PRIV int wca_mini_prepare_ai(struct dev_context *devc)
{
	int i;

	for (i = 0; i < WCA_MINI_AI_NUM_XFERS; i++) {
		devc->in_bufs[i] = g_try_malloc(WCA_MINI_AI_XFER_SIZE);
		if (!devc->in_bufs[i]) {
			wca_mini_free_ai(devc);
			return SR_ERR_MALLOC;
		}
		devc->in_xfers[i] = libusb_alloc_transfer(0);
		if (!devc->in_xfers[i]) {
			wca_mini_free_ai(devc);
			return SR_ERR_MALLOC;
		}
	}
	return SR_OK;
}

SR_PRIV int wca_mini_submit_ai(struct dev_context *devc)
{
	int i, ret;

	for (i = 0; i < WCA_MINI_AI_NUM_XFERS; i++) {
		libusb_fill_bulk_transfer(devc->in_xfers[i],
			devc->usb->devhdl, WCA_MINI_AI_EP,
			devc->in_bufs[i], WCA_MINI_AI_XFER_SIZE,
			wca_ai_xfer_cb, devc, 0);
		ret = libusb_submit_transfer(devc->in_xfers[i]);
		if (ret != 0) {
			sr_err("Failed to submit AI transfer: %s.",
			       libusb_error_name(ret));
			return SR_ERR_IO;
		}
		devc->in_active[i] = TRUE;
		devc->in_pending++;
	}
	return SR_OK;
}

SR_PRIV void wca_mini_cancel_ai(struct dev_context *devc)
{
	int i;

	for (i = 0; i < WCA_MINI_AI_NUM_XFERS; i++) {
		if (devc->in_xfers[i] && devc->in_active[i]) {
			(void)libusb_cancel_transfer(devc->in_xfers[i]);
		}
	}
}

SR_PRIV void wca_mini_free_ai(struct dev_context *devc)
{
	int i;

	for (i = 0; i < WCA_MINI_AI_NUM_XFERS; i++) {
		if (devc->in_xfers[i]) {
			libusb_free_transfer(devc->in_xfers[i]);
			devc->in_xfers[i] = NULL;
		}
		g_free(devc->in_bufs[i]);
		devc->in_bufs[i] = NULL;
		devc->in_active[i] = FALSE;
	}
	devc->in_pending = 0;
}

/* -------------------------------------------------------------------------
 * Signal generator (AO) streaming
 * ------------------------------------------------------------------------- */

static int wca_volts_to_code(double volts)
{
	long long code;
	double v;

	if (!isfinite(volts))
		v = 0.0;
	else
		v = volts;
	code = llround((v + WCA_MINI_SG_CAL_OFFSET) / WCA_MINI_SG_CAL_GAIN);
	if (code > WCA_MINI_SG_CODE_MAX)
		code = WCA_MINI_SG_CODE_MAX;
	if (code < WCA_MINI_SG_CODE_MIN)
		code = WCA_MINI_SG_CODE_MIN;
	return (int)code;
}

static inline void wca_put_ao_record(uint8_t *p, int code)
{
	uint32_t u = (uint32_t)code & 0xffffff;

	p[0] = 0xff;
	p[1] = 0xff;
	p[2] = u & 0xff;
	p[3] = (u >> 8) & 0xff;
	p[4] = (u >> 16) & 0xff;
	p[5] = 0x40;
}

SR_PRIV void wca_mini_fill_ao_idle(uint8_t *buf, size_t samples)
{
	int code = wca_volts_to_code(0.0);
	size_t i;

	for (i = 0; i < samples; i++)
		wca_put_ao_record(buf + 6 * i, code);
}

SR_PRIV void wca_mini_fill_sg_chunk(struct dev_context *devc, uint8_t *buf,
				    size_t samples)
{
	double two_pi = 2.0 * G_PI;
	double phase = devc->sg_phase;
	double inc = devc->sg_freq / (double)WCA_MINI_SAMPLERATE;
	size_t i;

	for (i = 0; i < samples; i++) {
		double base = 0.0, v;

		switch (devc->sg_waveform) {
		case WCA_MINI_WAVE_SINE:
			base = sin(two_pi * phase);
			break;
		case WCA_MINI_WAVE_SQUARE:
			base = (phase < devc->sg_duty) ? 1.0 : -1.0;
			break;
		case WCA_MINI_WAVE_TRIANGLE:
			if (phase < 0.25)
				base = 4.0 * phase;
			else if (phase < 0.75)
				base = 2.0 - 4.0 * phase;
			else
				base = 4.0 * phase - 4.0;
			break;
		case WCA_MINI_WAVE_SAWTOOTH:
			base = 2.0 * phase - 1.0;
			break;
		case WCA_MINI_WAVE_DC:
			base = 0.0;
			break;
		case WCA_MINI_WAVE_NOISE:
			base = g_rand_double(devc->rng) * 2.0 - 1.0;
			break;
		}
		if (devc->sg_waveform == WCA_MINI_WAVE_DC)
			v = devc->sg_offset;
		else
			v = base * devc->sg_amp + devc->sg_offset;
		wca_put_ao_record(buf + 6 * i, wca_volts_to_code(v));
		if (devc->sg_waveform != WCA_MINI_WAVE_DC &&
		    devc->sg_waveform != WCA_MINI_WAVE_NOISE) {
			phase += inc;
			if (phase >= 1.0)
				phase -= floor(phase);
			else if (phase < 0.0)
				phase -= floor(phase);
		}
	}
	devc->sg_phase = phase;
}

static uint64_t wca_sg_next_fill(const struct dev_context *devc)
{
	uint64_t fill = WCA_MINI_SG_CHUNK_SAMPLES;

	if (devc->sg_only && devc->sg_target) {
		if (devc->sg_generated >= devc->sg_target)
			return 0;
		if (fill > devc->sg_target - devc->sg_generated)
			fill = devc->sg_target - devc->sg_generated;
	}
	return fill;
}

static void LIBUSB_CALL wca_sg_xfer_cb(struct libusb_transfer *xfer)
{
	struct wca_mini_sg_slot *slot = xfer->user_data;
	struct dev_context *devc = slot->devc;
	uint64_t samples = 0;
	int ret;

	slot->active = FALSE;
	if (devc->out_pending > 0)
		devc->out_pending--;

	if (xfer->status == LIBUSB_TRANSFER_COMPLETED) {
		samples = xfer->actual_length / 6;
		devc->sg_played += samples;
		if (devc->sg_only && samples)
			sr_sw_limits_update_samples_read(&devc->limits,
							 samples);
		if (!devc->acq_stopping && devc->acq_active) {
			uint64_t fill = wca_sg_next_fill(devc);

			if (fill > 0) {
				wca_mini_fill_sg_chunk(devc, xfer->buffer,
						       fill);
				devc->sg_generated += fill;
				libusb_fill_bulk_transfer(xfer,
					devc->usb->devhdl, WCA_MINI_SG_EP,
					xfer->buffer, fill * 6,
					wca_sg_xfer_cb, slot, 0);
				ret = libusb_submit_transfer(xfer);
				if (ret == 0) {
					slot->active = TRUE;
					devc->out_pending++;
				} else {
					sr_err("SG transfer resubmit failed: %s.",
					       libusb_error_name(ret));
					devc->xfer_error = TRUE;
				}
			}
		}
	} else if (xfer->status != LIBUSB_TRANSFER_CANCELLED) {
		sr_err("SG transfer failed: %s.",
		       libusb_error_name(xfer->status));
		devc->xfer_error = TRUE;
	}
}

SR_PRIV int wca_mini_prepare_sg(struct dev_context *devc)
{
	int i;

	for (i = 0; i < WCA_MINI_SG_NUM_XFERS; i++) {
		devc->out_bufs[i] = g_try_malloc(WCA_MINI_SG_XFER_SIZE);
		if (!devc->out_bufs[i]) {
			wca_mini_free_sg(devc);
			return SR_ERR_MALLOC;
		}
		devc->out_xfers[i] = libusb_alloc_transfer(0);
		if (!devc->out_xfers[i]) {
			wca_mini_free_sg(devc);
			return SR_ERR_MALLOC;
		}
		devc->sg_slots[i].devc = devc;
		devc->sg_slots[i].index = i;
		devc->sg_slots[i].active = FALSE;
	}
	return SR_OK;
}

SR_PRIV int wca_mini_submit_sg(struct dev_context *devc)
{
	int i, ret;

	devc->sg_phase = fmod(devc->sg_phase_deg / 360.0, 1.0);
	if (devc->sg_phase < 0.0)
		devc->sg_phase += 1.0;
	devc->sg_generated = 0;
	devc->sg_played = 0;
	devc->sg_target = (devc->sg_only && devc->limits.limit_samples) ?
			  devc->limits.limit_samples : 0;
	devc->out_pending = 0;

	for (i = 0; i < WCA_MINI_SG_NUM_XFERS; i++) {
		uint64_t fill = wca_sg_next_fill(devc);

		if (fill == 0)
			break;
		wca_mini_fill_sg_chunk(devc, devc->out_bufs[i], fill);
		devc->sg_generated += fill;
		libusb_fill_bulk_transfer(devc->out_xfers[i],
			devc->usb->devhdl, WCA_MINI_SG_EP,
			devc->out_bufs[i], fill * 6,
			wca_sg_xfer_cb, &devc->sg_slots[i], 0);
		ret = libusb_submit_transfer(devc->out_xfers[i]);
		if (ret != 0) {
			sr_err("Failed to submit SG transfer: %s.",
			       libusb_error_name(ret));
			return SR_ERR_IO;
		}
		devc->sg_slots[i].active = TRUE;
		devc->out_pending++;
	}
	return SR_OK;
}

SR_PRIV void wca_mini_cancel_sg(struct dev_context *devc)
{
	int i;

	for (i = 0; i < WCA_MINI_SG_NUM_XFERS; i++) {
		if (devc->out_xfers[i] && devc->sg_slots[i].active)
			(void)libusb_cancel_transfer(devc->out_xfers[i]);
	}
}

SR_PRIV void wca_mini_stop_sg_idle(struct dev_context *devc)
{
	int transferred = 0, ret;

	if (!devc->usb || !devc->usb->devhdl || !devc->out_bufs[0])
		return;
	wca_mini_fill_ao_idle(devc->out_bufs[0], WCA_MINI_SG_CHUNK_SAMPLES);
	ret = libusb_bulk_transfer(devc->usb->devhdl, WCA_MINI_SG_EP,
				   devc->out_bufs[0], WCA_MINI_SG_XFER_SIZE,
				   &transferred, 2000);
	if (ret != 0) {
		sr_dbg("Final SG idle chunk transfer failed: %s.",
		       libusb_error_name(ret));
	}
}

SR_PRIV void wca_mini_free_sg(struct dev_context *devc)
{
	int i;

	for (i = 0; i < WCA_MINI_SG_NUM_XFERS; i++) {
		if (devc->out_xfers[i]) {
			libusb_free_transfer(devc->out_xfers[i]);
			devc->out_xfers[i] = NULL;
		}
		g_free(devc->out_bufs[i]);
		devc->out_bufs[i] = NULL;
		devc->sg_slots[i].active = FALSE;
	}
	devc->out_pending = 0;
}
