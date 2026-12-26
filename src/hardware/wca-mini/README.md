# wca-mini — A&D AD3661 WCAmini driver

USB `0dbc:0006` support for the A&D WCAmini 4-channel FFT analyzer / signal
generator, implemented directly with libusb (vendor control and bulk
endpoints), based on the reverse-engineered protocol in
`/c/shared/wca-analysis/` and `/c/shared/wca-shell/`.

Non-root access uses the udev rule in `contrib/60-sigrok4u-wcamin.rules`.

## Channels and channel groups

- Analog inputs: `ch1`, `ch2`, `ch3`, `ch4`, `EXT`, `MIC`
  (`MIC` is the internal microphone input; `EXT` is the fixed 20 V external
  input).
- Signal generator output: channel group `SG` with channel `OUT`.
  `OUT` is disabled by default; for generator-only sessions select it with
  `-C OUT` so the input channels are not captured.

All analog input channels run at the device's fixed 102400 S/s.

## Configuration

Input channel groups (`ch1`..`ch4`):

- `range`: `0.141`, `1.414` (default), `14.142` V
- `coupling`: `AC` (default), `DC`, `ICP` (the wca-shell spellings
  `DC_OFFSET` and `ICP2MA` are accepted as aliases for `DC` and `ICP`)
- `offset`: software DC offset in volts, subtracted after calibration
- `filter`: ADC pair high-pass / DC-blocking filter on/off (shared by pairs:
  `ch1/ch2`, `ch3/ch4`, `EXT/MIC`)

`EXT` group: fixed range `20`, coupling `AC`/`DC`, software `offset`,
`filter`.

`MIC` group: `volume` (0..100, I2C `0x2c 1900XX`), `filter`.

`SG` group:

- `enabled`: stream AO while acquiring
- `pattern`: `sine` (default), `square`, `triangle`, `sawtooth`, `dc`, `white`
  (`noise` is accepted as an alias for `white`)
- `output_frequency`: Hz, 0.001..51200
- `amplitude`: volts, 0..2.5
- `offset`: volts, -2.5..2.5
- `phase`: degrees, -360..360
- `output_duty_cycle`: fraction 0..1 (square wave)

Device-wide options: `samplerate` (fixed 102400 Hz, read/list),
`limit_samples`, `limit_time`/`limit_msec`, `continuous`, `conn`, and the
software trigger options below.

## Software trigger

The driver implements a host-side analog threshold trigger using the standard
libsigrok trigger configuration keys (`triggersource`, `triggerslope`,
`triggerlevel`, `captureratio`). The trigger is evaluated on the calibrated
analog sample stream; no device trigger registers are written.

- `triggersource`: `none` (default, free-running capture), `ch1`..`ch4`,
  `EXT`, or `MIC`.
- `triggerslope`: `r` (rising, default; also accepts `rising`, `rise`, `up`,
  `+`) or `f` (falling; also accepts `falling`, `fall`, `down`, `-`).
- `triggerlevel`: threshold in the channel's reported units (volts for
  calibrated channels, raw signed 24-bit counts for `MIC`), default 0.
- `captureratio`: percentage of the configured capture window kept before the
  trigger, 0..100 (default 25).

With `triggersource` other than `none`, samples are buffered until a
threshold crossing occurs; the pre-trigger window is then emitted, an
`SR_DF_TRIGGER` packet is sent, and the remaining post-trigger samples are
streamed. The total captured sample count follows `--samples` (or, when only
`--time` is used, the derived pre/post window with the time limit also acting
as the overall timeout while waiting for the trigger). Continuous triggered
capture has no pre-trigger buffer unless a sample/time limit supplies the
window size. `triggerlevel` is evaluated against the same conversion
(calibration and software offset) reported for that channel, and the trigger
source does not need to be an enabled/displayed channel.

Example: capture 102400 samples (1 s) triggered on ch1 rising through 0 V,
keeping 25 % pre-trigger and 75 % post-trigger:

```sh
sigrok-cli-sigrok4u -d wca-mini \
  -c "channel_group=ch1:range=1.414:coupling=AC" \
  -c "triggersource=ch1:triggerslope=r:triggerlevel=0:captureratio=25" \
  -C ch1 --samples 102400 -O analog -o trig.txt
```

## Signal generator from sigrok-cli

Generation-only session (play 1 s of a 1 kHz, 0.5 V sine):

```sh
sigrok-cli-sigrok4u -d wca-mini -g SG \
  -c "enabled=true:pattern=sine:output_frequency=1000:amplitude=0.5" \
  -C OUT --time 1000
```

`--samples N` limits the generated sample count (102400 samples = 1 s);
`--continuous` streams until interrupted. On stop the driver queues a final
idle 0 V AO chunk so the DAC does not hold the last sample.

Capture input and generate simultaneously (e.g. loopback into `ch1`):

```sh
sigrok-cli-sigrok4u -d wca-mini \
  -c "channel_group=SG:enabled=true:pattern=sine:output_frequency=1000:amplitude=0.5" \
  -C ch1 -O analog -o ch1.txt --time 500
```

Examples for input settings:

```sh
# ch1 0.141 V range, DC coupled, 12 V software offset
sigrok-cli-sigrok4u -d wca-mini -c "channel_group=ch1:range=0.141:coupling=DC:offset=12" ...

# EXT DC coupling
sigrok-cli-sigrok4u -d wca-mini -c "channel_group=EXT:coupling=DC" ...

# MIC 50 % volume
sigrok-cli-sigrok4u -d wca-mini -g MIC -c "volume=50" ...
```

## Calibration and conversion

Built-in calibration coefficients are embedded from the recorded
`dccal_after_powercycle.json` factory/recorded calibration:

```
V = (raw + OffsetCalValue) * GainCalValue - software_dc_offset
```

`ch1`..`ch4` select the coefficient row matching their configured range;
`EXT` uses the `EXT_20V` row. `MIC` has no calibration row and is reported
as raw signed 24-bit counts with unitless analog values. A calibration file
in the dccal JSON format can override the built-ins at
`~/.config/wca-mini/calibration.json` (or the path in
`WCA_MINI_CALIBRATION`).

## Initialization

On open the driver replays the captured vendor initialization sequence
(`replay_init.h`, generated from `replay_all.txt`), stops acquisition, and
applies the normal default front-end register configuration. Analog-switch
writes are spaced slightly because the front-end uses relays/muxes. The I2C
state left by the replay is preserved (notably the SG output path), and the
MIC volume is read back from hardware. Hidden/test registers (`0x4030`,
`0x4070`, `0x40e0`) are kept at 0.

## Configuration verification and rollback

Before changing the input front end, the driver reads the live hardware
configuration (`0x4000`, `0x4010`, `0x4020`, `0x4030`, `0x4060`, `0x4080`,
`0x4090`, plus MIC volume), so externally changed registers are detected and
corrected. After writing, it verifies the same registers (and MIC volume when
changed) against the requested values. On mismatch or transfer failure the
previous configuration is restored and the configuration call reports an
error. ADC-pair HPF registers (`0x40a0`, `0x40b0`, `0x40c0`) are likewise
read back and rolled back on mismatch. `0x4040` readback remains unreliable
and is not used to infer the selected range, matching the reference tool's
`0.141`/`14.142` tracking limitation.

## Limitations

- Fixed 102400 S/s sample clock; no alternate sample rates.
- Triggering is host-side only (one threshold trigger stage, rising/falling
  slope, no multi-stage or holdoff logic). The reference tool's `--trigger`
  syntax is not accepted by sigrok-cli's general trigger parser, so configure
  triggering through the `triggersource`/`triggerslope`/`triggerlevel`/
  `captureratio` options above. The wca-shell shell-only tools (`dccal`,
  `regs`, `regwrite`, `ctl`, `analyze`, `plot`, `liveplot`, raw-block
  `capture`/`decode`) have no corresponding libsigrok/PulseView interface and
  are not implemented in the driver.
- `MIC` is uncalibrated (raw counts); no MIC gain law conversion. The driver
  preserves the hardware MIC volume on open instead of forcing a default.
- ADC pair power bits are kept enabled; only the pair high-pass/DC-blocking
  filter is exposed (`filter`). The filter is shared within each ADC pair, and
  powering off a pair only zeros its channels, which sigrok channel selection
  already covers.
- SG waveforms are synthesized on the host. Sweep, burst, ramp, band-limited
  noise with selectable band edges, and arbitrary file playback have no
  standard libsigrok configuration keys and are not exposed.
- The AD3661 front-panel SG output is a 3.5 mm jack, not the EXT BNC input.
  A 10:1 probe/attenuator used in loopback measures roughly 23x lower than
  the configured SG amplitude; the driver reports calibrated BNC input
  voltage, so apply any probe correction on the user side.
- SG finite `--samples` and `--time` limits stop at chunk boundaries; the
  queued idle chunk adds up to one 65532-byte (≈107 ms) 0 V tail.
- Channel 1..4 BNC input range and coupling settings are applied through the
  captured WCAPRO-equivalent configuration cycles; `0x4040` readback is
  unreliable in hardware and is not used to infer the selected range.
