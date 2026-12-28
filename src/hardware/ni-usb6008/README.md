# ni-usb6008 — National Instruments USB-6008/6009 analog input driver

libusb-only driver for the NI USB-6008 (`3923:717a`) and USB-6009
(`3923:717b`), reverse engineered from USB traffic, the open-source
`lml_niusb6009` implementation, and the device firmware.  No NI-DAQmx,
NI-VISA, or kernel driver is required.

The standalone Python protocol library/CLI used to verify the command set is
kept separately in `~/Work/ni-usb6008/`; protocol details and firmware notes
are in its `docs/PROTOCOL.md`.

Non-root access uses the udev rule in `contrib/60-libsigrok.rules` (also
available in the sigrok4u tree as
`contrib/60-sigrok4u-niusb6008.rules`).

## Channels and input modes

Eight analog input channels, `AI0`..`AI7`.

The global `device_mode` option selects the input topology:

- `RSE` (default): all eight channels are referenced single-ended inputs
  relative to AI GND.  Range is fixed at +/-10 V.
- `DIFF`: up to four differential channels.  Enable only `AI0`..`AI3`; they
  correspond to the USB-6008/6009 differential pairs:

  | Driver channel | Differential pair |
  |---|---|
  | `AI0` | AI0 - AI4 |
  | `AI1` | AI1 - AI5 |
  | `AI2` | AI2 - AI6 |
  | `AI3` | AI3 - AI7 |

  Enabling `AI4`..`AI7` in DIFF mode is rejected with an error.

All enabled channels share one input range.  Range is selected with the global
`range` option and is one of `20`, `10` (default), `5`, `4`, `2.5`, `2`, `1.25`,
`1` (volts full scale, i.e. +/- the value).  RSE accepts only `10`.

Channels `AI0`..`AI7` are not dynamically renamed when switching to DIFF; use
only `AI0`..`AI3` in that mode.

## Sample rate

The firmware's verified on-demand sample path performs one conversion per
enabled channel every 1200 ticks of its 24 MHz clock, i.e. one row every
`50 us * nch`:

- row rate = `20000 / nch` rows/s (aggregate 20 kS/s of conversions)
- per-channel native rate = `20000 / nch` S/s
- for example: 1 channel -> 20000 S/s, 2 -> 10000 S/s, 4 -> 5000 S/s,
  8 -> 2500 S/s

The `samplerate` option is the per-channel output rate.  It defaults to the
native rate for the enabled channel count.  Lower rates are produced by
integer decimation of the hardware rows; the configured rate must match the
decimated rate (rounded to whole Hz) exactly.  `config_list` presents the
valid rates for the current channel count.  For example, with all 8 channels
enabled the valid rates are 2500, 1250, 625, 500, 250, 125, 100, 50, 25, 20,
10, 5, 4, 2 and 1 S/s.

The protocol transfers AI data in host-requested batches of at most 1024
samples/channel and 4096 response bytes (256 rows for 8 channels, 1024 rows
for 1 channel).  Each AI bulk response is followed by a zero-length packet
(ZLP); the driver transparently consumes the ZLP and continues the next
batch.  A new sample request is issued after each batch completes, so there is
a small host/USB gap between batches (a few milliseconds) and timestamps use
the nominal configured sample rate.  The
device's hardware-timed/continuous path (generic opcodes `0x16` / `0x09` /
`0x0a` seen in firmware) has not been verified and is not used.

`limit_samples`, `limit_time`/`limit_msec`, and `continuous` are supported
through libsigrok's software limits.  Sample limits are enforced exactly in
the decimated stream; time limits are checked after each batch (granularity
up to about 100 ms for 8 channels).

## Data conversion

- Differential: `V = (raw_u16 - 32768) * range_V / 32768`.
  USB-6008 12-bit codes have the low 4 bits zero; the formula also matches
  the 16-bit/14-bit USB-6009 representation.
- RSE: `V = (raw_u16 - 0x8000) * (20 / 32767) - 10`.
  (`0x8000` = -10 V, `0xffff` = +10 V, per NI's raw-data documentation.)

These are nominal conversions; per-device offset/gain calibration and the
USB-6009 have not been validated on hardware by this driver.

## Configuration options

- `device_mode`: `RSE` (default) or `DIFF` (`differential` also accepted)
- `range`: `20`, `10` (default), `5`, `4`, `2.5`, `2`, `1.25`, `1`
- `samplerate`: valid decimated per-channel rate; default is native
- `limit_samples`, `limit_time`/`limit_msec`, `continuous`
- `conn`: USB connection string for scan options

## Examples

RSE capture on AI0 and AI1, 1000 samples per channel at the native 10 kS/s
per channel (20 kS/s aggregate):

```sh
sigrok-cli-sigrok4u -d ni-usb6008 -C AI0,AI1 --samples 1000 -O analog
```

RSE capture at 1000 S/s (10x decimation) for 0.1 s:

```sh
sigrok-cli-sigrok4u -d ni-usb6008 -C AI0,AI1 \
  -c samplerate=1000 --time 100 -O analog
```

Differential capture on AI0/AI1 at +/-1.25 V:

```sh
sigrok-cli-sigrok4u -d ni-usb6008 -c "device_mode=DIFF:range=1.25" \
  -C AI0,AI1 --samples 500 -O analog
```

## Limitations / untested items

- Only analog input is exposed in libsigrok.  The standalone Python tool
  also supports DIO (read/config/write) and AO commands; libsigrok/PulseView
  has no DIO/AO surface for this driver.  Counter/PFI0, external triggers,
  and hardware-timed continuous streaming are not implemented.
- Triggering is not implemented in this driver (no software or hardware
  trigger support yet).
- No per-device calibration/EEPROM handling.  Differential and RSE voltage
  formulas are nominal.  Analog output scaling is not calibrated (standalone
  loopback measured about -0.195 V .. +4.620 V for codes 0..4095 on the test
  unit; the libsigrok driver does not expose AO).
- Each enabled channel set is configured with one common range; per-channel
  ranges are not supported by the command sequence used here.
- A malformed/truncated command can lock up the firmware's USB stack; recovery
  requires physically unplugging/replugging the device (software USB resets
  and controller rebind did not recover it during reverse engineering).  The
  driver only emits fixed, length-validated packets.
- Sample requests are limited to 1024 samples/channel and 4096 response bytes.
  A 2048-sample single-channel request returned no data in hardware tests.
- USB-6009 support is inferred from the shared protocol and is untested.

## Verification status

- Packet construction and conversion math: covered by tests in
  `~/Work/ni-usb6008/tests/`.
- Protocol commands were verified against hardware with the standalone Python
  library: AI setup/sample bursts and multi-batch captures, DIO read/config/
  write with P0.0->P0.1 loopback, and AO0->AI0 loopback (codes 0..4095).
- libsigrok driver live captures passed on a USB-6008 (firmware 1.03):
  RSE 1/2/8 channels, DIFF AI0/AI1 at +/-1.25 V and +/-10 V, multi-batch
  captures, integer rate decimation, sample/time limits, start/stop via
  session limits, and device recovery after physical power cycling via the
  CT-3USB1HUB UART.
