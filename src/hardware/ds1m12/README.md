# ds1m12 — USB Instruments / EasySync DS1M12A driver

USB 0403:fac2 dual-channel analog oscilloscope support, based on the
reverse-engineered protocol and Python reference implementation in
`/home/tai/Work/ds1m12/`.

## Modes

- `device_mode=Oscilloscope` (default): triggered scans using
  `ds1m12a_{1k,2k,4k,8k}.rbf`.
- `device_mode=Data Logger`: continuous streaming using `DDL1M12.rbf`.

User-supplied `.rbf` gateware blobs are loaded dynamically from the libsigrok
firmware search paths (for example `~/.local/share/sigrok-firmware/`,
`SIGROK_FIRMWARE_DIR`), or from `DS1M12_FIRMWARE_DIR`. Blobs are never
embedded in the repository.

## Calibration

Factory calibration is read automatically from the FT2232 EEPROM user area.
EEPROM is never written. The optional host-side JSON calibration overlay from
`docs/CALIBRATION.md` is not implemented.

## Limitations

- Function generator is intentionally not implemented (no PulseView UI).
- Scope trigger supports Auto / A / B / EXT edge triggers with level and
  slope. Pulse-width triggers and post-trigger sample delay from the reference
  implementation are not exposed because libsigrok/PulseView has no standard
  config keys for them without adding vendor-specific keys.
- Data Logger mode accepts sample rates 1 Hz–100 kHz (10 µs–1 s intervals).
  Longer intervals up to 100 s are not representable through libsigrok's
  uint64-Hz `samplerate`; they need a sample-interval/timebase extension.
- DDL per-sample `missing` and clipping flags have no analog datafeed
  representation; they are logged by the driver but not stored in waveform
  files.
- DDL live reconfiguration and independent per-channel stop are not exposed
  through the sigrok session model; stop/reconfigure/restart works.
- Factory EEPROM fuse/status byte is checked and warned about during capture,
  but there is no dedicated status-query config option.
