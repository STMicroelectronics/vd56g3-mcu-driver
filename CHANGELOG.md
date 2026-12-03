# Changelog


## [2.1.0] - 2026-12-03

### Added
- GPIO controls: pin control, VSYNC, PWM and strobe outputs, pin read-back and
  sync mode.

### Changed
- Digital gain aligned with the VD55G1 and VD1943 drivers: the register range
  is now 0x0100 - 0x07FF (1.0 to 7.996).
- Requires [mcu-img-sensor](https://github.com/STMicroelectronics/mcu-img-sensor) 1.2.0 or later.

### Fixed
- Stride of the per-stream-context registers (0x48 instead of 0x4c).


## [2.0.1] - 2026-06-15

### Changed
- Removed release-only source content from the `driver_vd56g3` target in
  `CMakeLists.txt`.


## [2.0.0] - 2026-03-31

First implementation of the VD56G3 driver compatible with the
[mcu-img-sensor](https://github.com/STMicroelectronics/mcu-img-sensor) `ll_img_sensor.h` API.

### Added
- Full `ll_img_sensor.h` vtable implementation for the VD56G3 global-shutter
  sensor.
- Support for 3 concurrent streams: IMG, ISL and Optical Flow (OF).
- Compatible sensor variants: Mono, RGB (Bayer 2×2) and RGBNIR (4×4).
- Pixel depth selection (8 / 10 bpp) on the IMG stream.
- ROI selection, binning (2×2) and sub-sampling (2×2, 4×4).
- Exposure and gain control (manual and auto modes).
- Unit-conversion helpers (gain float ↔ register, µs ↔ lines).
- Per-stream MIPI CSI-2 output configuration (virtual-channel, data-type).
- Generic controls: firmware error readback, image flip / mirror, optical-flow
  pipeline configuration.
