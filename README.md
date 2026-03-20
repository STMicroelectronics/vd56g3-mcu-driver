# VD56G3 Image Sensor Driver

Low-level driver for the **ST VD56G3** global-shutter image sensor family.

This driver is an implementation of the [**img-sensor**](https://github.com/STMicroelectronics/mcu-img-sensor) low-level
API (`ll_img_sensor.h`).  It populates the `img_sensor_ctx_t` virtual-table so
that the high-level, sensor-agnostic API (`img_sensor.h`) works out of the box.


## Compatible Sensors

| Part number | Optical revision | Pixel pattern | Notes |
|---|---|---|---|
| VD56G3 (mono) | `VD56G3_OPTICAL_REV_MONO` | Monochrome | No CFA |
| VD66GY (RGB) | `VD56G3_OPTICAL_REV_RGB` | Bayer RGGB 2×2 | Standard RGB variant |
| VD16GZ (RGBNIR) | `VD56G3_OPTICAL_REV_RGBNIR` | RGB + NIR 4×4 | Near-infrared variant |

The optical revision is auto-detected at boot from a dedicated register.


## Sensor Specifications

| Parameter | Value |
|---|---|
| Pixel array | 1120 × 1364 |
| Pixel depth | 8 / 10 bpp |
| Shutter | Global shutter |
| Interface | MIPI CSI-2 (1 or 2 data lanes) |
| Bus | I²C |
| Analog gain | ×1 – ×8 (reg 0 – 28) |
| Digital gain | ×1 – ×8 (Q8.8, reg 256 – 2048) |
| Streams | IMG, ISL (Intelligent Status Line), OF (Optical Flow) |
| GPIOs | 8 programmable |


## Supported Features

This driver implements the full `ll_img_sensor.h` interface:

- **Lifecycle** — init, deinit, start, stop
- **Pixel format** — get pattern, get/set depth (8 / 10 bpp)
- **Frame & timing** — ROI selection, binning (2×2), sub-sampling (2×2, 4×4), line length, frame length
- **Exposure & gain** — manual and auto modes, analog + digital gain, unit-conversion helpers
- **Stream control** — per-stream MIPI virtual-channel / data-type configuration
- **Generic controls** — firmware error readback, image flip / mirror, optical-flow pipeline configuration

### Streams

The driver exposes **3 concurrent streams**:

| Stream | Type | Description |
|---|---|---|
| **IMG** | `LL_IMG_SENSOR_STREAM_TYPE_IMG` | Standard image data (8 / 10 bpp, mono / RGB / RGBNIR) |
| **ISL** | `LL_IMG_SENSOR_STREAM_TYPE_ISL` | Intelligent Status Line — embedded sensor metadata |
| **OF** | `LL_IMG_SENSOR_STREAM_TYPE_OF` | On-chip optical-flow (FAST + BRIEF + Hamming matching) |


## Repository Organisation

```
vd56g3/
├── CMakeLists.txt   # Build configuration
├── LICENSE.md       # BSD-3-Clause license
├── vd56g3.h         # Driver header (public API + VD56G3-specific types)
├── vd56g3.c         # Driver implementation
└── README.md        # This file
```


## Quickstart

```c
#include "img_sensor.h"
#include "img_sensor_type.h"
#include "interface_device_is.h"
#include "vd56g3.h"

extern I2C_HandleTypeDef hi2c1;

// Caller-allocated contexts (no malloc in the driver)
static img_sensor_ctx_t sensor;
static ll_img_sensor_vd56g3_ctx_t vd56g3_data;

// Wire the VD56G3 vtable
vd56g3_new(&sensor, &vd56g3_data);

// Initialise
img_sensor_hw_config_t hw_config = {
    .comm.i2c.address = 0x20,
    .comm.i2c.address_size = 2,
    .comm.bus = BUS_TYPE_I2C,
    .comm.bus_handler = &hi2c1,
    .ext_clock = 25000000U,
    .mipi.lane_count = 2,
};
img_sensor_io_t io = {
    .control_pin = interface_device_control_pin,
    .read = interface_device_read,
    .write = interface_device_write,
    .delay = interface_device_delay,
};
img_sensor_init(&sensor, &hw_config, &io);

// Configure and stream
img_sensor_set_frame_size(&sensor, 640, 480);
img_sensor_set_frame_rate(&sensor, 60);
img_sensor_start(&sensor);
```


## Dependencies

- [**mcu-img-sensor**](https://github.com/STMicroelectronics/mcu-img-sensor) — Image sensor abstraction layer (`img_sensor.h`, `ll_img_sensor.h`, `img_sensor_type.h`)
