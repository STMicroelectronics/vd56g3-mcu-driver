/**
 ******************************************************************************
 * @file    vd56g3.h
 * @author  IMD Software Team
 * @brief   Driver of the VD56G3 global shutter image sensor.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 * Some of the content of this file contains AI generated output.
 ******************************************************************************
 */

#ifndef VD56G3_H
#define VD56G3_H

/**
 * @file vd56g3.h
 * @brief ST VD56G3 image sensor driver — low-level API.
 *
 * This header exposes the sensor-specific implementation of the
 * @ref img_sensor_ctx_t virtual-table for the ST VD56G3 global-shutter
 * image sensor.  It provides:
 *   - A constructor (@ref vd56g3_new) that wires every callback into
 *     the generic context.
 *   - All low-level functions that implement the @ref ll_img_sensor.h
 *     interface (init, stream control, pixel format, ROI, timing,
 *     exposure / gain, unit conversion, generic controls).
 *   - VD56G3-specific types: optical revision, optical-flow descriptor,
 *     and optical-flow configuration.
 *
 * The driver communicates with the sensor over I²C and outputs image,
 * ISL (Intelligent Status Line) and optical-flow data over MIPI CSI-2.
 *
 * Supported pixel array: 1120 × 1364, 8 / 10 bpp, mono / RGB / RGBNIR.
 */

#include "ll_img_sensor.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Number of programmable GPIOs on the VD56G3. */
#define VD56G3_GPIO_NB 8u

/**
 * @brief VD56G3 optical revision (colour-filter variant).
 *
 * The VD56G3 is manufactured in several CFA variants sharing the same
 * silicon; the optical revision is read from a dedicated register at boot.
 */
typedef enum {
    VD56G3_OPTICAL_REV_MONO,    /**< Monochrome (no CFA) */
    VD56G3_OPTICAL_REV_RGB,     /**< Bayer RGB 2×2 CFA */
    VD56G3_OPTICAL_REV_RGBNIR,  /**< 4×4 RGB + NIR CFA */
} vd56g3_optical_rev_t;

/**
 * @brief VD56G3 driver-private context.
 *
 * Stored in @c img_sensor_ctx_t::private_data.  Allocated by the caller and
 * zeroed by @ref vd56g3_new.
 */
typedef struct ll_img_sensor_vd56g3_ctx {
    vd56g3_optical_rev_t optical_rev; /**< Optical revision read at boot */
    uint32_t pixel_clock_hz;          /**< Pixel clock (Hz) */
} ll_img_sensor_vd56g3_ctx_t;

/**
 * @brief Firmware error code read via @ref LL_IMG_SENSOR_CTRL_FW_ERROR.
 *
 * Corresponds to the content of register VD56G3_REG_ERROR_CODE.
 * A value of 0 means no error.
 */
typedef uint16_t ll_img_sensor_vd56g3_ctrl_fw_error_t;

/**
 * @brief Single optical-flow BRIEF descriptor output by the VD56G3.
 *
 * Each descriptor describes one matched feature point between two
 * consecutive frames, including its position, displacement, and matching
 * quality scores.
 */
typedef struct img_sensor_vd56g3_of_descriptor {
    uint16_t x;    /**< X coordinate of the feature point (pixels) */
    uint16_t y;    /**< Y coordinate of the feature point (pixels) */
    int8_t dx;     /**< Horizontal displacement (signed, pixels) */
    int8_t dy;     /**< Vertical displacement (signed, pixels) */
    uint8_t best1; /**< Best Hamming score in [0, threshold] */
    uint8_t best2; /**< Second-best Hamming score in [best1, threshold] */
} img_sensor_vd56g3_of_descriptor_t;

/**
 * @brief Optical-flow pipeline configuration (read / written via @ref LL_IMG_SENSOR_CTRL_OF).
 *
 * Groups all tunable parameters of the VD56G3 on-chip optical-flow engine:
 * FAST corner detection, spatial filtering, BRIEF descriptor generation,
 * and Hamming matching.
 */
typedef struct {
    /** @name Stream identification */
    /** @{ */
    ll_img_sensor_stream_id_t stream_id; /**< OF stream ID — must have type @c LL_IMG_SENSOR_STREAM_TYPE_OF */
    /** @} */

    /** @name Transport */
    /** @{ */
    uint8_t interleaved_mode; /**< 0 = non-interleaved, 1 = interleaved OF output */
    uint16_t packet_size;     /**< MIPI packet size for OF data (bytes) */
    /** @} */

    /** @name FAST corner detector */
    /** @{ */
    uint8_t fast_corner_val;  /**< Number of adjacent pixels to detect a corner */
    uint16_t fast_init_thr;   /**< Initial value of the contrast threshold */
    uint8_t fast_min_thr;     /**< Minimum value of the contrast threshold */
    uint16_t fast_max_thr;    /**< Maximum value of the contrast threshold */
    /** @} */

    /** @name Spatial filter */
    /** @{ */
    uint8_t spatial_filter_pts_limit; /**< Descriptor density in 16x16-pixel square */
    /** @} */

    /** @name BRIEF descriptor generator */
    /** @{ */
    uint16_t brief_target_desc; /**< Target number of BRIEF descriptors per frame */
    uint16_t brief_max_desc;    /**< Hard maximum number of BRIEF descriptors */
    /** @} */

    /** @name Hamming matching */
    /** @{ */
    uint16_t hamming_win_width;  /**< Search window width (pixels) */
    uint16_t hamming_win_height; /**< Search window height (pixels) */
    uint8_t hamming_match_thr;   /**< Hamming distance matching threshold */
    uint16_t hamming_disp_thr;   /**< Displacement threshold (Q8.8 fixed-point) */
    /** @} */
} ll_img_sensor_vd56g3_ctrl_optical_flow_t;

typedef struct {
    ll_img_sensor_stream_id_t stream_id; /**< Stream ID associated with this GPIO */
    int8_t start_delay; /**< Start delay after VSYNC */
    int8_t end_delay;   /**< End delay after VSYNC */
} ll_img_sensor_vd56g3_ctrl_gpio_vsync_t;

typedef struct {
    ll_img_sensor_stream_id_t stream_id; /**< Stream ID associated with this GPIO */
    int8_t start_delay; /**< Start delay after strobe signal */
    int8_t end_delay;   /**< End delay after strobe signal */
} ll_img_sensor_vd56g3_ctrl_gpio_strobe_t;

typedef struct {
    ll_img_sensor_stream_id_t stream_id; /**< Stream ID associated with this GPIO */
    uint8_t duty_cycle; /**< PWM duty cycle (1-15) */
    uint32_t clk_divisor; /**< Clock divisor for PWM signal */
} ll_img_sensor_vd56g3_ctrl_gpio_pwm_t;

typedef struct {
    uint8_t index; /**< GPIO identifier */
    uint8_t value; /**< GPIO read value (low/high) */
} ll_img_sensor_vd56g3_ctrl_gpio_read_t;

/**
 * @brief Construct a VD56G3 driver instance ("virtual-table wiring").
 *
 * Zeroes @p vd56g3_ctx, stores it in @c ctx->private_data, and populates
 * every function pointer of @p ctx with the VD56G3 implementation.  After
 * this call the context is ready to be used.
 *
 * @param[in,out] ctx         Generic sensor context to populate.
 * @param[in,out] vd56g3_ctx  Driver-private storage (caller-allocated, zeroed
 *                            by this function).
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  @p ctx or @p vd56g3_ctx is NULL.
 */
img_sensor_error_t vd56g3_new(img_sensor_ctx_t *ctx, ll_img_sensor_vd56g3_ctx_t *vd56g3_ctx);

/**
 * @brief Initialise the VD56G3 sensor hardware.
 *
 * Performs the full boot sequence: XSHUTDOWN toggle, model-ID verification,
 * MCU boot, PLL / clock setup, optical-revision detection, GPIO init, and
 * MIPI CSI-2 lane configuration.  On success the context transitions to
 * @c LL_IMG_SENSOR_STATE_READY.
 *
 * @param[in,out] ctx        Sensor context (populated by @ref vd56g3_new).
 * @param[in]     hw_config  Board-level hardware configuration.
 * @param[in]     io_ctrl    Platform I/O callbacks.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  A pointer is NULL.
 * @retval IMG_SENSOR_ERROR_INVALID_STATE      Already initialised.
 * @retval IMG_SENSOR_ERROR_INVALID_DEVICE     Model ID mismatch or
 *         unsupported top-die revision.
 * @retval IMG_SENSOR_ERROR_NOT_IMPLEMENTED    Slow-boot revision requiring
 *         firmware patching.
 */
img_sensor_error_t vd56g3_init(img_sensor_ctx_t *ctx, const img_sensor_hw_config_t *hw_config,
                             const img_sensor_io_t *io_ctrl);

/**
 * @brief De-initialise the VD56G3 and power it down via XSHUTDOWN.
 *
 * @pre The sensor must be in READY state and **not** streaming.
 *
 * @param[in,out] ctx  Sensor context.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  @p ctx is NULL.
 * @retval IMG_SENSOR_ERROR_INVALID_STATE      Not initialised or still streaming.
 */
img_sensor_error_t vd56g3_deinit(img_sensor_ctx_t *ctx);

/**
 * @brief List the streams exposed by the VD56G3.
 *
 * The sensor exposes 3 streams per context: IMG, ISL and OF.
 *
 * @param[in]  ctx          Sensor context.
 * @param[out] capabilities Filled with stream descriptors.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  @p ctx or @p capabilities is NULL.
 */
img_sensor_error_t vd56g3_get_capabilities(img_sensor_ctx_t *ctx, ll_img_sensor_capabilities_t *capabilities);

/**
 * @brief Query the capabilities of a specific VD56G3 stream.
 *
 * For the IMG stream the capabilities depend on the current selection
 * (binning / sub-sampling) and frame length.  ISL capabilities are fixed.
 * OF capabilities depend on the maximum number of BRIEF descriptors.
 *
 * @pre The sensor must be in READY state.
 *
 * @param[in]  ctx                 Sensor context.
 * @param[in]  stream_id           Target stream (IMG, ISL or OF).
 * @param[out] stream_capabilities Filled with the stream's ranges.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  NULL pointer or invalid stream.
 * @retval IMG_SENSOR_ERROR_INVALID_STATE      Sensor not initialised.
 */
img_sensor_error_t vd56g3_get_stream_capabilities(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          ll_img_sensor_stream_capabilities_t *stream_capabilities);

/**
 * @brief Start streaming on the VD56G3.
 *
 * Waits for the FSM to reach SW_STBY then issues the START_STREAM command.
 *
 * @pre READY state, not already streaming.
 *
 * @param[in,out] ctx  Sensor context.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_STATE  Not ready, or already streaming.
 */
img_sensor_error_t vd56g3_start(img_sensor_ctx_t *ctx);

/**
 * @brief Stop streaming on the VD56G3.
 *
 * Issues the STOP_STREAM command and waits for the FSM to return to SW_STBY.
 *
 * @pre The sensor must be currently streaming.
 *
 * @param[in,out] ctx  Sensor context.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_STATE  Not currently streaming.
 */
img_sensor_error_t vd56g3_stop(img_sensor_ctx_t *ctx);

/**
 * @brief Configure the MIPI output for a VD56G3 stream.
 *
 * Enables / disables the stream and sets its virtual-channel and MIPI
 * data-type.
 *
 * @pre READY state, **not** streaming.
 *
 * @param[in] ctx        Sensor context.
 * @param[in] stream_id  Target stream (IMG, ISL or OF).
 * @param[in] config     Desired MIPI output settings.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  Invalid virtual-channel or stream.
 * @retval IMG_SENSOR_ERROR_INVALID_STATE      Not ready, or streaming.
 */
img_sensor_error_t vd56g3_set_stream_ctrl(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          ll_img_sensor_stream_ctrl_t config);

/**
 * @brief Read the current MIPI output configuration of a VD56G3 stream.
 *
 * @pre READY state.
 *
 * @param[in]  ctx        Sensor context.
 * @param[in]  stream_id  Target stream (IMG, ISL or OF).
 * @param[out] config     Current MIPI output settings.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_get_stream_ctrl(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          ll_img_sensor_stream_ctrl_t *config);

/**
 * @brief Get the pixel pattern of a VD56G3 stream.
 *
 * For the IMG stream the pattern depends on the optical revision, the current
 * ROI origin, and the flip mode.  ISL and OF streams always return MONO.
 *
 * @param[in]  ctx            Sensor context.
 * @param[in]  stream_id      Target stream.
 * @param[out] pixel_pattern  Current pixel pattern.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_get_pixel_pattern(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                           img_sensor_pixel_pattern_t *pixel_pattern);

/**
 * @brief Set the pixel bit-depth on the IMG stream.
 *
 * Only the IMG stream supports depth selection (8 or 10 bpp); other stream types return an error.
 *
 * @pre READY state, not streaming.
 *
 * @param[in] ctx          Sensor context.
 * @param[in] stream_id    Must be of type IMG.
 * @param[in] pixel_depth  @ref IMG_SENSOR_PIXEL_DEPTH_8 or
 *                         @ref IMG_SENSOR_PIXEL_DEPTH_10.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_UNSUPPORTED_FORMAT  Depth not supported.
 */
img_sensor_error_t vd56g3_set_pixel_depth(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                         img_sensor_pixel_depth_t pixel_depth);

/**
 * @brief Get the current pixel bit-depth.
 *
 * Non-IMG streams always report 8 bpp.
 *
 * @param[in]  ctx          Sensor context.
 * @param[in]  stream_id    Target stream.
 * @param[out] pixel_depth  Current depth.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_get_pixel_depth(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                         img_sensor_pixel_depth_t *pixel_depth);

/**
 * @brief Set the ROI, binning and sub-sampling for a VD56G3 stream.
 *
 * For the IMG stream this configures the vertical crop (Y_START / Y_END),
 * the output ROI, the readout mode (binning / sub-sampling), and mirrors
 * the ROI into the auto-exposure window.  For the OF stream the ROI must
 * fit within the current IMG vertical crop (set the IMG selection first).
 * ISL does not support selection.
 *
 * @note Binning and sub-sampling cannot be applied simultaneously.
 *
 * @pre READY state, not streaming.
 *
 * @param[in] ctx              Sensor context.
 * @param[in] stream_id        Target stream (IMG or OF).
 * @param[in] selection_config  ROI + binning / sub-sampling settings.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  Coordinates out of range,
 *         or both binning and sub-sampling enabled.
 * @retval IMG_SENSOR_ERROR_UNSUPPORTED_FORMAT  Unsupported binning /
 *         sub-sampling mode.
 */
img_sensor_error_t vd56g3_set_selection(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                       ll_img_sensor_selection_t selection_config);

/**
 * @brief Read the current ROI selection of a VD56G3 stream.
 *
 * @pre READY state.
 *
 * @param[in]  ctx              Sensor context.
 * @param[in]  stream_id        Target stream (IMG or OF).
 * @param[out] selection_config  Current ROI + binning / sub-sampling.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  ISL stream or invalid stream.
 */
img_sensor_error_t vd56g3_get_selection(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                       ll_img_sensor_selection_t *selection_config);

/**
 * @brief Set the line length (horizontal blanking + active) for the IMG stream.
 *
 * On the VD56G3 the line length is fixed at 1236 pixel-clock periods;
 * any other value is rejected.
 *
 * @pre READY state, not streaming.  IMG stream only.
 *
 * @param[in] ctx          Sensor context.
 * @param[in] stream_id    Must be of type IMG.
 * @param[in] line_length  Line length in pixel-clock units.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  Out of supported range or
 *         wrong stream type.
 */
img_sensor_error_t vd56g3_set_line_length(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                         uint32_t line_length);

/**
 * @brief Get the current line length.
 *
 * @param[in]  ctx          Sensor context.
 * @param[in]  stream_id    Target stream.
 * @param[out] line_length  Current line length in pixel-clock units.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_get_line_length(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                         uint32_t *line_length);

/**
 * @brief Set the frame length (vertical blanking + active) for the IMG stream.
 *
 * Adjusting the frame length is the primary mechanism for controlling the
 * frame rate.  The value must lie within the range returned by
 * @ref vd56g3_get_stream_capabilities.
 *
 * @pre READY state, not streaming.  IMG stream only.
 *
 * @param[in] ctx           Sensor context.
 * @param[in] stream_id     Must be of type IMG.
 * @param[in] frame_length  Frame length in line units.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  Out of range or wrong stream.
 */
img_sensor_error_t vd56g3_set_frame_length(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          uint32_t frame_length);

/**
 * @brief Get the current frame length.
 *
 * For the IMG stream the value is read from the FRAME_LENGTH context
 * register.  For ISL the fixed value 2 is returned.  For OF the frame
 * length is computed from the maximum number of BRIEF descriptors.
 *
 * @param[in]  ctx           Sensor context.
 * @param[in]  stream_id     Target stream.
 * @param[out] frame_length  Current frame length in line units.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_get_frame_length(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          uint32_t *frame_length);

/**
 * @brief Set the exposure and gain for the IMG stream.
 *
 * In MANUAL mode the values are written to the coarse-exposure, analog-gain
 * and per-channel digital-gain registers.  In AUTO mode only the exposure
 * mode register is updated; the gain / time fields are ignored.  FREEZE mode
 * is not yet implemented.
 *
 * @pre READY state.  IMG stream only.
 *
 * @param[in] ctx          Sensor context.
 * @param[in] stream_id    Must be of type IMG.
 * @param[in] expo_config  Exposure mode + gain / time in sensor-native units.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  Values out of supported range.
 * @retval IMG_SENSOR_ERROR_NOT_IMPLEMENTED    FREEZE mode requested.
 */
img_sensor_error_t vd56g3_set_exposure(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                      ll_img_sensor_expo_gain_t expo_config);

/**
 * @brief Read the current exposure and gain from the IMG stream.
 *
 * In AUTO mode the manual fields are zeroed.  In MANUAL mode the coarse
 * exposure, analog gain and digital gain are read.
 *
 * @pre READY state.  IMG stream only.
 *
 * @param[in]  ctx          Sensor context.
 * @param[in]  stream_id    Must be of type IMG.
 * @param[out] expo_config  Current exposure configuration.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_get_exposure(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                      ll_img_sensor_expo_gain_t *expo_config);

/**
 * @brief Convert a linear analog gain ratio to the VD56G3 register value.
 *
 * Formula: @c reg = 32 − 32/gain.  Valid input range: [1.0, 8.0].
 * Values outside this range are clamped and @p rounded is set.
 *
 * @param[in]  ctx      Sensor context.
 * @param[in]  gain     Analog gain as a linear ratio (1.0 – 8.0).
 * @param[out] reg_val  Resulting register value (0 – 28).
 * @param[out] rounded  true if the value was clamped or rounded.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_analog_gain_to_reg(img_sensor_ctx_t *ctx, float gain, uint32_t *reg_val,
                                            bool *rounded);

/**
 * @brief Convert a VD56G3 analog gain register value to a linear ratio.
 *
 * Formula: @c gain = 32 / (32 − reg).  Valid @p reg_val range: [0, 28].
 *
 * @param[in]  ctx      Sensor context.
 * @param[in]  reg_val  Register value (0 – 28).
 * @param[out] gain     Resulting linear gain ratio.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  @p reg_val > 28.
 */
img_sensor_error_t vd56g3_analog_gain_from_reg(img_sensor_ctx_t *ctx, uint32_t reg_val, float *gain);

/**
 * @brief Convert a linear digital gain ratio to the VD56G3 register value.
 *
 * Formula: @c reg = gain × 256 (Q8.8 fixed-point).  Valid range: [1.0, 8.0].
 * The same value is written to all four colour channels.
 *
 * @param[in]  ctx      Sensor context.
 * @param[in]  gain     Digital gain as a linear ratio (1.0 – 8.0).
 * @param[out] reg_val  Resulting Q8.8 register value (256 – 2048).
 * @param[out] rounded  true if the value was clamped or rounded.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_digital_gain_to_reg(img_sensor_ctx_t *ctx, float gain, uint32_t *reg_val,
                                             bool *rounded);

/**
 * @brief Convert a VD56G3 digital gain register value to a linear ratio.
 *
 * Formula: @c gain = reg / 256.  Valid @p reg_val range: [256, 2048].
 *
 * @param[in]  ctx      Sensor context.
 * @param[in]  reg_val  Q8.8 register value.
 * @param[out] gain     Resulting linear gain ratio.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_INVALID_PARAMETER  @p reg_val outside [256, 2048].
 */
img_sensor_error_t vd56g3_digital_gain_from_reg(img_sensor_ctx_t *ctx, uint32_t reg_val, float *gain);

/**
 * @brief Convert a duration in microseconds to a line count.
 *
 * Uses the pixel clock and current line length:
 * @c lines = time_us × pixel_clock_hz / (line_length × 1 000 000).
 *
 * @param[in]  ctx        Sensor context.
 * @param[in]  stream_id  Target stream (line length is shared).
 * @param[in]  time_us    Duration in microseconds.
 * @param[out] lines      Resulting line count.
 * @param[out] rounded    true if integer truncation occurred.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_us_to_lines(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                     uint32_t time_us, uint32_t *lines, bool *rounded);

/**
 * @brief Convert a line count to a duration in microseconds.
 *
 * Uses the pixel clock and current line length:
 * @c time_us = lines × line_length × 1 000 000 / pixel_clock_hz.
 *
 * @param[in]  ctx        Sensor context.
 * @param[in]  stream_id  Target stream (line length is shared).
 * @param[in]  lines      Line count to convert.
 * @param[out] time_us    Resulting duration in microseconds.
 * @param[out] rounded    true if integer truncation occurred.
 * @return IMG_SENSOR_ERROR_NONE on success.
 */
img_sensor_error_t vd56g3_lines_to_us(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                     uint32_t lines, uint32_t *time_us, bool *rounded);

/**
 * @brief Read a VD56G3-specific control.
 *
 * Supported controls:
 * | @p ctrl                         | @p ctrl_data type                                 |
 * |---------------------------------|----------------------------------------------------|
 * | @c LL_IMG_SENSOR_CTRL_FW_ERROR  | @ref ll_img_sensor_vd56g3_ctrl_fw_error_t *        |
 * | @c LL_IMG_SENSOR_CTRL_FLIP      | @ref ll_img_sensor_flip_mode_t *                   |
 * | @c LL_IMG_SENSOR_CTRL_OF        | @ref ll_img_sensor_vd56g3_ctrl_optical_flow_t *    |
 *
 * @param[in]     ctx        Sensor context.
 * @param[in]     ctrl       Control identifier.
 * @param[in,out] ctrl_data  Pointer to the control-specific structure.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_UNSUPPORTED_CTRL  Control not handled by this driver.
 */
img_sensor_error_t vd56g3_get_ctrl(img_sensor_ctx_t *ctx, ll_img_sensor_ctrl_t ctrl, void *ctrl_data);

/**
 * @brief Write a VD56G3-specific control.
 *
 * Supported controls:
 * | @p ctrl                     | @p ctrl_data type                                 |
 * |-----------------------------|----------------------------------------------------|
 * | @c LL_IMG_SENSOR_CTRL_FLIP  | @ref ll_img_sensor_flip_mode_t *                   |
 * | @c LL_IMG_SENSOR_CTRL_OF    | @ref ll_img_sensor_vd56g3_ctrl_optical_flow_t *    |
 *
 * @param[in] ctx        Sensor context.
 * @param[in] ctrl       Control identifier.
 * @param[in] ctrl_data  Pointer to the control-specific structure.
 * @return IMG_SENSOR_ERROR_NONE on success.
 * @retval IMG_SENSOR_ERROR_UNSUPPORTED_CTRL  Control not handled by this driver.
 */
img_sensor_error_t vd56g3_set_ctrl(img_sensor_ctx_t *ctx, ll_img_sensor_ctrl_t ctrl, void *ctrl_data);

#ifdef __cplusplus
}
#endif

#endif /* VD56G3_H */
