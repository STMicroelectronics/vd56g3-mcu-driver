/**
 ******************************************************************************
 * @file    vd56g3.c
 * @author  IMD Software Team
 * @brief   Driver of the VD56G3 global shutter image sensor,
 *          implementation.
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

#include "vd56g3.h"
#include "img_sensor_type.h"
#include "ll_img_sensor.h"
#include <stdint.h>
#include <string.h>

#ifndef MIN
#define MIN(a, b) ((a < b) ? a : b)
#endif
#ifndef MAX
#define MAX(a, b) ((a > b) ? a : b)
#endif
#ifndef CLAMP_TO_RANGE
#define CLAMP_TO_RANGE(min, value, max) MAX(min, MIN(value, max))
#endif

#define FLOAT_TO_Q58_T(value, dt) ((dt)(value * 256.0f))
#define Q58_TO_FLOAT(value)       ((float)value / 256.0f)

#define ARRAY_SIZE(a) (int)(sizeof(a) / sizeof(a[0]))

#define VD56G3_MODEL_ID          UINT16_C(0x5603)
#define VD56G3_TOP_DIE_SLOW_BOOT UINT8_C(0x020)
#define VD56G3_TOP_DIE_FAST_BOOT UINT8_C(0x031)

#define VD56G3_REG_STATUS             UINT16_C(0x000u)
#define VD56G3_REG_DEVICE_ID          (VD56G3_REG_STATUS)
#define VD56G3_REG_REVISION           (VD56G3_REG_STATUS + UINT16_C(0x2u))
#define VD56G3_REG_DEVICE_NUMBER      (VD56G3_REG_STATUS + UINT16_C(0x4u))
#define VD56G3_REG_ROM_REVISION       (VD56G3_REG_STATUS + UINT16_C(0x14u))
#define VD56G3_REG_UI_REVISION        (VD56G3_REG_STATUS + UINT16_C(0x18u))
#define VD56G3_REG_OPTICAL_REVISION   (VD56G3_REG_STATUS + UINT16_C(0x1au))
#define VD56G3_REG_ERROR_CODE         (VD56G3_REG_STATUS + UINT16_C(0x1cu))
#define VD56G3_REG_FW_PATCH_REVISION  (VD56G3_REG_STATUS + UINT16_C(0x1eu))
#define VD56G3_REG_SYSTEM_FSM         (VD56G3_REG_STATUS + UINT16_C(0x28u))
#define VD56G3_REG_GPIO_STATUS(index) (VD56G3_REG_STATUS + UINT16_C(0xb4u) + (uint16_t)(index))

#define VD56G3_GPIO_STATUS_MASK UINT8_C(0x1)

// FSM states for VD56G3_REG_SYSTEM_FSM
#define VD56G3_SYSTEM_FSM_READY_TO_BOOT UINT16_C(0x01)
#define VD56G3_SYSTEM_FSM_SW_STBY       UINT16_C(0x02)
#define VD56G3_SYSTEM_FSM_STREAMING     UINT16_C(0x03)
#define VD56G3_SYSTEM_FSM_ERROR         UINT16_C(0xFF)

#define VD56G3_REG_CMD        UINT16_C(0x200u)
#define VD56G3_REG_BOOT       (VD56G3_REG_CMD + UINT16_C(0x0u))
#define VD56G3_REG_STBY       (VD56G3_REG_CMD + UINT16_C(0x1u))
#define VD56G3_REG_STREAMING  (VD56G3_REG_CMD + UINT16_C(0x2u))
#define VD56G3_REG_VTPATCHING (VD56G3_REG_CMD + UINT16_C(0x3u))

// CMD values for VD56G3_REG_CMD
#define VD56G3_CMD_ACK          UINT8_C(0x0)
#define VD56G3_CMD_BOOT         UINT8_C(0x1)
#define VD56G3_CMD_PATCH_SETUP  UINT8_C(0x2)
#define VD56G3_CMD_START_STREAM UINT8_C(0x1)
#define VD56G3_CMD_STOP_STREAM  UINT8_C(0x1)
#define VD56G3_CMD_GPIO_UPDATE  UINT8_C(0x6)

#define VD56G3_REG_SENSOR_SETTING   UINT16_C(0x220u)
#define VD56G3_REG_EXT_CLOCK        (VD56G3_REG_SENSOR_SETTING)
#define VD56G3_REG_CLK_PLL_PREDIV   (VD56G3_REG_SENSOR_SETTING + UINT16_C(0x4u))
#define VD56G3_REG_CLK_SYS_PLL_MULT (VD56G3_REG_SENSOR_SETTING + UINT16_C(0x6u))
#define VD56G3_REG_VT_CLOCK_DIV     (VD56G3_REG_SENSOR_SETTING + UINT16_C(0x7u))

#define VD56G3_REG_STREAM_STATIC           UINT16_C(0x300u)
#define VD56G3_REG_LINE_LENGTH             (VD56G3_REG_STREAM_STATIC)
#define VD56G3_REG_ORIENTATION             (VD56G3_REG_STREAM_STATIC + UINT16_C(0x2u))
#define VD56G3_REG_FORMAT_CTRL             (VD56G3_REG_STREAM_STATIC + UINT16_C(0xAu))
#define VD56G3_REG_OIF_CTRL                (VD56G3_REG_STREAM_STATIC + UINT16_C(0x0Cu))
#define VD56G3_REG_OIF_VC_CTRL             (VD56G3_REG_STREAM_STATIC + UINT16_C(0x0Eu))
#define VD56G3_REG_OIF_IMG_CTRL            (VD56G3_REG_STREAM_STATIC + UINT16_C(0x0Fu))
#define VD56G3_REG_OIF_ISL_CTRL            (VD56G3_REG_STREAM_STATIC + UINT16_C(0x10u))
#define VD56G3_REG_OIF_OF_CTRL             (VD56G3_REG_STREAM_STATIC + UINT16_C(0x11u))
#define VD56G3_REG_OIF_CSI_BITRATE         (VD56G3_REG_STREAM_STATIC + UINT16_C(0x12u))
#define VD56G3_REG_ISL_ENABLE              (VD56G3_REG_STREAM_STATIC + UINT16_C(0x33u))
#define VD56G3_REG_OUTPUT_CTRL             (VD56G3_REG_STREAM_STATIC + UINT16_C(0x35u))
#define VD56G3_REG_HAMMING_DISTANCE_WIDTH  (VD56G3_REG_STREAM_STATIC + UINT16_C(0x3Cu))
#define VD56G3_REG_HAMMING_DISTANCE_HEIGHT (VD56G3_REG_STREAM_STATIC + UINT16_C(0x3Eu))
#define VD56G3_REG_VT_CTRL                 (VD56G3_REG_STREAM_STATIC + UINT16_C(0x9u))

#define VD56G3_SYNC_MODE_MASK   UINT8_C(0x03) // Mask for the sync mode bits in the VT_CTRL register
#define VD56G3_SYNC_MODE_SHIFT  UINT8_C(0x00) // Shift for the sync mode bits in the VT_CTRL register
#define VD56G3_SYNC_MODE_MASTER UINT8_C(0x00) // Master sync mode value in the VT_CTRL register
#define VD56G3_SYNC_MODE_GPIO   UINT8_C(0x01) // GPIO sync mode value in the VT_CTRL register

#define VD56G3_REG_STREAM_DYNAMIC UINT16_C(0x400u)
#define VD56G3_REG_AE_ROI_START_H (VD56G3_REG_STREAM_DYNAMIC + UINT16_C(0x32u))
#define VD56G3_REG_AE_ROI_START_V (VD56G3_REG_STREAM_DYNAMIC + UINT16_C(0x34u))
#define VD56G3_REG_AE_ROI_END_H   (VD56G3_REG_STREAM_DYNAMIC + UINT16_C(0x36u))
#define VD56G3_REG_AE_ROI_END_V   (VD56G3_REG_STREAM_DYNAMIC + UINT16_C(0x38u))

#define VD56G3_REG_STREAM_CTX_BASE                   UINT16_C(0x44c)
#define VD56G3_REG_STREAM_CTX_STEP                   UINT16_C(0x48)
#define VD56G3_REG_STREAM_CTX(i)                     ((uint16_t)(VD56G3_REG_STREAM_CTX_BASE + ((uint16_t)(i) * VD56G3_REG_STREAM_CTX_STEP)))
#define VD56G3_REG_STREAM_CTXi_EXP_MODE(i)           ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x00)))
#define VD56G3_REG_STREAM_CTXi_MANUAL_ANALOG_GAIN(i) ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x01)))
#define VD56G3_REG_STREAM_CTXi_MANUAL_COARSE_EXP(i)  ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x02)))
#define VD56G3_REG_STREAM_CTXi_MANUAL_DIGITAL_GAIN_CHx_(i, x) \
    ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x04) +   \
                ((uint16_t)(x) * UINT16_C(2)))) // x is the digital gain channel index (0-3)
#define VD56G3_REG_STREAM_CTXi_FRAME_LENGTH(i)                 ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x0C)))
#define VD56G3_REG_STREAM_CTXi_Y_START(i)                      ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x0E)))
#define VD56G3_REG_STREAM_CTXi_Y_END(i)                        ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x10)))
#define VD56G3_REG_STREAM_CTXi_OUT_ROI_X_START(i)              ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x12)))
#define VD56G3_REG_STREAM_CTXi_OUT_ROI_X_END(i)                ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x14)))
#define VD56G3_REG_STREAM_CTXi_OUT_ROI_Y_START(i)              ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x16)))
#define VD56G3_REG_STREAM_CTXi_OUT_ROI_Y_END(i)                ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x18)))
#define VD56G3_REG_STREAM_CTXi_GPIO_x_CTRL(i, x)               ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x1B) + (uint16_t)(x)))
#define VD56G3_REG_STREAM_CTXi_VSYNC_START_DELAY(i)            ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x23)))
#define VD56G3_REG_STREAM_CTXi_VSYNC_END_DELAY(i)              ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x24)))
#define VD56G3_REG_STREAM_CTXi_STROBE_START_DELAY(i)           ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x25)))
#define VD56G3_REG_STREAM_CTXi_STROBE_END_DELAY(i)             ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x26)))
#define VD56G3_REG_STREAM_CTXi_PWM_CTRL(i)                     ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x28)))
#define VD56G3_REG_STREAM_CTXi_READOUT_CTRL(i)                 ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x32)))
#define VD56G3_REG_STREAM_CTXi_OF_ROI_X_START(i)               ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x36)))
#define VD56G3_REG_STREAM_CTXi_OF_ROI_X_END(i)                 ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x38)))
#define VD56G3_REG_STREAM_CTXi_OF_ROI_Y_START(i)               ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x3A)))
#define VD56G3_REG_STREAM_CTXi_OF_ROI_Y_END(i)                 ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x3C)))
#define VD56G3_REG_STREAM_CTXi_OF_FAST_INIT_THRESHOLD(i)       ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x2e)))
#define VD56G3_REG_STREAM_CTXi_OF_FAST_CORNER_VAL(i)           ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x30)))
#define VD56G3_REG_STREAM_CTXi_OF_SPATIALFILTER_POINTSLIMIT(i) ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x31)))
#define VD56G3_REG_STREAM_CTXi_OF_HAMMING_THRESHOLD(i)         ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x33)))
#define VD56G3_REG_STREAM_CTXi_OF_HAMMING_DISP_THRESHOLD(i)    ((uint16_t)(VD56G3_REG_STREAM_CTX(i) + UINT16_C(0x34)))

#define VD56G3_GPIO_MAX                  UINT8_C(8)
#define VD56G3_GPIO_MODE_MASK            UINT8_C(0xf)
#define VD56G3_GPIO_MODE_OFFSET          UINT8_C(0)
#define VD56G3_GPIO_MODE_FSYNC_OUT       UINT8_C(0)
#define VD56G3_GPIO_MODE_GPIO_IN         UINT8_C(0x1)
#define VD56G3_GPIO_MODE_STROBE          UINT8_C(0x2)
#define VD56G3_GPIO_MODE_PWM_STROBE      UINT8_C(0x3)
#define VD56G3_GPIO_MODE_PWM             UINT8_C(0x4)
#define VD56G3_GPIO_MODE_GPIO_OUT        UINT8_C(0x5)
#define VD56G3_GPIO_MODE_VSYNC_OUT_MODE0 UINT8_C(0x6)
#define VD56G3_GPIO_MODE_VSYNC_OUT_MODE1 UINT8_C(0x7)
#define VD56G3_GPIO_MODE_VSYNC_OUT_MODE2 UINT8_C(0x8)
#define VD56G3_GPIO_MODE_VT_SLAVE_MODE   UINT8_C(0xa)

#define VD56G3_GPIO_VALUE_MASK   UINT8_C(0x10)
#define VD56G3_GPIO_VALUE_OFFSET UINT8_C(4)
#define VD56G3_GPIO_VALUE_HIGH   UINT8_C(1)
#define VD56G3_GPIO_VALUE_LOW    UINT8_C(0)

#define VD56G3_GPIO_POLARITY_MASK     UINT8_C(0x20)
#define VD56G3_GPIO_POLARITY_OFFSET   UINT8_C(5)
#define VD56G3_GPIO_POLARITY_NORMAL   UINT8_C(0)
#define VD56G3_GPIO_POLARITY_INVERTED UINT8_C(1)

#define VD56G3_PWM_CTRL_DUTY_CYCLE_MASK   UINT8_C(0x0f)
#define VD56G3_PWM_CTRL_DUTY_CYCLE_OFFSET UINT8_C(0)
#define VD56G3_PWM_CTRL_CLK_DIV_MASK      UINT32_C(0xffff0000)
#define VD56G3_PWM_CTRL_CLK_DIV_OFFSET    UINT8_C(16)
#define VD56G3_PWM_CTRL_CLK_DIV_MIN       UINT32_C(7)

#define VD56G3_REG_MAX_BRIEF_DESCRIPTORS       UINT16_C(0x0980)
#define VD56G3_REG_OF_MIN_FAST_THRESHOLD       UINT16_C(0x0965)
#define VD56G3_REG_OF_TARGET_BRIEF_DESCRIPTORS UINT16_C(0x0966)
#define VD56G3_REG_OF_MAX_FAST_THRESHOLD       UINT16_C(0x0968)
#define VD56G3_REG_OF_PACKET_SIZE              UINT16_C(0x0974)
#define VD56G3_REG_OF_INTERLEAVED              UINT16_C(0x095d)

#define VD56G3_MAX_WIDTH   1120
#define VD56G3_MAX_HEIGHT  1364
#define VD56G3_LINE_LENGTH 1236

#define VD56G3_OUTPUT_OF_ONLY     0
#define VD56G3_OUTPUT_IMG_ONLY    1
#define VD56G3_OUTPUT_OF_AND_IMG  2
#define VD56G3_OUTPUT_ISL_DISABLE 0
#define VD56G3_OUTPUT_ISL_ENABLE  1

#define VD56G3_REG_EXP_COARSE_INTG_MARGIN   UINT16_C(0x0946)
#define VD56G3_MIN_EXP_COARSE_INTG_MARGIN   68
#define VD56G3_MIN_MANUAL_EXP_COARSE        21
#define VD56G3_MAX_MANUAL_EXP_COARSE_OFFSET 7
#define VD56G3_VBLANK_MIN                   110
#define VD56G3_EXPOSURE_MARGIN              75
#define VD56G3_TARGET_PLL                   804000000UL
#define VD56G3_FRAME_LENGTH_ISL             2

#define VD56G3_MASK_VIRTUAL_CHANNEL                  UINT8_C(0x3)
#define VD56G3_MASK_DATATYPE                         UINT8_C(0x3f)
#define VD56G3_GET_TOP_DIE_REVISION(device_revision) ((uint8_t)((device_revision >> 8) & 0xFF))
#define VD56G3_GET_DATATYPE(reg_val)                 ((uint8_t)((reg_val) & VD56G3_MASK_DATATYPE))
#define VD56G3_GET_VIRTUAL_CHANNEL(reg_val, pos)     ((uint8_t)(((reg_val) >> (pos)) & VD56G3_MASK_VIRTUAL_CHANNEL))
#define VD56G3_UPDATE_FIELD_VIRTUAL_CHANNEL(reg_val, vc, pos)                      \
    ((uint8_t)((((uint8_t)((reg_val) & ~(VD56G3_MASK_VIRTUAL_CHANNEL << (pos)))) | \
                (((vc) & VD56G3_MASK_VIRTUAL_CHANNEL) << (pos)))))

#define VD56G3_UPDATE_FIELD_U16(reg_val, mask, value, pos)                         \
    ((uint16_t)((((uint16_t)(reg_val)) & (uint16_t)~((uint16_t)(mask) << (pos))) | \
                (uint16_t)((((uint16_t)(value)) & (uint16_t)(mask)) << (pos))))

#define VD56G3_MASK_LANE_SWAP_POLARITY_U16 UINT16_C(0x1)
#define VD56G3_MASK_LANE_MAPPING_U16       UINT16_C(0x3)

#define VD56G3_UPDATE_FIELD_LANE_CLK_SWAP_POLARITY(reg_val, swap) \
    VD56G3_UPDATE_FIELD_U16((reg_val), VD56G3_MASK_LANE_SWAP_POLARITY_U16, (swap), 3)

#define VD56G3_UPDATE_FIELD_LANE_0_SWAP_POLARITY(reg_val, swap) \
    VD56G3_UPDATE_FIELD_U16((reg_val), VD56G3_MASK_LANE_SWAP_POLARITY_U16, (swap), 6)

#define VD56G3_UPDATE_FIELD_LANE_1_SWAP_POLARITY(reg_val, swap) \
    VD56G3_UPDATE_FIELD_U16((reg_val), VD56G3_MASK_LANE_SWAP_POLARITY_U16, (swap), 9)

#define VD56G3_UPDATE_FIELD_LANE_0_MAPPING_PHY(reg_val, phy) \
    VD56G3_UPDATE_FIELD_U16((reg_val), VD56G3_MASK_LANE_MAPPING_U16, (phy), 4)

#define VD56G3_UPDATE_FIELD_LANE_1_MAPPING_PHY(reg_val, phy) \
    VD56G3_UPDATE_FIELD_U16((reg_val), VD56G3_MASK_LANE_MAPPING_U16, (phy), 7)

#define VD56G3_IS_OUT_CAPABILITY_RANGE(var, capability) (((var) < (capability).min) || ((var) > (capability).max))

#define VD56G3_EXP_MODE_AUTO   0
#define VD56G3_EXP_MODE_FREEZE 1
#define VD56G3_EXP_MODE_MANUAL 2

#define VD56G3_REG_DIGITAL_GAIN_MIN UINT16_C(0x0100) /* 1.0 or 256 in Q5.8 */
#define VD56G3_REG_DIGITAL_GAIN_MAX UINT16_C(0x07FF) /* 8.0 or 2048-1 in Q5.8 */

#define VD56G3_CTX_ACTIVE     1
#define VD56G3_STREAMS_BY_CTX 3
#if LL_IMG_MAX_STREAMS < (VD56G3_CTX_ACTIVE * VD56G3_STREAMS_BY_CTX)
#error "Please update MAX_STREAM so that it supports VD56G3_CTX_ACTIVE * VD56G3_STREAMS_BY_CTX"
#endif

// Internal functions for vd56g3 driver
static img_sensor_error_t vd56g3_system_fsm_ctrl(img_sensor_ctx_t *ctx, uint16_t reg, uint8_t cmd, bool wait_ack,
                                                 uint8_t expected_state, uint32_t timeout_ms);
static img_sensor_error_t vd56g3_system_fsm_wait_state(img_sensor_ctx_t *ctx, uint8_t state, uint32_t timeout_ms);
static img_sensor_error_t compute_pixel_pattern_22(ll_img_sensor_flip_mode_t mode, uint32_t x_start, uint32_t y_start,
                                                   img_sensor_pixel_pattern_t *pattern);
static img_sensor_error_t vd56g3_is_valid_stream(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id);

// control specific functions
static img_sensor_error_t vd56g3_ctrl_get_flip(img_sensor_ctx_t *ctx, ll_img_sensor_flip_mode_t *mode);
static img_sensor_error_t vd56g3_ctrl_set_flip(img_sensor_ctx_t *ctx, ll_img_sensor_flip_mode_t mode);
static img_sensor_error_t vd56g3_ctrl_get_fw_error(img_sensor_ctx_t *ctx,
                                                   ll_img_sensor_vd56g3_ctrl_fw_error_t *error_fw);
static img_sensor_error_t vd56g3_ctrl_get_of_config(img_sensor_ctx_t *ctx,
                                                    ll_img_sensor_vd56g3_ctrl_optical_flow_t *of_config);
static img_sensor_error_t vd56g3_ctrl_set_of_config(img_sensor_ctx_t *ctx,
                                                    ll_img_sensor_vd56g3_ctrl_optical_flow_t of_config);

static img_sensor_error_t vd56g3_ctrl_get_gpio(img_sensor_ctx_t *ctx, ll_img_sensor_ctrl_gpio_t *gpio);
static img_sensor_error_t vd56g3_ctrl_set_gpio(img_sensor_ctx_t *ctx, ll_img_sensor_ctrl_gpio_t *gpio);
static img_sensor_error_t vd56g3_ctrl_get_gpio_vsync(img_sensor_ctx_t *ctx,
                                                     ll_img_sensor_vd56g3_ctrl_gpio_vsync_t *config);
static img_sensor_error_t vd56g3_ctrl_set_gpio_vsync(img_sensor_ctx_t *ctx,
                                                     ll_img_sensor_vd56g3_ctrl_gpio_vsync_t *config);
static img_sensor_error_t vd56g3_ctrl_get_gpio_pwm(img_sensor_ctx_t *ctx, ll_img_sensor_vd56g3_ctrl_gpio_pwm_t *config);
static img_sensor_error_t vd56g3_ctrl_set_gpio_pwm(img_sensor_ctx_t *ctx, ll_img_sensor_vd56g3_ctrl_gpio_pwm_t *config);
static img_sensor_error_t vd56g3_ctrl_get_gpio_strobe(img_sensor_ctx_t *ctx,
                                                      ll_img_sensor_vd56g3_ctrl_gpio_strobe_t *config);
static img_sensor_error_t vd56g3_ctrl_set_gpio_strobe(img_sensor_ctx_t *ctx,
                                                      ll_img_sensor_vd56g3_ctrl_gpio_strobe_t *config);
static img_sensor_error_t vd56g3_ctrl_get_gpio_read(img_sensor_ctx_t *ctx, ll_img_sensor_vd56g3_ctrl_gpio_read_t *data);
static img_sensor_error_t vd56g3_ctrl_get_sync_mode(img_sensor_ctx_t *ctx, ll_img_sensor_sync_mode_t *mode);
static img_sensor_error_t vd56g3_ctrl_set_sync_mode(img_sensor_ctx_t *ctx, ll_img_sensor_sync_mode_t mode);

// direct control
static img_sensor_error_t vd56g3_load_optical_revision(img_sensor_ctx_t *ctx);
static img_sensor_error_t vd56g3_setup_clock(img_sensor_ctx_t *ctx);
static img_sensor_error_t vd56g3_setup_gpio(img_sensor_ctx_t *ctx);
static img_sensor_error_t vd56g3_setup_mipi(img_sensor_ctx_t *ctx);

img_sensor_error_t vd56g3_new(img_sensor_ctx_t *ctx, ll_img_sensor_vd56g3_ctx_t *vd56g3_ctx) {
    if (!ctx || !vd56g3_ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    memset(vd56g3_ctx, 0, sizeof(*vd56g3_ctx));
    ctx->private_data = vd56g3_ctx;
    ctx->init = vd56g3_init;
    ctx->deinit = vd56g3_deinit;
    ctx->get_capabilities = vd56g3_get_capabilities;
    ctx->get_stream_capabilities = vd56g3_get_stream_capabilities;
    ctx->start = vd56g3_start;
    ctx->stop = vd56g3_stop;
    ctx->set_stream_ctrl = vd56g3_set_stream_ctrl;
    ctx->get_stream_ctrl = vd56g3_get_stream_ctrl;
    ctx->get_pixel_pattern = vd56g3_get_pixel_pattern;
    ctx->set_pixel_depth = vd56g3_set_pixel_depth;
    ctx->get_pixel_depth = vd56g3_get_pixel_depth;
    ctx->set_selection = vd56g3_set_selection;
    ctx->get_selection = vd56g3_get_selection;
    ctx->set_line_length = vd56g3_set_line_length;
    ctx->get_line_length = vd56g3_get_line_length;
    ctx->set_frame_length = vd56g3_set_frame_length;
    ctx->get_frame_length = vd56g3_get_frame_length;
    ctx->set_exposure = vd56g3_set_exposure;
    ctx->get_exposure = vd56g3_get_exposure;
    ctx->conv.analog_gain_to_reg = vd56g3_analog_gain_to_reg;
    ctx->conv.analog_gain_from_reg = vd56g3_analog_gain_from_reg;
    ctx->conv.digital_gain_to_reg = vd56g3_digital_gain_to_reg;
    ctx->conv.digital_gain_from_reg = vd56g3_digital_gain_from_reg;
    ctx->conv.us_to_lines = vd56g3_us_to_lines;
    ctx->conv.lines_to_us = vd56g3_lines_to_us;
    ctx->get_ctrl = vd56g3_get_ctrl;
    ctx->set_ctrl = vd56g3_set_ctrl;
    ctx->state = LL_IMG_SENSOR_STATE_NONE; // initial state
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_init(img_sensor_ctx_t *ctx, const img_sensor_hw_config_t *hw_config,
                               const img_sensor_io_t *io_ctrl) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint16_t model_id;
    uint8_t top_die_revision = 0;
    uint16_t device_revision;

    if (!ctx || !hw_config || !io_ctrl) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    // Check if the camera is already initialized
    if (ctx->state != LL_IMG_SENSOR_STATE_NONE) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already initialized
    }
    // Store hw_config and io_ctrl
    ctx->hw_config = *hw_config;
    ctx->io = *io_ctrl;
    // Reset the VD6G camera hardware
    ret = ctx->io.control_pin(ctx, IMG_SENSOR_PIN_ID_XSHUT, IMG_SENSOR_PIN_STATE_LOW);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.delay(ctx, 10);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.control_pin(ctx, IMG_SENSOR_PIN_ID_XSHUT, IMG_SENSOR_PIN_STATE_HIGH);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.delay(ctx, 10);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // wait fsm read to boot
    ret = vd56g3_system_fsm_wait_state(ctx, VD56G3_SYSTEM_FSM_READY_TO_BOOT, 100);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // verify model ID
    ret = ctx->io.read(ctx, VD56G3_REG_DEVICE_ID, (uint8_t *)&model_id, sizeof(model_id));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (model_id != VD56G3_MODEL_ID) {
        return IMG_SENSOR_ERROR_INVALID_DEVICE;
    }
    // verify revision and determine top die revision
    ret = ctx->io.read(ctx, VD56G3_REG_REVISION, (uint8_t *)&device_revision, sizeof(device_revision));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    top_die_revision = VD56G3_GET_TOP_DIE_REVISION(device_revision);
    if (top_die_revision == VD56G3_TOP_DIE_SLOW_BOOT) { // need patch and vtpatch
        return IMG_SENSOR_ERROR_NOT_IMPLEMENTED;
    }
    if (top_die_revision != VD56G3_TOP_DIE_FAST_BOOT) {
        return IMG_SENSOR_ERROR_INVALID_DEVICE;
    }
    // boot mcu
    ret = vd56g3_system_fsm_ctrl(ctx, VD56G3_REG_BOOT, VD56G3_CMD_BOOT, true, VD56G3_SYSTEM_FSM_SW_STBY, 500);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // config clock
    ret = vd56g3_setup_clock(ctx);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // load optical_revision
    ret = vd56g3_load_optical_revision(ctx);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // init gpio
    ret = vd56g3_setup_gpio(ctx);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // setup mipi
    ret = vd56g3_setup_mipi(ctx);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    ctx->state |= LL_IMG_SENSOR_STATE_READY; // Set state to ready after successful initialization
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_deinit(img_sensor_ctx_t *ctx) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Cannot deinitialize if not initialized
    }
    // Check if the camera is in a state that allows deinitialization
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Cannot deinitialize while streaming
    }
    ret = ctx->io.control_pin(ctx, IMG_SENSOR_PIN_ID_XSHUT, IMG_SENSOR_PIN_STATE_LOW);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ctx->state = LL_IMG_SENSOR_STATE_NONE; // Reset state to none after deinitialization
    return ret;
}

img_sensor_error_t vd56g3_get_capabilities(img_sensor_ctx_t *ctx, ll_img_sensor_capabilities_t *capabilities) {
    if (!ctx || !capabilities) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    capabilities->total_streams = VD56G3_CTX_ACTIVE * VD56G3_STREAMS_BY_CTX; // 1 ctx with 3 types (IMG, ISL, OF)
    for (uint8_t ctx_id = 0; ctx_id < VD56G3_CTX_ACTIVE; ctx_id++) {         // currently we only support one ctx
        capabilities->stream[ctx_id * VD56G3_STREAMS_BY_CTX].id = ctx_id;
        capabilities->stream[ctx_id * VD56G3_STREAMS_BY_CTX].type = LL_IMG_SENSOR_STREAM_TYPE_IMG;
        capabilities->stream[ctx_id * VD56G3_STREAMS_BY_CTX + 1].id = ctx_id;
        capabilities->stream[ctx_id * VD56G3_STREAMS_BY_CTX + 1].type = LL_IMG_SENSOR_STREAM_TYPE_ISL;
        capabilities->stream[ctx_id * VD56G3_STREAMS_BY_CTX + 2].id = ctx_id;
        capabilities->stream[ctx_id * VD56G3_STREAMS_BY_CTX + 2].type = LL_IMG_SENSOR_STREAM_TYPE_OF;
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_stream_capabilities(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                                  ll_img_sensor_stream_capabilities_t *stream_capabilities) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_selection_t selection;
    uint32_t frame_length;
    uint32_t binning_subsampling_factor = 0;
    uint32_t active_height = 0;

    if (!ctx || !stream_capabilities) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (ctx->get_selection == NULL || ctx->get_line_length == NULL || ctx->get_frame_length == NULL) {
        return IMG_SENSOR_ERROR_NOT_IMPLEMENTED; // Capabilities retrieval requires selection, line length, and frame
                                                 // length controls to be implemented
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get capabilities
    }

    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    switch (stream_id.type) {
    case LL_IMG_SENSOR_STREAM_TYPE_IMG:
        // get current selection
        ret = ctx->get_selection(ctx, stream_id, &selection);
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        // get current frame length
        ret = ctx->get_frame_length(ctx, stream_id, &frame_length);
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }

        stream_capabilities->frame_height.min = (uint32_t)1;
        stream_capabilities->frame_height.max = (uint32_t)VD56G3_MAX_HEIGHT;
        stream_capabilities->frame_width.min = (uint32_t)1;
        stream_capabilities->frame_width.max = (uint32_t)VD56G3_MAX_WIDTH;

        stream_capabilities->line_length.min = (uint32_t)VD56G3_LINE_LENGTH;
        stream_capabilities->line_length.max = (uint32_t)VD56G3_LINE_LENGTH;

        binning_subsampling_factor =
            (uint32_t)BINNING_TO_COEFF(selection.binning) * (uint32_t)SUBSAMPLING_TO_COEFF(selection.subsampling);

        active_height = (selection.y_end - selection.y_start + 1U) / binning_subsampling_factor;
        stream_capabilities->frame_length.min = active_height + VD56G3_VBLANK_MIN;
        stream_capabilities->frame_length.max = (uint32_t)UINT16_MAX;

        // exposure_time.min = 21 lines (VD56G3_EXPOSURE_MIN / VD56G3_MIN_MANUAL_EXP_COARSE in both drivers)
        stream_capabilities->exposure_time.min = (uint32_t)VD56G3_MIN_MANUAL_EXP_COARSE;
        // exposure_time.max = frame_length - EXPOSURE_MARGIN  (same formula as old driver and Linux driver)
        stream_capabilities->exposure_time.max = (frame_length > VD56G3_EXPOSURE_MARGIN)
                                                     ? (frame_length - VD56G3_EXPOSURE_MARGIN)
                                                     : (uint32_t)VD56G3_MIN_MANUAL_EXP_COARSE;
        stream_capabilities->gain_analog.min = 0;
        stream_capabilities->gain_analog.max = 0x1c;
        stream_capabilities->gain_digital.min = VD56G3_REG_DIGITAL_GAIN_MIN;
        stream_capabilities->gain_digital.max = VD56G3_REG_DIGITAL_GAIN_MAX;

        stream_capabilities->supported_binning =
            IMG_SENSOR_BINNING_OFF | IMG_SENSOR_BINNING_2x2 | IMG_SENSOR_BINNING_4x4;
        stream_capabilities->supported_subsampling =
            IMG_SENSOR_SUBSAMPLING_OFF | IMG_SENSOR_SUBSAMPLING_2x2 | IMG_SENSOR_SUBSAMPLING_4x4;
        stream_capabilities->supported_pixel_depth = IMG_SENSOR_PIXEL_DEPTH_8 | IMG_SENSOR_PIXEL_DEPTH_10;
        break;

    case LL_IMG_SENSOR_STREAM_TYPE_ISL:
        stream_capabilities->frame_height.min = (uint32_t)0;
        stream_capabilities->frame_height.max = (uint32_t)0;
        stream_capabilities->frame_width.min = (uint32_t)0;
        stream_capabilities->frame_width.max = (uint32_t)0;

        stream_capabilities->line_length.min = (uint32_t)VD56G3_LINE_LENGTH;
        stream_capabilities->line_length.max = (uint32_t)VD56G3_LINE_LENGTH;

        stream_capabilities->frame_length.min = (uint32_t)VD56G3_FRAME_LENGTH_ISL;
        stream_capabilities->frame_length.max = (uint32_t)VD56G3_FRAME_LENGTH_ISL;

        // no expo/gain
        stream_capabilities->exposure_time.min = 0;
        stream_capabilities->exposure_time.max = 0;
        stream_capabilities->gain_analog.min = 0;
        stream_capabilities->gain_analog.max = 0;
        stream_capabilities->gain_digital.min = 0;
        stream_capabilities->gain_digital.max = 0;

        stream_capabilities->supported_binning = IMG_SENSOR_BINNING_OFF;
        stream_capabilities->supported_subsampling = IMG_SENSOR_SUBSAMPLING_OFF;
        stream_capabilities->supported_pixel_depth = IMG_SENSOR_PIXEL_DEPTH_8;
        break;

    case LL_IMG_SENSOR_STREAM_TYPE_OF:
        stream_capabilities->frame_height.min = (uint32_t)1;
        stream_capabilities->frame_height.max = (uint32_t)VD56G3_MAX_HEIGHT;
        stream_capabilities->frame_width.min = (uint32_t)1;
        stream_capabilities->frame_width.max = (uint32_t)VD56G3_MAX_WIDTH;

        stream_capabilities->line_length.min = (uint32_t)VD56G3_LINE_LENGTH;
        stream_capabilities->line_length.max = (uint32_t)VD56G3_LINE_LENGTH;
        stream_capabilities->frame_length.min = 0;
        stream_capabilities->frame_length.max = 2048 * sizeof(img_sensor_vd56g3_of_descriptor_t) / VD56G3_LINE_LENGTH;

        stream_capabilities->exposure_time.min = 0;
        stream_capabilities->exposure_time.max = 0;
        stream_capabilities->gain_analog.min = 0;
        stream_capabilities->gain_analog.max = 0;
        stream_capabilities->gain_digital.min = 0;
        stream_capabilities->gain_digital.max = 0;

        stream_capabilities->supported_binning = IMG_SENSOR_BINNING_OFF;
        stream_capabilities->supported_subsampling = IMG_SENSOR_SUBSAMPLING_OFF;
        stream_capabilities->supported_pixel_depth = IMG_SENSOR_PIXEL_DEPTH_8;
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid stream type
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_start(img_sensor_ctx_t *ctx) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to start streaming
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }
    ret = vd56g3_system_fsm_wait_state(ctx, VD56G3_SYSTEM_FSM_SW_STBY, 1000);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret =
        vd56g3_system_fsm_ctrl(ctx, VD56G3_REG_STBY, VD56G3_CMD_START_STREAM, true, VD56G3_SYSTEM_FSM_STREAMING, 1000);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ctx->state |= LL_IMG_SENSOR_STATE_STREAM; // Set state to streaming after successful start
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_stop(img_sensor_ctx_t *ctx) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_STREAM)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Not streaming
    }
    ret = vd56g3_system_fsm_ctrl(ctx, VD56G3_REG_STREAMING, VD56G3_CMD_STOP_STREAM, true, VD56G3_SYSTEM_FSM_SW_STBY,
                                 1000);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ctx->state &= (uint8_t)~LL_IMG_SENSOR_STATE_STREAM; // Clear state to not streaming after successful stop
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_set_stream_ctrl(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          ll_img_sensor_stream_ctrl_t config) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint8_t oif_vc_ctrl_reg = 0;
    uint8_t oif_x_ctrl_reg = config.data_type;
    uint8_t isl_enable_reg;
    uint8_t output_reg = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set stream control
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }
    if ((config.virtual_channel > VD56G3_MASK_VIRTUAL_CHANNEL)) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid virtual channel
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    // For virtual channel, we need to set the corresponding bit for the stream ID
    ret = ctx->io.read(ctx, VD56G3_REG_OIF_VC_CTRL, &oif_vc_ctrl_reg, sizeof(oif_vc_ctrl_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // for output control, we need to set the corresponding bit for the stream type
    ret = ctx->io.read(ctx, VD56G3_REG_OUTPUT_CTRL, &output_reg, sizeof(output_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    switch (stream_id.type) {
    case LL_IMG_SENSOR_STREAM_TYPE_IMG:
        // enable or disable img stream in output control register based on config.enable while keeping the of stream
        // state unchanged as img and of stream can be enabled at the same time
        if (config.enable) { // enable img stream
            switch (output_reg) {
            case VD56G3_OUTPUT_OF_ONLY:                // current state of only
                output_reg = VD56G3_OUTPUT_OF_AND_IMG; // enable of and img
                break;
            case VD56G3_OUTPUT_IMG_ONLY:   // current state only img
            case VD56G3_OUTPUT_OF_AND_IMG: // current state of + img
                // no need to change output_reg as img is already enabled
                break;
            default:
                return IMG_SENSOR_ERROR_INVALID_STATE; // Invalid state, should not happen
            }
        } else { // disable img stream
            switch (output_reg) {
            case VD56G3_OUTPUT_OF_ONLY: // current state of
                // no need to change output_reg as of is already disabled
                break;
            case VD56G3_OUTPUT_IMG_ONLY: // current state only img
                return IMG_SENSOR_ERROR_INVALID_STATE;
                break;
            case VD56G3_OUTPUT_OF_AND_IMG:          // current state of + img
                output_reg = VD56G3_OUTPUT_OF_ONLY; // disable img, keep of enabled
                break;
            default:
                return IMG_SENSOR_ERROR_INVALID_STATE; // Invalid state, should not happen
            }
        }
        // update virtual channel for img stream (bits 1:0)
        oif_vc_ctrl_reg = VD56G3_UPDATE_FIELD_VIRTUAL_CHANNEL(oif_vc_ctrl_reg, config.virtual_channel, 0);
        // write reg
        ret = ctx->io.write(ctx, VD56G3_REG_OUTPUT_CTRL, &output_reg, sizeof(output_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_OIF_IMG_CTRL, &oif_x_ctrl_reg, sizeof(oif_x_ctrl_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        break;
    case LL_IMG_SENSOR_STREAM_TYPE_ISL:
        if (config.enable) {
            isl_enable_reg = VD56G3_OUTPUT_ISL_ENABLE; // enable isl stream
        } else {
            isl_enable_reg = VD56G3_OUTPUT_ISL_DISABLE; // disable isl stream
        }
        // update virtual channel for isl stream (bits 3:2)
        oif_vc_ctrl_reg = VD56G3_UPDATE_FIELD_VIRTUAL_CHANNEL(oif_vc_ctrl_reg, config.virtual_channel, 2);
        // write reg
        ret = ctx->io.write(ctx, VD56G3_REG_ISL_ENABLE, &isl_enable_reg, sizeof(isl_enable_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_OIF_ISL_CTRL, &oif_x_ctrl_reg, sizeof(oif_x_ctrl_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        break;
    case LL_IMG_SENSOR_STREAM_TYPE_OF:
        if (config.enable) { // enable of stream
            switch (output_reg) {
            case VD56G3_OUTPUT_OF_ONLY: // current state of
                // no need to change output_reg to enable of stream
                break;
            case VD56G3_OUTPUT_IMG_ONLY:               // current state only img
                output_reg = VD56G3_OUTPUT_OF_AND_IMG; // enable img and of stream
                break;
            case VD56G3_OUTPUT_OF_AND_IMG: // current state of + img
                // no need to change output_reg as of is already enabled
                break;
            default:
                return IMG_SENSOR_ERROR_INVALID_STATE; // Invalid state, should not happen
            }

        } else { // disable of stream
            switch (output_reg) {
            case VD56G3_OUTPUT_OF_ONLY:                // current state of
                return IMG_SENSOR_ERROR_INVALID_STATE; // cannot disable of stream as it's the only stream enabled
                break;
            case VD56G3_OUTPUT_IMG_ONLY: // current state only img
                // no need to change output_reg as of stream is already disabled
                break;
            case VD56G3_OUTPUT_OF_AND_IMG:           // current state of + img
                output_reg = VD56G3_OUTPUT_IMG_ONLY; // disable of stream, keep img stream enabled
                break;
            default:
                return IMG_SENSOR_ERROR_INVALID_STATE; // Invalid state, should not happen
            }
        }
        // update virtual channel for of stream (bits 5:4)
        oif_vc_ctrl_reg = VD56G3_UPDATE_FIELD_VIRTUAL_CHANNEL(oif_vc_ctrl_reg, config.virtual_channel, 4);
        // write reg
        ret = ctx->io.write(ctx, VD56G3_REG_OUTPUT_CTRL, &output_reg, sizeof(output_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_OIF_OF_CTRL, &oif_x_ctrl_reg, sizeof(oif_x_ctrl_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid stream type
    }
    ret = ctx->io.write(ctx, VD56G3_REG_OIF_VC_CTRL, &oif_vc_ctrl_reg, sizeof(oif_vc_ctrl_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_stream_ctrl(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          ll_img_sensor_stream_ctrl_t *config) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint8_t oif_vc_ctrl_reg = 0;
    uint8_t oif_x_ctrl_reg = 0;
    uint8_t isl_enable_reg;
    uint8_t output_reg = 0;

    if (!ctx || !config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get stream control
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    ret = ctx->io.read(ctx, VD56G3_REG_OIF_VC_CTRL, &oif_vc_ctrl_reg, sizeof(oif_vc_ctrl_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    switch (stream_id.type) {
    case LL_IMG_SENSOR_STREAM_TYPE_IMG:
        ret = ctx->io.read(ctx, VD56G3_REG_OUTPUT_CTRL, &output_reg, sizeof(output_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        config->enable = (output_reg == VD56G3_OUTPUT_IMG_ONLY || output_reg == VD56G3_OUTPUT_OF_AND_IMG)
                             ? true
                             : false; // img stream is enabled if output_reg is 1 or 2
        ret = ctx->io.read(ctx, VD56G3_REG_OIF_IMG_CTRL, &oif_x_ctrl_reg, sizeof(oif_x_ctrl_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        config->data_type = VD56G3_GET_DATATYPE(oif_x_ctrl_reg);
        // virtual channel for IMG is in bits [1:0]
        config->virtual_channel = VD56G3_GET_VIRTUAL_CHANNEL(oif_vc_ctrl_reg, 0);
        break;
    case LL_IMG_SENSOR_STREAM_TYPE_ISL:
        ret = ctx->io.read(ctx, VD56G3_REG_ISL_ENABLE, &isl_enable_reg, sizeof(isl_enable_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        config->enable = isl_enable_reg ? true : false;
        ret = ctx->io.read(ctx, VD56G3_REG_OIF_ISL_CTRL, &oif_x_ctrl_reg, sizeof(oif_x_ctrl_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        config->data_type = VD56G3_GET_DATATYPE(oif_x_ctrl_reg);
        // virtual channel for ISL is in bits [3:2]
        config->virtual_channel = VD56G3_GET_VIRTUAL_CHANNEL(oif_vc_ctrl_reg, 2);
        break;
    case LL_IMG_SENSOR_STREAM_TYPE_OF:
        ret = ctx->io.read(ctx, VD56G3_REG_OUTPUT_CTRL, &output_reg, sizeof(output_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        config->enable = (output_reg == VD56G3_OUTPUT_OF_ONLY || output_reg == VD56G3_OUTPUT_OF_AND_IMG)
                             ? true
                             : false; // of stream is enabled if output_reg is 0 or 2
        ret = ctx->io.read(ctx, VD56G3_REG_OIF_OF_CTRL, &oif_x_ctrl_reg, sizeof(oif_x_ctrl_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        config->data_type = VD56G3_GET_DATATYPE(oif_x_ctrl_reg);
        // virtual channel for OF is in bits [5:4]
        config->virtual_channel = VD56G3_GET_VIRTUAL_CHANNEL(oif_vc_ctrl_reg, 4);
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid stream type
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_pixel_pattern(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                            img_sensor_pixel_pattern_t *pixel_pattern) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_vd56g3_ctx_t *vd56g3_ctx;
    ll_img_sensor_selection_t selection;
    ll_img_sensor_flip_mode_t flip_mode;

    if (!ctx || !pixel_pattern) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!ctx->private_data) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // private_data must be set to get pixel pattern
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get pixel pattern
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    vd56g3_ctx = (ll_img_sensor_vd56g3_ctx_t *)ctx->private_data;

    switch (stream_id.type) {
    case LL_IMG_SENSOR_STREAM_TYPE_ISL:
    case LL_IMG_SENSOR_STREAM_TYPE_OF:
        *pixel_pattern = IMG_SENSOR_PIXEL_PATTERN_MONO; // ISL and OF stream are always mono
        return IMG_SENSOR_ERROR_NONE;
    case LL_IMG_SENSOR_STREAM_TYPE_IMG:
        ret = ctx->get_selection(ctx, stream_id, &selection);
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->get_ctrl(ctx, LL_IMG_SENSOR_CTRL_FLIP, &flip_mode);
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        switch (vd56g3_ctx->optical_rev) {
        case VD56G3_OPTICAL_REV_MONO:
            *pixel_pattern = IMG_SENSOR_PIXEL_PATTERN_MONO;
            break;
        case VD56G3_OPTICAL_REV_RGB:
            *pixel_pattern = IMG_SENSOR_PIXEL_PATTERN_GRBG;
            ret = compute_pixel_pattern_22(flip_mode, selection.x_start, selection.y_start, pixel_pattern);
            if (ret != IMG_SENSOR_ERROR_NONE) {
                return ret;
            }
            break;
        case VD56G3_OPTICAL_REV_RGBNIR:
            *pixel_pattern = IMG_SENSOR_PIXEL_PATTERN_RGBNIR;
            break;
        default:
            return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Unknown optical revision
        }
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid stream type
    }

    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_set_pixel_depth(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          img_sensor_pixel_depth_t pixel_depth) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_stream_capabilities_t stream_capabilities;
    uint16_t format_ctrl_reg = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set pixel depth
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (stream_id.type != LL_IMG_SENSOR_STREAM_TYPE_IMG) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // skip pixel depth on other stream type than img
    }

    ret = vd56g3_get_stream_capabilities(ctx, stream_id, &stream_capabilities);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (!(stream_capabilities.supported_pixel_depth & pixel_depth)) {
        return IMG_SENSOR_ERROR_UNSUPPORTED_FORMAT; // Pixel depth not supported by the sensor
    }

    switch (pixel_depth) {
    case IMG_SENSOR_PIXEL_DEPTH_8:
        format_ctrl_reg = 8;
        break;
    case IMG_SENSOR_PIXEL_DEPTH_10:
        format_ctrl_reg = 10;
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid pixel depth
    }

    // write reg
    ret = ctx->io.write(ctx, VD56G3_REG_FORMAT_CTRL, (uint8_t *)&format_ctrl_reg, sizeof(format_ctrl_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_pixel_depth(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          img_sensor_pixel_depth_t *pixel_depth) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint16_t format_ctrl_reg = 0;

    if (!ctx || !pixel_depth) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get pixel depth
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (stream_id.type != LL_IMG_SENSOR_STREAM_TYPE_IMG) {
        *pixel_depth = IMG_SENSOR_PIXEL_DEPTH_8; // default pixel depth for non-img stream type
        return IMG_SENSOR_ERROR_NONE;
    }

    ret = ctx->io.read(ctx, VD56G3_REG_FORMAT_CTRL, (uint8_t *)&format_ctrl_reg, sizeof(format_ctrl_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    switch (format_ctrl_reg) { // pixel depth is in the lower 6 bits
    case 8:
        *pixel_depth = IMG_SENSOR_PIXEL_DEPTH_8;
        break;
    case 10:
        *pixel_depth = IMG_SENSOR_PIXEL_DEPTH_10;
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid pixel depth in register
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_set_selection(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                        ll_img_sensor_selection_t selection_config) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_stream_capabilities_t stream_capabilities;
    uint16_t y_start_reg = 0;
    uint16_t y_end_reg = 0;
    uint16_t roi_x_start_reg = 0;
    uint16_t roi_y_start_reg = 0;
    uint16_t roi_x_end_reg = 0;
    uint16_t roi_y_end_reg = 0;
    uint8_t readout_ctrl_reg = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set selection
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = vd56g3_get_stream_capabilities(ctx, stream_id, &stream_capabilities);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (!(stream_capabilities.supported_binning & selection_config.binning)) {
        return IMG_SENSOR_ERROR_UNSUPPORTED_FORMAT; // Binning mode not supported by the sensor
    }
    if (!(stream_capabilities.supported_subsampling & selection_config.subsampling)) {
        return IMG_SENSOR_ERROR_UNSUPPORTED_FORMAT; // Subsampling mode not supported by the sensor
    }
    if (selection_config.binning != IMG_SENSOR_BINNING_OFF &&
        selection_config.subsampling != IMG_SENSOR_SUBSAMPLING_OFF) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Cannot apply both binning and subsampling at the same time
    }
    if (selection_config.x_start >= selection_config.x_end || selection_config.y_start >= selection_config.y_end) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid ROI coordinates
    }
    if (VD56G3_IS_OUT_CAPABILITY_RANGE(selection_config.x_end - selection_config.x_start,
                                       stream_capabilities.frame_width) ||
        VD56G3_IS_OUT_CAPABILITY_RANGE(selection_config.y_end - selection_config.y_start,
                                       stream_capabilities.frame_height)) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // ROI coordinates out of sensor capability range
    }

    // load current vertical cropping (y_start and y_end)
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_Y_START(stream_id.id), (uint8_t *)&y_start_reg, sizeof(y_start_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_Y_END(stream_id.id), (uint8_t *)&y_end_reg, sizeof(y_end_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    switch (stream_id.type) {
    case LL_IMG_SENSOR_STREAM_TYPE_ISL:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Cannot set selection on ISL stream
    case LL_IMG_SENSOR_STREAM_TYPE_OF:
        // configure reg values based on selection
        // current implementation expect img selection set before OF selection
        if (selection_config.y_start < y_start_reg || selection_config.y_end > y_end_reg) {
            return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Cannot set selection outside of the current vertical crop
                                                       // defined by y_start and y_end
        }
        roi_x_start_reg = (uint16_t)selection_config.x_start;
        roi_y_start_reg = (uint16_t)selection_config.y_start -
                          y_start_reg; // setup y_start to 0 and manage vertical cropping through y_start and y_end
        roi_x_end_reg = (uint16_t)selection_config.x_end;
        roi_y_end_reg = (uint16_t)selection_config.y_end - y_start_reg; // setup y_end relative to y_start

        // write the selection configuration to the sensor registers
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_ROI_X_START(stream_id.id), (uint8_t *)&roi_x_start_reg,
                            sizeof(roi_x_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_ROI_Y_START(stream_id.id), (uint8_t *)&roi_y_start_reg,
                            sizeof(roi_y_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_ROI_X_END(stream_id.id), (uint8_t *)&roi_x_end_reg,
                            sizeof(roi_x_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_ROI_Y_END(stream_id.id), (uint8_t *)&roi_y_end_reg,
                            sizeof(roi_y_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        break;
    case LL_IMG_SENSOR_STREAM_TYPE_IMG:
        // configure reg values based on selection
        y_start_reg = (uint16_t)selection_config.y_start;
        y_end_reg = (uint16_t)selection_config.y_end;
        roi_x_start_reg = (uint16_t)selection_config.x_start;
        roi_y_start_reg = 0;
        roi_x_end_reg = (uint16_t)selection_config.x_end;
        roi_y_end_reg = (uint16_t)(selection_config.y_end - selection_config.y_start);

        if (selection_config.binning == IMG_SENSOR_BINNING_OFF &&
            selection_config.subsampling == IMG_SENSOR_SUBSAMPLING_OFF) {
            readout_ctrl_reg = 0u;
        } else if (selection_config.binning == IMG_SENSOR_BINNING_2x2) {
            readout_ctrl_reg = 1u;
        } else if (selection_config.binning == IMG_SENSOR_BINNING_4x4) {
            readout_ctrl_reg = 2u;
        } else if (selection_config.subsampling == IMG_SENSOR_SUBSAMPLING_2x2) {
            readout_ctrl_reg = 3u;
        } else if (selection_config.subsampling == IMG_SENSOR_SUBSAMPLING_4x4) {
            readout_ctrl_reg = 4u;
        } else {
            return IMG_SENSOR_ERROR_UNSUPPORTED_FORMAT;
        }
        // write the selection configuration to the sensor registers
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_Y_START(stream_id.id), (uint8_t *)&y_start_reg,
                            sizeof(y_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_Y_END(stream_id.id), (uint8_t *)&y_end_reg, sizeof(y_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_READOUT_CTRL(stream_id.id), &readout_ctrl_reg,
                            sizeof(readout_ctrl_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OUT_ROI_X_START(stream_id.id), (uint8_t *)&roi_x_start_reg,
                            sizeof(roi_x_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OUT_ROI_Y_START(stream_id.id), (uint8_t *)&roi_y_start_reg,
                            sizeof(roi_y_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OUT_ROI_X_END(stream_id.id), (uint8_t *)&roi_x_end_reg,
                            sizeof(roi_x_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OUT_ROI_Y_END(stream_id.id), (uint8_t *)&roi_y_end_reg,
                            sizeof(roi_y_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        // Set AE (Auto Exposure) ROI to match the output ROI.
        ret = ctx->io.write(ctx, VD56G3_REG_AE_ROI_START_H, (uint8_t *)&roi_x_start_reg, sizeof(roi_x_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_AE_ROI_END_H, (uint8_t *)&roi_x_end_reg, sizeof(roi_x_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_AE_ROI_START_V, (uint8_t *)&roi_y_start_reg, sizeof(roi_y_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_AE_ROI_END_V, (uint8_t *)&roi_y_end_reg, sizeof(roi_y_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid stream type
    }

    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_selection(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                        ll_img_sensor_selection_t *selection_config) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint16_t y_start_reg = 0;
    uint16_t y_end_reg = 0;
    uint16_t roi_x_start_reg = 0;
    uint16_t roi_y_start_reg = 0;
    uint16_t roi_x_end_reg = 0;
    uint16_t roi_y_end_reg = 0;
    uint8_t readout_ctrl_reg = 0;

    if (!ctx || !selection_config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get selection
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    // read the selection configuration from the sensor registers and store it in local variables
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_Y_START(stream_id.id), (uint8_t *)&y_start_reg, sizeof(y_start_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_Y_END(stream_id.id), (uint8_t *)&y_end_reg, sizeof(y_end_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    switch (stream_id.type) {
    case LL_IMG_SENSOR_STREAM_TYPE_ISL:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Cannot get selection on ISL stream
    case LL_IMG_SENSOR_STREAM_TYPE_OF:
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_ROI_X_START(stream_id.id), (uint8_t *)&roi_x_start_reg,
                           sizeof(roi_x_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_ROI_Y_START(stream_id.id), (uint8_t *)&roi_y_start_reg,
                           sizeof(roi_y_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_ROI_X_END(stream_id.id), (uint8_t *)&roi_x_end_reg,
                           sizeof(roi_x_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_ROI_Y_END(stream_id.id), (uint8_t *)&roi_y_end_reg,
                           sizeof(roi_y_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        selection_config->binning = IMG_SENSOR_BINNING_OFF;
        selection_config->subsampling = IMG_SENSOR_SUBSAMPLING_OFF;

        break;
    case LL_IMG_SENSOR_STREAM_TYPE_IMG:
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_READOUT_CTRL(stream_id.id), &readout_ctrl_reg,
                           sizeof(readout_ctrl_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OUT_ROI_X_START(stream_id.id), (uint8_t *)&roi_x_start_reg,
                           sizeof(roi_x_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OUT_ROI_Y_START(stream_id.id), (uint8_t *)&roi_y_start_reg,
                           sizeof(roi_y_start_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OUT_ROI_X_END(stream_id.id), (uint8_t *)&roi_x_end_reg,
                           sizeof(roi_x_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OUT_ROI_Y_END(stream_id.id), (uint8_t *)&roi_y_end_reg,
                           sizeof(roi_y_end_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }

        switch (readout_ctrl_reg) {
        case 0u:
            selection_config->binning = IMG_SENSOR_BINNING_OFF;
            selection_config->subsampling = IMG_SENSOR_SUBSAMPLING_OFF;
            break;
        case 1u:
            selection_config->binning = IMG_SENSOR_BINNING_2x2;
            selection_config->subsampling = IMG_SENSOR_SUBSAMPLING_OFF;
            break;
        case 2u:
            selection_config->binning = IMG_SENSOR_BINNING_4x4;
            selection_config->subsampling = IMG_SENSOR_SUBSAMPLING_OFF;
            break;
        case 3u:
            selection_config->binning = IMG_SENSOR_BINNING_OFF;
            selection_config->subsampling = IMG_SENSOR_SUBSAMPLING_2x2;
            break;
        case 4u:
            selection_config->binning = IMG_SENSOR_BINNING_OFF;
            selection_config->subsampling = IMG_SENSOR_SUBSAMPLING_4x4;
            break;
        default:
            return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid readout control value in register
        }
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid stream type
    }
    // Store the selection configuration retrieved from the sensor registers into the output parameter
    selection_config->x_start = roi_x_start_reg;
    selection_config->y_start = y_start_reg + roi_y_start_reg; // manage vertical cropping through y_start and y_end
    selection_config->x_end = roi_x_end_reg;
    selection_config->y_end = y_start_reg + roi_y_end_reg; // manage vertical cropping through y_start and y_end

    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_set_line_length(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          uint32_t line_length) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_stream_capabilities_t stream_capabilities;
    uint16_t line_length_reg = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set line length
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (stream_id.type != LL_IMG_SENSOR_STREAM_TYPE_IMG) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // skip line length on other stream type than img
    }
    ret = vd56g3_get_stream_capabilities(ctx, stream_id, &stream_capabilities);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (VD56G3_IS_OUT_CAPABILITY_RANGE(line_length, stream_capabilities.line_length)) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Line length out of supported range
    }

    line_length_reg = (uint16_t)line_length;
    ret = ctx->io.write(ctx, VD56G3_REG_LINE_LENGTH, (uint8_t *)&line_length_reg, sizeof(line_length_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_line_length(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                          uint32_t *line_length) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint16_t line_length_reg = 0;

    if (!ctx || !line_length) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get line length
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    ret = ctx->io.read(ctx, VD56G3_REG_LINE_LENGTH, (uint8_t *)&line_length_reg, sizeof(line_length_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    *line_length = line_length_reg;
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_set_frame_length(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                           uint32_t frame_length) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_stream_capabilities_t stream_capabilities;
    uint16_t frame_length_reg = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set frame length
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (stream_id.type != LL_IMG_SENSOR_STREAM_TYPE_IMG) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // skip frame length on other stream type than img
    }
    ret = vd56g3_get_stream_capabilities(ctx, stream_id, &stream_capabilities);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (VD56G3_IS_OUT_CAPABILITY_RANGE(frame_length, stream_capabilities.frame_length)) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Frame length out of supported range
    }
    frame_length_reg = (uint16_t)frame_length;
    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_FRAME_LENGTH(stream_id.id), (uint8_t *)&frame_length_reg,
                        sizeof(frame_length_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_frame_length(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                           uint32_t *frame_length) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint16_t of_max_brief_desc_reg = 0;
    uint32_t line_length = 0;
    uint16_t frame_length_reg = 0;
    uint32_t of_data_bytes = 0;

    if (!ctx || !frame_length) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get frame length
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    switch (stream_id.type) {
    case LL_IMG_SENSOR_STREAM_TYPE_ISL:
        *frame_length = VD56G3_FRAME_LENGTH_ISL; // ISL stream has a fixed frame length of 2 lines (1 line of data + 1
                                                 // line of metadata)
        break;
    case LL_IMG_SENSOR_STREAM_TYPE_OF:
        ret = ctx->io.read(ctx, VD56G3_REG_MAX_BRIEF_DESCRIPTORS, (uint8_t *)&of_max_brief_desc_reg,
                           sizeof(of_max_brief_desc_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->get_line_length(ctx, stream_id, &line_length);
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        // frame length for OF stream is depending on the number of brief descriptors request
        of_data_bytes = (uint32_t)of_max_brief_desc_reg * (uint32_t)sizeof(img_sensor_vd56g3_of_descriptor_t);
        *frame_length = (of_data_bytes + (uint32_t)line_length - 1u) / (uint32_t)line_length;
        break;
    case LL_IMG_SENSOR_STREAM_TYPE_IMG:
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_FRAME_LENGTH(stream_id.id), (uint8_t *)&frame_length_reg,
                           sizeof(frame_length_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        *frame_length = frame_length_reg;
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Unsupported stream type
    }

    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_set_exposure(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                       ll_img_sensor_expo_gain_t expo_config) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_stream_capabilities_t stream_capabilities;
    uint8_t exp_mode_reg = 0;
    uint16_t coarse_expo_reg = 0;
    uint8_t gain_analog_reg = 0;
    uint16_t gain_digital_reg = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set exposure
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (stream_id.type != LL_IMG_SENSOR_STREAM_TYPE_IMG) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // skip exposure configuration on other stream type than img
    }

    ret = vd56g3_get_stream_capabilities(ctx, stream_id, &stream_capabilities);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    switch (expo_config.mode) {
    case IMG_SENSOR_EXPOSURE_MODE_AUTO:
        exp_mode_reg = VD56G3_EXP_MODE_AUTO; // Assuming 0 represents auto mode in the register
        break;
    case IMG_SENSOR_EXPOSURE_MODE_MANUAL:
        if (VD56G3_IS_OUT_CAPABILITY_RANGE(expo_config.config.manual.exposure_time,
                                           stream_capabilities.exposure_time) ||
            VD56G3_IS_OUT_CAPABILITY_RANGE(expo_config.config.manual.gain_analog, stream_capabilities.gain_analog) ||
            VD56G3_IS_OUT_CAPABILITY_RANGE(expo_config.config.manual.gain_digital, stream_capabilities.gain_digital)) {
            return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Exposure time or gain out of supported range
        }
        exp_mode_reg = VD56G3_EXP_MODE_MANUAL;
        coarse_expo_reg = (uint16_t)expo_config.config.manual.exposure_time;
        gain_analog_reg = (uint8_t)expo_config.config.manual.gain_analog;
        gain_digital_reg = (uint16_t)expo_config.config.manual.gain_digital;
        break;
    case IMG_SENSOR_EXPOSURE_MODE_FREEZE:
        // exp_mode_reg = VD56G3_EXP_MODE_FREEZE;
        return IMG_SENSOR_ERROR_NOT_IMPLEMENTED;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Unsupported exposure mode
    }
    // write to register
    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_EXP_MODE(stream_id.id), &exp_mode_reg, sizeof(exp_mode_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (expo_config.mode == IMG_SENSOR_EXPOSURE_MODE_MANUAL) {
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_MANUAL_COARSE_EXP(stream_id.id), (uint8_t *)&coarse_expo_reg,
                            sizeof(coarse_expo_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_MANUAL_ANALOG_GAIN(stream_id.id), &gain_analog_reg,
                            sizeof(gain_analog_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        for (uint8_t ch = 0; ch < 4; ch++) {
            ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_MANUAL_DIGITAL_GAIN_CHx_(stream_id.id, ch),
                                ((uint8_t *)&gain_digital_reg), sizeof(gain_digital_reg));
            if (ret != IMG_SENSOR_ERROR_NONE) {
                return ret;
            }
        }
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_exposure(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id,
                                       ll_img_sensor_expo_gain_t *expo_config) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint8_t exp_mode_reg = 0;
    uint16_t coarse_expo_reg = 0;
    uint8_t gain_analog_reg = 0;
    uint16_t gain_digital_reg = 0;

    if (!ctx || !expo_config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get exposure
    }
    ret = vd56g3_is_valid_stream(ctx, stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (stream_id.type != LL_IMG_SENSOR_STREAM_TYPE_IMG) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // skip exposure configuration on other stream type than img
    }

    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_EXP_MODE(stream_id.id), &exp_mode_reg, sizeof(exp_mode_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    switch (exp_mode_reg) {
    case VD56G3_EXP_MODE_AUTO:
        expo_config->mode = IMG_SENSOR_EXPOSURE_MODE_AUTO;
        expo_config->config.manual.exposure_time = 0;
        expo_config->config.manual.gain_analog = 0;
        expo_config->config.manual.gain_digital = 0;

        break;
    case VD56G3_EXP_MODE_FREEZE:
        expo_config->mode = IMG_SENSOR_EXPOSURE_MODE_FREEZE;
        break;
    case VD56G3_EXP_MODE_MANUAL:
        expo_config->mode = IMG_SENSOR_EXPOSURE_MODE_MANUAL;
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_MANUAL_COARSE_EXP(stream_id.id), (uint8_t *)&coarse_expo_reg,
                           sizeof(coarse_expo_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_MANUAL_ANALOG_GAIN(stream_id.id), &gain_analog_reg,
                           sizeof(gain_analog_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_MANUAL_DIGITAL_GAIN_CHx_(stream_id.id, 0),
                           (uint8_t *)&gain_digital_reg, sizeof(gain_digital_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        expo_config->config.manual.exposure_time = coarse_expo_reg;
        expo_config->config.manual.gain_analog = gain_analog_reg;
        expo_config->config.manual.gain_digital = gain_digital_reg;

        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid exposure mode in register
    }

    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_analog_gain_to_reg(img_sensor_ctx_t *ctx, float gain, uint32_t *reg_val, bool *rounded) {
    if (!ctx || !reg_val || !rounded) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    *rounded = false;
    if (gain < 1.0f) {
        gain = 1.0f;
        *rounded = true;
    } else if (gain > 8.0f) {
        gain = 8.0f;
        *rounded = true;
    }
    *reg_val = (uint32_t)(32.0f - (32.0f / gain));
    float real_gain = 32.0f / (32.0f - (float)(*reg_val));
    if (real_gain != gain) {
        *rounded = true;
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_analog_gain_from_reg(img_sensor_ctx_t *ctx, uint32_t reg_val, float *gain) {
    if (!ctx || !gain) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (reg_val > 28) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Register value out of valid range
    }
    *gain = 32.0f / (32.0f - (float)reg_val);
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_digital_gain_to_reg(img_sensor_ctx_t *ctx, float gain, uint32_t *reg_val, bool *rounded) {
    float const gain_max = Q58_TO_FLOAT(VD56G3_REG_DIGITAL_GAIN_MAX);
    float const gain_min = Q58_TO_FLOAT(VD56G3_REG_DIGITAL_GAIN_MIN);
    float real_gain = 0.f;

    if (!ctx || !reg_val || !rounded) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }

    *rounded = false;

    gain = CLAMP_TO_RANGE(gain_min, gain, gain_max);
    *reg_val = FLOAT_TO_Q58_T(gain, uint32_t);

    real_gain = Q58_TO_FLOAT(*reg_val);
    if (real_gain != gain) {
        *rounded = true;
    }

    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_digital_gain_from_reg(img_sensor_ctx_t *ctx, uint32_t reg_val, float *gain) {
    if (!ctx || !gain) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }

    if (reg_val < VD56G3_REG_DIGITAL_GAIN_MIN || reg_val > VD56G3_REG_DIGITAL_GAIN_MAX) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Register value out of valid range
    }

    *gain = Q58_TO_FLOAT(reg_val);
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_us_to_lines(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id, uint32_t time_us,
                                      uint32_t *lines, bool *rounded) {

    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_vd56g3_ctx_t *vd56g3_ctx;
    uint64_t real_time_us;
    uint32_t line_length;
    uint64_t tmp_lines;

    if (!ctx || !lines || !rounded) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    *rounded = false;
    vd56g3_ctx = (ll_img_sensor_vd56g3_ctx_t *)ctx->private_data;
    if (!ctx->get_line_length) {
        return IMG_SENSOR_ERROR_NOT_IMPLEMENTED;
    }
    if (vd56g3_ctx->pixel_clock_hz == 0) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Avoid division by zero
    }

    ret = ctx->get_line_length(ctx, stream_id, &line_length);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // lines = time_us * pixel_clock_hz / (line_length * 1_000_000)
    tmp_lines = ((uint64_t)time_us * (uint64_t)vd56g3_ctx->pixel_clock_hz) / ((uint64_t)line_length * 1000000ULL);
    if (tmp_lines > (uint64_t)UINT32_MAX) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    *lines = (uint32_t)tmp_lines;

    real_time_us = ((uint64_t)(*lines) * (uint64_t)line_length * 1000000ULL) / (uint64_t)vd56g3_ctx->pixel_clock_hz;
    if (real_time_us != (uint64_t)time_us) {
        *rounded = true;
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_lines_to_us(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id, uint32_t lines,
                                      uint32_t *time_us, bool *rounded) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_vd56g3_ctx_t *vd56g3_ctx;
    uint64_t real_lines;
    uint32_t line_length;
    uint64_t tmp_time_us;

    if (!ctx || !time_us || !rounded) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    *rounded = false;
    vd56g3_ctx = (ll_img_sensor_vd56g3_ctx_t *)ctx->private_data;
    if (!ctx->get_line_length) {
        return IMG_SENSOR_ERROR_NOT_IMPLEMENTED;
    }
    if (vd56g3_ctx->pixel_clock_hz == 0) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Avoid division by zero
    }

    ret = ctx->get_line_length(ctx, stream_id, &line_length);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // time_us = lines * line_length * 1_000_000 / pixel_clock_hz
    tmp_time_us = ((uint64_t)lines * (uint64_t)line_length * 1000000ULL) / (uint64_t)vd56g3_ctx->pixel_clock_hz;
    if (tmp_time_us > (uint64_t)UINT32_MAX) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    *time_us = (uint32_t)tmp_time_us;

    real_lines = ((uint64_t)(*time_us) * (uint64_t)vd56g3_ctx->pixel_clock_hz) / ((uint64_t)line_length * 1000000ULL);
    if (real_lines != (uint64_t)lines) {
        *rounded = true;
    }
    return IMG_SENSOR_ERROR_NONE;
}

img_sensor_error_t vd56g3_get_ctrl(img_sensor_ctx_t *ctx, ll_img_sensor_ctrl_t ctrl, void *ctrl_data) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;

    if (!ctx || !ctrl_data) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    switch (ctrl) {
    case LL_IMG_SENSOR_CTRL_FW_ERROR:
        ret = vd56g3_ctrl_get_fw_error(ctx, (ll_img_sensor_vd56g3_ctrl_fw_error_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_FLIP:
        ret = vd56g3_ctrl_get_flip(ctx, (ll_img_sensor_flip_mode_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_OF:
        ret = vd56g3_ctrl_get_of_config(ctx, (ll_img_sensor_vd56g3_ctrl_optical_flow_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO:
        ret = vd56g3_ctrl_get_gpio(ctx, (ll_img_sensor_ctrl_gpio_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO_VSYNC:
        ret = vd56g3_ctrl_get_gpio_vsync(ctx, (ll_img_sensor_vd56g3_ctrl_gpio_vsync_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO_PWM:
        ret = vd56g3_ctrl_get_gpio_pwm(ctx, (ll_img_sensor_vd56g3_ctrl_gpio_pwm_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO_STROBE:
        ret = vd56g3_ctrl_get_gpio_strobe(ctx, (ll_img_sensor_vd56g3_ctrl_gpio_strobe_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO_READ:
        ret = vd56g3_ctrl_get_gpio_read(ctx, (ll_img_sensor_vd56g3_ctrl_gpio_read_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_SYNC_MODE:
        ret = vd56g3_ctrl_get_sync_mode(ctx, (ll_img_sensor_sync_mode_t *)ctrl_data);
        break;
    default:
        ret = IMG_SENSOR_ERROR_UNSUPPORTED_CTRL; // Unsupported control
        break;
    }
    return ret;
}

img_sensor_error_t vd56g3_set_ctrl(img_sensor_ctx_t *ctx, ll_img_sensor_ctrl_t ctrl, void *ctrl_data) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;

    if (!ctx || !ctrl_data) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    switch (ctrl) {
    case LL_IMG_SENSOR_CTRL_FLIP:
        ret = vd56g3_ctrl_set_flip(ctx, *(ll_img_sensor_flip_mode_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_OF:
        ret = vd56g3_ctrl_set_of_config(ctx, *(ll_img_sensor_vd56g3_ctrl_optical_flow_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO:
        ret = vd56g3_ctrl_set_gpio(ctx, (ll_img_sensor_ctrl_gpio_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO_VSYNC:
        ret = vd56g3_ctrl_set_gpio_vsync(ctx, (ll_img_sensor_vd56g3_ctrl_gpio_vsync_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO_PWM:
        ret = vd56g3_ctrl_set_gpio_pwm(ctx, (ll_img_sensor_vd56g3_ctrl_gpio_pwm_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_GPIO_STROBE:
        ret = vd56g3_ctrl_set_gpio_strobe(ctx, (ll_img_sensor_vd56g3_ctrl_gpio_strobe_t *)ctrl_data);
        break;
    case LL_IMG_SENSOR_CTRL_SYNC_MODE:
        ret = vd56g3_ctrl_set_sync_mode(ctx, *(ll_img_sensor_sync_mode_t *)ctrl_data);
        break;
    default:
        ret = IMG_SENSOR_ERROR_UNSUPPORTED_CTRL; // Unsupported control
        break;
    }
    return ret;
}

static img_sensor_error_t vd56g3_ctrl_get_fw_error(img_sensor_ctx_t *ctx,
                                                   ll_img_sensor_vd56g3_ctrl_fw_error_t *error_fw) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;

    if (!ctx || !error_fw) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_ERROR_CODE, (uint8_t *)error_fw, sizeof(ll_img_sensor_vd56g3_ctrl_fw_error_t));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    return ret;
}

static img_sensor_error_t vd56g3_ctrl_get_of_config(img_sensor_ctx_t *ctx,
                                                    ll_img_sensor_vd56g3_ctrl_optical_flow_t *of_config) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;

    if (!ctx || !of_config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    ret = vd56g3_is_valid_stream(ctx, of_config->stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (of_config->stream_id.type != LL_IMG_SENSOR_STREAM_TYPE_OF) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // skip OF configuration on other stream type than OF
    }

    ret = ctx->io.read(ctx, VD56G3_REG_OF_INTERLEAVED, (uint8_t *)&of_config->interleaved_mode,
                       sizeof(of_config->interleaved_mode));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_OF_PACKET_SIZE, (uint8_t *)&of_config->packet_size,
                       sizeof(of_config->packet_size));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_FAST_CORNER_VAL(of_config->stream_id.id),
                       &of_config->fast_corner_val, sizeof(of_config->fast_corner_val));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_FAST_INIT_THRESHOLD(of_config->stream_id.id),
                       (uint8_t *)&of_config->fast_init_thr, sizeof(of_config->fast_init_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret =
        ctx->io.read(ctx, VD56G3_REG_OF_MIN_FAST_THRESHOLD, &of_config->fast_min_thr, sizeof(of_config->fast_min_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_OF_MAX_FAST_THRESHOLD, (uint8_t *)&of_config->fast_max_thr,
                       sizeof(of_config->fast_max_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_SPATIALFILTER_POINTSLIMIT(of_config->stream_id.id),
                       &of_config->spatial_filter_pts_limit, sizeof(of_config->spatial_filter_pts_limit));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_OF_TARGET_BRIEF_DESCRIPTORS, (uint8_t *)&of_config->brief_target_desc,
                       sizeof(of_config->brief_target_desc));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_MAX_BRIEF_DESCRIPTORS, (uint8_t *)&of_config->brief_max_desc,
                       sizeof(of_config->brief_max_desc));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_HAMMING_DISTANCE_WIDTH, (uint8_t *)&of_config->hamming_win_width,
                       sizeof(of_config->hamming_win_width));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_HAMMING_DISTANCE_HEIGHT, (uint8_t *)&of_config->hamming_win_height,
                       sizeof(of_config->hamming_win_height));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_HAMMING_THRESHOLD(of_config->stream_id.id),
                       &of_config->hamming_match_thr, sizeof(of_config->hamming_match_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_OF_HAMMING_DISP_THRESHOLD(of_config->stream_id.id),
                       (uint8_t *)&of_config->hamming_disp_thr, sizeof(of_config->hamming_disp_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    return ret;
}

static img_sensor_error_t vd56g3_ctrl_set_of_config(img_sensor_ctx_t *ctx,
                                                    ll_img_sensor_vd56g3_ctrl_optical_flow_t of_config) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set frame length
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }

    ret = vd56g3_is_valid_stream(ctx, of_config.stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (of_config.stream_id.type != LL_IMG_SENSOR_STREAM_TYPE_OF) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // skip OF configuration on other stream type than OF
    }

    ret = ctx->io.write(ctx, VD56G3_REG_OF_INTERLEAVED, (uint8_t *)&of_config.interleaved_mode,
                        sizeof(of_config.interleaved_mode));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret =
        ctx->io.write(ctx, VD56G3_REG_OF_PACKET_SIZE, (uint8_t *)&of_config.packet_size, sizeof(of_config.packet_size));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_FAST_CORNER_VAL(of_config.stream_id.id),
                        &of_config.fast_corner_val, sizeof(of_config.fast_corner_val));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_FAST_INIT_THRESHOLD(of_config.stream_id.id),
                        (uint8_t *)&of_config.fast_init_thr, sizeof(of_config.fast_init_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_OF_MIN_FAST_THRESHOLD, &of_config.fast_min_thr, sizeof(of_config.fast_min_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_OF_MAX_FAST_THRESHOLD, (uint8_t *)&of_config.fast_max_thr,
                        sizeof(of_config.fast_max_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_SPATIALFILTER_POINTSLIMIT(of_config.stream_id.id),
                        &of_config.spatial_filter_pts_limit, sizeof(of_config.spatial_filter_pts_limit));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_OF_TARGET_BRIEF_DESCRIPTORS, (uint8_t *)&of_config.brief_target_desc,
                        sizeof(of_config.brief_target_desc));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_MAX_BRIEF_DESCRIPTORS, (uint8_t *)&of_config.brief_max_desc,
                        sizeof(of_config.brief_max_desc));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_HAMMING_DISTANCE_WIDTH, (uint8_t *)&of_config.hamming_win_width,
                        sizeof(of_config.hamming_win_width));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_HAMMING_DISTANCE_HEIGHT, (uint8_t *)&of_config.hamming_win_height,
                        sizeof(of_config.hamming_win_height));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_HAMMING_THRESHOLD(of_config.stream_id.id),
                        &of_config.hamming_match_thr, sizeof(of_config.hamming_match_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_OF_HAMMING_DISP_THRESHOLD(of_config.stream_id.id),
                        (uint8_t *)&of_config.hamming_disp_thr, sizeof(of_config.hamming_disp_thr));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    return ret;
}

// Internal helper functions for FSM state management
static img_sensor_error_t vd56g3_system_fsm_ctrl(img_sensor_ctx_t *ctx, uint16_t reg, uint8_t cmd, bool wait_ack,
                                                 uint8_t expected_state, uint32_t timeout_ms) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint8_t current_state;
    uint32_t elapsed_time = 0;
    const uint32_t poll_interval_ms = 10; // Poll every 10 ms
    bool ack_recv = false;

    ret = ctx->io.write(ctx, reg, &cmd, sizeof(cmd));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret; // write error
    }
    // poll for ack if needed
    if (wait_ack) {
        while (elapsed_time < timeout_ms) {
            ret = ctx->io.read(ctx, reg, &current_state, sizeof(current_state));
            if (ret != IMG_SENSOR_ERROR_NONE) {
                return ret; // read error
            }
            if (current_state == VD56G3_CMD_ACK) {
                ack_recv = true;
                break; // Desired state reached
            }
            ret = ctx->io.delay(ctx, poll_interval_ms);
            if (ret != IMG_SENSOR_ERROR_NONE) {
                return ret; // Delay error
            }
            elapsed_time += poll_interval_ms;
        }
        if (!ack_recv) {
            return IMG_SENSOR_ERROR_TIMEOUT; // Timeout occurred
        }
    }
    if ((timeout_ms - elapsed_time) < poll_interval_ms && ack_recv) {
        // Ack received but elapsed time is less than poll interval
        // Adjust timeout_ms to ensure FSM has enough time to transition to expected state
        timeout_ms += poll_interval_ms;
    }

    // After receiving ack, wait for the FSM to reach the expected state
    ret = vd56g3_system_fsm_wait_state(ctx, expected_state, timeout_ms - elapsed_time);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret; // FSM did not reach expected state in time
    }
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_system_fsm_wait_state(img_sensor_ctx_t *ctx, uint8_t state, uint32_t timeout_ms) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint8_t current_state;
    uint32_t elapsed_time = 0;
    const uint32_t poll_interval_ms = 10; // Poll every 10 ms

    while (elapsed_time < timeout_ms) {
        ret = ctx->io.read(ctx, VD56G3_REG_SYSTEM_FSM, &current_state, sizeof(current_state));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret; // Read error
        }
        if (current_state == state) {
            return IMG_SENSOR_ERROR_NONE; // Desired state reached
        }
        if (current_state == VD56G3_SYSTEM_FSM_ERROR) { // Assuming 0xff indicates an error state in the FSM
            return IMG_SENSOR_ERROR_HARDWARE;           // Sensor is in error state
        }
        ret = ctx->io.delay(ctx, poll_interval_ms);
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret; // Delay error
        }
        elapsed_time += poll_interval_ms;
    }
    return IMG_SENSOR_ERROR_TIMEOUT; // Timeout occurred
}

static img_sensor_error_t vd56g3_ctrl_get_flip(img_sensor_ctx_t *ctx, ll_img_sensor_flip_mode_t *mode) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint8_t flip_reg;

    if (!ctx || !mode) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    // Get the flip mode from the camera hardware
    ret = ctx->io.read(ctx, VD56G3_REG_ORIENTATION, &flip_reg, sizeof(flip_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    switch (flip_reg) {
    case 0: // No flip
        *mode = LL_IMG_SENSOR_FLIP_OFF;
        break;
    case 1: // flip
        *mode = LL_IMG_SENSOR_FLIP_X;
        break;
    case 2:
        *mode = LL_IMG_SENSOR_FLIP_Y;
        break;
    case 3:
        *mode = LL_IMG_SENSOR_FLIP_XY;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE; // Unsupported flip mode
    }
    return ret;
}

static img_sensor_error_t vd56g3_ctrl_set_flip(img_sensor_ctx_t *ctx, ll_img_sensor_flip_mode_t mode) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint8_t flip_reg;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set flip
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }

    switch (mode) {
    case LL_IMG_SENSOR_FLIP_OFF:
        flip_reg = 0; // No flip
        break;
    case LL_IMG_SENSOR_FLIP_X:
        flip_reg = 1; // flip
        break;
    case LL_IMG_SENSOR_FLIP_Y:
        flip_reg = 2;
        break;
    case LL_IMG_SENSOR_FLIP_XY:
        flip_reg = 3;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE; // Unsupported flip mode
    }
    // Write the flip mode to the camera hardware
    ret = ctx->io.write(ctx, VD56G3_REG_ORIENTATION, &flip_reg, sizeof(flip_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    return ret;
}

static img_sensor_error_t vd56g3_ctrl_get_gpio(img_sensor_ctx_t *ctx, ll_img_sensor_ctrl_gpio_t *gpio) {
    img_sensor_error_t ret;
    uint8_t gpio_reg;
    if (!ctx || !gpio) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to get GPIO
    }
    ret = vd56g3_is_valid_stream(ctx, gpio->stream);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (gpio->stream.type != LL_IMG_SENSOR_STREAM_TYPE_IMG) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // skip exposure configuration on other stream type than img
    }
    if (gpio->index >= VD56G3_GPIO_MAX) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER; // Invalid GPIO index
    }

    // Read the GPIO state from the camera hardware
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_GPIO_x_CTRL(gpio->stream.id, gpio->index), &gpio_reg,
                       sizeof(gpio_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    switch ((gpio_reg & VD56G3_GPIO_MODE_MASK) >> VD56G3_GPIO_MODE_OFFSET) {
    case VD56G3_GPIO_MODE_FSYNC_OUT:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_FSYNC_OUT;
        break;
    case VD56G3_GPIO_MODE_GPIO_IN:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_INPUT;
        break;
    case VD56G3_GPIO_MODE_STROBE:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_STROBE;
        break;
    case VD56G3_GPIO_MODE_PWM_STROBE:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_PWM_STROBE;
        break;
    case VD56G3_GPIO_MODE_PWM:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_PWM;
        break;
    case VD56G3_GPIO_MODE_GPIO_OUT:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_OUTPUT;
        break;
    case VD56G3_GPIO_MODE_VSYNC_OUT_MODE0:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_VSYNC_OUT_MODE0;
        break;
    case VD56G3_GPIO_MODE_VSYNC_OUT_MODE1:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_VSYNC_OUT_MODE1;
        break;
    case VD56G3_GPIO_MODE_VSYNC_OUT_MODE2:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_VSYNC_OUT_MODE2;
        break;
    case VD56G3_GPIO_MODE_VT_SLAVE_MODE:
        gpio->mode = LL_IMG_SENSOR_GPIO_MODE_VT_SLAVE_MODE;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE; // Unsupported GPIO mode
    }
    switch ((gpio_reg & VD56G3_GPIO_VALUE_MASK) >> VD56G3_GPIO_VALUE_OFFSET) {
    case VD56G3_GPIO_VALUE_LOW:
        gpio->value = LL_IMG_SENSOR_GPIO_VALUE_LOW;
        break;
    case VD56G3_GPIO_VALUE_HIGH:
        gpio->value = LL_IMG_SENSOR_GPIO_VALUE_HIGH;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE; // Unsupported GPIO value
    }
    switch ((gpio_reg & VD56G3_GPIO_POLARITY_MASK) >> VD56G3_GPIO_POLARITY_OFFSET) {
    case VD56G3_GPIO_POLARITY_NORMAL:
        gpio->polarity = LL_IMG_SENSOR_GPIO_POLARITY_NORMAL;
        break;
    case VD56G3_GPIO_POLARITY_INVERTED:
        gpio->polarity = LL_IMG_SENSOR_GPIO_POLARITY_INVERTED;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE; // Unsupported GPIO polarity
    }

    // GPIO is always enabled for this sensor
    gpio->enable = true;

    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_ctrl_set_gpio(img_sensor_ctx_t *ctx, ll_img_sensor_ctrl_gpio_t *gpio) {
    img_sensor_error_t ret;
    uint8_t gpio_reg;
    uint8_t mode;
    uint8_t value;
    uint8_t polarity;

    if (!ctx || !gpio) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    ret = vd56g3_is_valid_stream(ctx, gpio->stream);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (gpio->stream.type != LL_IMG_SENSOR_STREAM_TYPE_IMG || gpio->index >= VD56G3_GPIO_MAX) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }

    // sensor cant disable GPIO, must be enabled, return error if not enabled
    if (!gpio->enable) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }

    switch (gpio->mode) {
    case LL_IMG_SENSOR_GPIO_MODE_FSYNC_OUT:
        mode = VD56G3_GPIO_MODE_FSYNC_OUT;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_INPUT:
        mode = VD56G3_GPIO_MODE_GPIO_IN;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_STROBE:
        mode = VD56G3_GPIO_MODE_STROBE;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_PWM_STROBE:
        mode = VD56G3_GPIO_MODE_PWM_STROBE;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_PWM:
        mode = VD56G3_GPIO_MODE_PWM;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_OUTPUT:
        mode = VD56G3_GPIO_MODE_GPIO_OUT;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_VSYNC_OUT_MODE0:
        mode = VD56G3_GPIO_MODE_VSYNC_OUT_MODE0;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_VSYNC_OUT_MODE1:
        mode = VD56G3_GPIO_MODE_VSYNC_OUT_MODE1;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_VSYNC_OUT_MODE2:
        mode = VD56G3_GPIO_MODE_VSYNC_OUT_MODE2;
        break;
    case LL_IMG_SENSOR_GPIO_MODE_VT_SLAVE_MODE:
        if (gpio->index != 0) {
            return IMG_SENSOR_ERROR_INVALID_PARAMETER;
        }
        mode = VD56G3_GPIO_MODE_VT_SLAVE_MODE;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE;
    }
    switch (gpio->value) {
    case LL_IMG_SENSOR_GPIO_VALUE_LOW:
        value = VD56G3_GPIO_VALUE_LOW;
        break;
    case LL_IMG_SENSOR_GPIO_VALUE_HIGH:
        value = VD56G3_GPIO_VALUE_HIGH;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE;
    }
    switch (gpio->polarity) {
    case LL_IMG_SENSOR_GPIO_POLARITY_NORMAL:
        polarity = VD56G3_GPIO_POLARITY_NORMAL;
        break;
    case LL_IMG_SENSOR_GPIO_POLARITY_INVERTED:
        polarity = VD56G3_GPIO_POLARITY_INVERTED;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE;
    }

    gpio_reg = (uint8_t)((mode << VD56G3_GPIO_MODE_OFFSET) | (value << VD56G3_GPIO_VALUE_OFFSET) |
                         (polarity << VD56G3_GPIO_POLARITY_OFFSET));
    return ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_GPIO_x_CTRL(gpio->stream.id, gpio->index), &gpio_reg,
                         sizeof(gpio_reg));
}

static img_sensor_error_t vd56g3_ctrl_get_gpio_vsync(img_sensor_ctx_t *ctx,
                                                     ll_img_sensor_vd56g3_ctrl_gpio_vsync_t *config) {
    img_sensor_error_t ret;
    int8_t vsync_reg;

    if (!ctx || !config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }
    ret = vd56g3_is_valid_stream(ctx, config->stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_VSYNC_START_DELAY(config->stream_id.id), (uint8_t *)&vsync_reg,
                       sizeof(vsync_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    config->start_delay = vsync_reg;
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_VSYNC_END_DELAY(config->stream_id.id), (uint8_t *)&vsync_reg,
                       sizeof(vsync_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    config->end_delay = vsync_reg;

    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_ctrl_set_gpio_vsync(img_sensor_ctx_t *ctx,
                                                     ll_img_sensor_vd56g3_ctrl_gpio_vsync_t *config) {
    img_sensor_error_t ret;
    uint8_t vsync_reg;

    if (!ctx || !config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    ret = vd56g3_is_valid_stream(ctx, config->stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (config->start_delay < 0) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }

    vsync_reg = (uint8_t)config->start_delay;
    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_VSYNC_START_DELAY(config->stream_id.id), &vsync_reg,
                        sizeof(vsync_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    vsync_reg = (uint8_t)config->end_delay;
    return ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_VSYNC_END_DELAY(config->stream_id.id), &vsync_reg,
                         sizeof(vsync_reg));
}

static img_sensor_error_t vd56g3_ctrl_get_gpio_pwm(img_sensor_ctx_t *ctx,
                                                   ll_img_sensor_vd56g3_ctrl_gpio_pwm_t *config) {
    img_sensor_error_t ret;
    uint32_t pwm_reg;

    if (!ctx || !config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    ret = vd56g3_is_valid_stream(ctx, config->stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    ret =
        ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_PWM_CTRL(config->stream_id.id), (uint8_t *)&pwm_reg, sizeof(pwm_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    config->duty_cycle = (uint8_t)((pwm_reg & VD56G3_PWM_CTRL_DUTY_CYCLE_MASK) >> VD56G3_PWM_CTRL_DUTY_CYCLE_OFFSET);
    config->clk_divisor = (pwm_reg & VD56G3_PWM_CTRL_CLK_DIV_MASK) >> VD56G3_PWM_CTRL_CLK_DIV_OFFSET;
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_ctrl_set_gpio_pwm(img_sensor_ctx_t *ctx,
                                                   ll_img_sensor_vd56g3_ctrl_gpio_pwm_t *config) {
    img_sensor_error_t ret;
    uint32_t pwm_reg;

    if (!ctx || !config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    ret = vd56g3_is_valid_stream(ctx, config->stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (config->duty_cycle == 0 || config->duty_cycle > VD56G3_PWM_CTRL_DUTY_CYCLE_MASK ||
        config->clk_divisor < VD56G3_PWM_CTRL_CLK_DIV_MIN ||
        config->clk_divisor > (VD56G3_PWM_CTRL_CLK_DIV_MASK >> VD56G3_PWM_CTRL_CLK_DIV_OFFSET)) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }

    ret =
        ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_PWM_CTRL(config->stream_id.id), (uint8_t *)&pwm_reg, sizeof(pwm_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    pwm_reg &= ~(VD56G3_PWM_CTRL_DUTY_CYCLE_MASK | VD56G3_PWM_CTRL_CLK_DIV_MASK);
    pwm_reg |= ((uint32_t)config->duty_cycle << VD56G3_PWM_CTRL_DUTY_CYCLE_OFFSET) |
               (config->clk_divisor << VD56G3_PWM_CTRL_CLK_DIV_OFFSET);
    return ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_PWM_CTRL(config->stream_id.id), (uint8_t *)&pwm_reg,
                         sizeof(pwm_reg));
}

static img_sensor_error_t vd56g3_ctrl_get_gpio_strobe(img_sensor_ctx_t *ctx,
                                                      ll_img_sensor_vd56g3_ctrl_gpio_strobe_t *config) {
    img_sensor_error_t ret;
    int8_t strobe_reg;

    if (!ctx || !config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    ret = vd56g3_is_valid_stream(ctx, config->stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_STROBE_START_DELAY(config->stream_id.id), (uint8_t *)&strobe_reg,
                       sizeof(strobe_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    config->start_delay = strobe_reg;
    ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_STROBE_END_DELAY(config->stream_id.id), (uint8_t *)&strobe_reg,
                       sizeof(strobe_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    config->end_delay = strobe_reg;

    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_ctrl_set_gpio_strobe(img_sensor_ctx_t *ctx,
                                                      ll_img_sensor_vd56g3_ctrl_gpio_strobe_t *config) {
    img_sensor_error_t ret;
    uint8_t strobe_reg;

    if (!ctx || !config) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    ret = vd56g3_is_valid_stream(ctx, config->stream_id);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }

    strobe_reg = (uint8_t)config->start_delay;
    ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_STROBE_START_DELAY(config->stream_id.id), &strobe_reg,
                        sizeof(strobe_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    strobe_reg = (uint8_t)config->end_delay;
    return ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_STROBE_END_DELAY(config->stream_id.id), &strobe_reg,
                         sizeof(strobe_reg));
}

static img_sensor_error_t vd56g3_ctrl_get_gpio_read(img_sensor_ctx_t *ctx,
                                                    ll_img_sensor_vd56g3_ctrl_gpio_read_t *data) {
    img_sensor_error_t ret;
    uint8_t gpio_reg;

    if (!ctx || !data) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    if (data->index >= VD56G3_GPIO_MAX) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }

    if (!(ctx->state & LL_IMG_SENSOR_STATE_STREAM)) {
        ret =
            vd56g3_system_fsm_ctrl(ctx, VD56G3_REG_STBY, VD56G3_CMD_GPIO_UPDATE, true, VD56G3_SYSTEM_FSM_SW_STBY, 1000);
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
    }

    ret = ctx->io.read(ctx, VD56G3_REG_GPIO_STATUS(data->index), &gpio_reg, sizeof(gpio_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    data->value = gpio_reg & VD56G3_GPIO_STATUS_MASK;
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_ctrl_get_sync_mode(img_sensor_ctx_t *ctx, ll_img_sensor_sync_mode_t *mode) {
    img_sensor_error_t ret;
    uint8_t sync_mode_reg;
    if (!ctx || !mode) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Must be in ready state to set frame length
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE; // Already streaming
    }
    ret = ctx->io.read(ctx, VD56G3_REG_VT_CTRL, &sync_mode_reg, sizeof(sync_mode_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    switch (sync_mode_reg & VD56G3_SYNC_MODE_MASK) {
    case VD56G3_SYNC_MODE_MASTER:
        *mode = LL_IMG_SENSOR_SYNC_MODE_MASTER;
        break;
    case VD56G3_SYNC_MODE_GPIO:
        *mode = LL_IMG_SENSOR_SYNC_MODE_GPIO;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE;
    }
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_ctrl_set_sync_mode(img_sensor_ctx_t *ctx, ll_img_sensor_sync_mode_t mode) {
    img_sensor_error_t ret;
    uint8_t sync_mode_reg;
    uint8_t sync_mode;
    uint8_t gpio_reg;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (!(ctx->state & LL_IMG_SENSOR_STATE_READY)) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    if (ctx->state & LL_IMG_SENSOR_STATE_STREAM) {
        return IMG_SENSOR_ERROR_INVALID_STATE;
    }
    switch (mode) {
    case LL_IMG_SENSOR_SYNC_MODE_MASTER:
        sync_mode = VD56G3_SYNC_MODE_MASTER;
        break;
    case LL_IMG_SENSOR_SYNC_MODE_GPIO:
        sync_mode = VD56G3_SYNC_MODE_GPIO;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_MODE;
    }

    // Follower on GPIO requires GPIO_0 of context 0 in VT_SLAVE_MODE
    if (sync_mode == VD56G3_SYNC_MODE_GPIO) {
        ret = ctx->io.read(ctx, VD56G3_REG_STREAM_CTXi_GPIO_x_CTRL(0, 0), &gpio_reg, sizeof(gpio_reg));
        if (ret != IMG_SENSOR_ERROR_NONE) {
            return ret;
        }
        if (((gpio_reg & VD56G3_GPIO_MODE_MASK) >> VD56G3_GPIO_MODE_OFFSET) != VD56G3_GPIO_MODE_VT_SLAVE_MODE) {
            return IMG_SENSOR_ERROR_INVALID_STATE;
        }
    }

    ret = ctx->io.read(ctx, VD56G3_REG_VT_CTRL, &sync_mode_reg, sizeof(sync_mode_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    sync_mode_reg &= (uint8_t)~VD56G3_SYNC_MODE_MASK;
    sync_mode_reg |= (uint8_t)((sync_mode << VD56G3_SYNC_MODE_SHIFT) & VD56G3_SYNC_MODE_MASK);
    return ctx->io.write(ctx, VD56G3_REG_VT_CTRL, &sync_mode_reg, sizeof(sync_mode_reg));
}

static void shift_2d_array(char *src, char *dst, int N, int M, int n_shift, int m_shift) {
    n_shift = n_shift % N;
    m_shift = m_shift % M;
    for (int i = 0; i < N; i++) {
        int src_i = (i - n_shift + N) % N;
        for (int j = 0; j < M; j++) {
            int src_j = (j - m_shift + M) % M;
            dst[i * M + j] = src[src_i * M + src_j];
        }
    }
}

static img_sensor_error_t pixel_pattern_to_str_pattern(img_sensor_pixel_pattern_t pattern, char *str_pattern) {
    if (!str_pattern) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    // Convert the enum pattern to a 2x2 char array representation for easier manipulation
    switch (pattern) {
    case IMG_SENSOR_PIXEL_PATTERN_RGGB:
        // row-major 2x2: [R G / G B]
        str_pattern[0] = 'R';
        str_pattern[1] = 'G';
        str_pattern[2] = 'G';
        str_pattern[3] = 'B';
        break;
    case IMG_SENSOR_PIXEL_PATTERN_GRBG:
        // row-major 2x2: [G R / B G]
        str_pattern[0] = 'G';
        str_pattern[1] = 'R';
        str_pattern[2] = 'B';
        str_pattern[3] = 'G';
        break;
    case IMG_SENSOR_PIXEL_PATTERN_BGGR:
        str_pattern[0] = 'B';
        str_pattern[1] = 'G';
        str_pattern[2] = 'G';
        str_pattern[3] = 'R';
        break;
    case IMG_SENSOR_PIXEL_PATTERN_GBRG:
        str_pattern[0] = 'G';
        str_pattern[1] = 'B';
        str_pattern[2] = 'R';
        str_pattern[3] = 'G';
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t str_pattern_to_pixel_pattern(const char *str_pattern, img_sensor_pixel_pattern_t *pattern) {
    if (!str_pattern || !pattern) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    // Compare the input string pattern with known patterns to determine the corresponding enum value
    if (str_pattern[0] == 'R' && str_pattern[1] == 'G' && str_pattern[2] == 'G' && str_pattern[3] == 'B') {
        *pattern = IMG_SENSOR_PIXEL_PATTERN_RGGB;
    } else if (str_pattern[0] == 'G' && str_pattern[1] == 'R' && str_pattern[2] == 'B' && str_pattern[3] == 'G') {
        *pattern = IMG_SENSOR_PIXEL_PATTERN_GRBG;
    } else if (str_pattern[0] == 'B' && str_pattern[1] == 'G' && str_pattern[2] == 'G' && str_pattern[3] == 'R') {
        *pattern = IMG_SENSOR_PIXEL_PATTERN_BGGR;
    } else if (str_pattern[0] == 'G' && str_pattern[1] == 'B' && str_pattern[2] == 'R' && str_pattern[3] == 'G') {
        *pattern = IMG_SENSOR_PIXEL_PATTERN_GBRG;
    } else {
        *pattern = IMG_SENSOR_PIXEL_PATTERN_UNKNOWN;
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t compute_pixel_pattern_22(ll_img_sensor_flip_mode_t mode, uint32_t x_start, uint32_t y_start,
                                                   img_sensor_pixel_pattern_t *pattern) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    char local_pattern[4];
    char new_pattern[4];
    int x_shift = 0;
    int y_shift = 0;

    if (!pattern) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if ((*pattern & IMG_SENSOR_PIXEL_PATTERN_22) == 0) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    // Convert enum pattern to 2x2 char array
    ret = pixel_pattern_to_str_pattern(*pattern, local_pattern);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // Apply flip
    switch (mode) {
    case LL_IMG_SENSOR_FLIP_OFF:
        x_shift = 0;
        y_shift = 0;
        break;
    case LL_IMG_SENSOR_FLIP_X:
        x_shift = 1;
        y_shift = 0;
        break;
    case LL_IMG_SENSOR_FLIP_Y:
        x_shift = 0;
        y_shift = 1;
        break;
    case LL_IMG_SENSOR_FLIP_XY:
        x_shift = 1;
        y_shift = 1;
        break;
    default:
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    // Adjust for odd crop start positions
    x_shift += (int)(x_start);
    y_shift += (int)(y_start);
    // Perform the shift
    shift_2d_array(local_pattern, new_pattern, 2, 2, y_shift, x_shift);
    // Determine the new pattern
    ret = str_pattern_to_pixel_pattern(new_pattern, pattern);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    return ret;
}

static img_sensor_error_t vd56g3_is_valid_stream(img_sensor_ctx_t *ctx, ll_img_sensor_stream_id_t stream_id) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_capabilities_t capabilities;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    ret = vd56g3_get_capabilities(ctx, &capabilities);
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    for (uint8_t i = 0; i < capabilities.total_streams; i++) {
        if (capabilities.stream[i].id == stream_id.id && capabilities.stream[i].type == stream_id.type) {
            return IMG_SENSOR_ERROR_NONE;
        }
    }
    return IMG_SENSOR_ERROR_INVALID_PARAMETER;
}

static img_sensor_error_t vd56g3_load_optical_revision(img_sensor_ctx_t *ctx) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_vd56g3_ctx_t *vd56g3_ctx;
    uint16_t reg_optical_revision = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    vd56g3_ctx = (ll_img_sensor_vd56g3_ctx_t *)ctx->private_data;
    reg_optical_revision = 0;
    // Read the optical revision register to get the optical revision and update the context state
    ret =
        ctx->io.read(ctx, VD56G3_REG_OPTICAL_REVISION, (uint8_t *)&reg_optical_revision, sizeof(reg_optical_revision));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // Update the context state based on the register cache values
    switch (reg_optical_revision & 0x3u) {
    case 0u:
        vd56g3_ctx->optical_rev = VD56G3_OPTICAL_REV_MONO;
        break;
    case 1u:
        vd56g3_ctx->optical_rev = VD56G3_OPTICAL_REV_RGB;
        break;
    case 2u:
        vd56g3_ctx->optical_rev = VD56G3_OPTICAL_REV_RGBNIR;
        break;
    default:
        return IMG_SENSOR_ERROR_UNSUPPORTED_FORMAT;
    }
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_setup_clock(img_sensor_ctx_t *ctx) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    ll_img_sensor_vd56g3_ctx_t *vd56g3_ctx;
    const uint8_t predivs[] = { 1, 2, 4 };
    uint8_t pll_prediv = 0;
    uint8_t pll_mult_reg = 0;
    uint32_t pll_mult = 0;
    uint32_t ext_clock_reg = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    vd56g3_ctx = (ll_img_sensor_vd56g3_ctx_t *)ctx->private_data;
    ext_clock_reg = ctx->hw_config.ext_clock;
    // verify external clock
    if (ctx->hw_config.ext_clock < 6000000UL || ctx->hw_config.ext_clock > 27000000UL) {
        return IMG_SENSOR_ERROR_HARDWARE;
    }
    // PLL input should be in [6Mhz-12Mhz[
    for (int i = 0; i < ARRAY_SIZE(predivs); i++) {
        pll_prediv = predivs[i];
        if (ctx->hw_config.ext_clock / pll_prediv < 12000000UL) {
            break;
        }
    }
    // PLL output clock must be as close as possible to 804Mhz
    pll_mult = (uint32_t)((((uint64_t)VD56G3_TARGET_PLL * (uint64_t)pll_prediv) +
                           ((uint64_t)ctx->hw_config.ext_clock / 2ULL)) /
                          (uint64_t)ctx->hw_config.ext_clock);

    if (pll_mult == 0u || pll_mult > (uint32_t)UINT8_MAX) {
        return IMG_SENSOR_ERROR_HARDWARE;
    }
    pll_mult_reg = (uint8_t)pll_mult;
    // write clock configuration to sensor
    ret = ctx->io.write(ctx, VD56G3_REG_EXT_CLOCK, (uint8_t *)&ext_clock_reg, sizeof(ext_clock_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_CLK_PLL_PREDIV, &pll_prediv, sizeof(pll_prediv));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    ret = ctx->io.write(ctx, VD56G3_REG_CLK_SYS_PLL_MULT, &pll_mult_reg, sizeof(pll_mult_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // read back the clock div to compute the pixel clock
    uint8_t vt_clock_div;
    ret = ctx->io.read(ctx, VD56G3_REG_VT_CLOCK_DIV, &vt_clock_div, sizeof(vt_clock_div));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    if (vt_clock_div == 0) {
        return IMG_SENSOR_ERROR_HARDWARE;
    }
    // save the pixel clock in the context for later use in exposure calculations
    vd56g3_ctx->pixel_clock_hz = ((ctx->hw_config.ext_clock / pll_prediv) * pll_mult_reg) / vt_clock_div;
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_setup_gpio(img_sensor_ctx_t *ctx) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint8_t gpio_reg = 0;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    // force all gpio to 0
    for (uint8_t i = 0; i < VD56G3_CTX_ACTIVE; i++) {
        for (uint8_t j = 0; j < VD56G3_GPIO_NB; j++) {
            ret = ctx->io.write(ctx, VD56G3_REG_STREAM_CTXi_GPIO_x_CTRL(i, j), (uint8_t *)&gpio_reg, sizeof(gpio_reg));
            if (ret != IMG_SENSOR_ERROR_NONE) {
                return ret;
            }
        }
    }
    return IMG_SENSOR_ERROR_NONE;
}

static img_sensor_error_t vd56g3_setup_mipi(img_sensor_ctx_t *ctx) {
    img_sensor_error_t ret = IMG_SENSOR_ERROR_NONE;
    uint16_t oif_ctrl = 0;
    uint16_t oif_csi_bitrate_reg = 0;
    uint32_t oif_csi_bitrate;

    if (!ctx) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    if (ctx->hw_config.mipi.lane_count < 1 || ctx->hw_config.mipi.lane_count > 2) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    // Set MIPI configuration
    if (ctx->hw_config.mipi.clock_lane.phys_id != 0) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }

    if (ctx->hw_config.mipi.lane_count >= 1) {
        if (ctx->hw_config.mipi.data_lanes[0].phys_id == 0 || ctx->hw_config.mipi.data_lanes[0].phys_id > 3) {
            return IMG_SENSOR_ERROR_INVALID_PARAMETER;
        }
    }
    if (ctx->hw_config.mipi.lane_count == 2) {
        if (ctx->hw_config.mipi.data_lanes[1].phys_id == 0 || ctx->hw_config.mipi.data_lanes[1].phys_id > 3) {
            return IMG_SENSOR_ERROR_INVALID_PARAMETER;
        }
        if (ctx->hw_config.mipi.data_lanes[0].phys_id == ctx->hw_config.mipi.data_lanes[1].phys_id) {
            return IMG_SENSOR_ERROR_INVALID_PARAMETER;
        }
    }

    if (ctx->hw_config.mipi.lane_count == 1) {
        // force the 2 logic lane to be mapped on the other physical lane to avoid the tow logic lane being mapped
        // on the same physical lane
        if (ctx->hw_config.mipi.data_lanes[0].phys_id == 1) {
            ctx->hw_config.mipi.data_lanes[1].phys_id = 2;
        } else if (ctx->hw_config.mipi.data_lanes[0].phys_id == 2) {
            ctx->hw_config.mipi.data_lanes[1].phys_id = 1;
        }
    }

    // compute the OIF_CTRL register value based on the MIPI configuration in the context
    oif_ctrl = ctx->hw_config.mipi.lane_count & 7; // lane count is in bits [2:0];
    oif_ctrl = VD56G3_UPDATE_FIELD_LANE_CLK_SWAP_POLARITY(oif_ctrl, ctx->hw_config.mipi.clock_lane.swap_polarity);
    oif_ctrl = VD56G3_UPDATE_FIELD_LANE_0_SWAP_POLARITY(oif_ctrl, ctx->hw_config.mipi.data_lanes[0].swap_polarity);
    oif_ctrl = VD56G3_UPDATE_FIELD_LANE_0_MAPPING_PHY(oif_ctrl, ctx->hw_config.mipi.data_lanes[0].phys_id - 1u);
    oif_ctrl = VD56G3_UPDATE_FIELD_LANE_1_SWAP_POLARITY(oif_ctrl, ctx->hw_config.mipi.data_lanes[1].swap_polarity);
    oif_ctrl = VD56G3_UPDATE_FIELD_LANE_1_MAPPING_PHY(oif_ctrl, ctx->hw_config.mipi.data_lanes[1].phys_id - 1u);

    ret = ctx->io.write(ctx, VD56G3_REG_OIF_CTRL, (uint8_t *)&oif_ctrl, sizeof(oif_ctrl));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    // set mipi csi bitrate

    oif_csi_bitrate = (uint32_t)((ctx->hw_config.mipi.bitrate / 1000000UL) / (uint32_t)ctx->hw_config.mipi.lane_count);
    if (oif_csi_bitrate > (uint32_t)UINT16_MAX) {
        return IMG_SENSOR_ERROR_INVALID_PARAMETER;
    }
    oif_csi_bitrate_reg = (uint16_t)oif_csi_bitrate;

    ret = ctx->io.write(ctx, VD56G3_REG_OIF_CSI_BITRATE, (uint8_t *)&oif_csi_bitrate_reg, sizeof(oif_csi_bitrate_reg));
    if (ret != IMG_SENSOR_ERROR_NONE) {
        return ret;
    }
    return IMG_SENSOR_ERROR_NONE;
}
