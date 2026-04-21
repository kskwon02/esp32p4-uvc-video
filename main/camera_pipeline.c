/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <fcntl.h>
#include <errno.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include "esp_log.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "esp_video_isp_ioctl.h"
#include "esp_ldo_regulator.h"
#include "esp_cam_sensor_xclk.h"
#include "esp_video_init.h"
#include "esp_video_device.h"
#include "board_olimex_p4.h"
#include "camera_pipeline.h"

static const char *TAG = "cam_pipe";

static esp_ldo_channel_handle_t s_ldo_handle;
static int s_isp_fd = -1;  /* Cached ISP device fd for persistent control settings */

esp_err_t camera_init(void)
{
    /*
     * Step 1: Power up MIPI PHY via internal LDO.
     * Must happen before any MIPI CSI or sensor operations.
     */
    ESP_LOGI(TAG, "Enabling MIPI PHY LDO (chan=%d, %dmV)", BOARD_CSI_LDO_CHAN, BOARD_CSI_LDO_MV);
    esp_ldo_channel_config_t ldo_cfg = {
        .chan_id = BOARD_CSI_LDO_CHAN,
        .voltage_mv = BOARD_CSI_LDO_MV,
    };
    ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&ldo_cfg, &s_ldo_handle),
                        TAG, "LDO init failed");

    /*
     * Step 2: Provide master clock (XCLK) to OV5647 sensor.
     * Without this clock the sensor's I2C slave is dead and
     * detection will fail silently in esp_video_init().
     */
    ESP_LOGI(TAG, "Starting XCLK: GPIO%d @ %d Hz", BOARD_CAM_XCLK_PIN, BOARD_CAM_XCLK_FREQ);
    esp_cam_sensor_xclk_handle_t xclk_handle;
    ESP_RETURN_ON_ERROR(
        esp_cam_sensor_xclk_allocate(ESP_CAM_SENSOR_XCLK_ESP_CLOCK_ROUTER, &xclk_handle),
        TAG, "XCLK allocate failed");

    esp_cam_sensor_xclk_config_t xclk_cfg = {
        .esp_clock_router_cfg = {
            .xclk_pin = BOARD_CAM_XCLK_PIN,
            .xclk_freq_hz = BOARD_CAM_XCLK_FREQ,
        },
    };
    ESP_RETURN_ON_ERROR(esp_cam_sensor_xclk_start(xclk_handle, &xclk_cfg),
                        TAG, "XCLK start failed");

    /* Let sensor PLL lock after clock is applied */
    vTaskDelay(pdMS_TO_TICKS(20));

    /*
     * Step 3: Initialize video subsystem (I2C/SCCB, sensor detect, ISP, codecs).
     * LDO is already on, so we tell esp_video not to init it again.
     */
    static esp_video_init_csi_config_t csi_config = {
        .sccb_config = {
            .init_sccb = true,
            .i2c_config = {
                .port    = BOARD_I2C_PORT,
                .scl_pin = BOARD_I2C_SCL_PIN,
                .sda_pin = BOARD_I2C_SDA_PIN,
            },
            .freq = BOARD_I2C_FREQ,
        },
        .reset_pin     = BOARD_CAM_RESET_PIN,
        .pwdn_pin      = BOARD_CAM_PWDN_PIN,
        .dont_init_ldo = BOARD_CSI_DONT_INIT_LDO,
    };

    static const esp_video_init_config_t video_config = {
        .csi = &csi_config,
    };

    ESP_LOGI(TAG, "Initializing video subsystem (MIPI CSI + ISP + OV5647)");
    ESP_LOGI(TAG, "  I2C port=%d SDA=%d SCL=%d freq=%d",
             BOARD_I2C_PORT, BOARD_I2C_SDA_PIN, BOARD_I2C_SCL_PIN, BOARD_I2C_FREQ);

    esp_err_t ret = esp_video_init(&video_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_video_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /*
     * Step 4: Verify the CSI capture device was actually created.
     * esp_video_init() returns OK even when no sensor is detected
     * (it also creates codec devices that succeed independently).
     */
    int test_fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    if (test_fd < 0) {
        ESP_LOGE(TAG, "Sensor not detected: %s does not exist", ESP_VIDEO_MIPI_CSI_DEVICE_NAME);
        ESP_LOGE(TAG, "Check: (1) OV5647 ribbon cable seated?");
        ESP_LOGE(TAG, "       (2) I2C SDA=GPIO%d SCL=GPIO%d correct?",
                 BOARD_I2C_SDA_PIN, BOARD_I2C_SCL_PIN);
        ESP_LOGE(TAG, "       (3) XCLK on GPIO%d reaching sensor?", BOARD_CAM_XCLK_PIN);
        return ESP_ERR_NOT_FOUND;
    }
    close(test_fd);

    ESP_LOGI(TAG, "Camera sensor detected, %s ready", ESP_VIDEO_MIPI_CSI_DEVICE_NAME);
    return ESP_OK;
}

esp_err_t camera_open(camera_ctx_t *ctx)
{
    struct v4l2_capability cap;

    memset(ctx, 0, sizeof(*ctx));
    ctx->cap_fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    ESP_RETURN_ON_FALSE(ctx->cap_fd >= 0, ESP_FAIL, TAG, "Failed to open %s", ESP_VIDEO_MIPI_CSI_DEVICE_NAME);

    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_QUERYCAP, &cap) == 0,
                        ESP_FAIL, TAG, "QUERYCAP failed");

    ESP_LOGI(TAG, "Camera: %s (%s)", cap.card, cap.driver);
    ESP_LOGI(TAG, "  Capabilities: 0x%08lx", (unsigned long)cap.capabilities);

    /* Enumerate available formats */
    struct v4l2_fmtdesc fmtdesc = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
    };
    ESP_LOGI(TAG, "  Available formats:");
    while (ioctl(ctx->cap_fd, VIDIOC_ENUM_FMT, &fmtdesc) == 0) {
        ESP_LOGI(TAG, "    [%lu] %s (0x%08lx)", (unsigned long)fmtdesc.index,
                 fmtdesc.description, (unsigned long)fmtdesc.pixelformat);
        fmtdesc.index++;
    }

    return ESP_OK;
}

/*
 * ISP color profiles derived from Raspberry Pi libcamera OV5647 tuning.
 * Each profile has a CCM tuned for a specific color temperature range
 * and matching white balance gains.
 *
 * Source: https://github.com/raspberrypi/libcamera ov5647.json
 */
typedef struct {
    const char *name;
    float ccm[3][3];
    float wb_red_gain;
    float wb_blue_gain;
} isp_color_profile_t;

static const isp_color_profile_t s_profiles[] = {
    [0] = {  /* 2873K: Incandescent / Tungsten */
        .name = "Tungsten",
        .ccm = {
            {  1.88195f, -0.26249f, -0.61946f },
            { -0.40081f,  1.77632f, -0.37551f },
            {  0.00257f, -0.75415f,  1.75158f },
        },
        .wb_red_gain  = 1.50f,
        .wb_blue_gain = 1.76f,
    },
    [1] = {  /* 3725K: Warm Indoor */
        .name = "Indoor-Warm",
        .ccm = {
            {  1.94343f, -0.50885f, -0.43458f },
            { -0.38988f,  1.85523f, -0.46535f },
            { -0.00887f, -0.74623f,  1.75510f },
        },
        .wb_red_gain  = 1.46f,
        .wb_blue_gain = 1.49f,
    },
    [2] = {  /* 5095K: Fluorescent / Office */
        .name = "Fluorescent",
        .ccm = {
            {  2.00666f, -0.63316f, -0.37350f },
            { -0.40071f,  1.94742f, -0.54671f },
            { -0.03109f, -0.83048f,  1.86157f },
        },
        .wb_red_gain  = 1.37f,
        .wb_blue_gain = 1.33f,
    },
    [3] = {  /* 6015K: Daylight / Outdoor */
        .name = "Daylight",
        .ccm = {
            {  1.99726f, -0.63965f, -0.35761f },
            { -0.40616f,  1.94421f, -0.53805f },
            { -0.01886f, -0.73970f,  1.75855f },
        },
        .wb_red_gain  = 1.30f,
        .wb_blue_gain = 1.24f,
    },
    [4] = {  /* 6865K: Cloudy / Overcast */
        .name = "Cloudy",
        .ccm = {
            {  2.05107f, -0.68023f, -0.37084f },
            { -0.42693f,  1.93461f, -0.50768f },
            { -0.01654f, -0.69652f,  1.71306f },
        },
        .wb_red_gain  = 1.26f,
        .wb_blue_gain = 1.21f,
    },
    [5] = {  /* 7600K: Cool Daylight / Shade */
        .name = "Shade",
        .ccm = {
            {  2.06599f, -0.39161f, -0.67439f },
            { -0.43251f,  1.92138f, -0.48887f },
            { -0.01948f, -0.77319f,  1.79267f },
        },
        .wb_red_gain  = 1.22f,
        .wb_blue_gain = 1.19f,
    },
};

_Static_assert(sizeof(s_profiles) / sizeof(s_profiles[0]) == ISP_NUM_PROFILES,
               "s_profiles array size must match ISP_NUM_PROFILES");
#define ISP_DEFAULT_PROFILE CONFIG_ISP_DEFAULT_PROFILE_INDEX

/* Lazily open (and cache for process lifetime) the ISP device fd.
 * The ISP driver resets controls on fd close, so we MUST keep it open. */
static int isp_fd(void)
{
    if (s_isp_fd < 0) {
        s_isp_fd = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);
        if (s_isp_fd < 0) {
            ESP_LOGW(TAG, "Cannot open ISP device %s", ESP_VIDEO_ISP1_DEVICE_NAME);
        }
    }
    return s_isp_fd;
}

/* Kernel-side 3×3 Gaussian weighting used for sharpen + BF — fixed.
 * Declared as plain int; copied element-wise into target struct fields
 * (whose underlying storage width varies by ISP driver version). */
static const int s_gauss_3x3[3][3] = { {1,2,1},{2,4,2},{1,2,1} };

#define COPY_3X3(dst, src) do { \
    for (int _i = 0; _i < 3; _i++) \
        for (int _j = 0; _j < 3; _j++) \
            (dst)[_i][_j] = (src)[_i][_j]; \
} while (0)

/* ---- Individual ISP runtime setters ---------------------------------- */

void camera_isp_set_wb(bool enable, float red_gain, float blue_gain)
{
    int fd = isp_fd();
    if (fd < 0) return;
    esp_video_isp_wb_t wb = { .enable = enable, .red_gain = red_gain, .blue_gain = blue_gain };
    struct v4l2_ext_control c = { .id = V4L2_CID_USER_ESP_ISP_WB, .size = sizeof(wb), .ptr = &wb };
    struct v4l2_ext_controls ctrls = { .count = 1, .controls = &c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "ISP WB: %s R=%.3f B=%.3f", enable ? "on" : "off", red_gain, blue_gain);
    } else {
        ESP_LOGW(TAG, "ISP WB set failed (errno=%d)", errno);
    }
}

void camera_isp_set_ccm(bool enable, const float ccm9[9])
{
    int fd = isp_fd();
    if (fd < 0) return;
    esp_video_isp_ccm_t ccm = { .enable = enable };
    /* Row-major 3×3 copy */
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            ccm.matrix[i][j] = ccm9[i * 3 + j];
    struct v4l2_ext_control c = { .id = V4L2_CID_USER_ESP_ISP_CCM, .size = sizeof(ccm), .ptr = &ccm };
    struct v4l2_ext_controls ctrls = { .count = 1, .controls = &c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "ISP CCM: %s", enable ? "on (custom)" : "off");
    } else {
        ESP_LOGW(TAG, "ISP CCM set failed (errno=%d)", errno);
    }
}

void camera_isp_set_gamma(bool enable, const uint8_t y[16])
{
    int fd = isp_fd();
    if (fd < 0) return;
    /* x-axis is driver-fixed: 16,32,...,240,255. See camera_pipeline.c comment.
     * Caller supplies y values only. */
    static const uint8_t x_fixed[16] = {
        16,32,48,64,80,96,112,128,144,160,176,192,208,224,240,255
    };
    esp_video_isp_gamma_t gamma = { .enable = enable };
    for (int i = 0; i < 16; i++) {
        gamma.points[i].x = x_fixed[i];
        gamma.points[i].y = y[i];
    }
    struct v4l2_ext_control c = { .id = V4L2_CID_USER_ESP_ISP_GAMMA, .size = sizeof(gamma), .ptr = &gamma };
    struct v4l2_ext_controls ctrls = { .count = 1, .controls = &c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "ISP gamma: %s", enable ? "on" : "off");
    } else {
        ESP_LOGW(TAG, "ISP gamma set failed (errno=%d)", errno);
    }
}

void camera_isp_set_sharpen(bool enable,
                            uint8_t h_thresh, uint8_t l_thresh,
                            float h_coeff, float m_coeff)
{
    int fd = isp_fd();
    if (fd < 0) return;
    esp_video_isp_sharpen_t s = {
        .enable = enable,
        .h_thresh = h_thresh, .l_thresh = l_thresh,
        .h_coeff = h_coeff,   .m_coeff = m_coeff,
    };
    COPY_3X3(s.matrix, s_gauss_3x3);
    struct v4l2_ext_control c = { .id = V4L2_CID_USER_ESP_ISP_SHARPEN, .size = sizeof(s), .ptr = &s };
    struct v4l2_ext_controls ctrls = { .count = 1, .controls = &c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "ISP sharpen: %s h_thresh=%u l_thresh=%u h_coeff=%.2f m_coeff=%.2f",
                 enable ? "on" : "off", h_thresh, l_thresh, h_coeff, m_coeff);
    } else {
        ESP_LOGW(TAG, "ISP sharpen set failed (errno=%d)", errno);
    }
}

void camera_isp_set_bf(bool enable, uint8_t level)
{
    int fd = isp_fd();
    if (fd < 0) return;
    if (level < 2)  level = 2;
    if (level > 20) level = 20;
    esp_video_isp_bf_t bf = { .enable = enable, .level = level };
    COPY_3X3(bf.matrix, s_gauss_3x3);
    struct v4l2_ext_control c = { .id = V4L2_CID_USER_ESP_ISP_BF, .size = sizeof(bf), .ptr = &bf };
    struct v4l2_ext_controls ctrls = { .count = 1, .controls = &c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "ISP BF denoise: %s level=%u", enable ? "on" : "off", level);
    } else {
        ESP_LOGW(TAG, "ISP BF set failed (errno=%d)", errno);
    }
}

void camera_isp_set_demosaic(bool enable, float grad_ratio)
{
    int fd = isp_fd();
    if (fd < 0) return;
    esp_video_isp_demosaic_t d = { .enable = enable, .gradient_ratio = grad_ratio };
    struct v4l2_ext_control c = { .id = V4L2_CID_USER_ESP_ISP_DEMOSAIC, .size = sizeof(d), .ptr = &d };
    struct v4l2_ext_controls ctrls = { .count = 1, .controls = &c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "ISP demosaic: %s grad_ratio=%.2f", enable ? "on" : "off", grad_ratio);
    } else {
        ESP_LOGW(TAG, "ISP demosaic set failed (errno=%d)", errno);
    }
}

/* ---- Preset-based profile loader (delegates to the setters above) ---- */

/* Default sRGB-like gamma curve, same y-values we used before in the inline
 * profile code. Matches the x-pattern 16,32,...,240,255. */
static const uint8_t s_gamma_srgb_y[16] = {
    72, 99, 119, 136, 151, 164, 175, 186, 197, 206, 215, 224, 232, 240, 248, 255,
};

void camera_apply_isp_profile(int profile_idx)
{
    if (profile_idx < 0) {
        ESP_LOGI(TAG, "ISP profile: NEUTRAL — disabling all ISP overrides, "
                      "restoring driver defaults");
        /* Actively disable every ISP block so switching Daylight→Neutral
         * actually restores a clean baseline (rather than leaving whatever
         * the previous profile installed). Identity-CCM and 1.0 gains are
         * the sane 'off' values; the enable=false flag is what the driver
         * honours. */
        static const float identity_ccm[9] = {1.0f,0,0, 0,1.0f,0, 0,0,1.0f};
        camera_isp_set_ccm    (false, identity_ccm);
        camera_isp_set_wb     (false, 1.0f, 1.0f);
        camera_isp_set_gamma  (false, s_gamma_srgb_y);
        camera_isp_set_sharpen(false, 40, 10, 1.5f, 0.5f);
        camera_isp_set_bf     (false, 8);
        camera_isp_set_demosaic(false, 1.0f);
        return;
    }
    if (profile_idx >= ISP_NUM_PROFILES) {
        profile_idx = 0;
    }
    const isp_color_profile_t *p = &s_profiles[profile_idx];

    ESP_LOGI(TAG, "Applying ISP profile [%d] '%s' via %s",
             profile_idx, p->name, ESP_VIDEO_ISP1_DEVICE_NAME);

    /* CCM: flatten the [3][3] into a [9] for the generic setter. */
    float ccm9[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            ccm9[i * 3 + j] = p->ccm[i][j];

    camera_isp_set_ccm    (true, ccm9);
    camera_isp_set_wb     (true, p->wb_red_gain, p->wb_blue_gain);
    camera_isp_set_gamma  (true, s_gamma_srgb_y);
    camera_isp_set_sharpen(true, 40, 10, 1.5f, 0.5f);
    camera_isp_set_bf     (true, 8);
    camera_isp_set_demosaic(true, 1.0f);

    /* BLC: OV5647 raw black level = 1024 (10-bit). esp_isp_blc_*() not
     * present in IDF 5.5.1 — TODO when driver lands. */
}

esp_err_t camera_start(camera_ctx_t *ctx, uint32_t width, uint32_t height, uint32_t pixfmt)
{
    struct v4l2_format fmt = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .fmt.pix = {
            .width       = width,
            .height      = height,
            .pixelformat = pixfmt,
        },
    };

    ESP_LOGI(TAG, "Setting format %lux%lu pixfmt=0x%08lx",
             (unsigned long)width, (unsigned long)height, (unsigned long)pixfmt);
    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_S_FMT, &fmt) == 0,
                        ESP_FAIL, TAG, "S_FMT failed");

    ctx->width = fmt.fmt.pix.width;
    ctx->height = fmt.fmt.pix.height;
    ctx->pixel_format = fmt.fmt.pix.pixelformat;
    ESP_LOGI(TAG, "Negotiated: %lux%lu", (unsigned long)ctx->width, (unsigned long)ctx->height);

    /* Request buffers */
    struct v4l2_requestbuffers req = {
        .count  = CAM_BUFFER_COUNT,
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
    };
    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_REQBUFS, &req) == 0,
                        ESP_FAIL, TAG, "REQBUFS failed");

    /* Map and queue buffers */
    for (int i = 0; i < CAM_BUFFER_COUNT; i++) {
        struct v4l2_buffer buf = {
            .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
            .memory = V4L2_MEMORY_MMAP,
            .index  = i,
        };
        ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_QUERYBUF, &buf) == 0,
                            ESP_FAIL, TAG, "QUERYBUF %d failed", i);

        ctx->cap_buffer[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
                                  MAP_SHARED, ctx->cap_fd, buf.m.offset);
        ESP_RETURN_ON_FALSE(ctx->cap_buffer[i] != MAP_FAILED,
                            ESP_FAIL, TAG, "mmap %d failed", i);
        ctx->cap_buf_size[i] = buf.length;

        ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_QBUF, &buf) == 0,
                            ESP_FAIL, TAG, "QBUF %d failed", i);
    }

    /* Start streaming */
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_STREAMON, &type) == 0,
                        ESP_FAIL, TAG, "STREAMON failed");

    ESP_LOGI(TAG, "Camera streaming started (%lu buffers)", (unsigned long)CAM_BUFFER_COUNT);

    /* Apply ISP color correction after streaming is active */
    camera_apply_isp_profile(ISP_DEFAULT_PROFILE);

    return ESP_OK;
}

esp_err_t camera_stop(camera_ctx_t *ctx)
{
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(ctx->cap_fd, VIDIOC_STREAMOFF, &type);

    for (int i = 0; i < CAM_BUFFER_COUNT; i++) {
        if (ctx->cap_buffer[i] && ctx->cap_buffer[i] != MAP_FAILED) {
            munmap(ctx->cap_buffer[i], ctx->cap_buf_size[i]);
            ctx->cap_buffer[i] = NULL;
        }
    }

    ESP_LOGI(TAG, "Camera streaming stopped");
    return ESP_OK;
}

esp_err_t camera_dequeue(camera_ctx_t *ctx, uint32_t *buf_index, uint32_t *bytesused)
{
    struct v4l2_buffer buf = {
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
    };

    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_DQBUF, &buf) == 0,
                        ESP_FAIL, TAG, "DQBUF failed");

    *buf_index = buf.index;
    *bytesused = buf.bytesused;
    return ESP_OK;
}

esp_err_t camera_enqueue(camera_ctx_t *ctx, uint32_t buf_index)
{
    struct v4l2_buffer buf = {
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
        .index  = buf_index,
    };

    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_QBUF, &buf) == 0,
                        ESP_FAIL, TAG, "QBUF failed");
    return ESP_OK;
}
