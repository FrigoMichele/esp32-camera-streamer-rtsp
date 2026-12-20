#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include "driver/i2c_master.h"
#include "esp_cam_sensor.h"
#include "esp_check.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_sccb_i2c.h"
#include "ov5647.h"
#include "ov5647_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mipi_camera.h"
#include "h264_encoder.h"
#include "rtsp_connection.h"

static const char *TAG = "camera";

enum {
    FHD_BASE_FPS = 30,
    FHD_TARGET_FPS = 25,
    FHD_BASE_VTS = 1199,
    FHD_TARGET_VTS = (FHD_BASE_VTS * FHD_BASE_FPS + FHD_TARGET_FPS / 2) / FHD_TARGET_FPS,
    OV5647_VTS_H = 0x380e,
    OV5647_VTS_L = 0x380f,
};

// The driver retains the format and its register list after set_format().
static esp_cam_sensor_format_t s_fhd_format;
static const esp_cam_sensor_isp_info_t s_fhd_isp_info = {
    .isp_v1_info = {
        .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
        .pclk = 81666700,
        .hts = 2271,
        .vts = FHD_TARGET_VTS,
        .bayer_type = ESP_CAM_SENSOR_BAYER_GBRG,
    },
};

static esp_err_t set_ov5647_fhd_25fps(esp_cam_sensor_device_t *sensor,
                                     const esp_cam_sensor_format_t *base)
{
    const size_t bytes = base->regs_size * sizeof(ov5647_reginfo_t);
    ov5647_reginfo_t *regs = malloc(bytes);
    ESP_RETURN_ON_FALSE(regs, ESP_ERR_NO_MEM, TAG, "Could not allocate OV5647 register list");
    memcpy(regs, base->regs, bytes);

    ov5647_reginfo_t *vts_h = NULL;
    ov5647_reginfo_t *vts_l = NULL;
    for (int i = 0; i < base->regs_size; ++i) {
        if (regs[i].reg == OV5647_VTS_H) {
            vts_h = &regs[i];
        } else if (regs[i].reg == OV5647_VTS_L) {
            vts_l = &regs[i];
        }
    }
    if (!vts_h || !vts_l || ((vts_h->val << 8) | vts_l->val) != FHD_BASE_VTS) {
        free(regs);
        ESP_LOGE(TAG, "Unexpected vertical timing in OV5647 Full HD base mode");
        return ESP_ERR_NOT_SUPPORTED;
    }

    // Increase vertical blanking (1199 -> 1439 lines) without changing the
    // active image, pixel clock, or MIPI bit rate. Apply before exposure setup.
    vts_h->val = FHD_TARGET_VTS >> 8;
    vts_l->val = FHD_TARGET_VTS & 0xff;

    s_fhd_format = *base;
    s_fhd_format.name = "MIPI_2lane_RAW10_1920x1080_25fps";
    s_fhd_format.fps = FHD_TARGET_FPS;
    s_fhd_format.regs = regs;
    s_fhd_format.isp_info = &s_fhd_isp_info;
    esp_err_t err = esp_cam_sensor_set_format(sensor, &s_fhd_format);
    if (err != ESP_OK) {
        free(regs);
    }
    return err;
}

// Power the CSI PHY and configure the OV5647 without starting its stream.
static esp_err_t prepare_ov5647(esp_cam_sensor_device_t **sensor,
                               mipi_camera_config_t *cfg, uint8_t *fps)
{
    // Function EV Board wiring from test/rtsp-streamer.
    const esp_ldo_channel_config_t phy_power = {
        .chan_id = 3,
        .voltage_mv = 2500,
    };
    esp_ldo_channel_handle_t phy_ldo;
    ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&phy_power, &phy_ldo),
                        TAG, "Could not power CSI PHY");

    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = 7,
        .scl_io_num = 8,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &bus), TAG, "Could not start camera I2C");

    const sccb_i2c_config_t sccb_cfg = {
        .scl_speed_hz = 10000,
        .device_address = OV5647_SCCB_ADDR,
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    };
    esp_cam_sensor_config_t sensor_cfg = {
        .reset_pin = -1,
        .pwdn_pin = -1,
        .xclk_pin = -1,
        .sensor_port = ESP_CAM_SENSOR_MIPI_CSI,
    };
    ESP_RETURN_ON_ERROR(sccb_new_i2c_io(bus, &sccb_cfg, &sensor_cfg.sccb_handle),
                        TAG, "Could not create SCCB interface");
    *sensor = ov5647_detect(&sensor_cfg);
    ESP_RETURN_ON_FALSE(*sensor != NULL, ESP_ERR_NOT_FOUND, TAG, "OV5647 not detected at 0x36");

    esp_cam_sensor_format_array_t formats = {0};
    ESP_RETURN_ON_ERROR(esp_cam_sensor_query_format(*sensor, &formats),
                        TAG, "Could not list OV5647 formats");
    for (uint32_t i = 0; i < formats.count; ++i) {
        const esp_cam_sensor_format_t *format = &formats.format_array[i];
        if (format->format != ESP_CAM_SENSOR_PIXFORMAT_RAW10 ||
            format->width != 1920 || format->height != 1080 || format->fps != FHD_BASE_FPS) {
            continue;
        }
        ESP_RETURN_ON_ERROR(set_ov5647_fhd_25fps(*sensor, format),
                            TAG, "Could not set OV5647 Full HD at 25 fps");
        *cfg = (mipi_camera_config_t) {
            .width = format->width,
            .height = format->height,
            .lane_count = format->mipi_info.lane_num,
            // OV5647 reports the per-lane bit rate (pixel clock * 10 / 2).
            .lane_bit_rate_mbps = (format->mipi_info.mipi_clk + 500000) / 1000000,
            .bayer_order = COLOR_RAW_ELEMENT_ORDER_GBRG,
            .has_line_start_packet = format->mipi_info.line_sync_en,
            .has_line_end_packet = format->mipi_info.line_sync_en,
        };
        *fps = s_fhd_format.fps;
        ESP_LOGI(TAG, "OV5647 configured: %s", s_fhd_format.name);
        return ESP_OK;
    }
    ESP_LOGE(TAG, "OV5647 RAW10 1920x1080 at 30 fps mode not found");
    return ESP_ERR_NOT_SUPPORTED;
}

typedef struct {
    TaskHandle_t main_task;
    uint32_t width;
    uint32_t height;
    uint8_t fps;
} encoder_startup_t;

// Sole consumer of raw camera frames; CSI callbacks never run encoder code.
static void encoder_task(void *arg)
{
    encoder_startup_t *startup = arg;
    esp_cam_sensor_device_t *sensor = NULL;
    mipi_camera_config_t cfg = {0};
    uint8_t fps;
    ESP_ERROR_CHECK(prepare_ov5647(&sensor, &cfg, &fps));
    ESP_ERROR_CHECK(mipi_camera_init(&cfg));
    ESP_ERROR_CHECK(h264_encoder_init(cfg.width, cfg.height, fps));

    // Start streaming only after CSI and the ISP are ready.
    int stream_on = 1;
    ESP_ERROR_CHECK(esp_cam_sensor_ioctl(sensor, ESP_CAM_SENSOR_IOC_S_STREAM, &stream_on));
    startup->width = cfg.width;
    startup->height = cfg.height;
    startup->fps = fps;
    xTaskNotifyGive(startup->main_task);
    while (true) {
        esp_err_t err = h264_encoder_process_next(pdMS_TO_TICKS(2000));
        if (err == ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "No frame received; check sensor streaming and CSI settings");
            continue;
        }
        ESP_ERROR_CHECK(err);
    }
}

void app_main(void)
{
    encoder_startup_t startup = {.main_task = xTaskGetCurrentTaskHandle()};
    BaseType_t created = xTaskCreate(encoder_task, "h264_encoder", 8192, &startup,
                                     tskIDLE_PRIORITY + 1, NULL);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    // Wait for output pool and camera startup.
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    esp_err_t err = rtsp_connection_start(startup.width, startup.height, startup.fps);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RTSP unavailable: %s", esp_err_to_name(err));
    }

    int64_t previous_timestamp_us = -1;
    int64_t window_start_us = 0;
    int64_t encode_sum_us = 0;
    int64_t encode_max_us = 0;
    unsigned frames = 0;
    unsigned gaps = 0;
    const int64_t gap_threshold_us = 1500000 / startup.fps;
    while (true)
    {
        // Fetch frame
        h264_frame_t frame;
        ESP_ERROR_CHECK(h264_encoder_get_frame(&frame, portMAX_DELAY));

        if (!rtsp_connection_offer(&frame)) {
            ESP_ERROR_CHECK(h264_encoder_release_frame(&frame));
        }

        // [LOG] Report frame stats once per second to reduce serial logging overhead.
        if (previous_timestamp_us < 0) {
            window_start_us = frame.timestamp_us;
        } else {
            ++frames;
            encode_sum_us += frame.encode_us;
            if (frame.encode_us > encode_max_us) {
                encode_max_us = frame.encode_us;
            }
            if (frame.timestamp_us - previous_timestamp_us > gap_threshold_us) {
                ++gaps;
            }
            int64_t elapsed_us = frame.timestamp_us - window_start_us;
            if (elapsed_us >= 1000000) {
                ESP_LOGI(TAG, "H.264 %.1f fps, encode avg/max %" PRId64 "/%" PRId64
                         " us, capture gaps %u", frames * 1000000.0 / elapsed_us,
                         encode_sum_us / frames, encode_max_us, gaps);
                window_start_us = frame.timestamp_us;
                frames = gaps = 0;
                encode_sum_us = encode_max_us = 0;
            }
        }
        previous_timestamp_us = frame.timestamp_us;
    }
}
