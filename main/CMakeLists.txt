idf_component_register(SRCS "main.c" "mipi_camera.c" "h264_encoder.c" "rtsp_connection.c"
                       PRIV_REQUIRES esp_driver_cam esp_driver_isp esp_driver_i2c
                                     esp_hw_support esp_mm esp_psram esp_timer hal
                                     esp_eth esp_event esp_netif)
