# ESP32-P4 Camera RTSP Example

A minimal ESP-IDF example that captures video from a MIPI CSI camera, encodes it in hardware as H.264, and streams it over Ethernet with RTSP. The stream is 1920 × 1080 at 25 fps, with no audio.

`MIPI CSI camera → ISP → H.264 encoder → RTSP`

## What you need

- ESP32-P4 Function EV Board with 32 MB PSRAM
- Raspberry Pi Camera Rev 1.3 (OV5647) and a compatible ribbon adapter
- ESP-IDF v5.5.2
- Ethernet and a computer with `ffplay`

The example uses GPIO 7 for camera SDA, GPIO 8 for SCL, and CSI PHY LDO channel 3 at 2.5 V. Check your board and adapter before connecting the camera.

## Build and run

```sh
idf.py set-target esp32p4
idf.py menuconfig
idf.py build
idf.py flash monitor
```

In `menuconfig`, use **RTSP Ethernet settings** to set an   IP and subnet mask for your LAN.

Connect the board to Ethernet. On a computer on the same subnet, open the URL printed in the serial monitor. With the default IP:

```sh
ffplay -rtsp_transport udp rtsp://<esp-ip>:8554/live
```
## Code architecture

All example source files live in `main/` as a single ESP-IDF component.

`Camera ready queue → Encoder task → H.264 output queue → app_main() → RTSP queue`

[`main.c`](main/main.c) contains two functions that run in separate FreeRTOS tasks:

- **Application entry point — `app_main()`**
  - Creates the encoder task and waits for its ready notification.
  - Starts RTSP with the width, height, and frame rate reported by the encoder task.
  - Reads encoded frames from the output queue, offers them to RTSP, and logs frame stats once per second.

- **Encoder task — `encoder_task()`**
  - Configures the OV5647, initializes capture and encoding, and starts the camera. Then it notifies `app_main()` that the pipeline is ready.
  - Calls `h264_encoder_process_next()` in a loop to take raw camera frames and put encoded frames on the output queue. It does not send frames over the network.

The tasks use these modules:

- **Camera capture — [`mipi_camera.c`](main/mipi_camera.c) / [`mipi_camera.h`](main/mipi_camera.h)**
  - `mipi_camera_init()` sets up CSI, the ISP, and a pool of DMA buffers. The capture callback queues a frame descriptor, not a copy of the pixels.
  - The encoder task calls `mipi_camera_get_frame()` to borrow a `mipi_frame_t` and `mipi_camera_release_frame()` to return its buffer after encoding.

- **H.264 encoding — [`h264_encoder.c`](main/h264_encoder.c) / [`h264_encoder.h`](main/h264_encoder.h)**
  - `h264_encoder_init()` configures the hardware encoder and its output buffers. `h264_encoder_process_next()` takes one raw camera frame, encodes it without copying the input, and queues the resulting `h264_frame_t`.
  - `app_main()` calls `h264_encoder_get_frame()` to take the output. Whoever owns the frame calls `h264_encoder_release_frame()` exactly once to recycle the buffer.

- **Ethernet and RTSP — [`rtsp_connection.c`](main/rtsp_connection.c) / [`rtsp_connection.h`](main/rtsp_connection.h)**
  - `rtsp_connection_start()` starts the Ethernet and RTSP task. `rtsp_connection_offer()` hands off an encoded frame without blocking. It returns `false` if no client is playing or the single-frame queue is full; in that case, `app_main()` releases the frame.
  - If the handoff succeeds, RTSP owns the frame. Its callback copies the encoded bytes into the streaming library's buffer when sending, then releases the encoder buffer.