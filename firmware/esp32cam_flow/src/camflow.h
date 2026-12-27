// Optical flow from the ESP32-S3 camera board (OV2640), measured once per camera frame.
#pragma once

#include <Arduino.h>

struct FlowSample {
	uint64_t time_us;     // capture time of the newer frame
	float dx_rad, dy_rad; // image shift between the two frames as angles (image x = columns, y = rows)
	float dx_px, dy_px;   // same shift in pixels of the working image
	uint32_t dt_us;       // time between the two frames
	uint8_t quality;      // 0 = no usable texture / no clear match, 255 = best
	float texture;        // mean gradient of the working image
	float proc_ms;        // time spent on the flow computation
};

struct CamStats {
	float fps;
	float proc_ms;
	uint32_t frames, dropped;
	uint8_t last_quality;
	float last_dx_px, last_dy_px;
	float sum_dx_px, sum_dy_px; // shift summed since boot / last reset (good-quality frames only)
	bool ok;
	uint16_t sensor_pid;
	uint32_t keyframes;
	char error[48];
};

extern CamStats cam_stats;

// starts the camera and the flow task; samples come out of camflow_pop()
bool camflow_begin(float focal_px);
bool camflow_pop(FlowSample &s);

// copy of the latest working image (W x H, 8-bit gray) for the web page
static constexpr int FLOW_W = 80, FLOW_H = 60;
bool camflow_copy_image(uint8_t *dst);

// "reg <bank> <addr> [value]" reads / writes an OV2640 register (bank 0 = DSP, 1 = sensor),
// "reg16 <addr> [value]" the same for 16-bit register sensors (OV5640),
// "xclk <MHz>" changes the camera clock; returns a reply line
String camflow_command(const char *line);
