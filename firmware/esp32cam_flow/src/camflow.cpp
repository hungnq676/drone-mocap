// Optical flow on an ESP32-S3 camera board (OV2640).
//
// Each frame: 160x120 gray from the camera -> 2x2 average -> 80x60 working image.
// The shift between the previous and the current working image is found by block matching
// (sum of absolute differences, SAD) in two levels:
//   coarse: 40x30 half images, every shift within +-SEARCH half-px
//   fine:   80x60 images, the 5x5 shifts around twice the coarse best
// The fine best is refined to sub-pixel with a parabola through its neighbours, and the
// pixel shift is turned into an angle with the focal length in pixels.
//
// Tracking against a keyframe: instead of matching each frame against the previous one (where the
// sub-pixel error of every frame adds up), each frame is matched against a stored keyframe,
// searching +-KEY_SEARCH px around the shift predicted from the last two frames. The flow of a
// frame is the change of that shift, so while the camera stays within KEY_MAX px of the keyframe
// the summed position does not drift. A new keyframe is taken when the shift gets larger than
// KEY_MAX or the match is lost; only then the two-level frame-to-frame match above is used.
//
// OV5640 fast mode: only a 1344x992 window in the middle of the sensor is read (binned 2x2,
// then scaled to 160x120), with the internal clock doubled and the exposure capped below one
// frame: ~75 fps and less motion blur, for half the field of view.
//
// Quality (0..255) combines how textured the image is and how clearly the best shift
// stands out from the best candidate that is not its neighbour (a repeated pattern or a
// blank floor gives a second minimum almost as low). A best shift on the edge of the search range
// means the real motion was probably larger than the search, so quality is cut.

#pragma GCC optimize("O3")

#include "camflow.h"

#include <esp_camera.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

// ESP32-S3 camera boards (Freenove / GOOUUU ESP32-S3-CAM, same as ESP32-S3-EYE)
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM    8
#define Y3_GPIO_NUM    9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

static constexpr int HW = FLOW_W / 2, HH = FLOW_H / 2;
static constexpr int SEARCH = 4;                 // +- px searched in the half image (+-9 px full)
static constexpr int NS = 2 * SEARCH + 1;
static constexpr float MIN_TEXTURE = 1.5f;       // mean |gradient| below this = blank floor
static constexpr int KEY_SEARCH = 3;             // +- px around the predicted shift
static constexpr float KEY_MAX = 8.f;            // px from the keyframe before a new one is taken
static constexpr uint8_t KEY_MIN_QUALITY = 60;

CamStats cam_stats{};

static QueueHandle_t queue;
static SemaphoreHandle_t img_mutex;
static uint8_t img[2][FLOW_W * FLOW_H];
static uint8_t half[2][HW * HH];
static int cur = 0;
static float focal = 60.f;
static uint8_t key[FLOW_W * FLOW_H];

static bool camera_init()
{
	camera_config_t c{};
	c.ledc_channel = LEDC_CHANNEL_0;
	c.ledc_timer = LEDC_TIMER_0;
	c.pin_d0 = Y2_GPIO_NUM;
	c.pin_d1 = Y3_GPIO_NUM;
	c.pin_d2 = Y4_GPIO_NUM;
	c.pin_d3 = Y5_GPIO_NUM;
	c.pin_d4 = Y6_GPIO_NUM;
	c.pin_d5 = Y7_GPIO_NUM;
	c.pin_d6 = Y8_GPIO_NUM;
	c.pin_d7 = Y9_GPIO_NUM;
	c.pin_xclk = XCLK_GPIO_NUM;
	c.pin_pclk = PCLK_GPIO_NUM;
	c.pin_vsync = VSYNC_GPIO_NUM;
	c.pin_href = HREF_GPIO_NUM;
	c.pin_sccb_sda = SIOD_GPIO_NUM;
	c.pin_sccb_scl = SIOC_GPIO_NUM;
	c.pin_pwdn = PWDN_GPIO_NUM;
	c.pin_reset = RESET_GPIO_NUM;
	c.xclk_freq_hz = 20000000;
	c.pixel_format = PIXFORMAT_GRAYSCALE;
	c.frame_size = FRAMESIZE_QQVGA;              // 160x120
	c.fb_count = 2;
	c.fb_location = CAMERA_FB_IN_DRAM;
	c.grab_mode = CAMERA_GRAB_LATEST;

	const esp_err_t err = esp_camera_init(&c);

	if (err != ESP_OK) {
		snprintf(cam_stats.error, sizeof(cam_stats.error), "camera init 0x%x", err);
		return false;
	}

	sensor_t *sen = esp_camera_sensor_get();
	cam_stats.sensor_pid = sen->id.PID;

	if (sen->id.PID == OV5640_PID) {
		// window x 640..1983, y 480..1471, offsets 16/8, HTS 2060 (as the driver), VTS 520, out 160x120
		sen->set_res_raw(sen, 640, 480, 1983, 1471, 16, 8, 2060, 520, FLOW_W * 2, FLOW_H * 2, true, true);
		sen->set_reg(sen, 0x3036, 0xff, 0x28);   // PLL multiplier 20 -> 40
		sen->set_reg(sen, 0x3a02, 0xff, 0x01);   // max exposure 504 lines (< VTS) at 60 Hz ...
		sen->set_reg(sen, 0x3a03, 0xff, 0xf8);
		sen->set_reg(sen, 0x3a14, 0xff, 0x01);   // ... and 50 Hz
		sen->set_reg(sen, 0x3a15, 0xff, 0xf8);
	}

	return true;
}

// 2x2 (or larger) box average of the camera frame into the working image
static void downsample(const camera_fb_t *fb, uint8_t *dst)
{
	const int fx = fb->width / FLOW_W, fy = fb->height / FLOW_H;
	const int n = fx * fy;

	for (int y = 0; y < FLOW_H; y++) {
		for (int x = 0; x < FLOW_W; x++) {
			int sum = 0;

			for (int j = 0; j < fy; j++) {
				const uint8_t *row = fb->buf + (y * fy + j) * fb->width + x * fx;

				for (int i = 0; i < fx; i++) { sum += row[i]; }
			}

			dst[y * FLOW_W + x] = sum / n;
		}
	}
}

static float mean_of(const uint8_t *a)
{
	uint32_t s = 0;

	for (int i = 0; i < FLOW_W * FLOW_H; i++) { s += a[i]; }

	return (float)s / (FLOW_W * FLOW_H);
}

static float texture_of(const uint8_t *a)
{
	uint32_t s = 0;

	for (int y = 1; y < FLOW_H; y++) {
		for (int x = 1; x < FLOW_W; x++) {
			const int p = y * FLOW_W + x;
			s += abs(a[p] - a[p - 1]) + abs(a[p] - a[p - FLOW_W]);
		}
	}

	return (float)s / ((FLOW_W - 1) * (FLOW_H - 1));
}

// sub-pixel offset of the minimum of a parabola through (-1, a), (0, b), (1, c)
static float parabola(float a, float b, float c)
{
	const float d = a - 2.f * b + c;
	return d > 0.f ? 0.5f * (a - c) / d : 0.f;
}

static void halve(const uint8_t *src, uint8_t *dst)
{
	for (int y = 0; y < HH; y++) {
		const uint8_t *r0 = src + 2 * y * FLOW_W, *r1 = r0 + FLOW_W;

		for (int x = 0; x < HW; x++) {
			dst[y * HW + x] = (r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1]) >> 2;
		}
	}
}

// SAD of now(x) against prev(x - (sx, sy)) over the window that stays inside both images
// for any shift up to +-margin
static uint32_t sad_at(const uint8_t *prev, const uint8_t *now, int w, int h, int margin, int sx, int sy, int bias)
{
	uint32_t s = 0;

	for (int y = margin; y < h - margin; y++) {
		const uint8_t *a = now + y * w;
		const uint8_t *b = prev + (y - sy) * w - sx;

		for (int x = margin; x < w - margin; x++) {
			s += abs(a[x] - b[x] - bias);
		}
	}

	return s;
}

// shift d (px of the 80x60 image) such that now(x) ~ prev(x - d); returns quality 0..255
static uint8_t match(int p, int c, float &dx, float &dy)
{
	const int bias = (int)lroundf(mean_of(img[c]) - mean_of(img[p]));   // ignore auto-exposure steps

	// coarse
	static uint32_t sad[NS][NS];
	uint32_t best = UINT32_MAX;
	int bx = 0, by = 0;

	for (int sy = -SEARCH; sy <= SEARCH; sy++) {
		for (int sx = -SEARCH; sx <= SEARCH; sx++) {
			const uint32_t s = sad_at(half[p], half[c], HW, HH, SEARCH, sx, sy, bias);
			sad[sy + SEARCH][sx + SEARCH] = s;

			if (s < best) { best = s; bx = sx; by = sy; }
		}
	}

	uint32_t second = UINT32_MAX;

	for (int sy = -SEARCH; sy <= SEARCH; sy++) {
		for (int sx = -SEARCH; sx <= SEARCH; sx++) {
			if (abs(sx - bx) > 1 || abs(sy - by) > 1) { second = min(second, sad[sy + SEARCH][sx + SEARCH]); }
		}
	}

	const bool edge = abs(bx) == SEARCH || abs(by) == SEARCH;
	float q = second > 0 ? 1.f - (float)best / second : 0.f;   // 0 = second minimum as good as the best
	q = constrain(q * 2.f, 0.f, 1.f) * 255.f;

	// fine: 5x5 around the coarse result, so the best has neighbours on both sides for the parabola
	constexpr int F = 2, M = 2 * SEARCH + F;
	uint32_t f[2 * F + 1][2 * F + 1];
	uint32_t fbest = UINT32_MAX;
	int fx = 0, fy = 0;

	for (int j = -F; j <= F; j++) {
		for (int i = -F; i <= F; i++) {
			const uint32_t v = sad_at(img[p], img[c], FLOW_W, FLOW_H, M, 2 * bx + i, 2 * by + j, bias);
			f[j + F][i + F] = v;

			if (v < fbest) { fbest = v; fx = i; fy = j; }
		}
	}

	dx = 2 * bx + fx;
	dy = 2 * by + fy;
	const int cx = fx + F, cy = fy + F;

	if (cx > 0 && cx < 2 * F) { dx += parabola(f[cy][cx - 1], f[cy][cx], f[cy][cx + 1]); }

	if (cy > 0 && cy < 2 * F) { dy += parabola(f[cy - 1][cx], f[cy][cx], f[cy + 1][cx]); }

	return edge ? (uint8_t)(q / 4) : (uint8_t)q;
}

// shift (px) of now against the keyframe, searched around pred; false when the match is not trusted
static bool match_key(const uint8_t *now, float pdx, float pdy, float &dx, float &dy, uint8_t &quality)
{
	constexpr int R = KEY_SEARCH, NR = 2 * R + 1;
	const int px = (int)lroundf(pdx), py = (int)lroundf(pdy);
	const int margin = max(abs(px), abs(py)) + R + 1;

	if (margin > 16) { return false; }

	const int bias = (int)lroundf(mean_of(now) - mean_of(key));
	uint32_t sad[NR][NR];
	uint32_t best = UINT32_MAX;
	int bx = 0, by = 0;

	for (int j = -R; j <= R; j++) {
		for (int i = -R; i <= R; i++) {
			const uint32_t v = sad_at(key, now, FLOW_W, FLOW_H, margin, px + i, py + j, bias);
			sad[j + R][i + R] = v;

			if (v < best) { best = v; bx = i; by = j; }
		}
	}

	uint32_t second = UINT32_MAX;

	for (int j = 0; j < NR; j++) {
		for (int i = 0; i < NR; i++) {
			if (abs(i - R - bx) > 1 || abs(j - R - by) > 1) { second = min(second, sad[j][i]); }
		}
	}

	float q = second > 0 ? 1.f - (float)best / second : 0.f;
	quality = (uint8_t)(constrain(q * 2.f, 0.f, 1.f) * 255.f);

	if (abs(bx) == R || abs(by) == R || quality < KEY_MIN_QUALITY) { return false; }

	const int cx = bx + R, cy = by + R;
	dx = px + bx + parabola(sad[cy][cx - 1], sad[cy][cx], sad[cy][cx + 1]);
	dy = py + by + parabola(sad[cy - 1][cx], sad[cy][cx], sad[cy + 1][cx]);
	return true;
}

static void flow_task(void *)
{
	int64_t last_us = 0, fps_t0 = esp_timer_get_time();
	uint32_t fps_frames = 0;
	bool have_prev = false;
	bool have_key = false;
	float kx = 0, ky = 0, kx_prev = 0, ky_prev = 0;    // shift against the keyframe, this and last frame

	for (;;) {
		camera_fb_t *fb = esp_camera_fb_get();

		if (!fb) {
			vTaskDelay(1);
			continue;
		}

		const int64_t t_us = (int64_t)fb->timestamp.tv_sec * 1000000 + fb->timestamp.tv_usec;
		const int64_t p0 = esp_timer_get_time();
		const int next = cur ^ 1;

		xSemaphoreTake(img_mutex, portMAX_DELAY);
		downsample(fb, img[next]);
		halve(img[next], half[next]);
		cur = next;
		xSemaphoreGive(img_mutex);
		esp_camera_fb_return(fb);

		cam_stats.frames++;
		fps_frames++;

		if (have_prev) {
			FlowSample s{};
			s.time_us = esp_timer_get_time();
			s.dt_us = (uint32_t)(t_us - last_us);
			float nx, ny;
			uint8_t q;

			if (have_key && match_key(img[cur], 2 * kx - kx_prev, 2 * ky - ky_prev, nx, ny, q)) {
				s.dx_px = nx - kx;
				s.dy_px = ny - ky;
				s.quality = q;
				kx_prev = kx;
				ky_prev = ky;
				kx = nx;
				ky = ny;

			} else {
				// lost or no keyframe yet: frame-to-frame match, and this frame becomes the keyframe
				s.quality = match(cur ^ 1, cur, s.dx_px, s.dy_px);
				have_key = false;
			}

			if (!have_key || fabsf(kx) > KEY_MAX || fabsf(ky) > KEY_MAX) {
				memcpy(key, img[cur], sizeof(key));
				have_key = true;
				// keep the velocity for the next prediction
				kx_prev = -s.dx_px;
				ky_prev = -s.dy_px;
				kx = ky = 0;
				cam_stats.keyframes++;
			}

			s.texture = texture_of(img[cur]);

			if (s.texture < MIN_TEXTURE) { s.quality = 0; }

			s.dx_rad = atanf(s.dx_px / focal);
			s.dy_rad = atanf(s.dy_px / focal);
			s.proc_ms = (esp_timer_get_time() - p0) * 1e-3f;

			cam_stats.proc_ms = s.proc_ms;
			cam_stats.last_quality = s.quality;
			cam_stats.last_dx_px = s.dx_px;
			cam_stats.last_dy_px = s.dy_px;

			if (s.quality > 50) {
				cam_stats.sum_dx_px += s.dx_px;
				cam_stats.sum_dy_px += s.dy_px;
			}

			if (xQueueSend(queue, &s, 0) != pdTRUE) { cam_stats.dropped++; }
		}

		have_prev = true;
		last_us = t_us;
		vTaskDelay(1);                                  // let IDLE0 feed the watchdog

		const int64_t now = esp_timer_get_time();

		if (now - fps_t0 >= 1000000) {
			cam_stats.fps = fps_frames * 1e6f / (now - fps_t0);
			fps_frames = 0;
			fps_t0 = now;
		}
	}
}

bool camflow_begin(float focal_px)
{
	focal = focal_px;
	queue = xQueueCreate(16, sizeof(FlowSample));
	img_mutex = xSemaphoreCreateMutex();

	if (!camera_init()) {
		return false;
	}

	cam_stats.ok = true;
	// core 0 at low priority: WiFi (higher priority) preempts it, loop() keeps core 1 to itself
	xTaskCreatePinnedToCore(flow_task, "flow", 8192, nullptr, 1, nullptr, 0);
	return true;
}

bool camflow_pop(FlowSample &s)
{
	return queue && xQueueReceive(queue, &s, 0) == pdTRUE;
}

bool camflow_copy_image(uint8_t *dst)
{
	if (!cam_stats.ok) { return false; }

	xSemaphoreTake(img_mutex, portMAX_DELAY);
	memcpy(dst, img[cur], sizeof(img[0]));
	xSemaphoreGive(img_mutex);
	return true;
}

String camflow_command(const char *line)
{
	sensor_t *sen = esp_camera_sensor_get();

	if (!sen) { return "no camera"; }

	if (!strncmp(line, "reg id", 6)) {
		return String("reg id PID 0x") + String(sen->id.PID, HEX) + " VER 0x" + String(sen->id.VER, HEX)
		       + " MIDH 0x" + String(sen->id.MIDH, HEX) + " MIDL 0x" + String(sen->id.MIDL, HEX)
		       + " xclk " + sen->xclk_freq_hz;
	}

	int r16, v16;
	const int n16 = sscanf(line, "reg16 %i %i", &r16, &v16);

	if (n16 >= 1) {
		if (n16 == 2) { sen->set_reg(sen, r16, 0xff, v16); }

		return String("reg16 0x") + String(r16, HEX) + " = 0x" + String(sen->get_reg(sen, r16, 0xff), HEX);
	}

	int bank, addr, val, mhz;
	const int n = sscanf(line, "reg %i %i %i", &bank, &addr, &val);

	if (n >= 2) {
		const int reg = (bank << 8) | addr;

		if (n == 3) { sen->set_reg(sen, reg, 0xff, val); }

		return String("reg ") + bank + " 0x" + String(addr, HEX) + " = 0x" + String(sen->get_reg(sen, reg, 0xff), HEX);
	}

	if (sscanf(line, "xclk %i", &mhz) == 1) {
		return String("xclk ") + mhz + " MHz: " + sen->set_xclk(sen, LEDC_TIMER_0, mhz);
	}

	return "?";
}
