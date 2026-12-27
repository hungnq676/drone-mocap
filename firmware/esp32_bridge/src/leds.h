// Mocap marker LEDs: WS2812 / NeoPixel strips and 7-LED rings on four GPIOs, driven by the
// S3's four RMT TX channels. All lit LEDs show one colour, red by default; serial command
// "led <r> <g> <b>" changes it (0-255 each, not saved). The colour is sent again every second
// so a strip plugged in later lights up too.
//
// Each GPIO lights a range of its LEDs, saved in NVS ("leds" namespace), so a long strip can be cut
// down to a compact dot for the mocap (a whole 8-LED bar is a streak whose centre shifts when one
// end is hidden):
//   ledpin <gpio> all              every LED (default)
//   ledpin <gpio> last <n> [len]   only the last n of a strip of len LEDs (len default 8)
//   ledpin <gpio> first <n>        only the first n
//   ledpin <gpio> ends [len]       only the first and the last LED of a strip of len LEDs (two dots)
//   ledpin <gpio> off
//   ledid                          light one GPIO at a time, 3 s each, to see which GPIO is which strip
//   leds                           print the settings
#pragma once
#include <Arduino.h>
#include <Preferences.h>

// longest strip; extra data just falls off the end of a shorter strip or ring
static const uint16_t LEDS_PER_PIN = 60;
static const uint8_t LED_ENDS = 1;   // led_mode: first and last LED of a strip of led_count LEDs
#ifdef DRONE2
// second mocap drone, XIAO ESP32-S3: D3 = GPIO4 ring, D2 = GPIO3 rear-right 8-LED bar, D4 = GPIO5 rear-left bar.
// Default (empty NVS): ring all on, each bar only its first and last LED.
static const uint8_t LED_PINS[] = {4, 3, 5};
static const uint8_t LED_DEF_MODE[] = {0, LED_ENDS, LED_ENDS};
static const uint8_t LED_DEF_COUNT[] = {LEDS_PER_PIN, 8, 8};
#else
// XIAO ESP32-S3: D0 = GPIO1, D1 = GPIO2, D8 = GPIO7, D9 = GPIO8
// on the mocap drone: GPIO1 front-right ring, GPIO2 front-left ring, GPIO7 rear-right 8-LED bar, GPIO8 rear-left bar
// (bar LED 0 is the first after the data input)
static const uint8_t LED_PINS[] = {1, 2, 7, 8};
static const uint8_t LED_DEF_MODE[] = {0, 0, 0, 0};
static const uint8_t LED_DEF_COUNT[] = {LEDS_PER_PIN, LEDS_PER_PIN, LEDS_PER_PIN, LEDS_PER_PIN};
#endif
static const uint8_t NUM_LED_PINS = sizeof(LED_PINS);

static uint8_t led_rgb[3] = {150, 0, 0};
static rmt_data_t led_buf[LEDS_PER_PIN * 24];
// lit LEDs per GPIO: indices [led_first, led_first + led_count)
static uint8_t led_first[NUM_LED_PINS];
static uint8_t led_count[NUM_LED_PINS];
static uint8_t led_mode[NUM_LED_PINS];   // 0: the range above; LED_ENDS: LED 0 and LED led_count - 1
static int8_t led_only = -1;  // ledid: index of the only GPIO shown, -1 = all
static uint32_t led_id_t0 = 0;

inline void leds_fill(uint16_t first, uint16_t count, uint8_t mode = 0)
{
	// WS2812 wants GRB, MSB first; 10 MHz ticks: 0 = 0.4 us high + 0.85 us low, 1 = 0.8 + 0.45
	rmt_data_t *b = led_buf;

	for (uint16_t i = 0; i < LEDS_PER_PIN; i++) {
		const bool lit = count && (mode == LED_ENDS ? (i == 0 || i == count - 1) : (i >= first && i < first + count));
		const uint8_t grb[3] = {lit ? led_rgb[1] : (uint8_t)0, lit ? led_rgb[0] : (uint8_t)0, lit ? led_rgb[2] : (uint8_t)0};

		for (uint8_t c = 0; c < 3; c++) {
			for (int bit = 7; bit >= 0; bit--) {
				const bool one = grb[c] & (1 << bit);
				b->level0 = 1;
				b->duration0 = one ? 8 : 4;
				b->level1 = 0;
				b->duration1 = one ? 4 : 8;
				b++;
			}
		}
	}
}

inline void leds_show()
{
	for (uint8_t k = 0; k < NUM_LED_PINS; k++) {
		const bool shown = led_only < 0 || led_only == k;
		leds_fill(led_first[k], shown ? led_count[k] : 0, led_mode[k]);
		rmtWrite(LED_PINS[k], led_buf, LEDS_PER_PIN * 24, RMT_WAIT_FOR_EVER);
	}
}

inline void leds_load()
{
	Preferences p;
	p.begin("leds", true);

	for (uint8_t k = 0; k < NUM_LED_PINS; k++) {
		char key[4] = {'f', (char)('0' + k), 0};
		led_first[k] = p.getUChar(key, 0);
		key[0] = 'n';
		led_count[k] = p.getUChar(key, LED_DEF_COUNT[k]);
		key[0] = 'm';
		led_mode[k] = p.getUChar(key, LED_DEF_MODE[k]);
	}

	p.end();
}

inline void leds_save()
{
	Preferences p;
	p.begin("leds", false);

	for (uint8_t k = 0; k < NUM_LED_PINS; k++) {
		char key[4] = {'f', (char)('0' + k), 0};
		p.putUChar(key, led_first[k]);
		key[0] = 'n';
		p.putUChar(key, led_count[k]);
		key[0] = 'm';
		p.putUChar(key, led_mode[k]);
	}

	p.end();
}

inline void leds_print()
{
	for (uint8_t k = 0; k < NUM_LED_PINS; k++) {
		if (led_count[k] == 0) {
			Serial.printf("GPIO%u: off\n", LED_PINS[k]);
		} else if (led_mode[k] == LED_ENDS) {
			Serial.printf("GPIO%u: ends, LED 0 and %u\n", LED_PINS[k], led_count[k] - 1);
		} else if (led_first[k] == 0 && led_count[k] >= LEDS_PER_PIN) {
			Serial.printf("GPIO%u: all\n", LED_PINS[k]);
		} else {
			Serial.printf("GPIO%u: LED %u..%u\n", LED_PINS[k], led_first[k], led_first[k] + led_count[k] - 1);
		}
	}
}

inline void leds_begin()
{
	leds_load();

	for (uint8_t pin : LED_PINS) {
		if (!rmtInit(pin, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000)) { Serial.printf("led: rmtInit GPIO%u failed\n", pin); }
	}

	leds_show();
}

inline void leds_update()
{
	static uint32_t last = 0;

	if (led_only >= 0 && millis() - led_id_t0 > 3000) {
		// ledid: next GPIO every 3 s, then back to all
		led_id_t0 = millis();
		led_only = led_only + 1 < NUM_LED_PINS ? led_only + 1 : -1;
		Serial.printf(led_only < 0 ? "ledid: done, all on\n" : "ledid: only GPIO%u on\n", led_only < 0 ? 0 : LED_PINS[led_only]);
		last = 0;
	}

	if (millis() - last > 1000) {
		last = millis();
		leds_show();
	}
}

inline void leds_set(int r, int g, int b)
{
	led_rgb[0] = constrain(r, 0, 255);
	led_rgb[1] = constrain(g, 0, 255);
	led_rgb[2] = constrain(b, 0, 255);
	leds_show();
}

// "ledpin ...", "ledid", "leds"; returns false if the line is not an LED command
inline bool leds_command(const String &line)
{
	if (line == "leds") {
		leds_print();
		return true;
	}

	if (line == "ledid") {
		led_only = 0;
		led_id_t0 = millis();
		Serial.printf("ledid: only GPIO%u on\n", LED_PINS[0]);
		leds_show();
		return true;
	}

	if (!line.startsWith("ledpin ")) { return false; }

	char mode[8] = "";
	int pin = -1, n = 0, len = 8;
	const int got = sscanf(line.c_str() + 7, "%d %7s %d %d", &pin, mode, &n, &len);
	int k = -1;

	for (uint8_t i = 0; i < NUM_LED_PINS; i++) {
		if (LED_PINS[i] == pin) { k = i; }
	}

	if (k < 0 || got < 2) {
		Serial.println("ledpin <gpio> all | off | first <n> | last <n> [len] | ends [len]");
		return true;
	}

	const uint8_t old_mode = led_mode[k];
	led_mode[k] = 0;

	if (!strcmp(mode, "all")) {
		led_first[k] = 0;
		led_count[k] = LEDS_PER_PIN;
	} else if (!strcmp(mode, "off")) {
		led_first[k] = 0;
		led_count[k] = 0;
	} else if (!strcmp(mode, "first") && got >= 3) {
		led_first[k] = 0;
		led_count[k] = constrain(n, 0, LEDS_PER_PIN);
	} else if (!strcmp(mode, "ends")) {
		led_mode[k] = LED_ENDS;
		led_first[k] = 0;
		led_count[k] = constrain(got >= 3 ? n : len, 2, LEDS_PER_PIN);
	} else if (!strcmp(mode, "last") && got >= 3) {
		len = constrain(len, 1, LEDS_PER_PIN);
		n = constrain(n, 0, len);
		led_first[k] = len - n;
		led_count[k] = n;
	} else {
		led_mode[k] = old_mode;
		Serial.println("ledpin <gpio> all | off | first <n> | last <n> [len] | ends [len]");
		return true;
	}

	leds_save();
	leds_show();
	leds_print();
	return true;
}
