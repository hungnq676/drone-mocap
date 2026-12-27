// RC output to the FC as a CRSF receiver (ELRS protocol, ArduPilot auto-detects it on an RCIN port).
// The PC sends the radio's channels over UDP (port RC_UDP_PORT); this sends them on to the FC as
// RC_CHANNELS_PACKED frames at 100 Hz on RC_TX_PIN. No packet from the PC for RC_TIMEOUT_MS: the frames
// stop, the FC sees the radio lost and runs its RC failsafe (FS_THR_ENABLE).
//
// UDP packet: "RC" (2 bytes), sequence (uint16), channel count (uint8), then count x uint16 microseconds,
// little endian.
// Wiring: drone 1 XIAO D6 (GPIO43) -> FC R6 (SERIAL6, RCIN), D7 (GPIO44) <- FC T6 (unused for now);
// drone 2 D6 (GPIO43) -> FC UART3 R, D5 (GPIO6) <- FC UART3 T. Serial command "rcpins <tx> <rx>" changes
// them (saved in NVS, applied after a reboot).
#pragma once
#include <Arduino.h>
#include <AsyncUDP.h>
#include <Preferences.h>

#ifdef DRONE2
static const uint8_t RC_DEF_TX = 43, RC_DEF_RX = 6;
#else
static const uint8_t RC_DEF_TX = 43, RC_DEF_RX = 44;
#endif
static uint8_t RC_TX_PIN = RC_DEF_TX;
static uint8_t RC_RX_PIN = RC_DEF_RX;
static const uint16_t RC_UDP_PORT = 14600;
static const uint32_t RC_TIMEOUT_MS = 300;
static const uint32_t RC_PERIOD_MS = 10;

static AsyncUDP rc_udp;
static volatile uint16_t rc_us[16];
static volatile uint32_t rc_last_rx = 0;
static uint32_t rc_frames = 0, rc_packets = 0;
static uint16_t rc_seq = 0;

static uint8_t crsf_crc8(const uint8_t *p, uint8_t n)
{
	uint8_t crc = 0;

	for (uint8_t i = 0; i < n; i++) {
		crc ^= p[i];

		for (uint8_t b = 0; b < 8; b++) { crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : crc << 1; }
	}

	return crc;
}

static void rc_task(void *);

inline void rc_begin()
{
	for (auto &v : rc_us) { v = 1500; }

	Preferences p;
	p.begin("rc", true);
	RC_TX_PIN = p.getUChar("tx", RC_DEF_TX);
	RC_RX_PIN = p.getUChar("rx", RC_DEF_RX);
	p.end();
	Serial1.begin(420000, SERIAL_8N1, RC_RX_PIN, RC_TX_PIN);

	xTaskCreatePinnedToCore(rc_task, "rc_out", 3072, nullptr, 5, nullptr, 1);

	if (rc_udp.listen(RC_UDP_PORT)) {
		rc_udp.onPacket([](AsyncUDPPacket pkt) {
			const uint8_t *d = pkt.data();
			const size_t len = pkt.length();

			if (len < 5 || d[0] != 'R' || d[1] != 'C') { return; }

			const uint8_t n = d[4];

			if (n > 16 || len < 5 + 2u * n) { return; }

			for (uint8_t i = 0; i < n; i++) { rc_us[i] = d[5 + 2 * i] | (d[6 + 2 * i] << 8); }

			rc_seq = d[2] | (d[3] << 8);
			rc_packets++;
			rc_last_rx = millis();
		});
	}
}

static void rc_send_frame()
{
	const uint32_t now = millis();

	if (!rc_last_rx || now - rc_last_rx > RC_TIMEOUT_MS) { return; }   // PC silent: let the FC fail safe

	// 16 channels x 11 bits; CRSF value 172..1811 = 988..2012 us (992 = 1500 us)
	uint8_t f[26] = {0xC8, 24, 0x16};
	uint32_t acc = 0;
	uint8_t bits = 0, k = 3;

	for (uint8_t i = 0; i < 16; i++) {
		const int us = constrain((int)rc_us[i], 988, 2012);
		const uint32_t v = (uint32_t)((us - 1500) * 8 / 5 + 992) & 0x7FF;
		acc |= v << bits;
		bits += 11;

		while (bits >= 8) {
			f[k++] = acc & 0xFF;
			acc >>= 8;
			bits -= 8;
		}
	}

	f[25] = crsf_crc8(f + 2, 23);
	Serial1.write(f, sizeof(f));
	rc_frames++;
}

// own task: the frames keep their 100 Hz even when loop() stalls (web page, WiFi reconnect, USB)
static void rc_task(void *)
{
	TickType_t wake = xTaskGetTickCount();

	for (;;) {
		rc_send_frame();
		vTaskDelayUntil(&wake, pdMS_TO_TICKS(RC_PERIOD_MS));
	}
}

inline void rc_update() {}

// "rcpins <tx> <rx>": RC output pins, saved, used after a reboot; returns false if not this command
inline bool rc_command(const String &line)
{
	int tx, rx;

	if (!line.startsWith("rcpins")) { return false; }

	if (sscanf(line.c_str() + 6, "%d %d", &tx, &rx) == 2) {
		Preferences p;
		p.begin("rc", false);
		p.putUChar("tx", tx);
		p.putUChar("rx", rx);
		p.end();
		Serial.printf("rc pins tx GPIO%d rx GPIO%d saved, reboot to apply\n", tx, rx);
	} else {
		Serial.printf("rc pins tx GPIO%u rx GPIO%u\n", RC_TX_PIN, RC_RX_PIN);
	}

	return true;
}

// fields for /status
inline String rc_status_json()
{
	const uint32_t now = millis();
	return ",\"rc_out\":{\"tx_pin\":" + String(RC_TX_PIN) + ",\"packets\":" + String(rc_packets) + ",\"frames\":" + String(rc_frames) +
	       ",\"age_ms\":" + String(rc_last_rx ? now - rc_last_rx : -1) + ",\"ch1_4\":[" + String(rc_us[0]) + "," +
	       String(rc_us[1]) + "," + String(rc_us[2]) + "," + String(rc_us[3]) + "]}";
}
