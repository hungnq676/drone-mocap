// DroneBridge-style MAVLink WiFi bridge for ESP32-WROOM-32, updatable over the air.
//
// FC UART <-> WiFi:
//   UDP  : sends to every ground station that talked to us (port 14555 by default),
//          or broadcasts to port 14550 while nobody did. QGroundControl auto-connects.
//   TCP  : server on port 5760 (QGC "TCP" link), up to 2 clients.
//   UART bytes are cut into whole MAVLink v1/v2 frames before they go on WiFi.
//
// WiFi: joins the saved network. It opens its own access point (http://192.168.4.1) when
//       - the saved network is not in range at boot (e.g. flying outdoors), or joining fails within 20 s
//       - the connection is lost for 30 s
//       - the RC switch channel (RC_CHANNELS from the FC, default ch9) is high; low goes back to the network
//       so the web page (settings + OTA) is always reachable without touching the chip.
//
// Web page (http://<ip>/): live status, settings (saved in NVS), firmware upload (OTA).
//
// ESP32-S3 build also drives the mocap marker LEDs on D0 D1 D8 D9 (leds.h).

#include <Arduino.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <AsyncUDP.h>
#include <driver/gpio.h>

#if CONFIG_IDF_TARGET_ESP32S3
#include "leds.h"
#include "rc_out.h"
#endif

#ifndef DEFAULT_BAUD
#define DEFAULT_BAUD 115200
#endif
#ifndef DEFAULT_RX_PIN
#define DEFAULT_RX_PIN 16
#define DEFAULT_TX_PIN 17
#endif

// ---------- settings ----------

struct Config {
	uint8_t wifi_mode;       // 0 = access point, 1 = join network (AP fallback)
	String sta_ssid, sta_pass;
	String ap_ssid, ap_pass;
	uint8_t ap_channel;
	uint8_t rx_pin, tx_pin;
	uint32_t baud;
	uint16_t gcs_port;       // ground station UDP port (QGC listens on 14550)
	uint16_t local_port;     // our UDP port
	uint16_t tcp_port;
	String hostname;
	uint8_t ap_switch_ch;    // RC channel that forces AP mode when high, 0 = off
	uint8_t tx_power;        // WiFi TX power in 0.25 dBm (wifi_power_t), 0 = default
};

Config cfg;
Preferences prefs;

void load_config()
{
	prefs.begin("bridge", true);
	cfg.wifi_mode = prefs.getUChar("wmode", 1);
	cfg.sta_ssid = prefs.getString("sssid", "PTIT-LAB");
	cfg.sta_pass = prefs.getString("spass", "");
	cfg.ap_ssid = prefs.getString("assid", "DroneBridge-OTA");
	cfg.ap_pass = prefs.getString("apass", "dronebridge");
	cfg.ap_channel = prefs.getUChar("ach", 6);
	cfg.rx_pin = prefs.getUChar("rx", DEFAULT_RX_PIN);
	cfg.tx_pin = prefs.getUChar("tx", DEFAULT_TX_PIN);
	cfg.baud = prefs.getUInt("baud", DEFAULT_BAUD);
	cfg.gcs_port = prefs.getUShort("gport", 14550);
	cfg.local_port = prefs.getUShort("lport", 14555);
	cfg.tcp_port = prefs.getUShort("tport", 5760);
	cfg.hostname = prefs.getString("host", "drone");
	cfg.ap_switch_ch = prefs.getUChar("apsw", 9);
	cfg.tx_power = prefs.getUChar("txp", WIFI_POWER_11dBm);
	prefs.end();
}

void save_config()
{
	prefs.begin("bridge", false);
	prefs.putUChar("wmode", cfg.wifi_mode);
	prefs.putString("sssid", cfg.sta_ssid);
	prefs.putString("spass", cfg.sta_pass);
	prefs.putString("assid", cfg.ap_ssid);
	prefs.putString("apass", cfg.ap_pass);
	prefs.putUChar("ach", cfg.ap_channel);
	prefs.putUChar("rx", cfg.rx_pin);
	prefs.putUChar("tx", cfg.tx_pin);
	prefs.putUInt("baud", cfg.baud);
	prefs.putUShort("gport", cfg.gcs_port);
	prefs.putUShort("lport", cfg.local_port);
	prefs.putUShort("tport", cfg.tcp_port);
	prefs.putString("host", cfg.hostname);
	prefs.putUChar("apsw", cfg.ap_switch_ch);
	prefs.putUChar("txp", cfg.tx_power);
	prefs.end();
}

// GPIO43/44 are UART0 TX/RX after boot (the ROM drives 43 as an output), so detach a pin before using
// it for the FC link
void free_pin(int pin)
{
	if (pin >= 0) { gpio_reset_pin((gpio_num_t)pin); }
}

// ---------- state ----------

WebServer server(80);
// UDP runs on AsyncUDP: packets from the GCS are handled in the network task as they arrive.
// (With WiFiUDP polled from loop(), most GCS packets were dropped while loop() was busy sending.)
AsyncUDP udp;
portMUX_TYPE udp_clients_mux = portMUX_INITIALIZER_UNLOCKED;
WiFiServer *tcp_server = nullptr;
WiFiClient tcp_clients[2];

struct UdpClient {
	IPAddress ip;
	uint16_t port;
	uint32_t last_ms;
};
UdpClient udp_clients[4];

bool ap_mode = false;
const char *ap_reason = "";      // why we are in AP mode (shown on the web page)
uint32_t ap_since = 0;           // AP started at (ms)
bool sta_joining = false;        // STA started from loop(), waiting for the connection
uint32_t sta_join_start = 0;
uint32_t sta_lost_since = 0;

// RC switch from RC_CHANNELS (debounced)
uint16_t rc_switch_us = 0;
uint32_t rc_switch_ms = 0;       // when rc_switch_us was last received
int8_t rc_switch_state = -1;     // -1 unknown, 0 low, 1 high
uint32_t rc_switch_change_ms = 0;

bool restart_pending = false;
uint32_t restart_at = 0;

struct Stats {
	uint32_t uart_rx, uart_tx;     // bytes from / to the FC
	uint32_t frames, frame_errors; // MAVLink frames from the FC, bytes skipped while out of sync
	uint32_t fc_heartbeats;
	uint32_t fc_last_hb_ms;
	uint8_t fc_sysid, fc_autopilot;
	uint32_t uart_err[6];          // indexed by hardwareSerial_error_t
	uint32_t param_values;         // PARAM_VALUE frames from the FC (for the uart link test)
} st{};

// ---------- MAVLink framing (FC -> WiFi) ----------

uint8_t frame[280];
uint16_t frame_len = 0, frame_need = 0;

uint8_t out_buf[1400];
uint16_t out_len = 0;
uint32_t out_first_ms = 0;

void send_to_gcs(const uint8_t *data, size_t len)
{
	bool sent_udp = false;
	const uint32_t now = millis();

	UdpClient clients[4];
	portENTER_CRITICAL(&udp_clients_mux);
	memcpy(clients, udp_clients, sizeof(clients));
	portEXIT_CRITICAL(&udp_clients_mux);

	for (auto &c : clients) {
		if (c.port && now - c.last_ms < 10000) {
			udp.writeTo(data, len, c.ip, c.port);
			sent_udp = true;
		}
	}

	if (!sent_udp) {
		IPAddress bcast = ap_mode ? IPAddress(192, 168, 4, 255) : WiFi.broadcastIP();
		udp.writeTo(data, len, bcast, cfg.gcs_port);
	}

	for (auto &c : tcp_clients) {
		if (c && c.connected()) {
			c.write(data, len);
		}
	}
}

void flush_out()
{
	if (out_len) {
		extern uint32_t flush_max_us;
		const uint32_t t0 = micros();
		send_to_gcs(out_buf, out_len);
		out_len = 0;
		flush_max_us = max(flush_max_us, micros() - t0);
	}
}

void on_frame(const uint8_t *f, uint16_t len)
{
	st.frames++;

	// heartbeat from the autopilot (msgid 0, component 1)
	const bool v2 = f[0] == 0xFD;
	const uint32_t msgid = v2 ? (f[7] | (f[8] << 8) | (f[9] << 16)) : f[5];
	const uint8_t sysid = v2 ? f[5] : f[3];
	const uint8_t compid = v2 ? f[6] : f[4];
	const uint8_t *payload = f + (v2 ? 10 : 6);

	if (msgid == 22) { st.param_values++; }

	if (msgid == 0 && compid == 1) {
		st.fc_heartbeats++;
		st.fc_last_hb_ms = millis();
		st.fc_sysid = sysid;
		st.fc_autopilot = payload[5];
	}

	// RC_CHANNELS: u32 time_boot_ms, u16 chan1..chan18 (MAVLink 2 trims trailing zero bytes)
	if (msgid == 65 && cfg.ap_switch_ch >= 1 && cfg.ap_switch_ch <= 18) {
		const uint8_t payload_len = f[1];
		const uint8_t off = 4 + 2 * (cfg.ap_switch_ch - 1);
		rc_switch_us = (off + 1 < payload_len) ? (payload[off] | (payload[off + 1] << 8)) : 0;
		rc_switch_ms = millis();
	}

	if (out_len + len > sizeof(out_buf)) {
		flush_out();
	}

	if (out_len == 0) {
		out_first_ms = millis();
	}

	memcpy(out_buf + out_len, f, len);
	out_len += len;
}

void parse_uart_byte(uint8_t c)
{
	if (frame_len == 0) {
		if (c != 0xFD && c != 0xFE) {
			st.frame_errors++;
			return;
		}

		frame[frame_len++] = c;
		frame_need = 0;
		return;
	}

	frame[frame_len++] = c;

	if (frame_len == 3 && frame[0] == 0xFE) {
		frame_need = frame[1] + 8;           // stx len seq sys comp msg payload crc2

	} else if (frame_len == 3 && frame[0] == 0xFD) {
		frame_need = frame[1] + 12 + ((frame[2] & 0x01) ? 13 : 0); // + signature

	}

	if (frame_need && frame_len >= frame_need) {
		on_frame(frame, frame_len);
		frame_len = 0;

	} else if (frame_len >= sizeof(frame)) {
		st.frame_errors += frame_len;
		frame_len = 0;
	}
}

// ---------- WiFi ----------

void start_ap(const char *reason)
{
	ap_mode = true;
	ap_reason = reason;
	ap_since = millis();
	sta_joining = false;
	WiFi.disconnect(true);
	WiFi.mode(WIFI_AP);
	WiFi.softAP(cfg.ap_ssid.c_str(), cfg.ap_pass.length() >= 8 ? cfg.ap_pass.c_str() : nullptr, cfg.ap_channel);
	Serial.printf("AP %s (%s)  http://%s\n", cfg.ap_ssid.c_str(), reason, WiFi.softAPIP().toString().c_str());
}

// non-blocking: loop() watches the result
void start_sta()
{
	ap_mode = false;
	ap_reason = "";
	WiFi.softAPdisconnect(true);
	WiFi.mode(WIFI_STA);
	WiFi.setSleep(false); // modem sleep adds 100+ ms latency
	WiFi.begin(cfg.sta_ssid.c_str(), cfg.sta_pass.c_str());
	// small S3 boards often fail to associate at full TX power (antenna mismatch / supply droop)
	if (cfg.tx_power) { WiFi.setTxPower((wifi_power_t)cfg.tx_power); }
	sta_joining = true;
	sta_join_start = millis();
	sta_lost_since = 0;
}

bool sta_network_in_range()
{
	WiFi.mode(WIFI_STA);
	const int n = WiFi.scanNetworks();

	for (int i = 0; i < n; i++) {
		if (WiFi.SSID(i) == cfg.sta_ssid) {
			Serial.printf("found %s RSSI %d dBm ch %d\n", cfg.sta_ssid.c_str(), WiFi.RSSI(i), WiFi.channel(i));
			WiFi.scanDelete();
			return true;
		}
	}

	WiFi.scanDelete();
	return false;
}

void start_wifi()
{
	WiFi.setHostname(cfg.hostname.c_str());

	if (cfg.wifi_mode == 0 || cfg.sta_ssid.isEmpty()) {
		start_ap("AP mode set");

	} else if (!sta_network_in_range()) {
		start_ap("network not in range");

	} else {
		start_sta();
	}
}

void wifi_update()
{
	const uint32_t now = millis();

	// RC switch, debounced over 1 s; ignored when RC_CHANNELS stops coming
	if (cfg.ap_switch_ch && rc_switch_us && now - rc_switch_ms < 2000) {
		const int8_t s = rc_switch_us > 1700 ? 1 : (rc_switch_us < 1300 ? 0 : rc_switch_state);

		if (s != rc_switch_state) {
			// the first reading only matters when it asks for AP; a low switch at boot keeps the boot choice
			rc_switch_change_ms = (rc_switch_state == -1 && s == 0) ? 0 : now;
			rc_switch_state = s;

		} else if (rc_switch_change_ms && now - rc_switch_change_ms > 1000) {
			rc_switch_change_ms = 0;

			if (s == 1 && !ap_mode) {
				start_ap("RC switch");

			} else if (s == 0 && ap_mode && cfg.wifi_mode == 1 && !cfg.sta_ssid.isEmpty()) {
				start_sta();
			}
		}
	}

	if (ap_mode) {
		// fell back to AP because the network was lost or not found: try the network again every minute
		// while nobody uses the AP (before, only a reboot brought it back and the drone stayed offline)
		const bool fallback = !strcmp(ap_reason, "network lost") || !strcmp(ap_reason, "could not join network") ||
				      !strcmp(ap_reason, "network not in range");
		if (fallback && cfg.wifi_mode == 1 && !cfg.sta_ssid.isEmpty() && WiFi.softAPgetStationNum() == 0 &&
		    now - ap_since > 60000) {
			Serial.println("AP: trying the network again");
			start_sta();
		}
		return;
	}

	if (sta_joining) {
		if (WiFi.status() == WL_CONNECTED) {
			sta_joining = false;
			Serial.printf("WiFi %s  http://%s\n", cfg.sta_ssid.c_str(), WiFi.localIP().toString().c_str());

			// mDNS only once the network is up: starting it earlier crashes the mDNS task on a mode change
			static bool mdns_started = false;

			if (!mdns_started && MDNS.begin(cfg.hostname.c_str())) {
				MDNS.addService("http", "tcp", 80);
				mdns_started = true;
			}

		} else if (now - sta_join_start > 20000) {
			start_ap("could not join network");
		}

		return;
	}

	if (WiFi.status() != WL_CONNECTED) {
		if (!sta_lost_since) {
			sta_lost_since = now;

		} else if (now - sta_lost_since > 30000) {
			start_ap("network lost");
		}

	} else {
		sta_lost_since = 0;
	}
}

// ---------- web ----------

static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Drone MAVLink bridge</title>
<style>body{font:15px system-ui;background:#111827;color:#e5e7eb;max-width:620px;margin:24px auto;padding:12px}section{background:#1f2937;padding:18px 22px;border-radius:12px;margin-bottom:16px}h1{font-size:22px}h2{font-size:17px;margin-top:0}label{display:block;margin:8px 0 2px;color:#9ca3af}input,select{width:100%;box-sizing:border-box;padding:8px;background:#111827;color:#e5e7eb;border:1px solid #374151;border-radius:6px;font:inherit}.row{display:flex;gap:12px}.row>div{flex:1}button{margin-top:14px;padding:10px 22px;background:#2563eb;color:#fff;border:0;border-radius:8px;font:inherit}table{width:100%}td{padding:3px 0}td:last-child{text-align:right;font-family:monospace}progress{width:100%}.ok{color:#34d399}.bad{color:#f87171}</style></head><body>
<h1>Drone MAVLink bridge</h1>
<section><h2>Status</h2><table id="t"></table></section>
<section><h2>Settings</h2><form id="cfg">
<label>WiFi mode</label><select name="wifi_mode"><option value="1">Join network (falls back to AP)</option><option value="0">Access point</option></select>
<div class="row"><div><label>Network SSID</label><input name="sta_ssid"></div><div><label>Network password</label><input name="sta_pass" type="password" placeholder="(unchanged)"></div></div>
<div class="row"><div><label>AP SSID</label><input name="ap_ssid"></div><div><label>AP password (8+ chars, empty = open)</label><input name="ap_pass" type="password" placeholder="(unchanged)"></div></div>
<div class="row"><div><label>AP channel</label><input name="ap_channel" type="number" min="1" max="13"></div><div><label>Hostname</label><input name="hostname"></div></div>
<div class="row"><div><label>UART RX pin (from FC TX)</label><input name="rx_pin" type="number"></div><div><label>UART TX pin (to FC RX)</label><input name="tx_pin" type="number"></div><div><label>Baud</label><select name="baud"><option>57600</option><option>115200</option><option>230400</option><option>460800</option><option>921600</option></select></div></div>
<label>RC channel that switches to AP when high (0 = off)</label><input name="ap_switch_ch" type="number" min="0" max="18">
<div class="row"><div><label>GCS UDP port</label><input name="gcs_port" type="number"></div><div><label>Local UDP port</label><input name="local_port" type="number"></div><div><label>TCP port</label><input name="tcp_port" type="number"></div></div>
<button>Save and reboot</button> <span id="cs"></span></form></section>
<section><h2>Firmware update (OTA)</h2><p>Application .bin only (.pio/build/esp32dev/firmware.bin).</p><form id="f"><input type="file" name="firmware" accept=".bin" required><button>Upload firmware</button></form><progress id="p" max="100" value="0"></progress><p id="s">Ready</p></section>
<script>
const $=s=>document.querySelector(s);
async function load(){const c=await (await fetch('/config')).json();for(const k in c){const e=$('[name='+k+']');if(e&&e.type!='password')e.value=c[k];}}
async function stat(){try{const s=await (await fetch('/status')).json();
const hb=s.fc_hb_age_ms<3000?'<span class=ok>OK</span> sys '+s.fc_sysid+(s.fc_autopilot==12?' PX4':s.fc_autopilot==3?' ArduPilot':''):'<span class=bad>none</span>';
$('#t').innerHTML=[['WiFi',s.wifi+(s.ap_reason?' ('+s.ap_reason+')':'')],['RC switch ch'+s.ap_switch_ch,s.rc_switch_us?s.rc_switch_us+' us':'no RC_CHANNELS'],['IP',s.ip],['RSSI',s.rssi+' dBm'],['FC heartbeat',hb],['FC &rarr; WiFi',s.uart_rx+' B, '+s.frames+' frames'],['WiFi &rarr; FC',s.uart_tx+' B'],['Bytes skipped (not MAVLink)',s.frame_errors],['UDP clients',s.udp_clients],['TCP clients',s.tcp_clients],['Uptime',Math.round(s.uptime_ms/1000)+' s'],['Firmware',s.build]].map(r=>'<tr><td>'+r[0]+'</td><td>'+r[1]+'</td></tr>').join('');}catch(e){}}
$('#cfg').onsubmit=async e=>{e.preventDefault();const r=await fetch('/config',{method:'POST',body:new URLSearchParams(new FormData($('#cfg')))});$('#cs').textContent=await r.text();};
$('#f').onsubmit=e=>{e.preventDefault();let x=new XMLHttpRequest();x.open('POST','/update');x.upload.onprogress=e=>{if(e.lengthComputable){$('#p').value=e.loaded/e.total*100;$('#s').textContent=Math.round($('#p').value)+'%'}};x.onload=()=>$('#s').textContent=x.responseText;x.onerror=()=>$('#s').textContent='Connection lost';x.send(new FormData($('#f')));};
load();stat();setInterval(stat,1000);
</script></body></html>)HTML";

String json_escape(const String &s)
{
	String o;

	for (char c : s) {
		if (c == '"' || c == '\\') { o += '\\'; }

		o += c;
	}

	return o;
}

void handle_config_get()
{
	String j = "{";
	j += "\"wifi_mode\":" + String(cfg.wifi_mode);
	j += ",\"sta_ssid\":\"" + json_escape(cfg.sta_ssid) + "\"";
	j += ",\"ap_ssid\":\"" + json_escape(cfg.ap_ssid) + "\"";
	j += ",\"ap_channel\":" + String(cfg.ap_channel);
	j += ",\"hostname\":\"" + json_escape(cfg.hostname) + "\"";
	j += ",\"rx_pin\":" + String(cfg.rx_pin);
	j += ",\"tx_pin\":" + String(cfg.tx_pin);
	j += ",\"baud\":" + String(cfg.baud);
	j += ",\"gcs_port\":" + String(cfg.gcs_port);
	j += ",\"local_port\":" + String(cfg.local_port);
	j += ",\"tcp_port\":" + String(cfg.tcp_port);
	j += ",\"ap_switch_ch\":" + String(cfg.ap_switch_ch);
	j += "}";
	server.send(200, "application/json", j); // passwords are never sent back
}

void handle_config_post()
{
	auto arg_int = [](const char *name, long lo, long hi, long cur) {
		if (!server.hasArg(name)) { return cur; }

		const long v = server.arg(name).toInt();
		return (v >= lo && v <= hi) ? v : cur;
	};

	cfg.wifi_mode = arg_int("wifi_mode", 0, 1, cfg.wifi_mode);

	if (server.hasArg("sta_ssid")) { cfg.sta_ssid = server.arg("sta_ssid"); }

	if (server.arg("sta_pass").length()) { cfg.sta_pass = server.arg("sta_pass"); }

	if (server.arg("ap_ssid").length()) { cfg.ap_ssid = server.arg("ap_ssid"); }

	if (server.hasArg("ap_pass") && server.arg("ap_pass").length()) { cfg.ap_pass = server.arg("ap_pass"); }

	if (server.arg("hostname").length()) { cfg.hostname = server.arg("hostname"); }

	cfg.ap_channel = arg_int("ap_channel", 1, 13, cfg.ap_channel);
	cfg.rx_pin = arg_int("rx_pin", 0, 48, cfg.rx_pin);
	cfg.tx_pin = arg_int("tx_pin", 0, 48, cfg.tx_pin);   // ESP32: 34-39 are input only
	cfg.baud = arg_int("baud", 9600, 2000000, cfg.baud);
	cfg.gcs_port = arg_int("gcs_port", 1, 65535, cfg.gcs_port);
	cfg.local_port = arg_int("local_port", 1, 65535, cfg.local_port);
	cfg.tcp_port = arg_int("tcp_port", 1, 65535, cfg.tcp_port);
	cfg.ap_switch_ch = arg_int("ap_switch_ch", 0, 18, cfg.ap_switch_ch);

	save_config();
	server.send(200, "text/plain", "Saved, rebooting...");
	restart_pending = true;
	restart_at = millis() + 800;
}

void handle_status()
{
	const uint32_t now = millis();
	int n_udp = 0, n_tcp = 0;

	for (auto &c : udp_clients) { n_udp += (c.port && now - c.last_ms < 10000); }

	for (auto &c : tcp_clients) { n_tcp += (c && c.connected()); }

	String j = "{";
	j += "\"wifi\":\"" + (ap_mode ? String("AP ") + json_escape(cfg.ap_ssid) : json_escape(cfg.sta_ssid)
				 + (sta_joining ? " (joining)" : "")) + "\"";
	j += ",\"ap_reason\":\"" + String(ap_reason) + "\"";
	j += ",\"ap_switch_ch\":" + String(cfg.ap_switch_ch);
	j += ",\"rc_switch_us\":" + String(now - rc_switch_ms < 2000 ? rc_switch_us : 0);
	j += ",\"ip\":\"" + (ap_mode ? WiFi.softAPIP() : WiFi.localIP()).toString() + "\"";
	j += ",\"rssi\":" + String(ap_mode ? 0 : WiFi.RSSI());
	j += ",\"uart_rx\":" + String(st.uart_rx);
	j += ",\"uart_tx\":" + String(st.uart_tx);
	j += ",\"frames\":" + String(st.frames);
	j += ",\"frame_errors\":" + String(st.frame_errors);
	j += ",\"fc_hb_age_ms\":" + String(st.fc_heartbeats ? now - st.fc_last_hb_ms : 999999);
	j += ",\"fc_sysid\":" + String(st.fc_sysid);
	j += ",\"fc_autopilot\":" + String(st.fc_autopilot);
	j += ",\"udp_clients\":" + String(n_udp);
	j += ",\"tcp_clients\":" + String(n_tcp);
	j += ",\"uart_err\":{\"break\":" + String(st.uart_err[UART_BREAK_ERROR])
	     + ",\"buffer_full\":" + String(st.uart_err[UART_BUFFER_FULL_ERROR])
	     + ",\"fifo_ovf\":" + String(st.uart_err[UART_FIFO_OVF_ERROR])
	     + ",\"frame\":" + String(st.uart_err[UART_FRAME_ERROR])
	     + ",\"parity\":" + String(st.uart_err[UART_PARITY_ERROR]) + "}";
	j += ",\"chip\":\"" + String(ESP.getChipModel()) + " rev" + String(ESP.getChipRevision())
	     + " psram " + String(ESP.getPsramSize()) + " flash " + String(ESP.getFlashChipSize()) + "\"";
	j += ",\"uptime_ms\":" + String(now);
#if CONFIG_IDF_TARGET_ESP32S3
	j += rc_status_json();
#endif
	j += ",\"build\":\"" __DATE__ " " __TIME__ "\"";
	j += "}";
	server.send(200, "application/json", j);
}

void handle_update_done()
{
	const bool ok = !Update.hasError();
	server.send(200, "text/plain", ok ? "OK, rebooting" : String("Update failed: ") + Update.errorString());

	if (ok) {
		restart_pending = true;
		restart_at = millis() + 800;
	}
}

void handle_update_upload()
{
	HTTPUpload &up = server.upload();

	if (up.status == UPLOAD_FILE_START) {
		Update.begin(UPDATE_SIZE_UNKNOWN);

	} else if (up.status == UPLOAD_FILE_WRITE) {
		Update.write(up.buf, up.currentSize);

	} else if (up.status == UPLOAD_FILE_END) {
		Update.end(true);
	}
}

// ---------- USB serial commands ----------
// "wifi <ssid> <password>" or "wifi <ssid>\t<password>" (SSID with spaces): join that network from now on (password is not echoed)
// "baud <rate>": FC UART baud rate
// "txpower <dBm>": WiFi TX power
// "scan": find the GPIO the FC TX is wired to, "pins <rx> <tx>": set the UART pins

void serial_command()
{
	static String line;

	while (Serial.available()) {
		const char c = Serial.read();

		if (c != '\n' && c != '\r') {
			if (line.length() < 200) { line += c; }

			continue;
		}

		if (line.startsWith("wifi ")) {
			// "wifi <ssid>\t<pass>" lets the SSID contain spaces; plain "wifi <ssid> <pass>" still works
			const int tab = line.indexOf('\t', 5);
			const int sp = tab > 5 ? tab : line.indexOf(' ', 5);

			if (sp > 5) {
				cfg.wifi_mode = 1;
				cfg.sta_ssid = line.substring(5, sp);
				cfg.sta_pass = line.substring(sp + 1);
				save_config();
				Serial.printf("WiFi set to %s, rebooting\n", cfg.sta_ssid.c_str());
				restart_pending = true;
				restart_at = millis() + 300;
			}

#if CONFIG_IDF_TARGET_ESP32S3
		} else if (line.startsWith("led ")) {
			int r = 0, g = 0, b = 0;
			sscanf(line.c_str() + 4, "%d %d %d", &r, &g, &b);
			leds_set(r, g, b);
			Serial.printf("led %d %d %d\n", r, g, b);
		} else if (leds_command(line)) {
		} else if (rc_command(line)) {
#endif
		} else if (line.startsWith("txpower ")) {
			// dBm, applied now and saved (8.5, 11, 13, 15, 17, 18.5, 19.5)
			cfg.tx_power = (uint8_t)lroundf(line.substring(8).toFloat() * 4.f);
			save_config();
			WiFi.setTxPower((wifi_power_t)cfg.tx_power);
			Serial.printf("tx power %.2f dBm\n", WiFi.getTxPower() / 4.f);

		} else if (line.startsWith("mavtest")) {
			// ask the FC for FRAME_CLASS 20 times straight over the UART (no WiFi involved) and count replies
			static const uint8_t req[] = {0xfd, 0x0f, 0x00, 0x00, 0x00, 0xff, 0xbe, 0x14, 0x00, 0x00, 0xff, 0xff, 0x01, 0x01, 0x46, 0x52, 0x41,
						      0x4d, 0x45, 0x5f, 0x43, 0x4c, 0x41, 0x53, 0x53, 0x32, 0x49
						     };
			const uint32_t before = st.param_values;

			for (int k = 0; k < 20; k++) {
				Serial2.write(req, sizeof(req));
				const uint32_t t0 = millis();

				while (millis() - t0 < 150) {
					int n = Serial2.available();

					while (n-- > 0) { st.uart_rx++; parse_uart_byte(Serial2.read()); }
				}
			}

			Serial.printf("mavtest: %u/20 PARAM_VALUE replies over the UART\n", st.param_values - before);

		} else if (line.startsWith("loopcheck ")) {
			// "loopcheck <tx> <rx>": with a jumper between the two pins, send 10 test strings on <tx> and
			// count how many arrive on <rx>; the FC link UART is stopped meanwhile so nothing else touches the pins
			int tp, rp;

			if (sscanf(line.c_str() + 10, "%d %d", &tp, &rp) == 2) {
				Serial2.end();
				free_pin(tp);
				free_pin(rp);
				Serial1.begin(cfg.baud, SERIAL_8N1, rp, tp);
				delay(20);
				int good = 0;

				for (int k = 0; k < 10; k++) {
					while (Serial1.available()) { Serial1.read(); }

					const char msg[] = "LOOPCHECK-0123456789";
					Serial1.write((const uint8_t *)msg, sizeof(msg) - 1);
					Serial1.flush();
					delay(30);
					String got;

					while (Serial1.available()) { got += (char)Serial1.read(); }

					good += got == msg;
				}

				Serial.printf("loopcheck tx GPIO%d -> rx GPIO%d: %d/10 ok\n", tp, rp, good);
				Serial1.end();
				free_pin(cfg.rx_pin);
				free_pin(cfg.tx_pin);
				Serial2.begin(cfg.baud, SERIAL_8N1, cfg.rx_pin, cfg.tx_pin);
			}

		} else if (line.startsWith("selftest")) {
			const int tp = line.length() > 9 ? line.substring(9).toInt() : cfg.tx_pin;
			// read the TX pad back through a second UART (pad input stays enabled): shows whether the
			// line toggles correctly with the FC still attached (a short or heavy load corrupts the echo)
			Serial1.begin(cfg.baud, SERIAL_8N1, tp, -1);
			Serial2.end();
			Serial2.begin(cfg.baud, SERIAL_8N1, cfg.rx_pin, tp);
			gpio_set_direction((gpio_num_t)tp, GPIO_MODE_INPUT_OUTPUT);
			delay(20);

			while (Serial1.available()) { Serial1.read(); }

			const char msg[] = "SELFTEST-0123456789";
			Serial2.write((const uint8_t *)msg, sizeof(msg) - 1);
			Serial2.flush();
			delay(50);
			String got;

			while (Serial1.available()) { got += (char)Serial1.read(); }

			Serial.printf("selftest TX GPIO%d echo: sent %u, got %u '%s', level now %d\n", tp, sizeof(msg) - 1,
				      got.length(), got.c_str(), gpio_get_level((gpio_num_t)tp));
			Serial1.end();
			Serial2.end();
			Serial2.begin(cfg.baud, SERIAL_8N1, cfg.rx_pin, cfg.tx_pin);

		} else if (line.startsWith("looptest")) {
			// wire the TX pin to another pin (default GPIO6, D5) and check the bytes come back
			const int back = line.length() > 9 ? line.substring(9).toInt() : 6;
			free_pin(back);
			Serial1.begin(cfg.baud, SERIAL_8N1, back, -1);
			delay(20);

			while (Serial1.available()) { Serial1.read(); }

			const char msg[] = "LOOPBACK-TEST-0123456789";
			Serial2.write((const uint8_t *)msg, sizeof(msg) - 1);
			Serial2.flush();
			delay(50);
			String got;

			while (Serial1.available()) { got += (char)Serial1.read(); }

			Serial.printf("looptest tx GPIO%u -> GPIO%d: sent %u, got %u '%s'\n", cfg.tx_pin, back, sizeof(msg) - 1, got.length(), got.c_str());
			Serial1.end();

		} else if (line.startsWith("txscan")) {
			const int scan_rx = line.length() > 7 ? line.substring(7).toInt() : cfg.rx_pin;
			// with RX on the configured pin, try each GPIO as TX: send PARAM_REQUEST_READ(SYSID_THISMAV)
			// and count PARAM_VALUE replies (msgid 22) from the FC
			static const uint8_t req[] = {0xfd, 0x11, 0x00, 0x00, 0x00, 0xff, 0xbe, 0x14, 0x00, 0x00, 0xff, 0xff, 0x01, 0x01, 0x53, 0x59, 0x53, 0x49,
						      0x44, 0x5f, 0x54, 0x48, 0x49, 0x53, 0x4d, 0x41, 0x56, 0x90, 0xf9
						     };
			static const uint8_t pins[] = {0, 3, 4, 5, 6, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48};

			for (uint8_t pin : pins) {
				if (pin == scan_rx) { continue; }

				Serial2.end();
				free_pin(pin);
				Serial2.begin(cfg.baud, SERIAL_8N1, scan_rx, pin);
				delay(20);

				uint32_t replies = 0;
				uint8_t prev[10] = {};

				for (int k = 0; k < 3; k++) {
					Serial2.write(req, sizeof(req));
					const uint32_t t0 = millis();

					while (millis() - t0 < 250) {
						while (Serial2.available()) {
							// slide a 10-byte window; a v2 header with msgid 22 is a PARAM_VALUE
							memmove(prev, prev + 1, 9);
							prev[9] = Serial2.read();

							if (prev[0] == 0xFD && prev[7] == 22 && prev[8] == 0 && prev[9] == 0) { replies++; }
						}
					}
				}

				Serial.printf("txscan GPIO%u: %u PARAM_VALUE\n", pin, replies);
			}

			Serial.println("txscan done");
			Serial2.end();
			Serial2.begin(cfg.baud, SERIAL_8N1, cfg.rx_pin, cfg.tx_pin);

		} else if (line.startsWith("scan")) {
			// listen on each free GPIO in turn and count MAVLink start bytes, to find where the FC TX is wired
			static const uint8_t pins[] = {0, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48};
			const uint32_t bauds[] = {460800, 115200, 57600};

			for (uint32_t b : bauds) {
				for (uint8_t pin : pins) {
					Serial2.end();
					free_pin(pin);
					Serial2.begin(b, SERIAL_8N1, pin, -1);
					delay(20);

					while (Serial2.available()) { Serial2.read(); }

					uint32_t n = 0, mav = 0;
					const uint32_t t0 = millis();

					while (millis() - t0 < 400) {
						while (Serial2.available()) {
							const int c = Serial2.read();
							n++;
							mav += (c == 0xFD || c == 0xFE);
						}
					}

					if (n) { Serial.printf("scan baud %u GPIO%u: %u bytes, %u MAVLink starts\n", b, pin, n, mav); }
				}
			}

			Serial.println("scan done");
			Serial2.end();
			Serial2.begin(cfg.baud, SERIAL_8N1, cfg.rx_pin, cfg.tx_pin);

		} else if (line.startsWith("pins ")) {
			int rx, tx;

			if (sscanf(line.c_str() + 5, "%d %d", &rx, &tx) == 2) {
				cfg.rx_pin = rx;
				cfg.tx_pin = tx;
				save_config();
				Serial.printf("rx %d tx %d, rebooting\n", rx, tx);
				restart_pending = true;
				restart_at = millis() + 300;
			}

		} else if (line.startsWith("baud ")) {
			cfg.baud = line.substring(5).toInt();
			save_config();
			Serial.printf("baud %u, rebooting\n", cfg.baud);
			restart_pending = true;
			restart_at = millis() + 300;
		}

		line = "";
	}
}

// ---------- main ----------

void setup()
{
#if ARDUINO_USB_CDC_ON_BOOT
	// USB serial: never wait for the PC to read (an open but unread port stalled loop() for seconds)
	Serial.setTxTimeoutMs(0);
#endif
	Serial.begin(115200);
	load_config();

	Serial2.setRxBufferSize(4096);
	free_pin(cfg.rx_pin);
	free_pin(cfg.tx_pin);
	Serial2.begin(cfg.baud, SERIAL_8N1, cfg.rx_pin, cfg.tx_pin);
	Serial2.onReceiveError([](hardwareSerial_error_t e) {
		if (e < 6) { st.uart_err[e]++; }
	});

	start_wifi();
#if CONFIG_IDF_TARGET_ESP32S3
	leds_begin();
	rc_begin();
#endif

	if (udp.listen(cfg.local_port)) {
		udp.onPacket([](AsyncUDPPacket pkt) {
			const IPAddress ip = pkt.remoteIP();
			const uint16_t port = pkt.remotePort();
			const uint32_t now = millis();

			portENTER_CRITICAL(&udp_clients_mux);
			UdpClient *slot = nullptr, *oldest = &udp_clients[0];

			for (auto &c : udp_clients) {
				if (c.port == port && c.ip == ip) { slot = &c; break; }

				if (c.last_ms < oldest->last_ms) { oldest = &c; }
			}

			if (!slot) { slot = oldest; slot->ip = ip; slot->port = port; }

			slot->last_ms = now;
			portEXIT_CRITICAL(&udp_clients_mux);

			Serial2.write(pkt.data(), pkt.length());
			st.uart_tx += pkt.length();
		});
	}
	tcp_server = new WiFiServer(cfg.tcp_port);
	tcp_server->begin();
	tcp_server->setNoDelay(true);

	server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", PAGE); });
	server.on("/status", HTTP_GET, handle_status);
	server.on("/config", HTTP_GET, handle_config_get);
	server.on("/config", HTTP_POST, handle_config_post);
	server.on("/update", HTTP_POST, handle_update_done, handle_update_upload);
	server.begin();
}

uint32_t loop_max_us = 0, flush_max_us = 0;

void loop()
{
	static uint32_t loop_start = 0;
	const uint32_t loop_now = micros();

	if (loop_start) { loop_max_us = max(loop_max_us, loop_now - loop_start); }

	loop_start = loop_now;

	server.handleClient();
	wifi_update();
	serial_command();
#if CONFIG_IDF_TARGET_ESP32S3
	leds_update();
	rc_update();
#endif

	static uint32_t last_print = 0;

	if (millis() - last_print > 3000) {
		last_print = millis();
		Serial.printf("param_values %u  loop max %u us flush max %u us  ", st.param_values, loop_max_us, flush_max_us);
		loop_max_us = flush_max_us = 0;
		Serial.printf("wifi status %d  ", WiFi.status());
		Serial.printf("wifi %s ip %s  uart rx %u tx %u  frames %u  fc_hb %u\n", ap_mode ? "AP" : cfg.sta_ssid.c_str(),
			      (ap_mode ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str(), st.uart_rx, st.uart_tx, st.frames,
			      st.fc_heartbeats);
	}

	if (restart_pending && (int32_t)(millis() - restart_at) > 0) {
		ESP.restart();
	}

	// RX/TX wired the other way round: with no MAVLink frame for 3 s, swap the two pins and try again;
	// the first working order is saved
	static uint32_t swap_check_ms = 0;
	static bool link_found = false;

	if (!link_found) {
		if (st.frames > 3) {
			link_found = true;

			if (prefs.begin("bridge", true), prefs.getUChar("rx", 255) != cfg.rx_pin) {
				prefs.end();
				save_config();
				Serial.printf("FC link on rx %u tx %u, saved\n", cfg.rx_pin, cfg.tx_pin);

			} else {
				prefs.end();
			}

		} else if (millis() - swap_check_ms > 3000) {
			swap_check_ms = millis();
			std::swap(cfg.rx_pin, cfg.tx_pin);
			Serial2.end();
			free_pin(cfg.rx_pin);
			free_pin(cfg.tx_pin);
			Serial2.begin(cfg.baud, SERIAL_8N1, cfg.rx_pin, cfg.tx_pin);
			Serial.printf("no FC frames, trying rx %u tx %u\n", cfg.rx_pin, cfg.tx_pin);
		}
	}

	// FC -> WiFi
	int n = Serial2.available();

	while (n-- > 0) {
		st.uart_rx++;
		parse_uart_byte(Serial2.read());
	}

	if (out_len && (out_len > 1000 || millis() - out_first_ms >= 4)) {
		flush_out();
	}

	uint8_t buf[512];
	int len;

	// WiFi (TCP) -> FC
	if (tcp_server->hasClient()) {
		WiFiClient c = tcp_server->available();
		bool placed = false;

		for (auto &slot : tcp_clients) {
			if (!slot || !slot.connected()) { slot = c; slot.setNoDelay(true); placed = true; break; }
		}

		if (!placed) { c.stop(); }
	}

	for (auto &c : tcp_clients) {
		while (c && c.connected() && (len = c.available()) > 0) {
			len = c.read(buf, min(len, (int)sizeof(buf)));
			Serial2.write(buf, len);
			st.uart_tx += len;
		}
	}
}
