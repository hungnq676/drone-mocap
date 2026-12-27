// ESP32-S3 camera board: optical flow from the camera + MAVLink WiFi bridge to the FC, updatable over the air.
//
// Camera flow (camflow.cpp) goes to the FC on the same UART as DEBUG_FLOAT_ARRAY "CAMFLOW"
// (component 100), and to the ground station as well. PX4 logs it as debug_array; the EKF ignores it.
//   data[0..1] image shift in rad (x = image columns, y = rows) since the previous frame
//   data[2]    frame interval (us)        data[3] quality 0..255
//   data[4..5] shift in px (80x60 image)  data[6] texture   data[7] fps   data[8] compute time (ms)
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

#include <Arduino.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "camflow.h"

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
	float focal_px;          // camera focal length in px of the 80x60 flow image
};

Config cfg;
Preferences prefs;

void load_config()
{
	prefs.begin("bridge", true);
	cfg.wifi_mode = prefs.getUChar("wmode", 1);
	cfg.sta_ssid = prefs.getString("sssid", "PTIT-LAB");
	cfg.sta_pass = prefs.getString("spass", "");
	cfg.ap_ssid = prefs.getString("assid", "CamFlow-OTA");
	cfg.ap_pass = prefs.getString("apass", "dronebridge");
	cfg.ap_channel = prefs.getUChar("ach", 6);
	cfg.rx_pin = prefs.getUChar("rx", 14);   // free on the S3 camera boards (camera uses 4-18 except 14)
	cfg.tx_pin = prefs.getUChar("tx", 21);
	cfg.baud = prefs.getUInt("baud", 921600);
	cfg.gcs_port = prefs.getUShort("gport", 14550);
	cfg.local_port = prefs.getUShort("lport", 14555);
	cfg.tcp_port = prefs.getUShort("tport", 5760);
	cfg.hostname = prefs.getString("host", "camflow");
	cfg.ap_switch_ch = prefs.getUChar("apsw", 9);
	cfg.focal_px = prefs.getFloat("focal", 123.f);   // guess for the OV5640 middle window; calibrate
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
	prefs.putFloat("focal", cfg.focal_px);
	prefs.end();
}

// ---------- state ----------

WebServer server(80);
WiFiUDP udp;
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
	uint32_t camflow_sent;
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

	for (auto &c : udp_clients) {
		if (c.port && now - c.last_ms < 10000) {
			udp.beginPacket(c.ip, c.port);
			udp.write(data, len);
			udp.endPacket();
			sent_udp = true;
		}
	}

	if (!sent_udp) {
		IPAddress bcast = ap_mode ? IPAddress(192, 168, 4, 255) : WiFi.broadcastIP();
		udp.beginPacket(bcast, cfg.gcs_port);
		udp.write(data, len);
		udp.endPacket();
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
		send_to_gcs(out_buf, out_len);
		out_len = 0;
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

// ---------- CAMFLOW (camera -> FC + GCS) ----------

static uint16_t crc_x25(uint16_t crc, uint8_t b)
{
	uint8_t t = b ^ (uint8_t)(crc & 0xff);
	t ^= t << 4;
	return (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4);
}

// MAVLink v2 DEBUG_FLOAT_ARRAY (id 350): u64 time_usec, u16 array_id, char name[10], float data[58]
uint16_t pack_debug_float_array(uint8_t *out, uint64_t time_us, const float *data, int n)
{
	static uint8_t seq = 0;
	uint8_t p[8 + 2 + 10 + 58 * 4] = {};
	memcpy(p, &time_us, 8);
	const uint16_t array_id = 1;
	memcpy(p + 8, &array_id, 2);
	strncpy((char *)p + 10, "CAMFLOW", 10);
	memcpy(p + 20, data, n * 4);

	uint8_t len = 20 + n * 4;

	while (len > 1 && p[len - 1] == 0) { len--; }   // MAVLink 2 drops trailing zero bytes

	const uint8_t sysid = st.fc_sysid ? st.fc_sysid : 1;
	const uint8_t hdr[10] = {0xFD, len, 0, 0, seq++, sysid, 100, 350 & 0xff, 350 >> 8, 0};
	memcpy(out, hdr, 10);
	memcpy(out + 10, p, len);

	uint16_t crc = 0xffff;

	for (int i = 1; i < 10 + len; i++) { crc = crc_x25(crc, out[i]); }

	crc = crc_x25(crc, 232);                          // CRC_EXTRA of DEBUG_FLOAT_ARRAY
	out[10 + len] = crc & 0xff;
	out[11 + len] = crc >> 8;
	return 12 + len;
}

void send_camflow()
{
	FlowSample s;

	while (camflow_pop(s)) {
		const float d[9] = {s.dx_rad, s.dy_rad, (float)s.dt_us, (float)s.quality, s.dx_px, s.dy_px,
				    s.texture, cam_stats.fps, s.proc_ms
				   };
		uint8_t buf[12 + 20 + sizeof(d)];
		const uint16_t n = pack_debug_float_array(buf, s.time_us, d, 9);
		Serial2.write(buf, n);
		st.uart_tx += n;
		st.camflow_sent++;

		if (out_len + n > sizeof(out_buf)) { flush_out(); }

		if (out_len == 0) { out_first_ms = millis(); }

		memcpy(out_buf + out_len, buf, n);
		out_len += n;
	}
}

// ---------- WiFi ----------

void start_ap(const char *reason)
{
	ap_mode = true;
	ap_reason = reason;
	sta_joining = false;
	WiFi.disconnect(true);
	WiFi.mode(WIFI_AP);
	WiFi.softAP(cfg.ap_ssid.c_str(), cfg.ap_pass.length() >= 8 ? cfg.ap_pass.c_str() : nullptr, cfg.ap_channel);
	WiFi.setTxPower(WIFI_POWER_11dBm);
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
	WiFi.setTxPower(WIFI_POWER_11dBm);
	WiFi.begin(cfg.sta_ssid.c_str(), cfg.sta_pass.c_str());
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
	// full TX power draws current spikes that brown out the board on the drone's 5 V supply
	WiFi.setTxPower(WIFI_POWER_11dBm);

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
		return;
	}

	if (sta_joining) {
		if (WiFi.status() == WL_CONNECTED) {
			sta_joining = false;
			Serial.printf("WiFi %s  http://%s\n", cfg.sta_ssid.c_str(), WiFi.localIP().toString().c_str());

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
<section><h2>Camera + flow</h2><canvas id="cv" width="640" height="480" style="width:100%;background:#000;image-rendering:pixelated"></canvas>
<p id="fl" style="font-family:monospace"></p><button id="cb" type="button">Live view</button> <button id="rz" type="button">Reset path</button>
<p style="color:#9ca3af">Image 80x60 as the flow sees it. Yellow arrow: shift of the last frame (x10). Cyan: path of the summed shift (px).</p></section>
<section><h2>Settings</h2><form id="cfg">
<label>WiFi mode</label><select name="wifi_mode"><option value="1">Join network (falls back to AP)</option><option value="0">Access point</option></select>
<div class="row"><div><label>Network SSID</label><input name="sta_ssid"></div><div><label>Network password</label><input name="sta_pass" type="password" placeholder="(unchanged)"></div></div>
<div class="row"><div><label>AP SSID</label><input name="ap_ssid"></div><div><label>AP password (8+ chars, empty = open)</label><input name="ap_pass" type="password" placeholder="(unchanged)"></div></div>
<div class="row"><div><label>AP channel</label><input name="ap_channel" type="number" min="1" max="13"></div><div><label>Hostname</label><input name="hostname"></div></div>
<div class="row"><div><label>UART RX pin (from FC TX)</label><input name="rx_pin" type="number"></div><div><label>UART TX pin (to FC RX)</label><input name="tx_pin" type="number"></div><div><label>Baud</label><select name="baud"><option>57600</option><option>115200</option><option>230400</option><option>460800</option><option>921600</option></select></div></div>
<label>Camera focal length (px, 80x60 image)</label><input name="focal_px" type="number" step="0.1">
<label>RC channel that switches to AP when high (0 = off)</label><input name="ap_switch_ch" type="number" min="0" max="18">
<div class="row"><div><label>GCS UDP port</label><input name="gcs_port" type="number"></div><div><label>Local UDP port</label><input name="local_port" type="number"></div><div><label>TCP port</label><input name="tcp_port" type="number"></div></div>
<button>Save and reboot</button> <span id="cs"></span></form></section>
<section><h2>Firmware update (OTA)</h2><p>Application .bin only (.pio/build/esp32dev/firmware.bin).</p><form id="f"><input type="file" name="firmware" accept=".bin" required><button>Upload firmware</button></form><progress id="p" max="100" value="0"></progress><p id="s">Ready</p></section>
<script>
const $=s=>document.querySelector(s);
async function load(){const c=await (await fetch('/config')).json();for(const k in c){const e=$('[name='+k+']');if(e&&e.type!='password')e.value=c[k];}}
async function stat(){try{const s=await (await fetch('/status')).json();
const hb=s.fc_hb_age_ms<3000?'<span class=ok>OK</span> sys '+s.fc_sysid+(s.fc_autopilot==12?' PX4':s.fc_autopilot==3?' ArduPilot':''):'<span class=bad>none</span>';
$('#t').innerHTML=[['WiFi',s.wifi+(s.ap_reason?' ('+s.ap_reason+')':'')],['RC switch ch'+s.ap_switch_ch,s.rc_switch_us?s.rc_switch_us+' us':'no RC_CHANNELS'],['IP',s.ip],['RSSI',s.rssi+' dBm'],['FC heartbeat',hb],['FC &rarr; WiFi',s.uart_rx+' B, '+s.frames+' frames'],['WiFi &rarr; FC',s.uart_tx+' B'],['Bytes skipped (not MAVLink)',s.frame_errors],['UDP clients',s.udp_clients],['TCP clients',s.tcp_clients],['Camera',s.cam_ok?s.cam_fps.toFixed(1)+' fps, '+s.cam_proc_ms.toFixed(1)+' ms/frame':'<span class=bad>'+s.cam_err+'</span>'],['Flow',s.cam_q+' quality, '+s.cam_dx.toFixed(2)+' / '+s.cam_dy.toFixed(2)+' px'],['CAMFLOW sent',s.camflow_sent+' ('+s.cam_dropped+' dropped)'],['Uptime',Math.round(s.uptime_ms/1000)+' s'],['Firmware',s.build]].map(r=>'<tr><td>'+r[0]+'</td><td>'+r[1]+'</td></tr>').join('');}catch(e){}}
$('#cfg').onsubmit=async e=>{e.preventDefault();const r=await fetch('/config',{method:'POST',body:new URLSearchParams(new FormData($('#cfg')))});$('#cs').textContent=await r.text();};
$('#f').onsubmit=e=>{e.preventDefault();let x=new XMLHttpRequest();x.open('POST','/update');x.upload.onprogress=e=>{if(e.lengthComputable){$('#p').value=e.loaded/e.total*100;$('#s').textContent=Math.round($('#p').value)+'%'}};x.onload=()=>$('#s').textContent=x.responseText;x.onerror=()=>$('#s').textContent='Connection lost';x.send(new FormData($('#f')));};
const cv=$('#cv'),g=cv.getContext('2d'),im=document.createElement('canvas');im.width=80;im.height=60;const ig=im.getContext('2d');let live=false,busy=false,have=false,path=[],last=null;
async function frame(){try{const b=new Uint8Array(await (await fetch('/frame.bmp?'+Date.now())).arrayBuffer()),d=ig.createImageData(80,60);for(let i=0;i<4800;i++){const v=b[1078+i];d.data[4*i]=d.data[4*i+1]=d.data[4*i+2]=v;d.data[4*i+3]=255;}ig.putImageData(d,0,0);have=true;}catch(e){}busy=false;draw();}
function draw(){g.imageSmoothingEnabled=false;if(have)g.drawImage(im,0,0,640,480);else{g.fillStyle='#000';g.fillRect(0,0,640,480);}
const s=8;if(path.length>1){g.strokeStyle='#22d3ee';g.lineWidth=2;g.beginPath();path.forEach((p,i)=>{const x=320+p[0]*s/4,y=240+p[1]*s/4;i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();}
if(last){g.strokeStyle='#facc15';g.lineWidth=4;g.beginPath();g.moveTo(320,240);g.lineTo(320+last.cam_dx*s*10,240+last.cam_dy*s*10);g.stroke();}}
async function flow(){try{const s=await (await fetch('/status')).json();last=s;path.push([s.cam_sx,s.cam_sy]);if(path.length>400)path.shift();
$('#fl').textContent=`OV${s.cam_pid}  keyframes ${s.cam_keyframes}  ${s.cam_fps.toFixed(1)} fps  ${s.cam_proc_ms.toFixed(1)} ms  quality ${s.cam_q}  shift ${s.cam_dx.toFixed(2)} ${s.cam_dy.toFixed(2)} px  sum ${s.cam_sx.toFixed(1)} ${s.cam_sy.toFixed(1)} px`;
if(busy&&Date.now()-busy>1500)busy=false;if(live&&!busy){busy=Date.now();frame();}else draw();}catch(e){}}
$('#cb').onclick=()=>{live=!live;$('#cb').textContent=live?'Stop image':'Live view';};
$('#rz').onclick=async()=>{await fetch('/reset_path');path=[];};
setInterval(flow,150);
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
	j += ",\"focal_px\":" + String(cfg.focal_px, 1);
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
	cfg.tx_pin = arg_int("tx_pin", 0, 48, cfg.tx_pin);
	cfg.baud = arg_int("baud", 9600, 2000000, cfg.baud);
	cfg.gcs_port = arg_int("gcs_port", 1, 65535, cfg.gcs_port);
	cfg.local_port = arg_int("local_port", 1, 65535, cfg.local_port);
	cfg.tcp_port = arg_int("tcp_port", 1, 65535, cfg.tcp_port);
	cfg.ap_switch_ch = arg_int("ap_switch_ch", 0, 18, cfg.ap_switch_ch);

	if (server.hasArg("focal_px") && server.arg("focal_px").toFloat() > 5.f) { cfg.focal_px = server.arg("focal_px").toFloat(); }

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
	j += ",\"cam_ok\":" + String(cam_stats.ok ? "true" : "false");
	j += ",\"cam_err\":\"" + String(cam_stats.error) + "\"";
	j += ",\"cam_fps\":" + String(cam_stats.fps, 1);
	j += ",\"cam_proc_ms\":" + String(cam_stats.proc_ms, 2);
	j += ",\"cam_q\":" + String(cam_stats.last_quality);
	j += ",\"cam_dx\":" + String(cam_stats.last_dx_px, 2);
	j += ",\"cam_dy\":" + String(cam_stats.last_dy_px, 2);
	j += ",\"cam_dropped\":" + String(cam_stats.dropped);
	j += ",\"cam_keyframes\":" + String(cam_stats.keyframes);
	j += ",\"cam_pid\":\"" + String(cam_stats.sensor_pid, HEX) + "\"";
	j += ",\"cam_sx\":" + String(cam_stats.sum_dx_px, 2);
	j += ",\"cam_sy\":" + String(cam_stats.sum_dy_px, 2);
	j += ",\"camflow_sent\":" + String(st.camflow_sent);
	j += ",\"uptime_ms\":" + String(now);
	j += ",\"build\":\"" __DATE__ " " __TIME__ "\"";
	j += "}";
	server.send(200, "application/json", j);
}

// 8-bit gray BMP of the current flow image
void handle_frame()
{
	static uint8_t img[FLOW_W * FLOW_H];

	if (!camflow_copy_image(img)) {
		server.send(503, "text/plain", "camera not running");
		return;
	}

	const uint32_t row = (FLOW_W + 3) & ~3, data_off = 54 + 1024, size = data_off + row * FLOW_H;
	uint8_t h[54] = {'B', 'M'};
	auto put32 = [&](int o, uint32_t v) { memcpy(h + o, &v, 4); };
	put32(2, size);
	put32(10, data_off);
	put32(14, 40);
	put32(18, FLOW_W);
	put32(22, (uint32_t)(-FLOW_H));                  // negative height = top-down rows
	h[26] = 1;
	h[28] = 8;
	put32(46, 256);

	WiFiClient c = server.client();
	server.setContentLength(size);
	server.send(200, "image/bmp", "");
	c.write(h, sizeof(h));

	uint8_t pal[1024];

	for (int i = 0; i < 256; i++) { pal[4 * i] = pal[4 * i + 1] = pal[4 * i + 2] = i; pal[4 * i + 3] = 0; }

	c.write(pal, sizeof(pal));

	for (int y = 0; y < FLOW_H; y++) { c.write(img + y * FLOW_W, row); }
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
// "wifi <ssid> <password>": join that network from now on (password is not echoed)
// "reg <bank> <addr> [value]", "xclk <MHz>": camera register access for tuning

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
			const int sp = line.indexOf(' ', 5);

			if (sp > 5) {
				cfg.wifi_mode = 1;
				cfg.sta_ssid = line.substring(5, sp);
				cfg.sta_pass = line.substring(sp + 1);
				save_config();
				Serial.printf("WiFi set to %s, rebooting\n", cfg.sta_ssid.c_str());
				restart_pending = true;
				restart_at = millis() + 300;
			}

		} else if (line.startsWith("reg") || line.startsWith("xclk ")) {
			Serial.println(camflow_command(line.c_str()));
		}

		line = "";
	}
}

// ---------- main ----------

void setup()
{
	Serial.begin(115200);
	load_config();
	Serial.printf("\ncamflow: psram %u, uart rx %u tx %u @%u\n", ESP.getPsramSize(), cfg.rx_pin, cfg.tx_pin, cfg.baud);

	Serial2.setRxBufferSize(4096);
	Serial2.begin(cfg.baud, SERIAL_8N1, cfg.rx_pin, cfg.tx_pin);
	Serial2.onReceiveError([](hardwareSerial_error_t e) {
		if (e < 6) { st.uart_err[e]++; }
	});

	if (!camflow_begin(cfg.focal_px)) {
		Serial.printf("camera: %s\n", cam_stats.error);
	}

	Serial.println("camera started, starting WiFi");
	start_wifi();
	Serial.println("WiFi started");
	MDNS.begin(cfg.hostname.c_str());
	MDNS.addService("http", "tcp", 80);

	udp.begin(cfg.local_port);
	tcp_server = new WiFiServer(cfg.tcp_port);
	tcp_server->begin();
	tcp_server->setNoDelay(true);

	server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", PAGE); });
	server.on("/status", HTTP_GET, handle_status);
	server.on("/frame.bmp", HTTP_GET, handle_frame);
	server.on("/reset_path", HTTP_GET, [] { cam_stats.sum_dx_px = cam_stats.sum_dy_px = 0; server.send(200, "text/plain", "ok"); });
	server.on("/config", HTTP_GET, handle_config_get);
	server.on("/config", HTTP_POST, handle_config_post);
	server.on("/update", HTTP_POST, handle_update_done, handle_update_upload);
	server.begin();
}

void loop()
{
	server.handleClient();
	wifi_update();

	if (restart_pending && (int32_t)(millis() - restart_at) > 0) {
		ESP.restart();
	}

	// FC -> WiFi
	int n = Serial2.available();

	while (n-- > 0) {
		st.uart_rx++;
		parse_uart_byte(Serial2.read());
	}

	send_camflow();
	serial_command();

	static uint32_t last_print = 0;

	if (millis() - last_print > 2000) {
		last_print = millis();
		Serial.printf("cam %s %.1f fps %.1f ms  q %u  d %.2f %.2f px  sum %.1f %.1f  key %u  sent %u  fc_hb %u  uart rx %u  ip %s\n",
			      cam_stats.ok ? "ok" : cam_stats.error, cam_stats.fps, cam_stats.proc_ms, cam_stats.last_quality,
			      cam_stats.last_dx_px, cam_stats.last_dy_px, cam_stats.sum_dx_px, cam_stats.sum_dy_px, cam_stats.keyframes, st.camflow_sent, st.fc_heartbeats, st.uart_rx,
			      (ap_mode ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str());
	}

	if (out_len && (out_len > 1000 || millis() - out_first_ms >= 4)) {
		flush_out();
	}

	// WiFi (UDP) -> FC
	uint8_t buf[512];
	int len;

	while (udp.parsePacket() > 0) {
		const IPAddress ip = udp.remoteIP();
		const uint16_t port = udp.remotePort();
		UdpClient *slot = nullptr, *oldest = &udp_clients[0];

		for (auto &c : udp_clients) {
			if (c.port == port && c.ip == ip) { slot = &c; break; }

			if (c.last_ms < oldest->last_ms) { oldest = &c; }
		}

		if (!slot) { slot = oldest; slot->ip = ip; slot->port = port; }

		slot->last_ms = millis();

		while ((len = udp.read(buf, sizeof(buf))) > 0) {
			Serial2.write(buf, len);
			st.uart_tx += len;
		}
	}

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
