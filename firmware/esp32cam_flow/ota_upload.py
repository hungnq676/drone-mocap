"""Upload .pio/build/esp32cam/firmware.bin to the ESP32 Web OTA page.
Usage: python3 ota_upload.py <ip> [firmware.bin]"""
import sys, requests
ip = sys.argv[1]
fw = sys.argv[2] if len(sys.argv) > 2 else '.pio/build/esp32cam/firmware.bin'
with open(fw, 'rb') as f:
    r = requests.post('http://%s/update' % ip, files={'firmware': ('firmware.bin', f, 'application/octet-stream')}, timeout=120)
print(r.status_code, r.text)
