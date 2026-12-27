// Den calib mocap: vong WS2812 7 LED, bat len la sang do 255 lien tuc (tren cam thanh 1 cham).
// Van nhan lenh qua USB serial (go help).
#include <Adafruit_NeoPixel.h>

#define LED_PIN 2
#define NUM_LEDS 7

Adafruit_NeoPixel strip(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
bool demo = false;

void fill(uint8_t r, uint8_t g, uint8_t b) {
  strip.fill(strip.Color(r, g, b));
  strip.show();
}

void marker() {
  // kieu marker mocap: chi 2 LED dau thanh sang (cach nhau ~4.6 cm), 1 do 1 xanh duong
  strip.clear();
  strip.setPixelColor(0, strip.Color(255, 0, 0));
  strip.setPixelColor(NUM_LEDS - 1, strip.Color(0, 0, 255));
  strip.show();
}

void demo_step() {
  static uint32_t t0 = 0;
  static int step = 0;
  if (millis() - t0 < 1500) return;
  t0 = millis();
  switch (step++ % 4) {  // chi do va xanh duong, khong xanh la / trang
    case 0: fill(255, 0, 0); Serial.println("demo: do"); break;
    case 1: fill(0, 0, 255); Serial.println("demo: xanh duong"); break;
    case 2: fill(255, 0, 255); Serial.println("demo: do + xanh duong"); break;
    case 3: marker(); Serial.println("demo: marker (LED0 do, LED cuoi xanh duong)"); break;
  }
}

void help() {
  Serial.println("lenh:");
  Serial.println("  all r b        tat ca LED cung mau (0-255), vd: all 255 0 = do");
  Serial.println("  px i r b       1 LED (i = 0-6), cac LED khac giu nguyen");
  Serial.println("  red / blue     tat ca do / tat ca xanh duong");
  Serial.println("  marker         LED0 do, LED cuoi xanh duong");
  Serial.println("  off            tat");
  Serial.println("  demo           chay lai demo");
}

void handle(String line) {
  int a[3] = {0, 0, 0};
  line.trim();
  demo = false;
  // xanh la luon = 0: chi dung do + xanh duong (marker mocap)
  if (line.startsWith("all") && sscanf(line.c_str(), "all %d %d", &a[0], &a[1]) == 2) {
    fill(a[0], 0, a[1]);
  } else if (line.startsWith("px") && sscanf(line.c_str(), "px %d %d %d", &a[0], &a[1], &a[2]) == 3 &&
             a[0] >= 0 && a[0] < NUM_LEDS) {
    strip.setPixelColor(a[0], strip.Color(a[1], 0, a[2]));
    strip.show();
  } else if (line == "red") {
    fill(255, 0, 0);
  } else if (line == "blue") {
    fill(0, 0, 255);
  } else if (line == "marker") {
    marker();
  } else if (line == "off") {
    fill(0, 0, 0);
  } else if (line == "demo") {
    demo = true;
  } else {
    help();
    return;
  }
  Serial.println("ok");
}

void setup() {
  Serial.begin(115200);
  strip.begin();
  strip.setBrightness(255);  // sang nhat, khong gioi han
  fill(255, 0, 0);  // do lien tuc de calib
  delay(500);
  help();
}

void loop() {
  if (Serial.available()) handle(Serial.readStringUntil('\n'));
  if (demo) demo_step();
  static uint32_t t_show = 0;
  if (!demo && millis() - t_show > 200) {  // gui lai mau dinh ky: nhieu day / cham chap cung tu het
    t_show = millis();
    strip.show();
  }
}
