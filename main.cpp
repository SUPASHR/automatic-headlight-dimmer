#include "esp_camera.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ==========================================
// 1. RELAY & HIGH-INTENSITY DETECTION SETTINGS
// ==========================================
#define RELAY_PIN 14   // Connected to IO14 (change to 13 if using IO13)

// Raised thresholds so normal room light is ignored:
const uint8_t PIXEL_GLARE_LEVEL = 248;    // Only near-pure-white glare (max is 255) counts
const float GLARE_PERCENT_LIMIT = 6.0;    // At least 6% of frame must be intense glare
const uint8_t AVG_BRIGHTNESS_LIMIT = 215; // Raised from 140 so bright rooms don't trigger

// Keep High Beam OFF for 1 second after flashlight moves away
const unsigned long HOLD_OFF_MS = 1000;

// ==========================================
// 2. AI-THINKER ESP32-CAM PINOUT (OV3660)
// ==========================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

unsigned long lastGlareTime = 0;
bool highBeamOn = true;

// Releases pin for High Beam ON, pulls pin LOW for High Beam OFF
void setHighBeam(bool turnOn) {
  highBeamOn = turnOn;
  if (turnOn) {
    pinMode(RELAY_PIN, INPUT);    // High Beam ON (normal road condition)
  } else {
    pinMode(RELAY_PIN, OUTPUT);
    digitalWrite(RELAY_PIN, LOW); // High Beam OFF (when flashlight shines)
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  Serial.println("\nInitializing ESP32-CAM (OV3660) Headlight Dimmer...");

  setHighBeam(true);

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  
  config.pixel_format = PIXFORMAT_GRAYSCALE;
  config.frame_size   = FRAMESIZE_96X96;
  config.fb_count     = 1;
  config.fb_location  = CAMERA_FB_IN_DRAM;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    while (true) {
      delay(1000);
    }
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s != NULL) {
    s->set_vflip(s, 1);
    s->set_hmirror(s, 1);
  }

  Serial.println("Camera ready! High Beam is ON.");
}

void loop() {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture failed");
    delay(100);
    return;
  }

  uint32_t totalBrightness = 0;
  uint32_t glarePixels = 0;
  size_t totalPixels = fb->len;

  for (size_t i = 0; i < totalPixels; i++) {
    uint8_t pixel = fb->buf[i];
    totalBrightness += pixel;
    if (pixel >= PIXEL_GLARE_LEVEL) {
      glarePixels++;
    }
  }

  esp_camera_fb_return(fb);

  float avgBrightness = (float)totalBrightness / totalPixels;
  float glarePercent = ((float)glarePixels / totalPixels) * 100.0;

  bool flashlightDetected = (glarePercent >= GLARE_PERCENT_LIMIT) || 
                            (avgBrightness >= AVG_BRIGHTNESS_LIMIT);

  if (flashlightDetected) {
    lastGlareTime = millis();
    if (highBeamOn) {
      setHighBeam(false);
      Serial.println(">>> FLASHLIGHT DETECTED -> High Beam OFF");
    }
  } else {
    if (!highBeamOn && (millis() - lastGlareTime >= HOLD_OFF_MS)) {
      setHighBeam(true);
      Serial.println(">>> Road clear -> High Beam ON");
    }
  }

  Serial.printf("Avg: %.1f | Glare: %.1f%% | HighBeam: %s\n",
                avgBrightness, glarePercent, highBeamOn ? "ON" : "OFF");

  delay(80);
}
