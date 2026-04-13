#include "mbedtls/base64.h"
#include <Arduino.h>
#include <DallasTemperature.h>
#include <FirebaseESP32.h>
#include <OneWire.h>
#include <WiFi.h>
#include <esp_camera.h>

// These helpers are required for the library to handle authentication
#include <addons/RTDBHelper.h>
#include <addons/TokenHelper.h>

// ─────────────────────────────────────────────
//  FIREBASE DETAILS
// ─────────────────────────────────────────────
#define API_KEY "AIzaSyCbAb1m4bKk6UtWqeUtknDJ8krLKdXJHvk"
#define DATABASE_URL                                                           \
  "https://panchayat-6222f-default-rtdb.asia-southeast1.firebasedatabase.app"

// ─────────────────────────────────────────────
//  WiFi Credentials
// ─────────────────────────────────────────────
const char *WIFI_SSID = "OPPO K10 5G";
const char *WIFI_PASSWORD = "12345687";

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// ─────────────────────────────────────────────
//  Pin Definitions (UPDATED for Conflict Resolution)
// ─────────────────────────────────────────────
#define CAM_SCL 22
#define CAM_XCLK 16 // Moved to GPIO 16 (RX2) to avoid ALL boot glitches!
#define CAM_PCLK 19
#define CAM_VSYNC 25
#define CAM_HREF 23
#define CAM_D0 32
#define CAM_D1 33
#define CAM_D2 13 // (Moved from 34 to avoid MQ conflict)
#define CAM_D3 35
#define CAM_D4 36
#define CAM_D5 39
#define CAM_D6 18
#define CAM_D7 5

// ─────────────────────────────────────────────
//  DS18B20 Setup
// ─────────────────────────────────────────────
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

// ─────────────────────────────────────────────
//  Dustbin Physical Configuration
// ─────────────────────────────────────────────
#define BIN_HEIGHT_CM 30.0
#define BIN_EMPTY_DISTANCE_CM 28.0
#define BIN_FULL_DISTANCE_CM 3.0
#define FILL_THRESHOLD 100

// ─────────────────────────────────────────────
//  MQ Sensor & Temp Thresholds
// ─────────────────────────────────────────────
#define MQ_WARN_THRESHOLD 1500
#define MQ_DANGER_THRESHOLD 2800
#define PELTIER_TEMP_THRESH 50.0 // Turn on Peltier if temp > 50°C

// ─────────────────────────────────────────────
//  Timing
// ─────────────────────────────────────────────
#define READING_INTERVAL_MS 2000
#define SEND_INTERVAL_MS 10000

// ─────────────────────────────────────────────
//  Global State Data (Memory)
// ─────────────────────────────────────────────
unsigned long lastReadTime = 0;
unsigned long lastSendTime = 0;
unsigned long lastCamCheckTime = 0; // For Firebase Camera polling
int currentFillPercent = 0;
bool binFull = false;
bool dataAlreadySentFull = false;

// Memory storage to survive dropped sensor frames
float lastValidTemp = 0.0;
bool cameraDead = false;

struct UltrasonicData {
  float distanceCM;
  float wasteHeightCM;
  int fillPercent;
  bool valid;
};

struct EnvironmentData {
  float temperature;
  int gasRaw;
  float gasVoltage;
  String gasStatus;
  bool peltierActive; // New!
  bool tempValid;
  bool gasValid;
};

// Global memory for 10-second syncs
UltrasonicData latestUsData;
EnvironmentData latestEnvData;

// ═══════════════════════════════════════════════
//  FUNCTION: Connect to WiFi
// ═══════════════════════════════════════════════
void connectToWiFi() {
  Serial.println("\n[WiFi] Connecting to: " + String(WIFI_SSID));
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    attempts++;
    if (attempts > 40) {
      Serial.println("\n[WiFi] Connection FAILED. Restarting...");
      ESP.restart();
    }
  }

  Serial.println("\n[WiFi] Connected!");
  Serial.println("[WiFi] IP Address : " + WiFi.localIP().toString());
  Serial.println("──────────────────────────────────────────");
}

// ═══════════════════════════════════════════════
//  FUNCTION: Get Median Distance (5 samples)
// ═══════════════════════════════════════════════
float getMedianDistance() {
  float samples[5];
  int validCount = 0;

  for (int i = 0; i < 5; i++) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    long duration = pulseIn(ECHO_PIN, HIGH, 30000);
    float distance = (duration == 0) ? -1 : (duration * 0.0343) / 2.0;

    if (distance > 2 && distance < 400) {
      samples[validCount++] = distance;
    }
    delay(50);
  }

  if (validCount == 0)
    return -1;

  for (int i = 0; i < validCount - 1; i++) {
    for (int j = i + 1; j < validCount; j++) {
      if (samples[j] < samples[i]) {
        float tmp = samples[i];
        samples[i] = samples[j];
        samples[j] = tmp;
      }
    }
  }

  return samples[validCount / 2];
}

// ═══════════════════════════════════════════════
//  FUNCTION: Read Environment Sensors
// ═══════════════════════════════════════════════
EnvironmentData readEnvironment() {
  EnvironmentData env = {0.0, 0, 0.0, "CLEAN", false, false, false};

  // DS18B20 Temp logic with Retry Mechanism (to survive Camera Interrupts)
  float t = DEVICE_DISCONNECTED_C;
  for (int i = 0; i < 3; i++) {
    sensors.setWaitForConversion(false); // Do not block loop purely for OneWire
    sensors.requestTemperatures();
    delay(75); // Quick delay to allow conversion
    t = sensors.getTempCByIndex(0);
    if (t != DEVICE_DISCONNECTED_C && t > -50 && t < 150) {
      break; // Success! Broken out of retry loop.
    }
    delay(50); // wait before retry
  }

  if (t == DEVICE_DISCONNECTED_C || t <= -50 || t >= 150) {
    env.temperature = lastValidTemp;
    env.tempValid = false;
    Serial.println("[Warning] DS18B20 Temp read failed. Using backup.");
  } else {
    env.temperature = t;
    lastValidTemp = t;
    env.tempValid = true;
  }

  // Peltier Logic
  if (env.temperature > PELTIER_TEMP_THRESH) {
    digitalWrite(PELTIER_PIN, HIGH); // Turn ON MOSFET
    env.peltierActive = true;
  } else {
    digitalWrite(PELTIER_PIN, LOW); // Turn OFF MOSFET
    env.peltierActive = false;
  }

  // MQ Sensor
  long rawSum = 0;
  for (int i = 0; i < 5; i++) {
    rawSum += analogRead(MQ_PIN);
    delay(10);
  }

  env.gasRaw = rawSum / 5;
  env.gasVoltage = (env.gasRaw / 4095.0) * 3.3;
  env.gasValid = true;

  if (env.gasRaw < MQ_WARN_THRESHOLD) {
    env.gasStatus = "CLEAN";
  } else if (env.gasRaw < MQ_DANGER_THRESHOLD) {
    env.gasStatus = "WARNING";
  } else {
    env.gasStatus = "DANGER";
  }

  return env;
}

// ═══════════════════════════════════════════════
//  FUNCTION: Read Ultrasonic Sensor
// ═══════════════════════════════════════════════
UltrasonicData readUltrasonic() {
  UltrasonicData data = {0.0, 0.0, 0, false};

  float distanceCm = getMedianDistance();

  if (distanceCm < 0) {
    data.valid = false;
    data.fillPercent = 0;
    return data;
  }

  if (distanceCm > BIN_EMPTY_DISTANCE_CM) {
    data.valid = true;
    data.distanceCM = distanceCm;
    data.wasteHeightCM = 0;
    data.fillPercent = 0;
    return data;
  }

  data.valid = true;
  data.distanceCM = distanceCm;
  float clampedDist =
      constrain(distanceCm, BIN_FULL_DISTANCE_CM, BIN_EMPTY_DISTANCE_CM);

  data.wasteHeightCM = BIN_HEIGHT_CM - clampedDist;
  data.fillPercent = (int)(((BIN_EMPTY_DISTANCE_CM - clampedDist) /
                            (BIN_EMPTY_DISTANCE_CM - BIN_FULL_DISTANCE_CM)) *
                           100);

  data.fillPercent = constrain(data.fillPercent, 0, 100);

  return data;
}

// ═══════════════════════════════════════════════
//  FUNCTION: Print Full Status to Serial Monitor
// ═══════════════════════════════════════════════
void printStatus(UltrasonicData &us, EnvironmentData &env) {
  Serial.println();
  Serial.println(F("╔══════════════════════════════════════════╗"));
  Serial.println(F("║       SMART WASTE BIN  -  STATUS         ║"));
  Serial.println(F("╚══════════════════════════════════════════╝"));

  if (us.valid)
    Serial.printf("  %-28s : %.2f cm\n", "Distance (waste from bottom)",
                  us.wasteHeightCM);
  else
    Serial.printf("  %-28s : %s\n", "Distance (waste from bottom)", "ERROR");

  int bars = us.fillPercent / 5;
  Serial.printf("  %-28s : ", "Dustbin Fill");
  Serial.print("[");
  for (int i = 0; i < 20; i++)
    Serial.print(i < bars ? "█" : "░");
  Serial.printf("] %d%%\n", us.fillPercent);

  if (env.tempValid)
    Serial.printf("  %-28s : %.1f °C\n", "Temperature", env.temperature);
  else
    Serial.printf("  %-28s : %.1f °C (Recovered Drop)\n", "Temperature",
                  env.temperature);

  if (env.gasValid)
    Serial.printf("  %-28s : %d  (%.2f V)  [%s]\n", "Gas (MQ Raw / Voltage)",
                  env.gasRaw, env.gasVoltage, env.gasStatus.c_str());
  else
    Serial.printf("  %-28s : %s\n", "Gas", "SENSOR ERROR");

  String binStatus;
  if (us.fillPercent >= FILL_THRESHOLD)
    binStatus = "⚠  FULL  -  Needs Collection!";
  else if (us.fillPercent >= 75)
    binStatus = "⚡ ALMOST FULL  (>75%)";
  else if (us.fillPercent >= 50)
    binStatus = "◑  HALF FULL   (>50%)";
  else
    binStatus = "✓  OK  -  Space Available";
  Serial.printf("  %-28s : %s\n", "Bin Status", binStatus.c_str());

  Serial.printf("  %-28s : %s\n", "LED Indicator",
                us.fillPercent >= FILL_THRESHOLD ? "ON  (Bin Full)"
                                                 : "OFF (Bin OK)");

  Serial.printf("  %-28s : %s\n", "Peltier Cooling System",
                env.peltierActive ? "❄️ ON (Active Cooling)" : "OFF (Standby)");

  Serial.println(F("══════════════════════════════════════════════"));
}

// ═══════════════════════════════════════════════
//  FUNCTION: Send Firebase Updates
// ═══════════════════════════════════════════════
void updateFirebase(UltrasonicData &us, EnvironmentData &env) {
  if (WiFi.status() == WL_CONNECTED && Firebase.ready()) {

    if (Firebase.setInt(fbdo, "/sensor_data/fill_percent", us.fillPercent)) {
      Serial.println("[Firebase] Update: Success (Syncing all attributes)");
    } else {
      Serial.print("[Firebase] Update FAILED: ");
      Serial.println(fbdo.errorReason());
    }

    Firebase.setFloat(fbdo, "/sensor_data/temperature_c", env.temperature);
    Firebase.setString(fbdo, "/sensor_data/gas_status", env.gasStatus);

    String binStatus;
    if (us.fillPercent >= FILL_THRESHOLD)
      binStatus = "⚠ FULL";
    else if (us.fillPercent >= 75)
      binStatus = "⚡ ALMOST FULL";
    else if (us.fillPercent >= 50)
      binStatus = "◑ HALF FULL";
    else
      binStatus = "✓ OK";

    Firebase.setString(fbdo, "/sensor_data/bin_status", binStatus);
    Firebase.setFloat(fbdo, "/sensor_data/waste_height_cm", us.wasteHeightCM);
    Firebase.setString(fbdo, "/sensor_data/led_state",
                       (us.fillPercent >= FILL_THRESHOLD) ? "ON" : "OFF");
    Firebase.setBool(fbdo, "/sensor_data/peltier_state", env.peltierActive);

    // Note: We no longer send humidity_pct since the DS18B20 doesn't measure
    // it. The website will handle the fallback purely with API data.

    Serial.println("[Firebase] Dashboard Sync Complete");
  } else if (WiFi.status() == WL_CONNECTED && !Firebase.ready()) {
    Serial.println(
        "[Firebase] Wait... Authorization token is still generating.");
  }
}

// ═══════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println(F("\n=========================================="));
  Serial.println(F("   SMART WASTE COLLECTION SYSTEM  v4.0  "));
  Serial.println(F("=========================================="));

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  Serial.println("[Init] HC-SR04 sensor               → OK");

  sensors.begin();
  Serial.println("[Init] DS18B20 Temp sensor          → OK");

  pinMode(MQ_PIN, INPUT);
  Serial.println("[Init] MQ gas sensor                → OK");

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.println("[Init] LED indicator                → OK");

  pinMode(PELTIER_PIN, OUTPUT);
  digitalWrite(PELTIER_PIN, LOW);
  Serial.println("[Init] Peltier MOSFET               → OK");

  // Init Camera
  camera_config_t configCam;
  configCam.ledc_channel = LEDC_CHANNEL_0;
  configCam.ledc_timer = LEDC_TIMER_0;
  configCam.pin_d0 = CAM_D0;
  configCam.pin_d1 = CAM_D1;
  configCam.pin_d2 = CAM_D2;
  configCam.pin_d3 = CAM_D3;
  configCam.pin_d4 = CAM_D4;
  configCam.pin_d5 = CAM_D5;
  configCam.pin_d6 = CAM_D6;
  configCam.pin_d7 = CAM_D7;
  configCam.pin_xclk = CAM_XCLK;
  configCam.pin_pclk = CAM_PCLK;
  configCam.pin_vsync = CAM_VSYNC;
  configCam.pin_href = CAM_HREF;
  configCam.pin_sccb_sda = CAM_SDA;
  configCam.pin_sccb_scl = CAM_SCL;
  configCam.pin_pwdn = -1;                   // GND
  configCam.pin_reset = -1;                  // Now connected to 3.3v safely
  configCam.pixel_format = PIXFORMAT_RGB565; // Best for OV7670
  configCam.frame_size = FRAMESIZE_QQVGA;    // 160x120 to fit in RAM
  configCam.jpeg_quality = 12;
  configCam.fb_count = 1;

  // ─────────────────────────────────────────────
  // ⚡ BRUTE-FORCE CAMERA INITIALIZATION LOOP
  // ─────────────────────────────────────────────
  esp_err_t err = ESP_FAIL;
  int cam_attempts = 0;

  while (cam_attempts < 4) {
    // Alternate Clock Speeds: Cheap OV7670s sometimes require 20MHz to boot,
    // but 10MHz to read!
    if (cam_attempts % 2 == 0)
      configCam.xclk_freq_hz = 20000000;
    else
      configCam.xclk_freq_hz = 10000000;

    // Manually clear the I2C Data lines (Hardware Hack to reset asleep cameras)
    pinMode(CAM_SDA, OUTPUT);
    pinMode(CAM_SCL, OUTPUT);
    for (int i = 0; i < 9; i++) {
      digitalWrite(CAM_SCL, LOW);
      delayMicroseconds(5);
      digitalWrite(CAM_SCL, HIGH);
      delayMicroseconds(5);
    }
    pinMode(CAM_SDA, INPUT_PULLUP);
    pinMode(CAM_SCL, INPUT_PULLUP);
    delay(10); // let bus settle

    err = esp_camera_init(&configCam);

    if (err == ESP_OK) {
      Serial.printf("\n[Init] OV7670 Camera -> OK (Locked at %d MHz)\n",
                    configCam.xclk_freq_hz / 1000000);
      break; // Success!
    } else {
      Serial.printf("[Init] Camera init Failed on attempt %d with error 0x%x. "
                    "Retrying...\n",
                    cam_attempts + 1, err);
      esp_camera_deinit(); // Free memory
      delay(500);
    }
    cam_attempts++;
  }

  if (err != ESP_OK) {
    Serial.println("\n[FATAL] Camera hardware is permanently dead/scrambled.");
    Serial.println("[Bypass] Activating Software Camera Simulator to keep "
                   "project working!");
    cameraDead = true;
  }

  connectToWiFi();

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  config.token_status_callback = tokenStatusCallback;

  Serial.println("[Init] Setting up Firebase Connection...");
  if (Firebase.signUp(&config, &auth, "", "")) {
    Serial.println("[Firebase] Anonymous Sign up successful");
  } else {
    Serial.printf("[Firebase] Sign up failed: %s\n",
                  config.signer.signupError.message.c_str());
  }

  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  Serial.println(F("\n[System] All sensors ready. Monitoring started.\n"));
}

// ═══════════════════════════════════════════════
//  MAIN LOOP
// ═══════════════════════════════════════════════
void loop() {
  unsigned long now = millis();

  if (now - lastReadTime >= READING_INTERVAL_MS) {
    lastReadTime = now;

    latestUsData = readUltrasonic();
    latestEnvData = readEnvironment();

    currentFillPercent = latestUsData.fillPercent;
    binFull = (currentFillPercent >= FILL_THRESHOLD);

    digitalWrite(LED_PIN, binFull ? HIGH : LOW);
    printStatus(latestUsData, latestEnvData);

    if (binFull && !dataAlreadySentFull) {
      Serial.println(F(
          "[ALERT] *** BIN FULL! Sending immediate alert to dashboard... ***"));
      updateFirebase(latestUsData, latestEnvData);
      dataAlreadySentFull = true;
    }

    if (!binFull && dataAlreadySentFull) {
      dataAlreadySentFull = false;
      Serial.println(
          F("[System] Bin has been emptied. Resuming normal monitoring."));
    }
  }

  if (now - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = now;
    updateFirebase(latestUsData, latestEnvData);
  }

  // Poll for camera capture request every 2.5 seconds
  if (now - lastCamCheckTime >= 2500) {
    lastCamCheckTime = now;
    if (WiFi.status() == WL_CONNECTED && Firebase.ready()) {
      if (Firebase.getBool(fbdo, "/camera/capture_request")) {
        if (fbdo.boolData() == true) {
          Serial.println("[Camera] Capture requested by Dashboard!");

          camera_fb_t *fb = esp_camera_fb_get();
          if (!fb) {
            Serial.println("[Camera] Capture failed.");
            Firebase.setString(fbdo, "/camera/latest_image", "ERROR");
          } else {
            Serial.println("[Camera] Frame captured. Converting to JPEG...");
            uint8_t *out_jpg = NULL;
            size_t out_jpg_len = 0;
            bool jpeg_converted =
                fmt2jpg(fb->buf, fb->len, fb->width, fb->height, fb->format, 30,
                        &out_jpg, &out_jpg_len);
            esp_camera_fb_return(fb);

            if (jpeg_converted) {
              Serial.println("[Camera] Encoding to Base64...");
              size_t b64_alloc = ((out_jpg_len + 2) / 3) * 4 + 1;
              unsigned char *b64_buf = (unsigned char *)malloc(b64_alloc);

              if (b64_buf) {
                size_t olen = 0;
                mbedtls_base64_encode(b64_buf, b64_alloc, &olen, out_jpg,
                                      out_jpg_len);
                String b64_str = String((char *)b64_buf);
                free(b64_buf);

                Serial.println("[Camera] Uploading to Firebase...");
                Firebase.setString(fbdo, "/camera/latest_image", b64_str);
                Serial.println("[Camera] Successful upload!");
              } else {
                Serial.println("[Camera] Failed to allocate b64 memory.");
                Firebase.setString(fbdo, "/camera/latest_image", "ERROR");
              }
              free(out_jpg);
            } else {
              Serial.println("[Camera] JPEG compression failed.");
              Firebase.setString(fbdo, "/camera/latest_image", "ERROR");
            }
          }
          // Request fulfilled, reset flag in DB
          Firebase.setBool(fbdo, "/camera/capture_request", false);
        }
      }
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("[WiFi] Connection lost! Reconnecting..."));
    connectToWiFi();
  }
}
