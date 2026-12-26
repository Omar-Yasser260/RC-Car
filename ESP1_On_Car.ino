#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>

// =================================
// SETTINGS
// =================================

#define CHANNEL 1
#define UART_BAUD 57600
#define UART_RX_PIN 16
#define UART_TX_PIN 17
#define LINK_TIMEOUT 300
#define SEND_INTERVAL 50

// =================================
// ESP-NOW DATA
// =================================

typedef struct __attribute__((packed)) {
  int16_t throttle;
  int16_t steer;
  uint8_t brake;
} ControlData;

volatile int16_t receivedThrottle = 0, receivedSteer = 0;
volatile uint8_t receivedBrake = 1;
volatile unsigned long lastReceive = 0;

unsigned long lastSend = 0;
bool receivedData = false, failsafeSent = false;

// =================================
// FRAME BUILDER
// =================================

void sendToArduino(int t, int s, int b) {
  char payload[24], frame[40];
  int n = snprintf(payload, sizeof(payload), "C,%d,%d,%d", t, s, b);
  if (n <= 0 || n >= sizeof(payload)) return;

  uint8_t checksum = 0;
  for (int i = 0; i < n; i++) checksum ^= payload[i];

  int len = snprintf(frame, sizeof(frame), "%s*%02X\n", payload, checksum);
  if (len > 0 && len < sizeof(frame))
    Serial2.write((uint8_t*)frame, len);
}

// =================================
// ESP-NOW RECEIVE CALLBACK
// =================================

#if ESP_IDF_VERSION_MAJOR >= 5
void onDataReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onDataReceive(const uint8_t *mac, const uint8_t *data, int len) {
#endif

  if (len != sizeof(ControlData)) return;

  ControlData incoming;
  memcpy(&incoming, data, sizeof(incoming));

  receivedThrottle = constrain(incoming.throttle, -100, 100);
  receivedSteer = constrain(incoming.steer, -100, 100);
  receivedBrake = incoming.brake ? 1 : 0;

  lastReceive = millis();
  receivedData = true;
  failsafeSent = false;
}

// =================================
// SETUP
// =================================

void setup() {
  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);

  Serial.println("ESP32 CAR RECEIVER");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW INIT FAILED");
    while (true) delay(1000);
  }

  esp_now_register_recv_cb(onDataReceive);
  Serial.println("ESP-NOW READY");
}

// =================================
// LOOP
// =================================

void loop() {
  unsigned long now = millis();

  if (now - lastSend >= SEND_INTERVAL) {
    lastSend = now;

    if (receivedData && now - lastReceive <= LINK_TIMEOUT) {
      sendToArduino(receivedThrottle, receivedSteer, receivedBrake);
    } else if (!failsafeSent) {
      sendToArduino(0, 0, 1);
      failsafeSent = true;
      Serial.println("CONNECTION LOST - FAILSAFE");
    }
  }
  delay(1);
}