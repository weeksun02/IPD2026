#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

const int RED_PINS[3] = {14, 32, 13};
const int BLUE_PINS[3] = {27, 26, 25};

// 발매트와 동일한 패킷 형식
struct WaterState {
  uint8_t waterOn;
  uint8_t tempLevel;
  uint8_t flowLevel;
};
static_assert(sizeof(WaterState) == 3, "Packet size mismatch");

// 첫 패킷 수신 전에는 상태 미확인 (출수 상태를 자체 결정하지 않음)
WaterState currentState{};
bool stateValid = false;
unsigned long lastReceiveTime = 0;
const unsigned long RECEIVE_TIMEOUT = 2000;
QueueHandle_t stateQueue = NULL;

const char* TEMP_NAMES[6] = {
  "냉수 3단계", "냉수 2단계", "냉수 1단계",
  "온수 1단계", "온수 2단계", "온수 3단계"
};
const char* FLOW_NAMES[4] = {
  "정지", "1단계 (약)", "2단계 (중)", "3단계 (강)"
};

void updateLEDs() {
  int redCount = 0;
  int blueCount = 0;
  if (stateValid && currentState.waterOn == 1) {
    if (currentState.tempLevel <= 2) {
      blueCount = 3 - currentState.tempLevel;
    } else {
      redCount = currentState.tempLevel - 2;
    }
  }
  for (int i = 0; i < 3; i++) {
    digitalWrite(RED_PINS[i], i < redCount ? HIGH : LOW);
    digitalWrite(BLUE_PINS[i], i < blueCount ? HIGH : LOW);
  }
}

// ESP-NOW 수신 콜백: 최신 상태만 큐에 보관
void OnDataRecv(const esp_now_recv_info_t *info,
                const uint8_t *data, int len) {
  if (stateQueue == NULL || len != sizeof(WaterState)) return;
  WaterState incoming;
  memcpy(&incoming, data, sizeof(incoming));
  if (incoming.waterOn > 1 || incoming.tempLevel > 5 ||
      incoming.flowLevel < 1 || incoming.flowLevel > 3) return;
  xQueueOverwrite(stateQueue, &incoming);
}

void printStatus() {
  Serial.println("========================");
  Serial.print("출수 명령 상태: ");
  Serial.println(currentState.waterOn ? "열림" : "닫힘");
  Serial.print("설정 온도: ");
  Serial.println(TEMP_NAMES[currentState.tempLevel]);
  Serial.print("설정 유량: ");
  Serial.println(FLOW_NAMES[currentState.flowLevel]);
  Serial.print("현재 유량 명령: ");
  Serial.println(currentState.waterOn ? FLOW_NAMES[currentState.flowLevel] : "정지");
  Serial.println("========================");
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 3; i++) {
    pinMode(RED_PINS[i], OUTPUT);
    pinMode(BLUE_PINS[i], OUTPUT);
  }
  updateLEDs();
  stateQueue = xQueueCreate(1, sizeof(WaterState));
  if (stateQueue == NULL) {
    Serial.println("상태 큐 생성 실패");
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  if (esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.println("WiFi 채널 설정 실패");
    return;
  }
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW 초기화 실패");
    return;
  }
  if (esp_now_register_recv_cb(OnDataRecv) != ESP_OK) {
    Serial.println("수신 함수 등록 실패");
    return;
  }
  Serial.print("LED 박스 MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.println("발매트 상태 수신 대기 중");
}

void loop() {
  // 공유기 채널을 따라가는 매트를 찾기 위해 수신 채널 순회.
  static uint8_t channel=1;
  static unsigned long lastHop=0;

  WaterState incoming;
  if (stateQueue != NULL &&
      xQueueReceive(stateQueue, &incoming, 0) == pdTRUE) {
    bool changed = !stateValid ||
      currentState.waterOn != incoming.waterOn ||
      currentState.tempLevel != incoming.tempLevel ||
      currentState.flowLevel != incoming.flowLevel;
    currentState = incoming;
    stateValid = true;
    lastReceiveTime = millis();
    if (changed) {
      updateLEDs();
      printStatus();
    }
  }
  if (stateValid && millis() - lastReceiveTime >= RECEIVE_TIMEOUT) {
    stateValid = false;
    updateLEDs();
    Serial.println("통신 끊김 - 상태 미확인, LED 소등");
  }
  if (!stateValid && millis()-lastHop >= 750) {
    lastHop=millis();
    channel=channel%13+1;
    esp_wifi_set_channel(channel,WIFI_SECOND_CHAN_NONE);
  }
  delay(10);
}
