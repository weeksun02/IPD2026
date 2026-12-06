#include <Wire.h>
#include <DFRobot_GP8302.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <time.h>
#include <freertos/queue.h>
#include "secrets.h"
#include "wifi_setup.h"
#include "AppLink.h"

// =====================================
// 1. 압력센서 설정
// =====================================

const int SENSOR_PINS[5] = {
  34, 35, 32, 33, 36
};

const char* BUTTON_NAMES[5] = {
  "온수 버튼",
  "냉수 버튼",
  "시작/정지 버튼",
  "유량+ 버튼",
  "유량- 버튼"
};

const int PRESS_THRESHOLD = 1200;
const int RELEASE_THRESHOLD = 700;

const unsigned long DEBOUNCE_TIME = 80;

// 버튼 상태 저장
bool isPressed[5] = {};
bool armed[5] = {};

unsigned long pressStartTime[5] = {};
unsigned long releaseStartTime[5] = {};

int peakPressure[5] = {};

// =====================================
// 2. 밸브 모듈 설정
// =====================================

DFRobot_GP8302 hotModule;
DFRobot_GP8302 coldModule;
DFRobot_GP8302 mixModule;

int hotStatus = -1;
int coldStatus = -1;
int mixStatus = -1;

bool valvesReady = false;

// =====================================
// 3. 초기 상태
// =====================================

bool waterOn = false;

// 초기 온도: 냉수 3단계
int tempLevel = 0;

// 초기 유량: 3단계 (강)
int flowLevel = 3;

// 온수 밸브 전류
const float HOT_CURRENT[6] = {
  4.0, 7.2, 10.4,
  13.6, 16.8, 20.0
};

// 냉수 밸브 전류
//const float COLD_CURRENT[6] = {
//  20.0, 16.8, 13.6,
//  10.4, 7.2, 4.0
//};
const float COLD_CURRENT[6] = {
  20.0, 19.5, 19.0,
  18.5, 18.0, 4.0
};

// 혼합수 밸브 전류
const float FLOW_CURRENT[4] = {
  4.0, 9.33, 14.67, 20.0
};

const char* TEMP_NAMES[6] = {
  "냉수 3단계",
  "냉수 2단계",
  "냉수 1단계",
  "온수 1단계",
  "온수 2단계",
  "온수 3단계"
};

const char* FLOW_NAMES[4] = {
  "정지",
  "1단계 (약)",
  "2단계 (중)",
  "3단계 (강)"
};

// =====================================
// 4. LED 박스 무선통신
// =====================================

uint8_t receiverAddress[] = {
  0x10, 0x06, 0x1C,
  0x90, 0x79, 0xA4
};

bool wirelessReady = false;

// LED 박스와 동일한 3바이트 상태 패킷
struct WaterState {
  uint8_t waterOn;
  uint8_t tempLevel;
  uint8_t flowLevel;
};
static_assert(sizeof(WaterState) == 3, "Packet size mismatch");
const unsigned long SYNC_INTERVAL = 500;
unsigned long lastSyncTime = 0;

void setupWireless() {

  if (esp_now_init() != ESP_OK) {

    Serial.println("ESP-NOW 초기화 실패");
    return;
  }

  esp_now_peer_info_t peerInfo = {};

  memcpy(
    peerInfo.peer_addr,
    receiverAddress,
    6
  );

  peerInfo.channel = 0;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {

    Serial.println("LED 박스 등록 실패");
    return;
  }

  wirelessReady = true;

  Serial.println("LED 박스 등록 성공");
}

// =====================================
// 5. LED 박스 전체 상태 전송
// =====================================

void sendState() {
  lastSyncTime = millis();
  if (!wirelessReady) return;

  WaterState state = {
    (uint8_t)(waterOn && valvesReady && !petLock),
    (uint8_t)tempLevel,
    (uint8_t)flowLevel
  };

  lastSyncTime = millis();
  // 주기 전송으로 일시적인 전송 실패를 복구
  esp_now_send(receiverAddress,
               reinterpret_cast<const uint8_t*>(&state),
               sizeof(state));
}

// =====================================
// 6. 밸브 초기화
// =====================================

void setupValves() {

  hotStatus = hotModule.begin(21, 22);
  coldStatus = coldModule.begin(18, 19);
  mixStatus = mixModule.begin(17, 16);

  Serial.print("온수 모듈: ");
  Serial.println(
    hotStatus == 0 ? "연결 성공" : "연결 실패"
  );

  Serial.print("냉수 모듈: ");
  Serial.println(
    coldStatus == 0 ? "연결 성공" : "연결 실패"
  );

  Serial.print("혼합수 모듈: ");
  Serial.println(
    mixStatus == 0 ? "연결 성공" : "연결 실패"
  );

  if (mixStatus == 0) {
    mixModule.output(4.0);
  }

  if (hotStatus == 0) {
    hotModule.output(4.0);
  }

  if (coldStatus == 0) {
    coldModule.output(4.0);
  }

  valvesReady = (
    hotStatus == 0 &&
    coldStatus == 0 &&
    mixStatus == 0
  );

  if (valvesReady) {
    Serial.println("밸브 3개 초기화 성공");
  } else {
    Serial.println("밸브 연결 오류 - 출수 금지");
  }
}

// =====================================
// 7. 밸브 제어
// =====================================

void updateValves() {

  if (!waterOn || !valvesReady || petLock) {

    // 혼합수 밸브 먼저 닫기
    if (mixStatus == 0) {
      mixModule.output(4.0);
    }

    if (hotStatus == 0) {
      hotModule.output(4.0);
    }

    if (coldStatus == 0) {
      coldModule.output(4.0);
    }

    return;
  }

  // 온수 밸브
  hotModule.output(
    HOT_CURRENT[tempLevel]
  );

  // 냉수 밸브
  coldModule.output(
    COLD_CURRENT[tempLevel]
  );

  // 혼합수 밸브
  mixModule.output(
    FLOW_CURRENT[flowLevel]
  );
}

// =====================================
// 8. 현재 상태 출력
// =====================================

void printStatus(int button, int pressure) {

  Serial.println("========================");

  Serial.print("인식된 버튼: ");
  Serial.println(BUTTON_NAMES[button]);

  Serial.print("최대 센서 인식값: ");
  Serial.println(pressure);

  if (waterOn && valvesReady && !petLock) {

    Serial.println("밸브 상태: 열림 명령");

    Serial.print("현재 유량: ");
    Serial.println(FLOW_NAMES[flowLevel]);

    Serial.print("현재 온도: ");
    Serial.println(TEMP_NAMES[tempLevel]);

    Serial.println("------------------------");

    Serial.print("온수 밸브: ");
    Serial.print(HOT_CURRENT[tempLevel], 2);
    Serial.println(" mA");

    Serial.print("냉수 밸브: ");
    Serial.print(COLD_CURRENT[tempLevel], 2);
    Serial.println(" mA");

    Serial.print("혼합수 밸브: ");
    Serial.print(FLOW_CURRENT[flowLevel], 2);
    Serial.println(" mA");

  } else {

    Serial.println("밸브 상태: 닫힘 명령");
    Serial.println("현재 유량: 정지");

    Serial.print("설정 유량: ");
    Serial.println(FLOW_NAMES[flowLevel]);

    Serial.print("설정 온도: ");
    Serial.println(TEMP_NAMES[tempLevel]);

    Serial.println("온수 밸브: 4.00 mA");
    Serial.println("냉수 밸브: 4.00 mA");
    Serial.println("혼합수 밸브: 4.00 mA");
  }

  Serial.println("========================");
}

// =====================================
// 9. 버튼 기능 실행
// =====================================

void handleButton(int button, int pressure) {

  if (petLock) {
    queueBlocked();
    return;
  }
  if (!valvesReady) {

    Serial.println("밸브 모듈 연결 오류");
    return;
  }

  bool stateChanged = false;

  switch (button) {

    // 온수
    case 0:

      if (tempLevel < 5) {
        tempLevel++;
        stateChanged = true;
      }

      break;

    // 냉수
    case 1:

      if (tempLevel > 0) {
        tempLevel--;
        stateChanged = true;
      }

      break;

    // 시작/정지
    case 2:

      if (waterOn) {
        waterOn = false;
        updateValves();
        finishSession(tempLevel, flowLevel);
      } else {
        if (!canStartSession()) return;
        beginSession();
        waterOn = true;
      }
      stateChanged = true;

      break;

    // 유량 증가
    case 3:

      if (flowLevel < 3) {
        flowLevel++;
        stateChanged = true;
      }

      break;

    // 유량 감소
    case 4:

      if (flowLevel > 1) {
        flowLevel--;
        stateChanged = true;
      }

      break;
  }

  // 상태가 변경된 경우에만 실행
  if (stateChanged) {

    updateValves();

    sendState();

    printStatus(button, pressure);
  }
}

// =====================================
// 10. 압력센서 측정
// =====================================

int readPressure(int pin) {

  long sum = 0;

  for (int i = 0; i < 10; i++) {

    sum += analogRead(pin);
    delay(1);
  }

  return sum / 10;
}

// =====================================
// 11. 초기 설정
// =====================================

void setup() {

  Serial.begin(115200);

  delay(2000);

  Serial.println("========================");
  Serial.println("스마트 절수페달 시작");
  Serial.println("========================");

  analogReadResolution(12);

  for (int i = 0; i < 5; i++) {

    pinMode(SENSOR_PINS[i], INPUT);

    isPressed[i] = false;
    armed[i] = false;

    pressStartTime[i] = 0;
    releaseStartTime[i] = 0;
    peakPressure[i] = 0;
  }

  setupValves();

  pinMode(0, INPUT_PULLUP);
  WiFi.mode(WIFI_STA);
  if (wifisetup::consumeSetupRequest() || !wifisetup::connectSaved()) {
    wifisetup::runSetupMode("SUGO-mat-01");
  }
  configTime(9 * 3600, 0, "pool.ntp.org", "time.google.com");
  setupWireless();
  startAppLink();

  updateValves();
  sendState();

  Serial.println("========================");
  Serial.println("초기화 완료");
  Serial.println("밸브 상태: 닫힘 명령");
  Serial.println("현재 유량: 정지");
  Serial.println("설정 유량: 3단계 (강)");
  Serial.println("설정 온도: 냉수 3단계");
  Serial.println("압력센서 입력 대기 중");
  Serial.println("========================");
}

// =====================================
// 12. 압력센서 반복 측정
// =====================================

void loop() {
  bool oldLock = petLock;
  serviceAppLink();
  if (petLock != oldLock) {
    if (petLock && waterOn) {
      waterOn = false;
      updateValves();
      finishSession(tempLevel, flowLevel);
    }
    for (int i=0;i<5;i++) {
      armed[i]=false; isPressed[i]=false;
      pressStartTime[i]=releaseStartTime[i]=0; peakPressure[i]=0;
    }
    sendState();
    Serial.println(petLock ? "앱 잠금 / 연결 미확인" : "앱 잠금 해제");
  }
  static unsigned long bootAt=0;
  if (digitalRead(0)==LOW) {
    if (!bootAt) bootAt=millis();
    if (millis()-bootAt>=3000) {
      if (waterOn) { waterOn=false; updateValves(); finishSession(tempLevel,flowLevel); }
      sendState();
      wifisetup::requestSetupMode();
    }
  } else bootAt=0;


  if (millis() - lastSyncTime >= SYNC_INTERVAL) {
    sendState();
  }

  for (int s = 0; s < 5; s++) {

    int sensorValue = readPressure(
      SENSOR_PINS[s]
    );

    unsigned long now = millis();

    // 전원 연결 직후 센서가
    // 눌리지 않은 상태인지 확인
    if (!armed[s]) {

      if (sensorValue <= RELEASE_THRESHOLD) {
        armed[s] = true;
      }

      continue;
    }

    // ---------------------------------
    // 아직 버튼을 밟지 않은 상태
    // ---------------------------------

    if (!isPressed[s]) {

      if (sensorValue >= PRESS_THRESHOLD) {

        if (pressStartTime[s] == 0) {

          pressStartTime[s] = now;
          peakPressure[s] = sensorValue;
        }

        if (sensorValue > peakPressure[s]) {
          peakPressure[s] = sensorValue;
        }

        if (now - pressStartTime[s]
            >= DEBOUNCE_TIME) {

          // 눌렸다는 사실만 저장
          // 아직 밸브 작동하지 않음
          isPressed[s] = true;

          releaseStartTime[s] = 0;
        }

      } else {

        pressStartTime[s] = 0;
        peakPressure[s] = 0;
      }
    }

    // ---------------------------------
    // 버튼을 밟고 있는 상태
    // ---------------------------------

    else {

      if (sensorValue > peakPressure[s]) {
        peakPressure[s] = sensorValue;
      }

      // 발을 뗐는지 확인
      if (sensorValue <= RELEASE_THRESHOLD) {

        if (releaseStartTime[s] == 0) {
          releaseStartTime[s] = now;
        }

        if (now - releaseStartTime[s]
            >= DEBOUNCE_TIME) {

          // 발을 뗐을 때 딱 한 번 실행
          handleButton(s, peakPressure[s]);

          // 버튼 상태 초기화
          isPressed[s] = false;

          pressStartTime[s] = 0;
          releaseStartTime[s] = 0;
          peakPressure[s] = 0;
        }

      } else {

        releaseStartTime[s] = 0;
      }
    }
  }

  delay(5);
}
