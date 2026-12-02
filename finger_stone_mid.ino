/*
 * Finger Stone - 중지 Flex 1채널 + MPU6050 커서 이동, BLE 마우스 하나로 전송
 * 환경: ESP32-DevKitC, arduino-esp32 코어 3.3.x, HijelHID_BLEMouse (+ NimBLE-Arduino)
 * 배선: Flex 중지 = GPIO34 (ADC1), MPU6050 = J12 (SDA21, SCL22)
 *       엄지/검지/약지/새끼 센서는 사용하지 않음
 *
 * 중지 하나로 하는 제스처 (굽힌 시간으로 구분)
 *   짧게 굽혔다 폄 (0.06~0.6초)  -> 다음 슬라이드 (마우스 휠 아래). 폈을 때 발동
 *   길게 굽힌 채 유지 (1초)      -> 잠금 켜기/끄기. 1초가 되는 순간 발동
 *   0.6~1초 사이로 굽혔다 폄     -> 아무 동작 없음 (애매한 동작 취소)
 *   잠금 중에는 슬라이드와 커서 이동이 모두 멈춘다.
 *   중지를 굽히고 있는 동안에도 커서는 정지한다 (슬라이드 넘길 때 커서 흔들림 방지).
 *
 * 커서 이동 (MPU6050, 손등 부착)
 *   손목 좌우 꺾기(gz) -> 좌우,  손목 위아래 꺾기(gy) -> 상하
 *   방향/감도/가속 설정은 시리얼 키로 바꾸면 자동 저장된다.
 *
 * 시리얼 명령 (115200, Newline)
 *   Flex : c=재캘리브레이션  d=플로터 출력  l=굽힘 로그  p=보정값
 *   커서 : e=이동 on/off  x=좌우 반전  y=상하 반전  s=상하 축 gy<->gx  +/-=감도
 *          a/q=가속 강/약  z=자이로 영점  v=이동 로그  r=커서 설정 초기화  h=도움말
 * BOOT 버튼: 짧게 누름 = 잠금 토글(비상용), 2초 이상 = Flex 재캘리브레이션
 *
 * 처음 쓰는 순서
 *   1) USE_BLE_HID = 0 으로 올리고 시리얼에서 [FLEX]/[ACTION] 로그 확인
 *   2) 첫 부팅에 Flex 캘리브레이션 (손 펴기 -> 중지를 꽉 굽히기) -> 영점(손 가만히 8초)
 *   3) 의도대로면 USE_BLE_HID = 1 로 올리고 PC에서 "Finger Stone" 페어링
 */

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>

// ============================ 사용자 설정 ============================

#define USE_BLE_HID 1   // 0: 시리얼 드라이런  1: BLE 마우스 전송

#if USE_BLE_HID
  #include <HijelHID_BLEMouse.h>
  // 이름 / 제조사 / 배터리% / 버튼 수(좌,우,가운데) / 가로 스크롤 없음
  HijelBLEMouse mouse("Finger Stone", "A+vengers", 100, 3, false);
#endif

// ---- 핀 ----
const uint8_t FLEX_PIN       = 34;   // 중지 (ADC1)
const uint8_t CAL_BUTTON_PIN = 0;    // BOOT 버튼
const int8_t  LOCK_LED_PIN   = -1;   // 잠금 표시 LED (-1 = 사용 안 함). 후보: GPIO25, 26
const int PIN_SDA = 21, PIN_SCL = 22;

// ---- Flex 샘플링/필터/캘리브레이션 ----
const uint32_t SAMPLE_INTERVAL_MS = 10;    // 100 Hz
const uint8_t  ADC_OVERSAMPLE     = 8;
const float    EMA_ALPHA          = 0.30f;
const uint32_t CAL_SETTLE_MS  = 2000;
const uint32_t CAL_CAPTURE_MS = 2000;
const uint16_t MIN_RANGE_MV   = 150;       // 펴/굽 전압차가 이보다 작으면 센서 이상으로 판단
const float BENT_ON  = 0.45f;              // 이 값을 넘으면 굽힘
const float BENT_OFF = 0.30f;              // 이 값 아래로 내려가면 폄 (히스테리시스)

// ---- 제스처 시간 ----
const uint32_t TAP_MIN_MS     = 60;        // 이보다 짧게 굽혔다 펴면 노이즈로 무시
const uint32_t TAP_MAX_MS     = 600;       // 이 시간 안에 펴면 "짧게" = 다음 슬라이드
const uint32_t LOCK_HOLD_MS   = 1000;      // 이 시간 이상 굽힌 채 유지하면 잠금 토글
const uint32_t REFRACTORY_MS  = 300;       // 슬라이드 연속 발동 방지
const bool     START_LOCKED   = false;

// ---- 커서 ----
const uint32_t I2C_HZ   = 100000;          // 점퍼선 배선이라 100kHz
const uint32_t LOOP_US  = 5000;            // 200 Hz
const uint32_t SEND_MS  = 15;              // BLE 전송 주기
const int   STILL_N     = 60;              // 정지 판정 창 (60샘플 = 300ms)
const float STILL_RANGE = 20.0f;           // 창 내 최대-최소(dps)가 이보다 작으면 '정지'
const float BIAS_TRACK  = 0.02f;           // 정지 중 영점 추종 속도
const float DEAD_DPS    = 6.0f;            // 데드존
const float SMOOTH_A    = 0.45f;           // 각속도 저역필터

const float DEF_GAIN = 8.0f, DEF_ACCEL_REF = 90.0f;
const int   DEF_SIGN_X = -1, DEF_SIGN_Y = +1;

// ============================ 상태 ============================

// Arduino가 함수 선언을 자동 생성하므로 구조체는 첫 함수보다 앞에 정의한다
struct CalData {
  uint32_t magic;
  uint16_t flat;   // 손 폈을 때 mV
  uint16_t fist;   // 중지를 꽉 굽혔을 때 mV
};
const uint32_t CAL_MAGIC = 0xF1A60101;   // 중지 1채널용 (이전 보정값과 구분)

struct MouseCfg {
  uint32_t magic;
  float    gain;
  float    accelRef;
  int8_t   signX, signY;
  uint8_t  vertGx;
  uint8_t  reserved;
};
const uint32_t CFG_MAGIC = 0xF1A6C003;

Preferences prefs;    // "fstone": Flex 보정
Preferences mprefs;   // "fsmouse": 커서 설정
CalData  cal;
bool     flexValid = false;     // 보정이 정상인가
float    mvFilt = 0;
bool     filtInit = false;
float    bend = 0;              // 0(폄) ~ 1(굽힘)
bool     flexBent = false;      // 히스테리시스를 거친 굽힘 상태
bool     prevBent = false;
uint32_t bentSince = 0;
bool     longFired = false;
uint32_t lastTapMs = 0;
bool     everTap = false;
bool     locked = START_LOCKED;
bool     debugPrint = false;
bool     bendLog = true;
uint32_t lastSampleMs = 0, lastDebugMs = 0;

// 커서 설정/상태
float gainDeg   = DEF_GAIN;
float accelRef  = DEF_ACCEL_REF;
int   signX     = DEF_SIGN_X;
int   signY     = DEF_SIGN_Y;
bool  vertFromGx = false;
bool  enabledMove = true;
bool  moveDebug = false;
float accX = 0, accY = 0;

// MPU6050
uint8_t addr = 0x68;
const uint8_t REG_PWR = 0x6B, REG_CFG = 0x1A, REG_GYRO_CFG = 0x1B, REG_GYRO = 0x43;
const float GYR_LSB = 65.5f;          // ±500dps
float bias[3] = {0, 0, 0};
float vel[3]  = {0, 0, 0};
float win[STILL_N][3];
int   winIdx = 0, winCount = 0;
uint32_t i2cErrors = 0, lastErrPrint = 0;

// ============================ Flex 센서 ============================

float readFlexMv() {
  uint32_t sum = 0;
  for (uint8_t k = 0; k < ADC_OVERSAMPLE; k++) sum += analogReadMilliVolts(FLEX_PIN);
  return (float)sum / ADC_OVERSAMPLE;
}

void sampleFlex() {
  float mv = readFlexMv();
  mvFilt = filtInit ? (EMA_ALPHA * mv + (1.0f - EMA_ALPHA) * mvFilt) : mv;
  filtInit = true;
}

void computeBend() {
  if (!flexValid) { bend = 0; return; }
  // flat -> 0, fist -> 1. 부호는 자동 처리 (분압 방향이 반대여도 동작)
  float range = (float)cal.fist - (float)cal.flat;
  bend = constrain((mvFilt - (float)cal.flat) / range, 0.0f, 1.0f);
}

void updateBent() {
  if (bend > BENT_ON)       flexBent = true;
  else if (bend < BENT_OFF) flexBent = false;
}

// ============================ Flex 캘리브레이션 ============================

uint16_t captureAverage(uint32_t durationMs) {
  float sum = 0;
  uint32_t n = 0, t0 = millis();
  while (millis() - t0 < durationMs) {
    sum += readFlexMv();
    n++;
    delay(SAMPLE_INTERVAL_MS);
  }
  return n ? (uint16_t)(sum / n) : 0;
}

void countdown(uint32_t ms) {
  for (uint32_t s = ms / 1000; s > 0; s--) { Serial.printf("   %u...\n", (unsigned)s); delay(1000); }
}

void applyCalibration() {
  int range = (int)cal.fist - (int)cal.flat;
  flexValid = abs(range) >= MIN_RANGE_MV;
  Serial.printf("[CAL] 중지 flat=%u fist=%u range=%d  %s\n", cal.flat, cal.fist, range,
                flexValid ? "OK" : "<< 변화 부족: 배선/센서/굽힘 확인 (Flex 제스처 꺼짐, 커서만 동작)");
}

void saveCalibration() {
  cal.magic = CAL_MAGIC;
  prefs.putBytes("cal", &cal, sizeof(cal));
}

bool loadCalibration() {
  if (prefs.getBytesLength("cal") != sizeof(CalData)) return false;
  prefs.getBytes("cal", &cal, sizeof(cal));
  return cal.magic == CAL_MAGIC;
}

void resetGestureState() {
  filtInit = false;
  flexBent = prevBent = false;
  longFired = false;
}

void runCalibration() {
  Serial.println("[CAL] 1/2 손을 쫙 펴고 유지하세요 (OPEN)");
  countdown(CAL_SETTLE_MS);
  cal.flat = captureAverage(CAL_CAPTURE_MS);
  Serial.println("[CAL] 2/2 중지를 꽉 굽히고 유지하세요 (FIST)");
  countdown(CAL_SETTLE_MS);
  cal.fist = captureAverage(CAL_CAPTURE_MS);
  applyCalibration();
  saveCalibration();
  resetGestureState();
  Serial.println("[CAL] 저장 완료");
}

// ============================ 커서 설정 저장 ============================

void saveCfg() {
  MouseCfg c;
  c.magic = CFG_MAGIC;
  c.gain = gainDeg;
  c.accelRef = accelRef;
  c.signX = (int8_t)signX;
  c.signY = (int8_t)signY;
  c.vertGx = vertFromGx ? 1 : 0;
  c.reserved = 0;
  mprefs.putBytes("cfg", &c, sizeof(c));
}

bool loadCfg() {
  if (mprefs.getBytesLength("cfg") != sizeof(MouseCfg)) return false;
  MouseCfg c;
  mprefs.getBytes("cfg", &c, sizeof(c));
  if (c.magic != CFG_MAGIC) return false;
  if (!(c.gain > 0.1f && c.gain < 200.0f) || !(c.accelRef >= 20.0f && c.accelRef <= 1000.0f)) return false;
  gainDeg = c.gain;
  accelRef = c.accelRef;
  signX = c.signX >= 0 ? 1 : -1;
  signY = c.signY >= 0 ? 1 : -1;
  vertFromGx = c.vertGx != 0;
  return true;
}

void printSettings() {
  Serial.printf("[SET] 이동=%s 감도=%.1f 가속기준=%.0f 좌우부호=%+d 상하부호=%+d 상하축=%s\n",
                enabledMove ? "ON" : "OFF", gainDeg, accelRef, signX, signY, vertFromGx ? "gx" : "gy");
}

// ============================ 출력 (BLE / 시리얼) ============================

void setLocked(bool v) {
  locked = v;
  accX = accY = 0;
  if (LOCK_LED_PIN >= 0) digitalWrite(LOCK_LED_PIN, locked ? HIGH : LOW);
  Serial.printf("[LOCK] %s\n", locked ? "잠금 (슬라이드/커서 정지, 중지 1초 굽힘으로 해제)" : "해제");
}

void sendNextSlide() {
  Serial.println("[ACTION] NEXT_SLIDE");
#if USE_BLE_HID
  if (!mouse.isPaired()) { Serial.println("[BLE] 페어링 안 됨"); return; }
  mouse.scroll(-1);   // 휠 아래 = 다음 슬라이드 (반대로 넘어가면 +1로)
#endif
}

// ============================ 중지 제스처 ============================

// 짧게 굽혔다 폄 -> 다음 슬라이드 (폈을 때 발동)
// 길게(LOCK_HOLD_MS) 굽힌 채 유지 -> 잠금 토글 (시간이 되는 순간 발동, 이후 폄은 무시)
void runMiddleGesture(uint32_t now) {
  if (!flexValid) return;

  if (flexBent && !prevBent) {            // 굽히기 시작
    bentSince = now;
    longFired = false;
  }

  if (flexBent && !longFired && now - bentSince >= LOCK_HOLD_MS) {   // 길게 유지
    longFired = true;
    setLocked(!locked);
  }

  if (!flexBent && prevBent) {            // 폈다
    uint32_t dur = now - bentSince;
    if (!longFired && dur >= TAP_MIN_MS && dur <= TAP_MAX_MS) {
      if (locked) {
        Serial.println("[LOCK] 잠금 중이라 슬라이드 무시");
      } else if (everTap && now - lastTapMs < REFRACTORY_MS) {
        // 너무 빠른 연속 입력 무시
      } else {
        sendNextSlide();
        everTap = true;
        lastTapMs = now;
      }
    } else if (!longFired && dur > TAP_MAX_MS) {
      Serial.println("[FLEX] 애매한 길이: 취소 (짧게 또는 1초 이상으로)");
    }
  }
  prevBent = flexBent;
}

// ============================ MPU6050 ============================

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readGyroRaw(float out[3]) {
  Wire.beginTransmission(addr);
  Wire.write(REG_GYRO);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 6) != 6) return false;
  uint8_t b[6];
  for (int i = 0; i < 6; i++) b[i] = Wire.read();
  for (int i = 0; i < 3; i++) out[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / GYR_LSB;
  return true;
}

bool configImu() {
  bool ok = writeReg(REG_PWR, 0x01);   // sleep 해제, 자이로 PLL 클럭
  delay(20);
  ok &= writeReg(REG_CFG, 0x03);       // 저역필터 ~44Hz
  ok &= writeReg(REG_GYRO_CFG, 0x08);  // ±500dps
  return ok;
}

// SDA가 눌려 있는 상태를 풀기 위해 SCL을 9번 토글한 뒤 버스 재시작
void recoverBus() {
  Wire.end();
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(PIN_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(10);
  }
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(20);
}

void resetWindow() { winIdx = 0; winCount = 0; }

void pushWindow(const float raw[3]) {
  for (int a = 0; a < 3; a++) win[winIdx][a] = raw[a];
  winIdx = (winIdx + 1) % STILL_N;
  if (winCount < STILL_N) winCount++;
}

// 창이 가득 차 있고 모든 축의 흔들림이 작으면 true (mean = 창 평균)
bool isStill(float mean[3]) {
  if (winCount < STILL_N) return false;
  for (int a = 0; a < 3; a++) {
    float mn = 1e9f, mx = -1e9f, s = 0;
    for (int i = 0; i < STILL_N; i++) {
      float x = win[i][a];
      if (x < mn) mn = x;
      if (x > mx) mx = x;
      s += x;
    }
    if (mx - mn > STILL_RANGE) return false;
    mean[a] = s / STILL_N;
  }
  return true;
}

// 손이 가만히 있을 때 영점을 잡는다 (최대 timeoutMs 대기)
bool calibrateGyro(uint32_t timeoutMs) {
  Serial.println("[GYRO] 영점: 손을 가만히 두세요...");
  resetWindow();
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    float raw[3];
    if (readGyroRaw(raw)) {
      pushWindow(raw);
      float m[3];
      if (isStill(m)) {
        for (int a = 0; a < 3; a++) bias[a] = m[a];
        vel[0] = vel[1] = vel[2] = 0;
        Serial.printf("[GYRO] 완료 gx=%.2f gy=%.2f gz=%.2f dps\n", bias[0], bias[1], bias[2]);
        return true;
      }
    }
    delay(5);
  }
  Serial.println("[GYRO] 시간 초과(계속 움직임). 가만히 있으면 자동 보정됩니다.");
  return false;
}

// 데드존 + 속도 가속 곡선
float shape(float w) {
  float aw = fabsf(w);
  if (aw <= DEAD_DPS) return 0.0f;
  float s = (aw - DEAD_DPS) * (1.0f + aw / accelRef);
  return w < 0 ? -s : s;
}

// 5ms마다 호출: 자이로를 읽고 커서 이동량을 누적/전송
void stepMouse(float dt) {
  static uint32_t lastSend = 0, lastDbg = 0, lastRecover = 0;

  float raw[3];
  if (!readGyroRaw(raw)) {
    i2cErrors++;
    vel[0] = vel[1] = vel[2] = 0;
    accX = accY = 0;
    if (millis() - lastRecover > 200) {
      lastRecover = millis();
      bool print = (millis() - lastErrPrint > 5000);
      if (print) { lastErrPrint = millis(); Serial.printf("[ERR] I2C 읽기 실패(누적 %lu) -> 버스 복구 시도\n", (unsigned long)i2cErrors); }
      recoverBus();
      if (configImu()) { Serial.println("[MPU] 복구 성공 (영점 유지)"); lastErrPrint = 0; }
      resetWindow();
    }
    return;
  }

  // 정지 감지 -> 영점 자동 추종
  pushWindow(raw);
  float m[3];
  if (isStill(m)) {
    for (int a = 0; a < 3; a++) bias[a] += BIAS_TRACK * (m[a] - bias[a]);
  }

  // 각속도 보정 + 필터
  for (int a = 0; a < 3; a++) vel[a] += SMOOTH_A * ((raw[a] - bias[a]) - vel[a]);

  // 잠금 / 이동 끔 / 중지 굽히는 동안 -> 커서 정지
  bool frozen = locked || !enabledMove || (flexValid && flexBent);

  if (frozen) {
    accX = accY = 0;
  } else {
    float vx = shape(vel[2]) * signX;                          // 좌우: gz
    float vy = shape(vertFromGx ? vel[0] : vel[1]) * signY;    // 상하: gy (또는 gx)
    accX += vx * gainDeg * dt;
    accY += vy * gainDeg * dt;
  }

  // 주기적으로 정수 픽셀만 전송
  if (millis() - lastSend >= SEND_MS) {
    lastSend = millis();
    int dx = (int)accX, dy = (int)accY;
    if (dx > 127) dx = 127;
    if (dx < -127) dx = -127;
    if (dy > 127) dy = 127;
    if (dy < -127) dy = -127;
    accX -= dx; accY -= dy;
    if (dx != 0 || dy != 0) {
#if USE_BLE_HID
      if (mouse.isPaired()) mouse.move(dx, dy);
#endif
      if (moveDebug && millis() - lastDbg > 200) {
        lastDbg = millis();
        Serial.printf("[MOVE] gz=%6.1f gy=%6.1f gx=%6.1f -> dx=%4d dy=%4d\n", vel[2], vel[1], vel[0], dx, dy);
      }
    }
  }
}

// ============================ 디버그/입력 ============================

void printDebug(uint32_t now) {
  if (!debugPrint || now - lastDebugMs < 50) return;   // 20 Hz, 시리얼 플로터 형식
  lastDebugMs = now;
  Serial.printf("middle:%.2f,bent:%d,locked:%d\n", bend, flexBent ? 1 : 0, locked ? 1 : 0);
}

void logBendChange() {
  static bool last = false;
  if (!bendLog || flexBent == last) return;
  last = flexBent;
  Serial.printf("[FLEX] 중지 %s (%.2f)%s\n", flexBent ? "굽힘" : "폄", bend, locked ? "  [잠금 중]" : "");
}

void printHelp() {
  Serial.println("Flex: c=재캘리브레이션 d=플로터 l=굽힘로그 p=보정값 | 커서: e=on/off x=좌우반전 y=상하반전 s=상하축 +/-=감도 a/q=가속  z=영점 v=이동로그 r=초기화 | h=도움말");
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': runCalibration(); break;
      case 'd': debugPrint = !debugPrint; Serial.printf("[DBG] %s\n", debugPrint ? "ON" : "OFF"); break;
      case 'l': bendLog = !bendLog; Serial.printf("[LOG] 굽힘 로그 %s\n", bendLog ? "ON" : "OFF"); break;
      case 'p': applyCalibration(); break;
      case 'e': enabledMove = !enabledMove; printSettings(); break;
      case 'x': signX = -signX; saveCfg(); printSettings(); break;
      case 'y': signY = -signY; saveCfg(); printSettings(); break;
      case 's': vertFromGx = !vertFromGx; saveCfg(); printSettings(); break;
      case '+': gainDeg *= 1.25f; if (gainDeg > 150) gainDeg = 150; saveCfg(); printSettings(); break;
      case '-': gainDeg /= 1.25f; if (gainDeg < 0.5f) gainDeg = 0.5f; saveCfg(); printSettings(); break;
      case 'a': accelRef /= 1.25f; if (accelRef < 20) accelRef = 20; saveCfg(); printSettings(); break;
      case 'q': accelRef *= 1.25f; if (accelRef > 1000) accelRef = 1000; saveCfg(); printSettings(); break;
      case 'z': calibrateGyro(8000); break;
      case 'v': moveDebug = !moveDebug; Serial.printf("[OUT] 이동 로그 %s\n", moveDebug ? "ON" : "OFF"); break;
      case 'r':
        gainDeg = DEF_GAIN; accelRef = DEF_ACCEL_REF; signX = DEF_SIGN_X; signY = DEF_SIGN_Y;
        vertFromGx = false; saveCfg();
        Serial.println("[SET] 커서 설정을 기본값으로 되돌림");
        printSettings();
        break;
      case 'h': printHelp(); break;
      default: break;
    }
  }
}

void handleButton() {
  static uint32_t pressedSince = 0;
  static bool calDone = false;
  if (digitalRead(CAL_BUTTON_PIN) == LOW) {
    if (!pressedSince) { pressedSince = millis(); calDone = false; }
    else if (!calDone && millis() - pressedSince >= 2000) {
      calDone = true;
      runCalibration();
      while (digitalRead(CAL_BUTTON_PIN) == LOW) delay(10);
    }
  } else {
    // 짧게(0.05~1초) 눌렀다 떼면 잠금 토글 (비상용)
    if (pressedSince && !calDone) {
      uint32_t d = millis() - pressedSince;
      if (d >= 50 && d < 1000) setLocked(!locked);
    }
    pressedSince = 0;
  }
}

// ============================ setup / loop ============================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n== Finger Stone 중지 Flex + MPU6050 커서 ==");

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(CAL_BUTTON_PIN, INPUT_PULLUP);
  if (LOCK_LED_PIN >= 0) { pinMode(LOCK_LED_PIN, OUTPUT); digitalWrite(LOCK_LED_PIN, locked ? HIGH : LOW); }

#if USE_BLE_HID
  mouse.begin();
  Serial.println("[BLE] 마우스 광고 시작: PC에서 'Finger Stone' 페어링 (이전 등록이 있으면 삭제 후 다시)");
#else
  Serial.println("[BLE] 꺼짐 (USE_BLE_HID=0, 시리얼 드라이런)");
#endif

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(20);
  bool imuOk = configImu();
  Serial.println(imuOk ? "[MPU] 초기화 완료" : "[MPU] 초기화 실패: 배선 확인 (SDA21/SCL22). 계속 재시도합니다");

  mprefs.begin("fsmouse", false);
  if (loadCfg()) Serial.println("[SET] 저장된 커서 설정 사용");
  else Serial.println("[SET] 커서 설정: 기본값");
  printSettings();

  prefs.begin("fstone", false);
  if (loadCalibration()) {
    Serial.println("[CAL] 저장된 Flex 캘리브레이션 사용 (재측정: 시리얼 'c' 또는 BOOT 2초)");
    applyCalibration();
  } else {
    Serial.println("[CAL] 저장된 값이 없어 Flex 캘리브레이션을 시작합니다");
    runCalibration();
  }

  if (imuOk) calibrateGyro(8000);    // Flex 보정 이후, 손을 가만히 둔 상태에서
  if (locked) Serial.println("[LOCK] 잠금 상태로 시작");
  printHelp();
}

void loop() {
  static uint32_t nextUs = micros();
  static uint32_t lastUs = micros();

  handleSerial();
  handleButton();

  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextUs) < 0) return;          // 5ms 주기 대기 (블로킹 없음)
  nextUs += LOOP_US;
  if ((int32_t)(nowUs - nextUs) > 50000) nextUs = nowUs + LOOP_US;   // 오래 밀렸으면 재동기
  float dt = (nowUs - lastUs) * 1e-6f;
  lastUs = nowUs;
  if (dt <= 0 || dt > 0.1f) dt = LOOP_US * 1e-6f;

  uint32_t now = millis();
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {     // Flex는 100Hz
    lastSampleMs = now;
    sampleFlex();
    computeBend();
    updateBent();
    runMiddleGesture(now);
    logBendChange();
    printDebug(now);
  }

  stepMouse(dt);                                       // MPU는 200Hz
}
