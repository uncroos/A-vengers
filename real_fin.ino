/*
 * Finger Stone - Flex 3채널(엄지/검지/중지) 제스처 컨트롤러 + BLE 마우스
 * 환경: ESP32-DevKitC, arduino-esp32 코어 3.3.x, HijelHID_BLEMouse (+ NimBLE-Arduino)
 * 배선: Flex 36/39/34 = 엄지/검지/중지 (모두 ADC1). 약지·새끼 센서는 고장이라 사용하지 않음
 *       (MPU6050 커서 이동이 필요하면 finger_stone_main.ino 사용)
 *
 * 흐름
 *   ADC 읽기(오버샘플) -> EMA 필터 -> 캘리브레이션(폄=0, 주먹=1)으로 굽힘 정규화
 *   -> 손가락별 히스테리시스(굽힘/폄) -> 3비트 포즈 -> 제스처 표 매칭
 *   -> 디바운스/유지시간 -> 액션 1회 전송
 *
 * 제스처 (아래 GESTURES 표만 고치면 바뀜)
 *   주먹(엄지+검지+중지 모두 굽힘) 0.5초 유지 -> 잠금 켜기/끄기
 *   엄지만 굽힘        -> 좌클릭
 *   검지만 굽힘        -> 우클릭
 *   중지만 굽힘        -> 다음 슬라이드 (마우스 휠 아래)
 *   엄지+중지 굽힘     -> 이전 슬라이드 (마우스 휠 위)
 *   잠금 중에는 주먹 외 모든 제스처 무시. 주먹을 쥐면 손이 펴질 때까지 다른 제스처 차단.
 *
 * 처음 쓰는 순서
 *   1) USE_BLE_HID = 0 으로 업로드 -> 시리얼 모니터 115200 (PC 연결 없이 로직만 확인)
 *   2) 첫 부팅에 캘리브레이션 자동 진행 (손 펴기 -> 주먹 쥐기)
 *   3) [POSE]/[ACTION] 로그가 의도대로면 USE_BLE_HID = 1 로 바꾸고 PC에서 "Finger Stone" 페어링
 *
 * 시리얼 명령: c=재캘리브레이션  d=플로터 출력 토글  l=포즈 로그 토글  p=보정값 출력  h=도움말
 * BOOT 버튼(GPIO0): 짧게 = 잠금 토글(비상용), 2초 이상 = 재캘리브레이션
 */

#include <Arduino.h>
#include <Preferences.h>

// ============================ 사용자 설정 ============================

#define USE_BLE_HID 1   // 0: 시리얼 드라이런  1: BLE 마우스 전송

#if USE_BLE_HID
  #include <HijelHID_BLEMouse.h>
  // 이름 / 제조사 / 배터리% / 버튼 수(좌,우,가운데) / 가로 스크롤 없음
  HijelBLEMouse mouse("Finger Stone", "A+vengers", 100, 3, false);
#endif

// ---- 핀 ----
const uint8_t NUM_FINGERS = 3;
const uint8_t FLEX_PINS[NUM_FINGERS] = {36, 39, 34};
const char* const FINGER_NAMES[NUM_FINGERS] = {"thumb", "index", "middle"};
const uint8_t CAL_BUTTON_PIN = 0;    // BOOT 버튼 (부팅 후 입력으로만 사용)
const int8_t  LOCK_LED_PIN   = -1;   // 잠금 표시 LED (-1 = 사용 안 함). 후보: GPIO25, 26

// ---- 샘플링/필터/캘리브레이션 ----
const uint32_t SAMPLE_INTERVAL_MS = 10;    // 100 Hz
const uint8_t  ADC_OVERSAMPLE     = 8;     // 샘플당 ADC 평균 횟수
const float    EMA_ALPHA          = 0.30f; // 클수록 빠르고 노이즈 많음
const uint32_t CAL_SETTLE_MS  = 2000;      // 자세 잡는 시간
const uint32_t CAL_CAPTURE_MS = 2000;      // 측정 시간
const uint16_t MIN_RANGE_MV   = 150;       // 펴/굽 전압차가 이보다 작으면 그 손가락은 무시

// 손가락별 굽힘 판정 (히스테리시스: ON 초과 = 굽힘, OFF 미만 = 폄). 안 굽혀지는 손가락은 ON을 낮춤
const float BENT_ON[NUM_FINGERS]    = {0.60f, 0.55f, 0.45f};
const float BENT_OFF[NUM_FINGERS]   = {0.40f, 0.35f, 0.30f};
// 제스처에서 "펴져 있어야 하는" 손가락은 굽힘값이 이 값 이하여야 인정 (전환 중 오발동 방지)
const float OPEN_CLEAR[NUM_FINGERS] = {0.40f, 0.30f, 0.30f};

// ---- 제스처 확정 ----
const uint32_t DEBOUNCE_MS   = 120;   // 같은 포즈가 이 시간 이상 유지돼야 인정
const uint32_t REFRACTORY_MS = 400;   // 발동 후 이 시간 동안 다음 제스처 금지
const bool     START_LOCKED  = false;

// ============================ 제스처 정의 ============================

// 포즈 비트: 1 = 굽힘, 0 = 폄
const uint8_t B_THUMB  = 1 << 0;
const uint8_t B_INDEX  = 1 << 1;
const uint8_t B_MIDDLE = 1 << 2;
const uint8_t B_ALL    = 0x07;

enum Action : uint8_t { ACT_NONE, ACT_LEFT_CLICK, ACT_RIGHT_CLICK, ACT_LOCK_TOGGLE, ACT_NEXT, ACT_PREV };
const char* const ACTION_NAMES[] = {"NONE", "LEFT_CLICK", "RIGHT_CLICK", "LOCK_TOGGLE", "NEXT_SLIDE", "PREV_SLIDE"};

struct Gesture {
  const char* name;
  uint8_t  bent;     // 굽혀져 있어야 하는 손가락
  uint8_t  care;     // 비교할 손가락 (care 중 bent가 아닌 손가락은 "확실히 펴짐"이어야 함)
  Action   action;
  uint16_t holdMs;   // 포즈가 처음 잡힌 시점부터 유지해야 하는 시간
};

// 위에서부터 먼저 일치하는 항목이 선택됨
const Gesture GESTURES[] = {
  // 이름            굽힌 손가락                    비교     액션              hold
  {"FIST",         B_ALL,                          B_ALL,  ACT_LOCK_TOGGLE,  500},
  {"THUMB",        B_THUMB,                        B_ALL,  ACT_LEFT_CLICK,   250},
  {"INDEX",        B_INDEX,                        B_ALL,  ACT_RIGHT_CLICK,  250},
  {"THUMB_MIDDLE", (uint8_t)(B_THUMB | B_MIDDLE),  B_ALL,  ACT_PREV,         250},
  {"MIDDLE",       B_MIDDLE,                       B_ALL,  ACT_NEXT,         250},
};
const uint8_t NUM_GESTURES = sizeof(GESTURES) / sizeof(GESTURES[0]);

// ============================ 상태 ============================

// Arduino가 함수 선언을 자동 생성하므로 구조체는 첫 함수보다 앞에 정의
struct CalData {
  uint32_t magic;
  uint16_t flat[NUM_FINGERS];   // 손 폈을 때 mV
  uint16_t fist[NUM_FINGERS];   // 주먹 쥐었을 때 mV
};
const uint32_t CAL_MAGIC = 0xF1A60003;   // 3손가락용 (main 스케치와 같은 보정값 공유)

Preferences prefs;
CalData  cal;
uint8_t  validMask = B_ALL;     // 보정이 정상인 손가락
float    mvFilt[NUM_FINGERS];
bool     filtInit = false;
float    bend[NUM_FINGERS];     // 0(폄) ~ 1(굽힘)
uint8_t  bentState = 0;         // 히스테리시스를 거친 3비트 포즈
bool     locked = START_LOCKED;
bool     debugPrint = false;
bool     poseLog = true;
uint32_t lastSampleMs = 0, lastDebugMs = 0;

int8_t   candIdx = -1;  uint32_t candSince = 0;   // 후보(디바운스 중)
int8_t   curIdx  = -1;  uint32_t curSince  = 0;   // 확정된 제스처
bool     fired = false; uint32_t lastFireMs = 0;
bool     everFired = false;
bool     fistLatch = false;     // 주먹 후 손이 펴질 때까지 주먹 외 제스처 차단

// ============================ 센서 읽기 ============================

float readFingerMv(uint8_t i) {
  uint32_t sum = 0;
  for (uint8_t k = 0; k < ADC_OVERSAMPLE; k++) sum += analogReadMilliVolts(FLEX_PINS[i]);
  return (float)sum / ADC_OVERSAMPLE;
}

void sampleFingers() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    float mv = readFingerMv(i);
    mvFilt[i] = filtInit ? (EMA_ALPHA * mv + (1.0f - EMA_ALPHA) * mvFilt[i]) : mv;
  }
  filtInit = true;
}

void computeBend() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    if (!(validMask & (1 << i))) { bend[i] = 0; continue; }
    // flat -> 0, fist -> 1. 분압 방향이 반대여도 부호가 자동 처리됨
    float range = (float)cal.fist[i] - (float)cal.flat[i];
    float b = (mvFilt[i] - (float)cal.flat[i]) / range;
    bend[i] = constrain(b, 0.0f, 1.0f);
  }
}

void updateBentState() {
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    if (bend[i] > BENT_ON[i])       bentState |=  (1 << i);
    else if (bend[i] < BENT_OFF[i]) bentState &= ~(1 << i);
  }
}

// ============================ 캘리브레이션 ============================

void captureAverage(uint16_t out[], uint32_t durationMs) {
  float sum[NUM_FINGERS] = {0};
  uint32_t n = 0, t0 = millis();
  while (millis() - t0 < durationMs) {
    for (uint8_t i = 0; i < NUM_FINGERS; i++) sum[i] += readFingerMv(i);
    n++;
    delay(SAMPLE_INTERVAL_MS);
  }
  for (uint8_t i = 0; i < NUM_FINGERS; i++) out[i] = n ? (uint16_t)(sum[i] / n) : 0;
}

void countdown(uint32_t ms) {
  for (uint32_t s = ms / 1000; s > 0; s--) { Serial.printf("   %u...\n", (unsigned)s); delay(1000); }
}

void applyCalibration() {
  validMask = 0;
  Serial.println("[CAL] 결과 (mV)   손가락  flat  fist  range");
  for (uint8_t i = 0; i < NUM_FINGERS; i++) {
    int range = (int)cal.fist[i] - (int)cal.flat[i];
    bool ok = abs(range) >= MIN_RANGE_MV;
    if (ok) validMask |= (1 << i);
    Serial.printf("      %-7s %5u %5u %5d  %s\n", FINGER_NAMES[i], cal.flat[i], cal.fist[i], range,
                  ok ? "OK" : "<< 변화 부족: 배선/센서/굽힘 확인 (이 손가락은 무시됨)");
  }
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

void runCalibration() {
  Serial.println("[CAL] 1/2 손을 쫙 펴고 유지하세요 (OPEN)");
  countdown(CAL_SETTLE_MS);
  captureAverage(cal.flat, CAL_CAPTURE_MS);
  Serial.println("[CAL] 2/2 주먹을 꽉 쥐고 유지하세요 (FIST)");
  countdown(CAL_SETTLE_MS);
  captureAverage(cal.fist, CAL_CAPTURE_MS);
  applyCalibration();
  saveCalibration();
  filtInit = false;
  bentState = 0;
  fistLatch = false;
  curIdx = candIdx = -1;
  Serial.println("[CAL] 저장 완료");
}

// ============================ 출력 (BLE / 시리얼) ============================

void setLocked(bool v) {
  locked = v;
  if (LOCK_LED_PIN >= 0) digitalWrite(LOCK_LED_PIN, locked ? HIGH : LOW);
  Serial.printf("[LOCK] %s\n", locked ? "잠금 (주먹으로 해제)" : "해제");
}

void sendAction(Action a) {
  Serial.printf("[ACTION] %s\n", ACTION_NAMES[a]);
#if USE_BLE_HID
  if (!mouse.isPaired()) { Serial.println("[BLE] 페어링 안 됨"); return; }
  switch (a) {
    case ACT_LEFT_CLICK:  mouse.click(MouseButton::Left);  break;
    case ACT_RIGHT_CLICK: mouse.click(MouseButton::Right); break;
    case ACT_NEXT:        mouse.scroll(-1); break;   // 휠 아래 = 다음 슬라이드 (반대면 +1/-1 맞바꾸기)
    case ACT_PREV:        mouse.scroll(1);  break;   // 휠 위 = 이전 슬라이드
    default: break;
  }
#endif
}

void fire(const Gesture& g) {
  if (g.action == ACT_LOCK_TOGGLE) { setLocked(!locked); return; }
  if (locked) { Serial.printf("[LOCK] 잠금 중이라 무시: %s\n", g.name); return; }
  sendAction(g.action);
}

// ============================ 제스처 엔진 ============================

int8_t matchGesture(uint8_t pose) {
  for (uint8_t g = 0; g < NUM_GESTURES; g++) {
    uint8_t care = GESTURES[g].care & validMask;   // 이상 있는 손가락은 비교 제외
    if (care == 0) continue;
    if ((pose & care) != (GESTURES[g].bent & care)) continue;
    bool clearlyOpen = true;   // 펴져 있어야 하는 손가락이 굽히는 중이면 불인정
    for (uint8_t i = 0; i < NUM_FINGERS; i++) {
      uint8_t bit = 1 << i;
      if ((care & bit) && !(GESTURES[g].bent & bit) && bend[i] > OPEN_CLEAR[i]) clearlyOpen = false;
    }
    if (clearlyOpen) return g;
  }
  return -1;
}

void runGestureEngine(uint32_t now) {
  // 주먹이 되면 손이 펴질 때까지 주먹 외 제스처 차단 (쥐고 펴는 도중 중간 포즈 오발동 방지)
  // 래치 해제는 중지만 본다 (엄지/검지가 클릭용으로 굽어 있어도 래치가 안 풀리는 문제 방지)
  const uint8_t FIST_MASK = B_ALL & validMask;
  if (FIST_MASK) {
    const uint8_t RELEASE_MASK = B_MIDDLE & validMask;
    if ((bentState & FIST_MASK) == FIST_MASK) fistLatch = true;
    else if ((bentState & RELEASE_MASK) == 0) fistLatch = false;
  }
  int8_t m = matchGesture(bentState);
  if (fistLatch && m >= 0 && GESTURES[m].action != ACT_LOCK_TOGGLE) m = -1;

  // 디바운스: 같은 후보가 DEBOUNCE_MS 유지되면 확정
  if (m != candIdx) { candIdx = m; candSince = now; }
  if (now - candSince >= DEBOUNCE_MS && candIdx != curIdx) {
    curIdx = candIdx;
    curSince = candSince;
    fired = false;
  }
  if (curIdx < 0 || fired) return;
  if (candIdx != curIdx) return;   // 포즈가 이미 바뀌었으면 대기 중이던 제스처 취소

  const Gesture& g = GESTURES[curIdx];
  if (now - curSince < g.holdMs) return;
  if (everFired && now - lastFireMs < REFRACTORY_MS) return;

  fire(g);
  fired = true;          // 같은 포즈를 유지하는 동안은 1회만
  everFired = true;
  lastFireMs = now;
}

// ============================ 디버그/입력 ============================

void printDebug(uint32_t now) {
  if (!debugPrint || now - lastDebugMs < 50) return;   // 20 Hz, 시리얼 플로터 형식
  lastDebugMs = now;
  for (uint8_t i = 0; i < NUM_FINGERS; i++) Serial.printf("%s:%.2f,", FINGER_NAMES[i], bend[i]);
  Serial.printf("gesture:%d,locked:%d\n", curIdx + 1, locked ? 1 : 0);
}

void logPoseChange() {
  static uint8_t lastPose = 0xFF;
  if (!poseLog || bentState == lastPose) return;
  lastPose = bentState;
  Serial.printf("[POSE] ");
  for (uint8_t i = 0; i < NUM_FINGERS; i++)
    Serial.printf("%s=%d(%.2f)%s ", FINGER_NAMES[i], (bentState >> i) & 1, bend[i], (validMask & (1 << i)) ? "" : "[무시됨]");
  int8_t m = matchGesture(bentState);
  if (fistLatch && (m < 0 || GESTURES[m].action != ACT_LOCK_TOGGLE)) Serial.print("-> 주먹: 손이 펴질 때까지 다른 제스처 차단");
  else Serial.printf("-> %s", m < 0 ? "일치하는 제스처 없음" : GESTURES[m].name);
  Serial.printf("%s\n", locked ? "  [잠금 중]" : "");
}

void printHelp() {
  Serial.println("명령: c=캘리브레이션  d=플로터 출력 토글  l=포즈 로그 토글  p=보정값  h=도움말");
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') runCalibration();
    else if (c == 'd') { debugPrint = !debugPrint; Serial.printf("[DBG] %s\n", debugPrint ? "ON" : "OFF"); }
    else if (c == 'l') { poseLog = !poseLog; Serial.printf("[LOG] 포즈 로그 %s\n", poseLog ? "ON" : "OFF"); }
    else if (c == 'p') applyCalibration();
    else if (c == 'h') printHelp();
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
    // 짧게(0.05~1초) 눌렀다 떼면 잠금 토글 (제스처가 안 먹을 때 비상용)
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
  Serial.println("\n== Finger Stone flex3 gesture controller ==");

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);   // 0~약 3.1V (센서는 3V3 구동)
  pinMode(CAL_BUTTON_PIN, INPUT_PULLUP);
  if (LOCK_LED_PIN >= 0) { pinMode(LOCK_LED_PIN, OUTPUT); digitalWrite(LOCK_LED_PIN, locked ? HIGH : LOW); }

#if USE_BLE_HID
  mouse.begin();
  Serial.println("[BLE] 마우스 광고 시작: PC에서 'Finger Stone' 페어링 (이전 키보드 등록이 있으면 삭제 후 다시)");
#else
  Serial.println("[BLE] 꺼짐 (USE_BLE_HID=0, 시리얼 드라이런)");
#endif

  prefs.begin("fstone", false);
  if (loadCalibration()) {
    Serial.println("[CAL] 저장된 캘리브레이션 사용 (재측정: 시리얼 'c' 또는 BOOT 2초)");
    applyCalibration();
  } else {
    Serial.println("[CAL] 저장된 값이 없어 캘리브레이션을 시작합니다");
    runCalibration();
  }
  if (locked) Serial.println("[LOCK] 잠금 상태로 시작");
  printHelp();
}

void loop() {
  handleSerial();
  handleButton();

  uint32_t now = millis();
  if (now - lastSampleMs < SAMPLE_INTERVAL_MS) return;
  lastSampleMs = now;

  sampleFingers();
  computeBend();
  updateBentState();
  runGestureEngine(now);
  logPoseChange();
  printDebug(now);
}
