#include <PRIZM.h>
#include "HUSKYLENS.h"

HUSKYLENS huskylens;
PRIZM prizm;
EXPANSION exc;

// =========================== ENUMS ===========================
enum Turn { RIGHT = 1,
            LEFT = 2 };
enum Go { FRONT = 1,
          BACK = 2 };
enum Goo { FRONT2 = 1,
           BACK2 = 2 };
enum MoveType { FORWARD = 1,
                BACKWARD = 2,
                ROTATE_LEFT = 3,
                ROTATE_RIGHT = 4 };
enum FSMState {
  CHECK_MISMATCH = 0,
  MOVE_TO_PICK = 1,
  PICK_PALETTE = 2,
  CHECK_TARGET_EMPTY = 3,
  MOVE_HELD_TO_TEMP_SPOT = 4,
  MOVE_TO_PLACE = 5,
  PLACE_PALETTE = 6,
  RETURN_TO_BASE = 7,
  FINISHED = 8,
  WAITING_FOR_ACTION = 9
};

// =========================== CONSTANTS ===========================
#define PHYSICAL_ZONE_EXIT_AREA 0
#define PHYSICAL_ZONE_ENTRANCE_AREA 1
#define PHYSICAL_ZONE_AREA_1_USER_DEF 2
#define PHYSICAL_ZONE_AREA_3_USER_DEF 3
#define PHYSICAL_ZONE_AREA_4_USER_DEF 4
#define PHYSICAL_ZONE_AREA_2_USER_DEF 5
#define ZONE_HOME_SPECIAL_ACTION 7
#define ROBOT_HOME_BASE 8

// =========================== STRUCTS ===========================
typedef struct {
  uint8_t type;
  int16_t value;
} Move;

typedef struct {
  int8_t palette_id;
  int8_t from_zone_idx;
  int8_t to_zone_idx;
} ActionLog;

typedef struct {
  uint8_t current_state;
  bool running;
  int8_t currentPickIndex;
  int8_t targetPlaceIndex;
  int8_t global_temp_palette_id;
  int8_t global_temp_original_base_idx;
  int8_t fixed_temp_zone_idx;
  int8_t robot_current_zone;
  int8_t robot_holding_palette_id;
  int8_t Base_data[6];
  uint8_t Base_size;
  int8_t savedIDs_data[6];
  uint8_t savedIDs_size;
  Move moveHistory_data[20];
  uint8_t moveHistory_count;
  uint8_t temp_moves_count;
  ActionLog actionHistory_data[20];
  uint8_t actionHistory_count;
} FSMContext;

// =========================== GLOBAL VARIABLES ===========================
// QR Scanning variables
int8_t savedIDs[6];
uint8_t savedCount = 0;
uint8_t timeoutCount = 0;
struct {
  uint8_t cameraEnabled : 1;
  uint8_t waitForDetection : 1;
  uint8_t stepInProgress : 1;
} flags;
uint8_t step = 0;
int8_t lastSeenID = -1;
uint8_t sameCount = 0;
const uint8_t REPEAT_LIMIT = 2;
unsigned long lastEventTime = 0;
const unsigned long TIMEOUT_MS = 5000;

// System control variables
bool qr_scanning_complete = false;
bool fsm_algorithm_complete = false;

// FSM Context
FSMContext fsm_context;

// =========================== QR SCANNING FUNCTIONS ===========================
void qr_processCameraAndTimeout();
void qr_checkCamera();
void qr_handleDetectionComplete();
bool qr_isSaved(int8_t id);
void qr_showSavedIDs();
void qr_rotate90Deg(Turn turn);
void qr_short_goback(Go go);
void qr_long_goback(Goo goo);
void qr_longlong_goback(Goo goo);

// =========================== FSM FUNCTIONS ===========================
void initFSMContext(FSMContext* ctx);
void logMove(FSMContext* ctx, uint8_t move_type, int16_t value);
void clear_move_history(FSMContext* ctx);
void rotate90Deg_actual(FSMContext* ctx, uint8_t turn);
void short_goback_actual(FSMContext* ctx, uint8_t go);
void long_goback_actual(FSMContext* ctx, uint8_t goo);
void longlong_goback_actual(FSMContext* ctx, uint8_t goo);
void motor_stop();
void pickUpPalette();
void placeDownPalette();
void goToZone(FSMContext* ctx, int8_t targetZone);
void showSavedIDs(const __FlashStringHelper* step_name, const FSMContext* ctx);
int8_t find_another_empty_slot(const FSMContext* ctx, const int8_t* exclude_indices, uint8_t exclude_count, bool allow_fixed_temp_if_not_active_global = false);
bool find_next_action(FSMContext* ctx);
void runFSM(FSMContext* ctx);
void printActionSequence(const FSMContext* ctx);
const char* getZoneName(int8_t zone);
void transferQRDataToFSM();

// =========================== SETUP ===========================
void setup() {
  Serial.begin(9600);
  prizm.PrizmBegin();
  prizm.resetEncoders();
  Wire.begin();

  // QR 스캐닝 초기화
  for (uint8_t i = 0; i < 6; i++) savedIDs[i] = 0;
  lastEventTime = millis();

  if (!huskylens.begin(Wire)) {
    Serial.println(F("❌ HuskyLens 초기화 실패"));
    while (1)
      ;
  }
  Serial.println(F("✅ HuskyLens 연결됨"));

  flags.cameraEnabled = false;
  flags.waitForDetection = false;
  flags.stepInProgress = false;

  // FSM 초기화
  initFSMContext(&fsm_context);
  Serial.println("=== 로봇 시작 동작 실행 ===");
  robot_start();
  Serial.println("=== QR 스캐닝 시작 ===");
}

// =========================== MAIN LOOP ===========================
void loop() {
  if (!qr_scanning_complete) {
    // QR 스캐닝 단계
    qr_processCameraAndTimeout();

    switch (step) {
      case 0:
        Serial.println(F("▶ Step 0: 전진 후 감지 시작 (6번 구역)"));
        if (!flags.stepInProgress) {
          qr_short_goback(FRONT);
          flags.cameraEnabled = true;
          flags.waitForDetection = true;
          lastEventTime = millis();
          Serial.println(F("📷 카메라 ON (전진 후 감지 대기 - Step 0)"));
          flags.stepInProgress = true;
        } else if (!flags.waitForDetection) {
          qr_short_goback(BACK);
          Serial.println(F("↩ Step 0 감지 후 후진 완료"));
          step++;
          flags.stepInProgress = false;
        }
        break;
      case 1:
        Serial.println(F("▶ Step 1: 우회전"));
        qr_rotate90Deg(RIGHT);
        step++;
        break;
      case 2:
        Serial.println(F("▶ Step 2: 장거리 전진"));
        qr_long_goback(FRONT2);
        step++;
        break;
      case 3:
        Serial.println(F("▶ Step 3: 좌회전"));
        qr_rotate90Deg(LEFT);
        step++;
        break;
      case 4:
        Serial.println(F("▶ Step 4: 전진 후 감지 시작 (5번 구역)"));
        if (!flags.stepInProgress) {
          qr_short_goback(FRONT);
          flags.cameraEnabled = true;
          flags.waitForDetection = true;
          lastEventTime = millis();
          Serial.println(F("📷 카메라 ON (전진 후 감지 대기 - Step 4)"));
          flags.stepInProgress = true;
        } else if (!flags.waitForDetection) {
          qr_short_goback(BACK);
          Serial.println(F("↩ Step 4 감지 후 후진 완료"));
          step++;
          flags.stepInProgress = false;
        }
        break;
      case 5:
        Serial.println(F("▶ Step 5: 우회전"));
        qr_rotate90Deg(RIGHT);
        step++;
        break;
      case 6:
        Serial.println(F("▶ Step 6: 매우 장거리 전진"));
        qr_longlong_goback(FRONT2);
        step++;
        break;
      case 7:
        Serial.println(F("▶ Step 7: 장거리 전진"));
        qr_long_goback(FRONT2);
        step++;
        break;
      case 8:
        Serial.println(F("▶ Step 8: 좌회전"));
        qr_rotate90Deg(LEFT);
        step++;
        break;
      case 9:
        Serial.println(F("▶ Step 9: 전진 후 감지 대기 (1번 구역)"));
        if (!flags.stepInProgress) {
          qr_short_goback(FRONT);
          flags.cameraEnabled = true;
          flags.waitForDetection = true;
          lastEventTime = millis();
          Serial.println(F("📷 카메라 ON (전진 후 감지 대기 - Step 9)"));
          flags.stepInProgress = true;
        } else if (!flags.waitForDetection) {
          qr_short_goback(BACK);
          Serial.println(F("↩ Step 9 감지 후 후진 완료"));
          step++;
          flags.stepInProgress = false;
        }
        break;
      case 10:
        Serial.println(F("▶ Step 10: Step 9 후진 완료, 다음 스텝으로 진행"));
        step++;
        break;
      case 11:
        Serial.println(F("▶ Step 11: 후진 후 감지 대기 (3번 구역)"));
        if (!flags.stepInProgress) {
          qr_short_goback(BACK);
          flags.cameraEnabled = true;
          flags.waitForDetection = true;
          lastEventTime = millis();
          Serial.println(F("📷 카메라 ON (후진 후 감지 대기 - Step 11)"));
          flags.stepInProgress = true;
        } else if (!flags.waitForDetection) {
          qr_short_goback(FRONT);
          Serial.println(F("↪ Step 11 감지 후 전진 완료"));
          step++;
          flags.stepInProgress = false;
        }
        break;
      case 12:
        Serial.println(F("▶ Step 12: Step 11 전진 완료, 다음 스텝으로 진행"));
        step++;
        break;
      case 13:
        Serial.println(F("▶ Step 13: 우회전 후 장거리 전진"));
        qr_rotate90Deg(LEFT);
        qr_long_goback(FRONT2);
        step++;
        break;
      case 14:
        Serial.println(F("▶ Step 14: 좌회전 (추가된 스텝)"));
        qr_rotate90Deg(LEFT);
        step++;
        break;
      case 15:
        Serial.println(F("▶ Step 15: 전진 후 감지 시작 (4번 구역)"));
        if (!flags.stepInProgress) {
          qr_short_goback(FRONT);
          flags.cameraEnabled = true;
          flags.waitForDetection = true;
          lastEventTime = millis();
          Serial.println(F("📷 카메라 ON (전진 후 감지 시작 - Step 15)"));
          flags.stepInProgress = true;
        } else if (!flags.waitForDetection) {
          qr_short_goback(BACK);
          Serial.println(F("↩ Step 15 감지 후 후진 완료"));
          step++;
          flags.stepInProgress = false;
        }
        break;
      case 16:
        Serial.println(F("▶ Step 16: Step 15 후진 완료, 다음 스텝으로 진행"));
        step++;
        break;
      case 17:
        Serial.println(F("▶ Step 17: 후진 후 감지 대기 (2번 구역)"));
        if (!flags.stepInProgress) {
          qr_short_goback(BACK);
          flags.cameraEnabled = true;
          flags.waitForDetection = true;
          lastEventTime = millis();
          Serial.println(F("📷 카메라 ON (후진 후 감지 대기 - Step 17)"));
          flags.stepInProgress = true;
        } else if (!flags.waitForDetection) {
          qr_short_goback(FRONT);
          Serial.println(F("↪ Step 17 감지 후 전진 완료"));
          step++;
          flags.stepInProgress = false;
        }
        break;
      case 18:
        Serial.println(F("▶ Step 18: 좌회전 (재방문 또는 추가된 좌회전)"));
        qr_rotate90Deg(LEFT);
        step++;
        break;
      case 19:
        Serial.println(F("✅ QR 스캐닝 완료!"));
        motor_stop();
        qr_showSavedIDs();
        transferQRDataToFSM();
        qr_scanning_complete = true;
        Serial.println("=== 팔레트 정렬 알고리즘 시작 ===");
        break;
    }
  } else if (!fsm_algorithm_complete) {
    // FSM 팔레트 정렬 단계
    runFSM(&fsm_context);

    if (!fsm_context.running) {
      fsm_algorithm_complete = true;
      Serial.println("=== FSM 알고리즘 완료 ===");
      Serial.println("=== 로봇 복귀 동작 실행 ===");
      robot_finish();
      Serial.println("=== 모든 작업 완료 ===");
    }
  } else {
    // 모든 작업 완료 후 대기
    delay(1000);
  }

  delay(100);
}

// =========================== DATA TRANSFER ===========================
void transferQRDataToFSM() {
  Serial.println("QR 감지 결과를 FSM으로 전달:");

  // 올바른 매핑으로 수정
  fsm_context.savedIDs_data[PHYSICAL_ZONE_EXIT_AREA] = savedIDs[0];        // 6번→출구
  fsm_context.savedIDs_data[PHYSICAL_ZONE_ENTRANCE_AREA] = savedIDs[1];    // 5번→입구
  fsm_context.savedIDs_data[PHYSICAL_ZONE_AREA_1_USER_DEF] = savedIDs[2];  // 1번→1번
  fsm_context.savedIDs_data[PHYSICAL_ZONE_AREA_3_USER_DEF] = savedIDs[3];  // 3번→3번
  fsm_context.savedIDs_data[PHYSICAL_ZONE_AREA_4_USER_DEF] = savedIDs[4];  // 4번→4번
  fsm_context.savedIDs_data[PHYSICAL_ZONE_AREA_2_USER_DEF] = savedIDs[5];  // 2번→2번

  // 매핑 결과 출력
  const char* zone_names[] = { "출구(6번)", "입구(5번)", "1번", "3번", "4번", "2번" };
  for (uint8_t i = 0; i < 6; i++) {
    Serial.print("Zone ");
    Serial.print(zone_names[i]);
    Serial.print(": ");
    Serial.println(fsm_context.savedIDs_data[i]);
  }
}


// =========================== QR SCANNING FUNCTIONS ===========================
void qr_processCameraAndTimeout() {
  if (flags.cameraEnabled) {
    qr_checkCamera();
  }

  if (flags.waitForDetection) {
    if ((millis() - lastEventTime > TIMEOUT_MS)) {
      if (savedCount < 2) {
        Serial.print(F("⛔ 첫 두 개 ID는 타임아웃 허용 안함 (현재 step: "));
        Serial.print(step);
        Serial.println(F("), 유효 ID 감지 대기 중..."));
        lastEventTime = millis();
        return;
      }

      if (timeoutCount < 2 && savedCount < 6) {
        savedIDs[savedCount++] = -1;
        timeoutCount++;
        Serial.print(F("⚠ 5초간 감지 없음 → -1 저장 (현재 step: "));
        Serial.print(step);
        Serial.print(F(", timeoutCount: "));
        Serial.print(timeoutCount);
        Serial.print(F(", savedCount: "));
        Serial.print(savedCount);
        Serial.println(F(")"));
        qr_handleDetectionComplete();
      } else {
        Serial.print(F("🚫 감지 대기 중, 타임아웃 조건 불충분 또는 배열 공간 부족"));
        qr_handleDetectionComplete();
        Serial.println(F("✅ 2회 타임아웃 또는 배열 공간 부족으로 감지 대기 강제 종료."));
      }
    }
  }
}

void qr_checkCamera() {
  if (!huskylens.request() || !huskylens.available()) {
    return;
  }

  HUSKYLENSResult result = huskylens.read();
  int8_t thisID = result.ID;
  if (thisID <= 0) {
    return;
  }

  Serial.print(F("🌟 ID 감지: "));
  Serial.print(thisID);
  Serial.print(F(", lastSeenID: "));
  Serial.print(lastSeenID);
  Serial.print(F(", sameCount: "));
  Serial.println(sameCount);

  if (thisID == lastSeenID) {
    sameCount++;
  } else {
    lastSeenID = thisID;
    sameCount = 1;
  }

  if (sameCount >= REPEAT_LIMIT) {
    Serial.print(F("✅ ID 연속 감지 성공: "));
    Serial.println(thisID);
    sameCount = 0;
    lastSeenID = -1;

    if (!qr_isSaved(thisID) && savedCount < 6) {
      savedIDs[savedCount++] = thisID;
      Serial.print(F("🆕 새로운 ID 저장됨: "));
      Serial.println(thisID);
      qr_handleDetectionComplete();
    } else {
      Serial.print(F("🔄 이미 저장된 ID이거나 저장 공간 부족: "));
      Serial.print(thisID);
      Serial.print(F(", savedCount: "));
      Serial.println(savedCount);
      qr_handleDetectionComplete();
    }
  }
}

void qr_handleDetectionComplete() {
  if (!flags.waitForDetection) return;
  flags.cameraEnabled = false;
  flags.waitForDetection = false;
  lastEventTime = millis();
  timeoutCount = 0;
  Serial.println(F("📷 감지 대기 상태 종료 (감지 성공 또는 타임아웃)"));
}

bool qr_isSaved(int8_t id) {
  for (uint8_t i = 0; i < savedCount; i++) {
    if (savedIDs[i] == id) return true;
  }
  return false;
}

void qr_showSavedIDs() {
  Serial.print(F("저장된 ID들: "));
  for (uint8_t i = 0; i < savedCount; i++) {
    Serial.print(savedIDs[i]);
    Serial.print(F(" "));
  }
  Serial.println();
}

void qr_rotate90Deg(Turn turn) {
  prizm.resetEncoders();
  int enc = (turn == RIGHT) ? 1400 : -1400;

  for (uint8_t i = 0; i < 10; i++) {
    prizm.setMotorDegrees(20 * i, enc, 20 * i, -enc);
    delay(20);
  }

  prizm.setMotorDegrees(200, enc, 200, -enc);
  delay(1200);

  for (uint8_t i = 10; i > 0; i--) {
    prizm.setMotorDegrees(20 * i, enc, 20 * i, -enc);
    delay(20);
  }

  motor_stop();
}

void qr_short_goback(Go go) {
  prizm.resetEncoders();
  int enc = (go == FRONT) ? 800 : -800;
  bool center = analogRead(A2) > 100;
  bool left = analogRead(A1) > 100;
  bool right = analogRead(A3) > 100;

  for (uint8_t i = 0; i < 100; i++) {
    int speed = 3 * i;
    int left_val = enc;
    int right_val = enc;

    if (i >= 30) {
      if (!center && !left && !right) {
        left_val = enc;
        right_val = enc;
      } else if ((!center && !right && left)) {
        left_val = enc + 2;
        right_val = enc - 2;
      } else if ((!center && right && !left)) {
        left_val = enc - 2;
        right_val = enc + 2;
      } else if (center && !left && !right) {
        left_val = enc;
        right_val = enc;
      }
    }

    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(3);
  }

  prizm.setMotorDegrees(300, enc, 300, enc);
  delay(270);

  for (uint8_t i = 100; i > 0; i--) {
    int speed = 3 * i;
    int left_val = enc;
    int right_val = enc;
    bool center = analogRead(A2) > 100;
    bool left = analogRead(A1) > 100;
    bool right = analogRead(A3) > 100;

    if (i <= 70) {
      if (!center && !left && !right) {
        left_val = enc;
        right_val = enc;
      } else if ((!center && !right && left)) {
        left_val = enc - 2;
        right_val = enc + 2;
      } else if ((!center && right && !left)) {
        left_val = enc + 2;
        right_val = enc - 2;
      } else if (center && !left && !right) {
        left_val = enc;
        right_val = enc;
      }
    }

    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(3);
  }

  motor_stop();
}

void qr_long_goback(Goo goo) {
  prizm.resetEncoders();
  int enc = (goo == FRONT2) ? 3240 : -3240;
  bool center = analogRead(A2) > 100;
  bool left = analogRead(A1) > 100;
  bool right = analogRead(A3) > 100;

  for (uint8_t i = 0; i < 100; i++) {
    int speed = 3 * i;
    int left_val = enc;
    int right_val = enc;

    if (i >= 30) {
      if (!center && !left && !right) {
        left_val = enc;
        right_val = enc;
      } else if ((!center && !right && left)) {
        left_val = enc + 3;
        right_val = enc - 3;
      } else if ((!center && right && !left)) {
        left_val = enc - 3;
        right_val = enc + 3;
      } else if (center && !left && !right) {
        left_val = enc;
        right_val = enc;
      }
    }

    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(1);
  }

  prizm.setMotorDegrees(300, enc, 300, enc);
  delay(1300);

  for (uint8_t i = 100; i > 0; i--) {
    int speed = 3 * i;
    int left_val = enc;
    int right_val = enc;
    bool center = analogRead(A2) > 100;
    bool left = analogRead(A1) > 100;
    bool right = analogRead(A3) > 100;

    if (i <= 70) {
      if (!center && !left && !right) {
        left_val = enc;
        right_val = enc;
      } else if ((!center && !right && left)) {
        left_val = enc - 3;
        right_val = enc + 3;
      } else if ((!center && right && !left)) {
        left_val = enc + 3;
        right_val = enc - 3;
      } else if (center && !left && !right) {
        left_val = enc;
        right_val = enc;
      }
    }

    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(1);
  }

  motor_stop();
  delay(500);
  flags.cameraEnabled = false;
  flags.waitForDetection = false;
  lastEventTime = millis();
}

void qr_longlong_goback(Goo goo) {
  prizm.resetEncoders();
  int enc = (goo == FRONT2) ? 5800 : -5800;

  for (uint8_t i = 0; i < 100; i++) {
    int speed = 3 * i;
    int left_val = enc;
    int right_val = enc;
    bool center = analogRead(A2) > 100;
    bool left = analogRead(A1) > 100;
    bool right = analogRead(A3) > 100;

    if (i >= 30) {
      if (!center && !left && !right) {
        left_val = enc;
        right_val = enc;
      } else if ((!center && right && !left)) {
        left_val = enc + 3;
        right_val = enc - 3;
      } else if ((!center && !right && left)) {
        left_val = enc - 3;
        right_val = enc + 3;
      } else if (center && !left && !right) {
        left_val = enc;
        right_val = enc;
      }
    }

    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(1);
  }

  prizm.setMotorDegrees(300, enc, 300, enc);
  delay(3600);

  for (uint8_t i = 100; i > 0; i--) {
    int speed = 3 * i;
    int left_val = enc;
    int right_val = enc;
    bool center = analogRead(A2) > 100;
    bool left = analogRead(A1) > 100;
    bool right = analogRead(A3) > 100;

    if (i <= 70) {
      if (!center && !left && !right) {
        left_val = enc;
        right_val = enc;
      } else if ((!center && !right && left)) {
        left_val = enc - 3;
        right_val = enc + 3;
      } else if ((!center && right && !left)) {
        left_val = enc + 3;
        right_val = enc - 3;
      } else if ((center && !left && !right)) {
        left_val = enc;
        right_val = enc;
      }
    }

    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(1);
  }

  motor_stop();
  flags.cameraEnabled = false;
  flags.waitForDetection = false;
  lastEventTime = millis();
}

// =========================== FSM FUNCTIONS ===========================
void initFSMContext(FSMContext* ctx) {
  ctx->current_state = CHECK_MISMATCH;
  ctx->running = true;
  ctx->currentPickIndex = -1;
  ctx->targetPlaceIndex = -1;
  ctx->global_temp_palette_id = -1;
  ctx->global_temp_original_base_idx = -1;
  ctx->fixed_temp_zone_idx = -1;
  ctx->robot_current_zone = ROBOT_HOME_BASE;
  ctx->robot_holding_palette_id = -1;

  ctx->Base_data[PHYSICAL_ZONE_EXIT_AREA] = 6;
  ctx->Base_data[PHYSICAL_ZONE_ENTRANCE_AREA] = 5;
  ctx->Base_data[PHYSICAL_ZONE_AREA_1_USER_DEF] = 1;
  ctx->Base_data[PHYSICAL_ZONE_AREA_3_USER_DEF] = 3;
  ctx->Base_data[PHYSICAL_ZONE_AREA_4_USER_DEF] = 4;
  ctx->Base_data[PHYSICAL_ZONE_AREA_2_USER_DEF] = 2;
  ctx->Base_size = 6;

  ctx->savedIDs_size = 6;
  ctx->moveHistory_count = 0;
  ctx->temp_moves_count = 0;
  ctx->actionHistory_count = 0;
}

void motor_stop() {
  prizm.setMotorSpeeds(0, 0);
  delay(50);
}

void pickUpPalette() {
  Serial.println(F(">> Action: 팔레트 집기"));
  exc.setMotorPowers(2, -70, 0);
  delay(1500);
}

void placeDownPalette() {
  Serial.println(F(">> Action: 팔레트 내려놓기"));
  exc.setMotorPowers(2, 60, 0);
  delay(1000);
}

const char* getZoneName(int8_t zone) {
  switch (zone) {
    case ROBOT_HOME_BASE: return "HOME";
    case PHYSICAL_ZONE_EXIT_AREA: return "PZ0 출고(6)";
    case PHYSICAL_ZONE_ENTRANCE_AREA: return "PZ1 입고(5)";
    case PHYSICAL_ZONE_AREA_1_USER_DEF: return "PZ2 1번구역";
    case PHYSICAL_ZONE_AREA_3_USER_DEF: return "PZ3 3번구역";
    case PHYSICAL_ZONE_AREA_4_USER_DEF: return "PZ4 4번구역";
    case PHYSICAL_ZONE_AREA_2_USER_DEF: return "PZ5 2번구역";
    case ZONE_HOME_SPECIAL_ACTION: return "HOME";
    default: return "Unknown";
  }
}

// 나머지 FSM 함수들은 원본과 동일하므로 생략...
// (rotate90Deg_actual, short_goback_actual, long_goback_actual, longlong_goback_actual,
//  goToZone, showSavedIDs, find_another_empty_slot, find_next_action, runFSM, printActionSequence)

// [나머지 FSM 함수들을 여기에 추가해야 합니다 - 원본 Master_algo_0619.ino의 함수들]
void logMove(FSMContext* ctx, uint8_t move_type, int16_t value) {
  if (ctx->moveHistory_count < 20) {
    ctx->moveHistory_data[ctx->moveHistory_count].type = move_type;
    ctx->moveHistory_data[ctx->moveHistory_count].value = value;
    ctx->moveHistory_count++;
  }
}

void clear_move_history(FSMContext* ctx) {
  ctx->moveHistory_count = 0;
}

void rotate90Deg_actual(FSMContext* ctx, uint8_t turn) {
  if (turn == RIGHT) Serial.println(F("  - Action: 90도 우회전"));
  else Serial.println(F("  - Action: 90도 좌회전"));

  prizm.resetEncoders();
  int enc_val = (turn == RIGHT) ? 1400 : -1400;
  for (uint8_t i = 0; i < 10; i++) {
    prizm.setMotorDegrees(20 * i, -enc_val, 20 * i, enc_val);
    delay(20);
  }
  prizm.setMotorDegrees(200, -enc_val, 200, enc_val);
  delay(1200);
  for (uint8_t i = 10; i > 0; i--) {
    prizm.setMotorDegrees(20 * i, -enc_val, 20 * i, enc_val);
    delay(20);
  }
  motor_stop();
  logMove(ctx, (uint8_t)(turn == RIGHT ? ROTATE_RIGHT : ROTATE_LEFT), 1400);
}

void short_goback_actual(FSMContext* ctx, uint8_t go) {
  if (go == FRONT) Serial.println(F("  - Action: 짧게 전진"));
  else Serial.println(F("  - Action: 짧게 후진"));
  prizm.resetEncoders();
  int enc_val = (go == FRONT) ? 800 : -800;
  bool center = analogRead(A2) > 100;
  bool left = analogRead(A1) > 100;
  bool right = analogRead(A3) > 100;

  for (uint8_t i = 0; i < 100; i++) {
    int speed = 3 * i;
    int left_val = enc_val;
    int right_val = enc_val;

    if (i >= 30) {
      if (!center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      } else if ((!center && !right && left)) {
        left_val = enc_val + 2;
        right_val = enc_val - 2;
      } else if ((!center && right && !left)) {
        left_val = enc_val - 2;
        right_val = enc_val + 2;
      } else if (center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      }
    }
    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(3);
  }

  prizm.setMotorDegrees(300, enc_val, 300, enc_val);
  delay(270);

  for (uint8_t i = 100; i > 0; i--) {
    int speed = 3 * i;
    int left_val = enc_val;
    int right_val = enc_val;

    bool center = analogRead(A2) > 100;
    bool left = analogRead(A1) > 100;
    bool right = analogRead(A3) > 100;
    if (i <= 70) {
      if (!center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      } else if ((!center && !right && left)) {
        left_val = enc_val - 2;
        right_val = enc_val + 2;
      } else if ((!center && right && !left)) {
        left_val = enc_val + 2;
        right_val = enc_val - 2;
      } else if (center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      }
    }
    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(3);
  }
  motor_stop();
  logMove(ctx, (uint8_t)(go == FRONT ? FORWARD : BACKWARD), 800);
}

void long_goback_actual(FSMContext* ctx, uint8_t goo) {
  if (goo == FRONT2) Serial.println(F("  - Action: 길게 전진"));
  else Serial.println(F("  - Action: 길게 후진"));
  prizm.resetEncoders();
  int enc_val = (goo == FRONT2) ? 3240 : -3240;

  bool center = analogRead(A2) > 100;
  bool left = analogRead(A1) > 100;
  bool right = analogRead(A3) > 100;

  for (uint8_t i = 0; i < 100; i++) {
    int speed = 3 * i;
    int left_val = enc_val;
    int right_val = enc_val;

    if (i >= 30) {
      if (!center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      } else if ((!center && !right && left)) {
        left_val = enc_val + 3;
        right_val = enc_val - 3;
      } else if ((!center && right && !left)) {
        left_val = enc_val - 3;
        right_val = enc_val + 3;
      } else if (center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      }
    }
    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(1);
  }
  prizm.setMotorDegrees(300, enc_val, 300, enc_val);
  delay(1300);

  for (uint8_t i = 100; i > 0; i--) {
    int speed = 3 * i;
    int left_val = enc_val;
    int right_val = enc_val;

    bool center = analogRead(A2) > 100;
    bool left = analogRead(A1) > 100;
    bool right = analogRead(A3) > 100;
    if (i <= 70) {
      if (!center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      } else if ((!center && !right && left)) {
        left_val = enc_val - 3;
        right_val = enc_val + 3;
      } else if ((!center && right && !left)) {
        left_val = enc_val + 3;
        right_val = enc_val - 3;
      } else if (center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      }
    }
    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(1);
  }
  motor_stop();
  logMove(ctx, (uint8_t)(goo == FRONT2 ? FORWARD : BACKWARD), 3240);
}

void longlong_goback_actual(FSMContext* ctx, uint8_t goo) {
  if (goo == FRONT2)
    Serial.println(F("  - Action: 아주 길게 전진"));
  else
    Serial.println(F("  - Action: 아주 길게 후진"));

  prizm.resetEncoders();
  int enc_val = (goo == FRONT2) ? 5800 : -5800;

  for (uint8_t i = 0; i < 100; i++) {
    int speed = 3 * i;
    int left_val = enc_val;
    int right_val = enc_val;

    bool center = analogRead(A2) > 100;
    bool left = analogRead(A1) > 100;
    bool right = analogRead(A3) > 100;
    if (i >= 30) {
      if (!center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      } else if ((!center && right && !left)) {
        left_val = enc_val + 3;
        right_val = enc_val - 3;
      } else if ((!center && !right && left)) {
        left_val = enc_val - 3;
        right_val = enc_val + 3;
      } else if (center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      }
    }
    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(1);
  }

  prizm.setMotorDegrees(300, enc_val, 300, enc_val);
  delay(3600);

  for (uint8_t i = 100; i > 0; i--) {
    int speed = 3 * i;
    int left_val = enc_val;
    int right_val = enc_val;

    bool center = analogRead(A2) > 100;
    bool left = analogRead(A1) > 100;
    bool right = analogRead(A3) > 100;
    if (i <= 70) {
      if (!center && !left && !right) {
        left_val = enc_val;
        right_val = enc_val;
      } else if ((!center && !right && left)) {
        left_val = enc_val - 3;
        right_val = enc_val + 3;
      } else if ((!center && right && !left)) {
        left_val = enc_val + 3;
        right_val = enc_val - 3;
      } else if ((center && !left && !right)) {
        left_val = enc_val;
        right_val = enc_val;
      }
    }
    prizm.setMotorDegrees(speed, left_val, speed, right_val);
    delay(1);
  }
  logMove(ctx, (uint8_t)(goo == FRONT2 ? FORWARD : BACKWARD), 5800);
  motor_stop();
}

void goToZone(FSMContext* ctx, int8_t targetZone) {
  int8_t currentZone = ctx->robot_current_zone;

  if (!((targetZone >= 0 && targetZone < ctx->Base_size) || targetZone == ZONE_HOME_SPECIAL_ACTION)) return;
  if (targetZone < ctx->Base_size && currentZone == targetZone) return;

  Serial.print(F(">> Navigating: "));
  Serial.print(getZoneName(currentZone));
  Serial.print(F(" -> "));
  Serial.println(getZoneName(targetZone));

  if (targetZone == ZONE_HOME_SPECIAL_ACTION) {
    if (currentZone != ROBOT_HOME_BASE) {
      switch (currentZone) {
        case PHYSICAL_ZONE_EXIT_AREA:
          short_goback_actual(ctx, (uint8_t)BACK);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          break;
        case PHYSICAL_ZONE_ENTRANCE_AREA:
          short_goback_actual(ctx, (uint8_t)BACK);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          break;
        case PHYSICAL_ZONE_AREA_1_USER_DEF:
          short_goback_actual(ctx, (uint8_t)BACK);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          long_goback_actual(ctx, (uint8_t)BACK2);
          break;
        case PHYSICAL_ZONE_AREA_3_USER_DEF:
          short_goback_actual(ctx, (uint8_t)BACK);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          long_goback_actual(ctx, (uint8_t)BACK2);
          break;
        case PHYSICAL_ZONE_AREA_4_USER_DEF:
          short_goback_actual(ctx, (uint8_t)BACK);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          break;
        case PHYSICAL_ZONE_AREA_2_USER_DEF:
          short_goback_actual(ctx, (uint8_t)BACK);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          break;
      }
    }
    ctx->robot_current_zone = ROBOT_HOME_BASE;
    return;
  }

  if (currentZone == ROBOT_HOME_BASE) {
    switch (targetZone) {
      case PHYSICAL_ZONE_EXIT_AREA:
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        longlong_goback_actual(ctx, (uint8_t)FRONT2);
        long_goback_actual(ctx, (uint8_t)FRONT2);
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        short_goback_actual(ctx, (uint8_t)FRONT);
        break;
      case PHYSICAL_ZONE_ENTRANCE_AREA:
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        longlong_goback_actual(ctx, (uint8_t)FRONT2);
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        short_goback_actual(ctx, (uint8_t)FRONT);
        break;
      case PHYSICAL_ZONE_AREA_1_USER_DEF:
        long_goback_actual(ctx, (uint8_t)FRONT2);
        rotate90Deg_actual(ctx, (uint8_t)RIGHT);
        short_goback_actual(ctx, (uint8_t)FRONT);
        break;
      case PHYSICAL_ZONE_AREA_3_USER_DEF:
        long_goback_actual(ctx, (uint8_t)FRONT2);
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        short_goback_actual(ctx, (uint8_t)FRONT);
        break;
      case PHYSICAL_ZONE_AREA_4_USER_DEF:
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        short_goback_actual(ctx, (uint8_t)FRONT);
        break;
      case PHYSICAL_ZONE_AREA_2_USER_DEF:
        rotate90Deg_actual(ctx, (uint8_t)LEFT);
        short_goback_actual(ctx, (uint8_t)FRONT);
        break;
    }
    ctx->robot_current_zone = targetZone;
    return;
  }

  short_goback_actual(ctx, (uint8_t)BACK);

  switch (currentZone) {
    case PHYSICAL_ZONE_EXIT_AREA:
      rotate90Deg_actual(ctx, (uint8_t)LEFT);
      switch (targetZone) {
        case PHYSICAL_ZONE_ENTRANCE_AREA:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_1_USER_DEF:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_3_USER_DEF:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_2_USER_DEF:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_4_USER_DEF:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
      }
      break;
    case PHYSICAL_ZONE_ENTRANCE_AREA:
      switch (targetZone) {
        case PHYSICAL_ZONE_EXIT_AREA:
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_1_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_3_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_2_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_4_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
      }
      break;
    case PHYSICAL_ZONE_AREA_1_USER_DEF:
      rotate90Deg_actual(ctx, (uint8_t)RIGHT);
      switch (targetZone) {
        case PHYSICAL_ZONE_EXIT_AREA:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_ENTRANCE_AREA:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_3_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_2_USER_DEF:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_4_USER_DEF:
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
      }
      break;
    case PHYSICAL_ZONE_AREA_3_USER_DEF:
      switch (targetZone) {
        case PHYSICAL_ZONE_EXIT_AREA:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_ENTRANCE_AREA:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_1_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_2_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_4_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
      }
      break;
    case PHYSICAL_ZONE_AREA_4_USER_DEF:
      switch (targetZone) {
        case PHYSICAL_ZONE_EXIT_AREA:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_ENTRANCE_AREA:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_1_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_3_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_2_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
      }
      break;
    case PHYSICAL_ZONE_AREA_2_USER_DEF:
      switch (targetZone) {
        case PHYSICAL_ZONE_EXIT_AREA:
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_ENTRANCE_AREA:
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          longlong_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_1_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)RIGHT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_3_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          long_goback_actual(ctx, (uint8_t)FRONT2);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
        case PHYSICAL_ZONE_AREA_4_USER_DEF:
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          rotate90Deg_actual(ctx, (uint8_t)LEFT);
          short_goback_actual(ctx, (uint8_t)FRONT);
          break;
      }
  }
  ctx->robot_current_zone = targetZone;
}

void showSavedIDs(const __FlashStringHelper* step_name, const FSMContext* ctx) {
  Serial.print(F("\n--- "));
  Serial.print(step_name);
  Serial.println(F(" 요약"));
  Serial.println(F("--------------------------------"));
  Serial.println(F("Idx(물리) | 구역명칭 (Base값) | 현위치팔레트 | 상태"));
  Serial.println(F("--------------------------------"));
  char status_str[16];
  const char* zone_names[] = {
    "출구(PZ0)", "입구(PZ1)", "1번(PZ2)", "3번(PZ3)", "4번(PZ4)", "2번(PZ5)"
  };
  for (uint8_t idx = 0; idx < ctx->Base_size; ++idx) {
    int8_t base_val = ctx->Base_data[idx];
    int8_t saved_val = ctx->savedIDs_data[idx];
    if (saved_val == -1) {
      strcpy(status_str, "비어있음");
    } else if (saved_val == ctx->global_temp_palette_id && idx == ctx->fixed_temp_zone_idx) {
      strcpy(status_str, "임시보관");
    } else if (saved_val == base_val) {
      strcpy(status_str, "일치 OO");
    } else {
      strcpy(status_str, "불일치 XX");
    }
    Serial.print(idx);
    Serial.print(F(" | "));
    Serial.print(zone_names[idx]);
    Serial.print(F("("));
    Serial.print(base_val);
    Serial.print(F(") | "));
    if (saved_val == -1) Serial.print(F("-"));
    else Serial.print(saved_val);
    Serial.print(F(" | "));
    Serial.println(status_str);
  }
  Serial.println(F("--------------------------------"));
}

int8_t find_another_empty_slot(const FSMContext* ctx, const int8_t* exclude_indices, uint8_t exclude_count, bool allow_fixed_temp_if_not_active_global) {
  int8_t preferred_slots[] = {
    PHYSICAL_ZONE_AREA_1_USER_DEF,
    PHYSICAL_ZONE_AREA_3_USER_DEF,
    PHYSICAL_ZONE_AREA_4_USER_DEF,
    PHYSICAL_ZONE_AREA_2_USER_DEF
  };
  for (int8_t slot_to_check : preferred_slots) {
    bool is_excluded = false;
    for (uint8_t j = 0; j < exclude_count; ++j) {
      if (slot_to_check == exclude_indices[j]) {
        is_excluded = true;
        break;
      }
    }
    if (is_excluded) continue;
    if (ctx->savedIDs_data[slot_to_check] == -1) {
      bool is_active_global_temp_spot =
        (slot_to_check == ctx->fixed_temp_zone_idx && ctx->global_temp_palette_id != -1 && ctx->savedIDs_data[ctx->fixed_temp_zone_idx] == ctx->global_temp_palette_id);
      if (!is_active_global_temp_spot) {
        if (allow_fixed_temp_if_not_active_global || slot_to_check != ctx->fixed_temp_zone_idx || ctx->global_temp_palette_id == -1) {
          return slot_to_check;
        }
      }
    }
  }
  for (uint8_t i = 0; i < ctx->savedIDs_size; ++i) {
    bool is_excluded = false;
    for (uint8_t j = 0; j < exclude_count; ++j) {
      if (i == exclude_indices[j]) {
        is_excluded = true;
        break;
      }
    }
    if (is_excluded) continue;
    if (ctx->savedIDs_data[i] == -1) {
      bool is_active_global_temp_spot =
        (i == ctx->fixed_temp_zone_idx && ctx->global_temp_palette_id != -1 && ctx->savedIDs_data[ctx->fixed_temp_zone_idx] == ctx->global_temp_palette_id);
      if (!is_active_global_temp_spot) {
        if (allow_fixed_temp_if_not_active_global || (uint8_t)i != (uint8_t)ctx->fixed_temp_zone_idx || ctx->global_temp_palette_id == -1) {
          return (int8_t)i;
        }
      }
    }
  }
  return -1;
}

bool find_next_action(FSMContext* ctx) {
  ctx->currentPickIndex = -1;
  ctx->targetPlaceIndex = -1;

  if (ctx->global_temp_palette_id != -1 && ctx->fixed_temp_zone_idx >= 0 && ctx->fixed_temp_zone_idx < ctx->savedIDs_size && ctx->savedIDs_data[ctx->fixed_temp_zone_idx] == ctx->global_temp_palette_id) {
    if (ctx->global_temp_original_base_idx >= 0 && ctx->global_temp_original_base_idx < ctx->savedIDs_size && ctx->savedIDs_data[ctx->global_temp_original_base_idx] == -1) {
      ctx->currentPickIndex = ctx->fixed_temp_zone_idx;
      ctx->targetPlaceIndex = ctx->global_temp_original_base_idx;
      return true;
    }
  }

  for (uint8_t i = 0; i < ctx->savedIDs_size; ++i) {
    int8_t current_palette_id = ctx->savedIDs_data[i];
    if (current_palette_id != -1 && current_palette_id != ctx->Base_data[i]) {
      if (!(ctx->global_temp_palette_id != -1 && current_palette_id == ctx->global_temp_palette_id && i == ctx->fixed_temp_zone_idx)) {
        int8_t actual_destination_idx = -1;
        for (uint8_t j = 0; j < ctx->Base_size; ++j) {
          if (ctx->Base_data[j] == current_palette_id) {
            actual_destination_idx = j;
            break;
          }
        }
        if (actual_destination_idx != -1 && ctx->savedIDs_data[actual_destination_idx] == -1) {
          ctx->currentPickIndex = i;
          ctx->targetPlaceIndex = actual_destination_idx;
          return true;
        }
      }
    }
  }

  for (uint8_t i = 0; i < ctx->savedIDs_size; ++i) {
    int8_t current_palette_id = ctx->savedIDs_data[i];
    if (current_palette_id != -1 && current_palette_id != ctx->Base_data[i]) {
      if (!(ctx->global_temp_palette_id != -1 && current_palette_id == ctx->global_temp_palette_id && i == ctx->fixed_temp_zone_idx)) {
        int8_t actual_destination_idx = -1;
        for (uint8_t j = 0; j < ctx->Base_size; ++j) {
          if (ctx->Base_data[j] == current_palette_id) {
            actual_destination_idx = j;
            break;
          }
        }
        if (actual_destination_idx != -1 && ctx->savedIDs_data[actual_destination_idx] != -1) {
          int8_t blocker_at_dest_id = ctx->savedIDs_data[actual_destination_idx];
          if (!(ctx->global_temp_palette_id != -1 && blocker_at_dest_id == ctx->global_temp_palette_id && actual_destination_idx == ctx->fixed_temp_zone_idx)) {
            int8_t exclude_indices[] = { (int8_t)i, (int8_t)actual_destination_idx };
            int8_t empty_slot_for_blocker = find_another_empty_slot(ctx, exclude_indices, 2, true);
            if (empty_slot_for_blocker != -1) {
              ctx->currentPickIndex = actual_destination_idx;
              ctx->targetPlaceIndex = empty_slot_for_blocker;
              ctx->global_temp_palette_id = blocker_at_dest_id;
              ctx->fixed_temp_zone_idx = empty_slot_for_blocker;
              for (int k = 0; k < ctx->Base_size; ++k) {
                if (ctx->Base_data[k] == blocker_at_dest_id) {
                  ctx->global_temp_original_base_idx = k;
                  break;
                }
              }
              return true;
            }
          }
        }
      }
    }
  }

  return false;
}

void runFSM(FSMContext* ctx) {
  if (!ctx->running) return;
  switch (ctx->current_state) {
    case CHECK_MISMATCH:
      {
        showSavedIDs(F("CHECK_MISMATCH 진입"), ctx);
        bool action_found = find_next_action(ctx);
        if (action_found) {
          int8_t palette_id_to_move = ctx->savedIDs_data[ctx->currentPickIndex];
          if (palette_id_to_move == -1) palette_id_to_move = ctx->global_temp_palette_id;

          Serial.print(F(">> Decision: 팔레트 "));
          Serial.print(palette_id_to_move);
          Serial.print(F("을(를) "));
          Serial.print(getZoneName(ctx->currentPickIndex));
          Serial.print(F("에서 "));
          Serial.print(getZoneName(ctx->targetPlaceIndex));
          Serial.println(F("(으)로 이동"));

          ctx->current_state = MOVE_TO_PICK;
        } else {
          bool is_truly_sorted = true;
          for (uint8_t i = 0; i < ctx->Base_size; ++i) {
            if (ctx->savedIDs_data[i] != ctx->Base_data[i]) {
              is_truly_sorted = false;
              break;
            }
          }
          if (is_truly_sorted && ctx->robot_holding_palette_id == -1 && ctx->global_temp_palette_id == -1) {
            ctx->current_state = FINISHED;
          } else {
            ctx->current_state = WAITING_FOR_ACTION;
          }
        }
        break;
      }
    case MOVE_TO_PICK:
      {
        goToZone(ctx, ctx->currentPickIndex);
        ctx->current_state = PICK_PALETTE;
        break;
      }
    case PICK_PALETTE:
      {
        pickUpPalette();
        ctx->robot_holding_palette_id = ctx->savedIDs_data[ctx->currentPickIndex];
        if (ctx->robot_holding_palette_id == -1) ctx->robot_holding_palette_id = ctx->global_temp_palette_id;

        if (ctx->currentPickIndex == ctx->fixed_temp_zone_idx && ctx->savedIDs_data[ctx->currentPickIndex] == ctx->global_temp_palette_id) {
          ctx->savedIDs_data[ctx->currentPickIndex] = -1;
        } else {
          ctx->savedIDs_data[ctx->currentPickIndex] = -1;
        }

        showSavedIDs(F("STEP (픽업 완료)"), ctx);

        bool is_temp_move = (ctx->robot_holding_palette_id == ctx->global_temp_palette_id && ctx->targetPlaceIndex == ctx->fixed_temp_zone_idx);

        if (is_temp_move) {
          ctx->current_state = MOVE_HELD_TO_TEMP_SPOT;
        } else {
          ctx->current_state = MOVE_TO_PLACE;
        }
        break;
      }
    case MOVE_HELD_TO_TEMP_SPOT:
      {
        goToZone(ctx, ctx->targetPlaceIndex);
        placeDownPalette();
        ctx->savedIDs_data[ctx->targetPlaceIndex] = ctx->robot_holding_palette_id;
        ctx->robot_current_zone = ctx->targetPlaceIndex;
        ctx->robot_holding_palette_id = -1;
        showSavedIDs(F("STEP (임시 보관 완료)"), ctx);

        bool action_found = find_next_action(ctx);
        if (action_found) {
          ctx->current_state = MOVE_TO_PICK;
        } else {
          ctx->current_state = RETURN_TO_BASE;
        }
        break;
      }
    case MOVE_TO_PLACE:
      {
        goToZone(ctx, ctx->targetPlaceIndex);
        ctx->current_state = PLACE_PALETTE;
        break;
      }
    case PLACE_PALETTE:
      {
        placeDownPalette();
        if (ctx->actionHistory_count < 20) {
          ActionLog& entry = ctx->actionHistory_data[ctx->actionHistory_count++];
          entry.palette_id = ctx->robot_holding_palette_id;
          entry.from_zone_idx = ctx->currentPickIndex;
          entry.to_zone_idx = ctx->targetPlaceIndex;
        }
        ctx->savedIDs_data[ctx->targetPlaceIndex] = ctx->robot_holding_palette_id;

        if (ctx->robot_holding_palette_id == ctx->global_temp_palette_id && ctx->targetPlaceIndex == ctx->global_temp_original_base_idx) {
          ctx->global_temp_palette_id = -1;
          ctx->global_temp_original_base_idx = -1;
          ctx->fixed_temp_zone_idx = -1;
        }
        ctx->robot_current_zone = ctx->targetPlaceIndex;
        ctx->robot_holding_palette_id = -1;
        showSavedIDs(F("STEP (배치 완료)"), ctx);

        bool action_found = find_next_action(ctx);
        if (action_found) {
          ctx->current_state = MOVE_TO_PICK;
        } else {
          ctx->current_state = RETURN_TO_BASE;
        }
        break;
      }
    case RETURN_TO_BASE:
      {
        showSavedIDs(F("RETURN_TO_BASE 진입"), ctx);
        goToZone(ctx, ZONE_HOME_SPECIAL_ACTION);
        clear_move_history(ctx);
        ctx->current_state = CHECK_MISMATCH;
        break;
      }
    case FINISHED:
      {
        showSavedIDs(F("최종 상태"), ctx);
        goToZone(ctx, ZONE_HOME_SPECIAL_ACTION);
        clear_move_history(ctx);
        printActionSequence(ctx);
        ctx->running = false;
        motor_stop();
        break;
      }
    case WAITING_FOR_ACTION:
      {
        showSavedIDs(F("WAITING_FOR_ACTION 상태"), ctx);
        delay(5000);
        //ctx->current_state = CHECK_MISMATCH;
        // 강제 완료 체크 (3회 이상 WAITING 상태 반복시)
        static uint8_t waiting_count = 0;
        waiting_count++;
        if (waiting_count >= 2) {
          Serial.println("강제 완료 조건 적용");
          ctx->current_state = FINISHED;
          waiting_count = 0;
        } else {
          ctx->current_state = CHECK_MISMATCH;
        }
        break;
      }
    default:
      {
        ctx->running = false;
        break;
      }
  }
}

void printActionSequence(const FSMContext* ctx) {
  for (uint8_t i = 0; i < ctx->actionHistory_count; ++i) {
    const ActionLog& entry = ctx->actionHistory_data[i];
    Serial.print(i + 1);
    Serial.print(F(". 팔레트 "));
    Serial.print(entry.palette_id);
    Serial.print(F(" : "));
    Serial.print(getZoneName(entry.from_zone_idx));
    Serial.print(F(" -> "));
    Serial.println(getZoneName(entry.to_zone_idx));
  }
}

void robot_start() {
  //시작하자마자 45도 틀기
  prizm.resetEncoders();
  prizm.setMotorDegrees(159, 700, 159, -700);
  delay(1000);
  prizm.resetEncoders();
  motor_stop();

  prizm.resetEncoders();
  prizm.setMotorDegrees(200, 1500, 200, 1500);
  delay(500);
  prizm.resetEncoders();
  motor_stop();

  prizm.resetEncoders();
  prizm.setMotorDegrees(150, -700, 150, 700);
  delay(1000);
  prizm.resetEncoders();
  motor_stop();

  prizm.resetEncoders();
  prizm.setMotorDegrees(300, 1500, 300, 1500);
  delay(1400);
  prizm.resetEncoders();
  motor_stop();
}

void robot_finish() {
  //모든 동작 완료 후 복귀
  prizm.resetEncoders();
  prizm.setMotorDegrees(500, -20000, 500, -20000);
  delay(4700);
  prizm.resetEncoders();
  motor_stop();

  qr_rotate90Deg(LEFT);

  prizm.resetEncoders();
  prizm.setMotorDegrees(400, -15000, 400, -15000);
  delay(1450);
  prizm.resetEncoders();
  motor_stop();
}