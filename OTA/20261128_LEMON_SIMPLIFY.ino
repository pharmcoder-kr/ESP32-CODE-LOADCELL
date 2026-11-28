// ===== Part 1: 선언부 및 FreeRTOS 태스크 구현 =====

#include <WiFi.h>
#include <EEPROM.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <queue>
#include <TMCStepper.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <Adafruit_VL53L0X.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Update.h>
#include <stdarg.h>
#include <LittleFS.h>
#include <time.h>
#include <string.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#if __has_include(<esp_idf_version.h>)
#include <esp_idf_version.h>
#endif
#include "SparkFun_Qwiic_Scale_NAU7802_Arduino_Library.h"

// ── 펌웨어 버전 정보 ────────────────────────────────────────────────────────────
#define FIRMWARE_VERSION "1.0.62"
// OTA/앱 구분용: 기존 시럽조제기(flow) vs 로드셀형(1ml당 g). 앱이 이 값으로 업데이트 레포 선택.
#define FIRMWARE_MODEL "loadcell"
// 1.0.76: 펌프 ON 중 LittleFS flush 보류, DSP_MOVE_WAIT 로그 폭주 제거, HTTP 수동조제 즉시시작

// ── HMI(Nextion) 버전/모델 ─────────────────────────────────────────────────────
// 초기값(EEPROM에 저장된 값이 없으면 사용). LCD OTA 성공 시 EEPROM에 최신 버전 저장.
#define HMI_VERSION_DEFAULT "1.0.0"
#define HMI_MODEL "loadcell"
#define NEXTION_BAUD_NORMAL   9600
#define NEXTION_BAUD_UPLOAD   115200
#define NEXTION_BAUD_FAST     230400
#define NEXTION_BAUD_MAX      512000
// 평상시 통신 속도. 부팅 시 휘발성 baud 명령으로 상향 시도하고, 실패하면 9600으로 되돌림
#define NEXTION_BAUD_RUNTIME  115200
// 로드셀 무게 표시 전송 주기(값이 바뀔 때만 전송). 9600으로 떨어지면 느린 주기 사용
#define HMI_WEIGHT_INTERVAL_FAST_MS  50
#define HMI_WEIGHT_INTERVAL_SLOW_MS  250
// 값 변화가 없어도 이 주기마다 한 번은 재전송(페이지 전환 후 표시 동기화)
#define HMI_WEIGHT_RESYNC_MS  1000
#define NEXTION_UPLOAD_CHUNK  4096
#define NEXTION_UPLOAD_ACK_TIMEOUT_MS 8000
#define NEXTION_UPLOAD_READ_TIMEOUT_MS 20000
#define NEXTION_UPLOAD_SETTLE_MS 350
#define NEXTION_UPLOAD_INTERCHUNK_MS 0
#define NEXTION_UART_TX_BUF   8192
#define NEXTION_UART_RX_BUF   512

struct Job;

#define DIR_PIN      33    // 스텝모터 DIR
#define STEP_PIN     25    // 스텝모터 STEP
#define EN_PIN       13    // 스텝모터 ENABLE (LOW = ON)
#define UART_TX      17    // 스텝모터 UART TX
#define LIMIT_PIN    34    // 홈 센서(EE-SX674) 출력 핀 (외부 6.8kΩ로 3.3V 풀업)
#define R_SENSE      0.11f // 전류 감지 저항
#define DRIVER_ADDR  0b00  // UART 주소
#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 23
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
SemaphoreHandle_t nextionMutex;

// 병 유무 판정 임계값(mm) - 기본값, EEPROM(p{n}a)으로 변경 가능
#define BOTTLE_PRESENT_MM_DEFAULT  90
int g_bottlePresentMm = BOTTLE_PRESENT_MM_DEFAULT;

// 1초 동안 여러번 측정해서 다수결로 판정
#define BOTTLE_SAMPLE_MS    500
#define BOTTLE_INTERVAL_MS  50
#define TOF_MEASURE_SAMPLES 5

#define HOME_LIGHT_ON false  // L을 +5V에 묶어 Light-ON이면 true로 바꾸세요.
#define STEPS_PER_CM 1000
// ── Water sensor & Buzzer ─────────────────────────────────
#define WATER_SENSOR_PIN          4     // 수위센서 OUT 핀
#define WATER_USE_INTERNAL_PULLUP 0     // 1: INPUT_PULLUP, 0: INPUT
#define WATER_ACTIVE_HIGH         1     // 1: 센싱=HIGH, 0: 센싱=LOW(반전)
#define WATER_SENSOR_ENABLED      0     // 0: 수위센서 기능 비활성 (체크/부저/부족메시지 안 함)

#define BUZZER_PIN                22    // 부저 +핀(능동 부저 가정)
#if WATER_SENSOR_ENABLED
#define DEBUG_WATER 1   // 0이면 디버그 출력 끔
#else
#define DEBUG_WATER 0
#endif

// 부저 패턴: 1s ON / 0.5s OFF × 3
#define BUZZ_ON_MS    1000
#define BUZZ_OFF_MS    500
#define BUZZ_REPEAT       3
#define EEPROM_MAGIC 0xA55A1234

long offsetRaw = 0;
float k = 1.0f;
int8_t signDir = 1;
int g_cal_100ml = 100;
int g_cal_60ml  = 60;
int g_cal_30ml  = 30;

float g_per_ml_100 = 1.0f;
float g_per_ml_60  = 1.0f;
float g_per_ml_30  = 1.0f;

NAU7802 scale;

// ── 로드셀 안전 게이트/정체 감지 ─────────────────────────────────────────────
#define SCALE_STAGNATION_MS            3000
#define SCALE_STAGNATION_GRACE_MS      1500
#define SCALE_STAGNATION_MIN_CHANGE_G  5.0f
#define SCALE_PREFLIGHT_ATTEMPTS       8
#define SCALE_PREFLIGHT_MIN_OK         3
#define SCALE_PREFLIGHT_SAMPLE_DELAY_MS 80
#define SCALE_READ_WAIT_MS             250
#define SCALE_WEIGHT_FAIL_UNHEALTHY    3     // 이 횟수부터 g_scaleHealthy=false (분주 즉시정지용)
#define SCALE_WEIGHT_FAIL_RECOVER      8     // weightTask 연속 실패 시 복구
#define SCALE_RECOVER_COOLDOWN_MS      2500
#define SCALE_STUCK_SAME_COUNT         12    // raw 고정 시 복구 트리거
// 분주 중 로드셀 불건전 지속 시 펌프 강제 정지 (넘침 방지)
#define SCALE_DISPENSE_UNHEALTHY_ABORT_MS  500UL
// 용량 비례 안전 타임아웃 (고정 60초는 소량 분주에서 과도)
#define DISPENSE_SAFETY_BASE_MS        8000UL
#define DISPENSE_SAFETY_PER_ML_MS      400UL
#define DISPENSE_SAFETY_MAX_MS         45000UL
// 목표 대비 이 mL 상당 무게를 넘기면 즉시 컷 (읽기 지연·오버슛 대비)
#define OVERSHOOT_HARD_ABORT_ML        4.0f

// ── Task Watchdog: hang 시 강제 리셋 (펌프 PWM 끊김) ───────────────────────────
// hmiTask/dispenseTask/weightTask 구독. 긴 모션·분주 루프에서는 taskWdtKick() 필수.
#define TASK_WDT_TIMEOUT_S             5

struct CalData {
  uint32_t magic;
  long offsetRaw;
  float k;
  int8_t signDir;
};

CalData cal;
volatile float g_currentWeight = 0.0f;   // 실시간 무게
volatile bool g_scaleHealthy = false;   // 로드셀 통신/변환 정상 여부
volatile unsigned long g_weightLastOkMs = 0;  // 마지막 정상 무게 갱신 시각
SemaphoreHandle_t i2cMutex;

inline void buzzerOn();
inline void buzzerOff();
bool waterSensed();
void startBuzzerAlertPattern();
void buzzerAlertTask(void* pvParameters);
bool g_lowWaterAlertActive = false;   // HMI 경고 중복 전송 방지용
void showLowWaterAlert();             // 프로토타입


// === Jog speed tuning (half period, us) ===
// 값이 클수록 느리게 회전합니다.
#define JOG_US_START    800   // 시작시 천천히
#define JOG_US_TARGET   400   // 가속 후 목표 속도
#define JOG_ACCEL_PER_STEP 2  // 매 스텝당 half-period 감소량(가속율). 값이 클수록 빨리 가속

// 연속 펄스용 (가변 half-period)
inline void stepPulseJogVariable(uint16_t us_half_period) {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(us_half_period);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(us_half_period);
}

// 조그 상태: 0=정지, 1=정방향(병쪽), 2=역방향(홈쪽)
volatile uint8_t g_jogDir = 0;

TaskHandle_t jogTaskHandle = nullptr;

// 프로토타입
void jogTask(void* pvParameters);

inline bool homeTriggered() {
  int v = digitalRead(LIMIT_PIN);
  return HOME_LIGHT_ON ? (v == HIGH)  // Light-ON: 빛이 있을 때 싱크 -> LOW, 막히면 HIGH인 제품류
                       : (v == LOW);  // Dark-ON: 막히면 LOW (권장 기본)
}

HardwareSerial  TMCserial(2);
TMC2209Stepper  driver(&TMCserial, R_SENSE, DRIVER_ADDR);

#define NEXTION_RX 18
#define NEXTION_TX 19
HardwareSerial nextion(1);
volatile uint32_t g_nextionBaud = NEXTION_BAUD_NORMAL;   // 현재 ESP32측 UART 속도
volatile bool g_jobQueueDisplayDirty = true;             // 페이지 전환 후 대기열 텍스트 강제 재전송
WiFiServer server(80);

// EEPROM addresses
#define ADDR_SSID      0
#define ADDR_PASSWORD 32
#define ADDR_FLAG     100
#define VALID_FLAG    0xA5
#define ADDR_VOLUME   128
#define ADDR_MARGIN   132
#define ADDR_CAL_DATA 220   // 새로운 주소
#define ADDR_CAL_100ML 240
#define ADDR_CAL_60ML  244
#define ADDR_CAL_30ML  248
#define ADDR_STEPSPG     168   // 4바이트: pG가 갈 위치 (pM으로 저장)
#define CAL_SEC_30   2.0f
#define CAL_SEC_60   3.0f
#define CAL_SEC_100  5.0f
#define ADDR_STEPS_FLAG   152
#define STEPS_VALID_FLAG  0xA7
#define ADDR_STEPS30      156   // 4바이트
#define ADDR_STEPS60      160   // 4바이트
#define ADDR_STEPS100     164   // 4바이트
#define ADDR_PUMP_DUTY    172   // 펌프 PWM duty (float 0.0~1.0 저장)
#define ADDR_MANUAL_PUMP_DUTY 281  // 수동펌프(pS) PWM duty (float)
#define ADDR_BOTTLE_THRESH      285  // int: 시럽병 TOF 역치(mm)
#define ADDR_BOTTLE_THRESH_FLAG 289
#define BOTTLE_THRESH_VALID     0xAC
#define ADDR_PUMP_Q5_PCT        290  // uint8_t: 5단계(가장 느림) 펌프속도 % (1..100)
#define ADDR_PUMP_Q5_PCT_FLAG   291
#define PUMP_Q5_PCT_VALID       0xAD
// ★ 새로 추가: 병별 최대 분주량 저장용 EEPROM 주소 (int 4바이트씩)
#define ADDR_MAX30        176   // 30cc 병 최대 분주량
#define ADDR_MAX60        180   // 60cc 병 최대 분주량
#define ADDR_MAX100       184   // 100cc 병 최대 분주량
#define ADDR_SPLIT_DIST   188   // 나눠담기 모드 (uint8_t 0/1)
#define SPLIT_DIST_VALID  0xA8
#define ADDR_MARGIN_MODE_ML   193  // 덤 mL 모드 (vol.bt0)
#define ADDR_MARGIN_MODE_PCT  194  // 덤 % 모드 (vol.bt1)
#define ADDR_MARGIN_MODE_FLAG 195
#define MARGIN_MODE_VALID     0xA9
#define ADDR_SPLIT_EXC_START  196  // int: 나눠담기 제외 시작 mL (p{n}es)
#define ADDR_SPLIT_EXC_END    204  // int: 나눠담기 제외 끝 mL (p{n}ee)
#define ADDR_SPLIT_EXC_FLAG   208
#define SPLIT_EXC_VALID       0xAA
#define ADDR_RX_CHECK         209  // 처방연동 확인후시작 (p1check=1)
#define ADDR_RX_CHECK_FLAG    210
#define RX_CHECK_VALID        0xAB
#define ADDR_STANDBY_POS      292  // 시럽병 안쪽(수동조제 위치) 대기 (p1position=1)
#define ADDR_STANDBY_POS_FLAG 293
#define STANDBY_POS_VALID     0xAE
#define ADDR_VOL_SYNC         294  // 용량(g/ml) 통일: p1i=1 / p0i=0
#define ADDR_VOL_SYNC_FLAG    295
#define VOL_SYNC_VALID        0xAF
#define ADDR_BOTTLE_AUTO      296  // 빈병 장착 시 자동 진행 (p1auto=1)
#define ADDR_BOTTLE_AUTO_FLAG 297
#define BOTTLE_AUTO_VALID     0xB0
// EEPROM addresses (아래 적당한 곳에 추가)
#define ADDR_BOOT_INIT_FLAG  200
#define BOOT_INIT_DONE_FLAG  0x5A
#define ADDR_HMI_VER_FLAG    259
#define HMI_VER_VALID_FLAG   0xB1
#define ADDR_HMI_VER         260   // 16바이트 버전 문자열
#define HMI_VER_MAX_LEN      16
#define ADDR_HMI_BAUD_FLAG   276
#define HMI_BAUD_VALID_FLAG  0xB2
#define ADDR_HMI_BAUD        277   // uint32_t 성공 업로드 baud

enum DispenseState {
  DSP_IDLE, DSP_HOMING, DSP_HOMED_WAIT, DSP_MOVE, DSP_MOVE_WAIT,
  DSP_PUMP, DSP_PUMP_WAIT, DSP_RETURN, DSP_RETURN_WAIT,
  DSP_COMPLETE, DSP_WAIT_CONFIRM
};

DispenseState dspState = DSP_WAIT_CONFIRM;
unsigned long dspTimer = 0;
uint32_t dspPumpDuration = 0;
// ── 전역 페이지 상태 ─────────────────────────────────────────
String g_currentPage = "";      // 현재 Nextion 페이지 이름
// HMI 실제 페이지 objname (오타 포함). ESP 접두사와 반드시 일치해야 함.
static const char *HMI_PAGE_DISTRIBUTION = "distriubution";
static const char *HMI_PAGE_ADMIN = "admin";

// (이 함수를 다른 곳에서 호출하므로 미리 프로토타입 선언)
struct DispenseSegment {
  uint32_t steps;
  int volume_mL;
  float g_per_ml;
};
void updateCompleteNextLabel();
void deleteNextQueuedJob();
#define COMPLETE_T0_MAX_CHARS 18
#define COMPLETE_T1_MAX_CHARS 18
// t2 표시폭이 t0보다 좁아 18자면 끝이 잘림 → 16자로 나눠 t5에 이어붙임
#define COMPLETE_T2_MAX_CHARS 16
static String escapeNextionQuoted(const String &text);
static void splitUtf8HeadTail(const String &text, int maxChars, String &head, String &tail);
bool scalePreflightOk();
bool initNau7802Hardware();
bool recoverNau7802(const char *reason);
bool scaleWaitAndReadRaw(long &rawOut, uint32_t waitMs);
bool scaleReadRawReliable(long &rawOut, const char *context);
void sendCompleteT0Text(const String &msg);
void sendCompleteT1Text(const String &msg);
void sendCompleteJobDoneText(const String &jobMsg);
String buildCompletePatientText(const Job &job, int total_mL,
                                const DispenseSegment *segments, int segmentCount);
bool isTotalVolumeWithinMax(int total_mL);
int getMaxAllowedTotalVolume();
int getMaxAllowedTotalVolume(int total_mL);
bool isInSplitExceptionRange(int total_mL);
bool isRejectedBySplitException(int originalTotal_mL);
bool isJobVolumeAllowed(const Job &job, bool *rejectedByException);
int buildDispensePlan(int total_mL, DispenseSegment *segments, int maxSeg);
int buildDispensePlan(int total_mL, DispenseSegment *segments, int maxSeg, int exceptionBasis_mL);
int jobTotal_mL(const Job &job);
int jobNextPourVolume_mL(const Job &job);
String buildSplitPartialDoneText(const Job &job, int justDone_mL);
String buildSplitNextJobText(const Job &job);
void enqueueSplitContinuationJob(const Job &source, int remaining_mL, int lastPour_mL);
bool pauseSplitContinuationAfterPartial(const Job &source,
                                        const DispenseSegment *segments,
                                        int segmentCount,
                                        int segmentIndex,
                                        const char *reason);
bool enqueuePartialDispenseResume(const Job &source,
                                  const DispenseSegment *segments,
                                  int segmentCount,
                                  int segmentIndex,
                                  int dispensed_mL_in_segment,
                                  const char *reason);
String buildSplitPartialInstallHint(int remaining_mL);
bool needsNew100ccBottleBeforeNext(const DispenseSegment *segments, int nextSegmentIndex);
bool runLoadcellDispenseSegment(int volume_mL, float g_per_ml,
                                bool &stagnationAbort, float *dispensed_g_out);
void sendPumpSpeedToHMI();
void sendPumpQ5PctToHMI();
void sendManualPumpSpeedToHMI();
static int dutyToPumpSpeedLevel(float duty);
void sendSplitDistModeToHMI();
void sendMarginModeToHMI();
void sendBottleThresholdToHMI();
void confirmCompleteAndAdvance(const char *reason);
void doTare();
int measureTofMmAverage(int samples);
int computeMarginMlForVolume(int volume_mL, int marginSetting);
int computeMarginMlForVolume(int volume_mL);
bool isMarginPercentMode();
void saveHmiVersionToEEPROM(const String &ver);
void loadHmiVersionFromEEPROM();
void saveHmiUploadBaudToEEPROM(uint32_t baud);
uint32_t loadHmiUploadBaudFromEEPROM();
bool waitNextionUploadAck(uint32_t timeoutMs, uint32_t *skipTo);
void drainNextionRx();
void nextionSendCmdRaw(const String &cmd);
void exitNextionReparseMode();
void hmiOtaUpdateTask(void* pvParameters);
void sendToNextion(const String &cmd);
void appendNextionCmd(String &out, const String &cmd);
void sendToNextionBatch(const String &payload);
bool tryUpgradeNextionBaud();
void restoreNextionBaudNormal();

// ── 웹 로그 링 버퍼 + LittleFS 일별 블랙박스 (GET /logs) ─────────────────────
#define WEB_LOG_BUF_SIZE 8192
#define BB_FLUSH_BYTES        512
#define BB_FLUSH_INTERVAL_MS  3000
#define BB_DAY_MAX_BYTES      (256UL * 1024UL)
#define BB_KEEP_DAYS          7
#define BB_LOG_DIR            "/logs"

static char webLogBuf[WEB_LOG_BUF_SIZE];
static size_t webLogUsed = 0;
static size_t webLogStart = 0;
static SemaphoreHandle_t webLogMutex = NULL;

static bool g_bbFsReady = false;
static bool g_bbTimeSynced = false;
static volatile bool g_bbSuspendFs = false;  // FW OTA 중 LittleFS 기록 중단 (플래시 충돌 방지)
// 펌프 ON 중 FS flush 금지 — LittleFS가 분주/WDT kick을 밀어 hang→리셋 유발 방지
static volatile bool g_bbPauseFsFlush = false;
static char g_bbPending[BB_FLUSH_BYTES + 64];
static size_t g_bbPendingLen = 0;
static unsigned long g_bbLastFlushMs = 0;
static String g_bbCurrentDate = "";
static size_t g_bbDayBytes = 0;

void webLogInit();
static void webLogAppendRaw(const char* data, size_t len);
static void bbFlushPending(bool force);
static void bbEnsureDayFile();
static void bbPruneOldLogs();
static String bbTodayDateStr();
static String bbStampPrefix();
void bbSyncTimeFromNtp();
static String webLogGetRamText();
static String webLogReadDayFile(const String& ymd);
static String webLogApplyTail(const String& text, int tailLines);
static String webLogBuildResponse(const String& req);
static String webLogMetaText();

void webLogInit() {
  if (!webLogMutex) webLogMutex = xSemaphoreCreateMutex();
  g_bbPendingLen = 0;
  g_bbLastFlushMs = millis();
  g_bbFsReady = LittleFS.begin(true);
  if (g_bbFsReady) {
    if (!LittleFS.exists(BB_LOG_DIR)) {
      LittleFS.mkdir(BB_LOG_DIR);
    }
    bbPruneOldLogs();
    Serial.println("✅ LittleFS blackbox ready");
  } else {
    Serial.println("⚠ LittleFS begin 실패 — RAM 로그만 사용");
  }
}

static String bbTodayDateStr() {
  time_t now = time(nullptr);
  if (g_bbTimeSynced && now > 1700000000) {
    struct tm ti;
    localtime_r(&now, &ti);
    char buf[16];
    strftime(buf, sizeof(buf), "%Y-%m-%d", &ti);
    return String(buf);
  }
  // NTP 전: 부팅일 고정 폴더 (재부팅 전후는 같은 파일이 아닐 수 있음 → 동기화 후 정상 일별)
  unsigned long dayIdx = millis() / 86400000UL;
  char buf[24];
  snprintf(buf, sizeof(buf), "bootday-%lu", dayIdx);
  return String(buf);
}

static String bbStampPrefix() {
  time_t now = time(nullptr);
  if (g_bbTimeSynced && now > 1700000000) {
    struct tm ti;
    localtime_r(&now, &ti);
    char buf[32];
    // 당일 필터링용으로 날짜+시각 모두 기록
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S ", &ti);
    return String(buf);
  }
  char buf[24];
  unsigned long ms = millis();
  snprintf(buf, sizeof(buf), "T+%lums ", ms);
  return String(buf);
}

void bbSyncTimeFromNtp() {
  if (WiFi.status() != WL_CONNECTED) return;
  configTime(9 * 3600, 0, "pool.ntp.org", "time.google.com");
  for (int i = 0; i < 20; i++) {
    time_t now = time(nullptr);
    if (now > 1700000000) {
      g_bbTimeSynced = true;
      bbEnsureDayFile();
      // SLOG 매크로보다 앞에 정의될 수 있어 Serial+append 직접 사용
      {
        String msg = bbStampPrefix() + "🕒 NTP 동기화 완료 → 블랙박스 일별 로그 활성화\n";
        Serial.print(msg);
        webLogAppendRaw(msg.c_str(), msg.length());
      }
      return;
    }
    delay(250);
  }
  {
    String msg = bbStampPrefix() + "⚠ NTP 동기화 실패 — uptime 스탬프 유지\n";
    Serial.print(msg);
    webLogAppendRaw(msg.c_str(), msg.length());
  }
}

static void bbPruneOldLogs() {
  if (!g_bbFsReady) return;
  File root = LittleFS.open(BB_LOG_DIR);
  if (!root || !root.isDirectory()) {
    if (root) root.close();
    return;
  }
  // 파일명 YYYY-MM-DD.log 만 날짜 비교. bootday-* 는 최대 3개만 유지.
  time_t now = time(nullptr);
  struct tm ti;
  if (g_bbTimeSynced && now > 1700000000) {
    localtime_r(&now, &ti);
  } else {
    memset(&ti, 0, sizeof(ti));
  }

  File f = root.openNextFile();
  while (f) {
    String name = String(f.name());
    // LittleFS may return "/logs/..." or just filename
    int slash = name.lastIndexOf('/');
    String base = (slash >= 0) ? name.substring(slash + 1) : name;
    bool remove = false;
    if (base.endsWith(".log") && base.length() >= 14 && base.charAt(4) == '-') {
      // YYYY-MM-DD.log
      String ymd = base.substring(0, 10);
      int y = ymd.substring(0, 4).toInt();
      int m = ymd.substring(5, 7).toInt();
      int d = ymd.substring(8, 10).toInt();
      if (y >= 2020 && g_bbTimeSynced) {
        struct tm fileTm = {};
        fileTm.tm_year = y - 1900;
        fileTm.tm_mon = m - 1;
        fileTm.tm_mday = d;
        time_t ft = mktime(&fileTm);
        if (ft > 0 && difftime(now, ft) > (double)(BB_KEEP_DAYS * 86400L)) {
          remove = true;
        }
      }
    }
    String fullPath = String(BB_LOG_DIR) + "/" + base;
    f.close();
    if (remove) {
      LittleFS.remove(fullPath);
    }
    f = root.openNextFile();
  }
  root.close();
}

/** 현재 일자 파일 핸들 상태만 맞춘다. flush를 호출하지 않음(재귀 금지). */
static void bbSwitchToDay(const String& day) {
  if (!g_bbFsReady || day.length() == 0) return;
  if (day == g_bbCurrentDate) return;
  g_bbCurrentDate = day;
  String path = String(BB_LOG_DIR) + "/" + day + ".log";
  if (LittleFS.exists(path)) {
    File existing = LittleFS.open(path, "r");
    g_bbDayBytes = existing ? existing.size() : 0;
    if (existing) existing.close();
  } else {
    g_bbDayBytes = 0;
    File created = LittleFS.open(path, "a");
    if (created) created.close();
  }
}

static void bbEnsureDayFile() {
  if (!g_bbFsReady) return;
  String day = bbTodayDateStr();
  if (day == g_bbCurrentDate) return;

  // 날짜가 바뀌면 이전 파일로 남은 버퍼를 먼저 기록(재귀 없이 직접 write)
  if (g_bbPendingLen > 0 && g_bbCurrentDate.length() > 0 &&
      g_bbDayBytes < BB_DAY_MAX_BYTES) {
    String oldPath = String(BB_LOG_DIR) + "/" + g_bbCurrentDate + ".log";
    size_t room = BB_DAY_MAX_BYTES - g_bbDayBytes;
    size_t writeLen = g_bbPendingLen;
    if (writeLen > room) writeLen = room;
    File file = LittleFS.open(oldPath, "a");
    if (file) {
      g_bbDayBytes += file.write((const uint8_t*)g_bbPending, writeLen);
      file.close();
    }
    g_bbPendingLen = 0;
    g_bbLastFlushMs = millis();
  } else if (day != g_bbCurrentDate) {
    g_bbPendingLen = 0;
  }

  bbSwitchToDay(day);
}

static void bbFlushPending(bool force) {
  if (!g_bbFsReady || g_bbPendingLen == 0) {
    if (force) g_bbPendingLen = 0;
    return;
  }
  // 펌프 ON 중에는 force여도 FS 접근 금지 (버퍼만 유지 → pumpOff에서 flush)
  if (g_bbPauseFsFlush) return;

  unsigned long nowMs = millis();
  if (!force && g_bbPendingLen < BB_FLUSH_BYTES &&
      (nowMs - g_bbLastFlushMs) < BB_FLUSH_INTERVAL_MS) {
    return;
  }

  // 일자 파일이 아직 없으면 전환만 (ensure→flush 재귀 금지)
  if (g_bbCurrentDate.length() == 0) {
    bbSwitchToDay(bbTodayDateStr());
  }
  if (g_bbCurrentDate.length() == 0) {
    g_bbPendingLen = 0;
    return;
  }

  if (g_bbDayBytes >= BB_DAY_MAX_BYTES) {
    g_bbPendingLen = 0;
    g_bbLastFlushMs = nowMs;
    return;
  }
  String path = String(BB_LOG_DIR) + "/" + g_bbCurrentDate + ".log";
  size_t room = BB_DAY_MAX_BYTES - g_bbDayBytes;
  size_t writeLen = g_bbPendingLen;
  if (writeLen > room) writeLen = room;
  File file = LittleFS.open(path, "a");
  if (file) {
    size_t w = file.write((const uint8_t*)g_bbPending, writeLen);
    file.close();
    g_bbDayBytes += w;
  }
  g_bbPendingLen = 0;
  g_bbLastFlushMs = nowMs;
}

static void bbPersistChunk(const char* data, size_t len) {
  // 펌웨어 OTA(Update.write)와 LittleFS 동시 기록이 end()/재부팅을 깨뜨릴 수 있음
  if (g_bbSuspendFs || !g_bbFsReady || !data || len == 0) return;
  for (size_t i = 0; i < len; i++) {
    if (g_bbPendingLen >= sizeof(g_bbPending) - 1) {
      if (g_bbPauseFsFlush) {
        // 펌프 ON + 버퍼 가득: FS flush 대신 앞쪽 버리고 최근 로그만 유지
        size_t keep = g_bbPendingLen / 2;
        memmove(g_bbPending, g_bbPending + (g_bbPendingLen - keep), keep);
        g_bbPendingLen = keep;
      } else {
        bbFlushPending(true);
      }
    }
    g_bbPending[g_bbPendingLen++] = data[i];
    if (data[i] == '\n' && !g_bbPauseFsFlush) {
      bbFlushPending(false);
    }
  }
  if (!g_bbPauseFsFlush) {
    bbFlushPending(false);
  }
}

static void webLogAppendRaw(const char* data, size_t len) {
  if (!webLogMutex || !data || len == 0) return;
  if (xSemaphoreTake(webLogMutex, pdMS_TO_TICKS(10)) != pdTRUE) return;
  for (size_t i = 0; i < len; i++) {
    if (webLogUsed >= WEB_LOG_BUF_SIZE) {
      webLogStart = (webLogStart + 1) % WEB_LOG_BUF_SIZE;
    } else {
      webLogUsed++;
    }
    webLogBuf[(webLogStart + webLogUsed - 1) % WEB_LOG_BUF_SIZE] = data[i];
  }
  bbPersistChunk(data, len);
  xSemaphoreGive(webLogMutex);
}

static String webLogSanitizeForWeb(const String& msg) {
  if (msg.indexOf("PW:") >= 0 || msg.indexOf("Password") >= 0) {
    int c = msg.indexOf(':');
    if (c >= 0) return msg.substring(0, c + 1) + " ****";
  }
  return msg;
}

void webLogLine() {
  Serial.println();
  webLogAppendRaw("\n", 1);
}

template<typename T>
void webLogLine(const T& msg) {
  String s = bbStampPrefix() + webLogSanitizeForWeb(String(msg));
  Serial.println(s);
  s += '\n';
  webLogAppendRaw(s.c_str(), s.length());
}

void webLogPrintf(const char* fmt, ...) {
  char body[240];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(body, sizeof(body), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  String s = bbStampPrefix() + String(body);
  Serial.print(s);
  webLogAppendRaw(s.c_str(), s.length());
}

#define SLOG(x) webLogLine(x)
#define WLOGF(...) webLogPrintf(__VA_ARGS__)

static String webLogQueryValue(const String& qs, const char* key) {
  String k = String(key) + "=";
  int p = qs.indexOf(k);
  if (p < 0) return "";
  int start = p + k.length();
  int amp = qs.indexOf('&', start);
  if (amp < 0) return qs.substring(start);
  return qs.substring(start, amp);
}

static String webLogGetRamText() {
  String out;
  if (!webLogMutex) return "";
  if (xSemaphoreTake(webLogMutex, pdMS_TO_TICKS(50)) != pdTRUE) return "(log busy)\n";
  if (webLogUsed == 0) {
    xSemaphoreGive(webLogMutex);
    return "";
  }
  out.reserve(webLogUsed + 1);
  for (size_t i = 0; i < webLogUsed; i++) {
    out += webLogBuf[(webLogStart + i) % WEB_LOG_BUF_SIZE];
  }
  xSemaphoreGive(webLogMutex);
  return out;
}

static String webLogReadDayFile(const String& ymd) {
  if (!g_bbFsReady || ymd.length() == 0) return "";
  String path = String(BB_LOG_DIR) + "/" + ymd + ".log";
  if (!LittleFS.exists(path)) return "";
  File file = LittleFS.open(path, "r");
  if (!file) return "";
  String out;
  out.reserve(file.size() + 16);
  while (file.available()) {
    out += (char)file.read();
  }
  file.close();
  return out;
}

static String webLogApplyTail(const String& text, int tailLines) {
  if (tailLines <= 0 || text.length() == 0) return text;
  int lineCount = 0;
  for (int i = (int)text.length() - 1; i >= 0; i--) {
    if (text.charAt(i) == '\n') {
      lineCount++;
      if (lineCount >= tailLines) return text.substring(i + 1);
    }
  }
  return text;
}

static String webLogMetaText() {
  String out = "fs=" + String(g_bbFsReady ? "ok" : "off") +
               " ntp=" + String(g_bbTimeSynced ? "ok" : "no") +
               " today=" + bbTodayDateStr() +
               " day_bytes=" + String((unsigned long)g_bbDayBytes) + "\n";
  if (!g_bbFsReady) return out + "(no files)\n";
  File root = LittleFS.open(BB_LOG_DIR);
  if (!root || !root.isDirectory()) {
    if (root) root.close();
    return out + "(log dir missing)\n";
  }
  File f = root.openNextFile();
  while (f) {
    String name = String(f.name());
    int slash = name.lastIndexOf('/');
    String base = (slash >= 0) ? name.substring(slash + 1) : name;
    out += base + "\t" + String((unsigned long)f.size()) + "\n";
    f.close();
    f = root.openNextFile();
  }
  root.close();
  return out;
}

static String webLogBuildResponse(const String& req) {
  // flush so file includes latest lines before read
  if (webLogMutex && xSemaphoreTake(webLogMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    bbFlushPending(true);
    xSemaphoreGive(webLogMutex);
  }

  int q = req.indexOf('?');
  String qs = "";
  if (q >= 0) {
    qs = req.substring(q + 1);
    int sp = qs.indexOf(' ');
    if (sp >= 0) qs = qs.substring(0, sp);
  }

  if (webLogQueryValue(qs, "meta") == "1") {
    return webLogMetaText();
  }

  int tail = webLogQueryValue(qs, "tail").toInt();
  if (tail < 0) tail = 0;

  String dateParam = webLogQueryValue(qs, "date");
  String out;
  if (dateParam.length() >= 8) {
    // specific day file only (no RAM — RAM is "today live")
    out = webLogReadDayFile(dateParam);
    if (out.length() == 0) out = "(no log file for " + dateParam + ")\n";
  } else {
    String today = bbTodayDateStr();
    String filePart = webLogReadDayFile(today);
    String ramPart = webLogGetRamText();
    // Avoid duplicating the entire RAM buffer if it was already flushed to file:
    // still append RAM as "live tail" — duplicates acceptable for diagnostics.
    out.reserve(filePart.length() + ramPart.length() + 64);
    if (filePart.length()) {
      out += filePart;
      if (!filePart.endsWith("\n")) out += '\n';
      out += "----- RAM (live) -----\n";
    }
    out += ramPart.length() ? ramPart : "(no logs yet)\n";
  }
  return webLogApplyTail(out, tail);
}

// ── 전역 플래그 ───────────────────────────────────────────────────────────
bool pageSwitchedToProcess = false;  // 이 줄을 추가하세요
// 전역 변수 추가
volatile bool isDispenseReady = false;
// 처방연동(HTTP) 작업: complete에서 확인(pR) 후 시작 (p1check). 수동/예제는 즉시 시작.
bool g_prescriptionConfirmCheck = false;   // true=p1check, false=p0check(기존)
volatile bool g_confirmToStart = false;    // pR 1회분 시작 허가 토큰
// 키패드 대기(큐 비어 있음) 시 홀더 위치: true=수동조제(pG) 위치, false=home
bool g_standbyAtManualPos = false;         // true=p1position, false=p0position(기존)
// 빈병 장착 시 자동 다음작업: true=p1auto, false=p0auto(기존 pR 확인)
bool g_bottleAutoAdvance = false;
// 용량(g/ml) 통일: true=p1i/p1sync(30ml 설정을 60/100에도 사용), false=p0i/p0sync(병별)
bool g_volumeCalSync = false;
// HMI pEMERGENCY 비상정지 요청 (분주 태스크에서 소비)
volatile bool g_emergencyStopRequested = false;

// ── 수동펌프(pS) 안전장치 ───────────────────────────────────────────────────
// pI 유실·hmiTask 블로킹 중 버퍼 꼬임 시 펌프가 무한 ON 되는 것을 막음
#define MANUAL_PUMP_MAX_MS 8000UL
volatile unsigned long g_manualPumpDeadlineMs = 0;  // 0=수동연속펌프 아님
void flushNextionRxAfterMotion();
void serviceManualPumpWatchdog();
bool canAcceptManualPumpCommand();

// TOF 거리(mm) N회 측정 평균. 실패 시 -1
int measureTofMmAverage(int samples) {
  if (samples < 1) samples = 1;
  long sum = 0;
  int ok = 0;
  String line = "[TOF] values: ";

  for (int i = 0; i < samples; i++) {
    if (g_emergencyStopRequested) break;

    VL53L0X_RangingMeasurementData_t measure;
    bool valid = false;
    if (xSemaphoreTakeRecursive(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      lox.rangingTest(&measure, false);
      xSemaphoreGiveRecursive(i2cMutex);
      valid = true;
    } else {
      SLOG("⚠ I2C mutex 획득 실패 (TOF measure)");
    }

    if (valid && measure.RangeStatus == 0) {
      ok++;
      sum += measure.RangeMilliMeter;
      if (ok > 1) line += ", ";
      line += String(measure.RangeMilliMeter);
    }

    vTaskDelay(pdMS_TO_TICKS(BOTTLE_INTERVAL_MS));
  }

  if (ok < 1) {
    SLOG(line + " | avg=fail");
    return -1;
  }
  int avg = (int)(sum / ok);
  WLOGF("%s | avg=%d (ok=%d/%d)\n", line.c_str(), avg, ok, samples);
  return avg;
}

bool bottleDetectedByVL53_1s() {
  SLOG("🔍 bottleDetected 시작");
  unsigned long t0 = millis();
  int ok = 0;
  int present = 0;

  // 측정값 저장용 (최대 1초 / 50ms ≈ 20개)
  uint16_t values[25];
  int valueCount = 0;

  while (millis() - t0 < BOTTLE_SAMPLE_MS) {
    if (g_emergencyStopRequested) {
      SLOG("🔍 bottleDetected 종료 (비상정지)");
      return false;
    }
    VL53L0X_RangingMeasurementData_t measure;
    bool valid = false;
    if (xSemaphoreTakeRecursive(i2cMutex, pdMS_TO_TICKS(20)) == pdTRUE)
    {
      lox.rangingTest(&measure, false);
      xSemaphoreGiveRecursive(i2cMutex);
      valid = true;
    }
    else
    {
      SLOG("⚠ I2C mutex 획득 실패");
    }

    if (valid && measure.RangeStatus == 0) {   // 정상 측정만 사용
      ok++;
      if (valueCount < 25) {
        values[valueCount++] = measure.RangeMilliMeter;
      }

      if (measure.RangeMilliMeter <= g_bottlePresentMm) {
        present++;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(BOTTLE_INTERVAL_MS));
  }

  // 🔍 측정값 + threshold 출력 (1회) — SLOG로 /logs에도 남김
  {
    String line = "[BOTTLE] values: ";
    for (int i = 0; i < valueCount; i++) {
      line += String(values[i]);
      if (i < valueCount - 1) line += ", ";
    }
    line += " | threshold=";
    line += String(g_bottlePresentMm);
    SLOG(line);
  }

  if (ok < 3) {
    SLOG("🔍 bottleDetected 종료 (측정 부족)");
    return false;
  }

  bool result = (present * 2 >= ok);
  SLOG("🔍 bottleDetected 종료 result=" + String(result));
  return result;
}


String ssidList[6];
String selectedSSID;
String wifiPassword;
String inputBuffer;
bool readyToConnect = false;
int ffCount = 0;

int volumeFlag = 0;
int marginFlag = 0;
int U_volume = 0;
int S_offset = 0;
// 덤 모드: bt0=mL 고정추가, bt1=분주량 대비 % 추가 (둘 중 하나만 1)
uint8_t g_marginModeMl = 1;
uint8_t g_marginModePercent = 0;

// 예제조제: HMI p{n}Uprep / p{n}Sprep / p{n}prepnum
int g_prepVolume = 0;   // Uprep 목표 분주량(덤 제외)
int g_prepMargin = 0;   // Spreprep 덤 설정값 (mL 또는 %, 현재 덤 모드 따름)
#define PREP_NUM_MAX 50
// prepnum 직후 HMI가 pP를 같이 보내는 경우 수동조제 중복 추가 방지
volatile bool g_ignoreNextManualStart = false;

// ★ 새로 추가: 병별 최대 분주량 (기본값 30, 60, 100)
int maxBottle30 = 30;
int maxBottle60 = 60;
int maxBottle100 = 100;

// 나눠담기 시 한 작업에 허용할 최대 분주 단계 (예: 100mL×20 = 2000mL)
#define MAX_DISPENSE_SEGMENTS 20

// 나눠담기: 총량이 100ml 병 최대를 넘으면 100cc 병부터 반복 분주
bool g_splitDispenseEnabled = false;
// 나눠담기 ON이어도 이 구간(mL)은 나눠담기 제외 → 단병 최대 초과 시 분주 거부
int g_splitExceptionStart = 0;  // p{n}es
int g_splitExceptionEnd = 0;    // p{n}ee

// 100cc 병 연속 분주 시 병 교체 대기(부분 완료) 플래그
bool g_splitPartialPause = false;
int g_splitPartialDone_mL = 0;
// true: 시럽 잔량 부족으로 같은 병에서 남은 양 이어분주 (병 교체 아님)
bool g_splitPartialSyrupRefill = false;

// 완료된 시럽병을 꺼내기 전에는 다음 분주 보류
#define BOTTLE_SWAP_MIN_FILL_G     1.0f   // 이보다 적게 담긴 경우 교체 요구 안 함
#define BOTTLE_SWAP_MIN_DROP_G     5.0f   // 꺼냄 판정 최소 감소량
#define BOTTLE_SWAP_DROP_RATIO     0.5f   // 담긴 무게의 이 비율 이상 빠져야 꺼냄으로 판정
#define BOTTLE_SWAP_CONFIRM_COUNT  3      // 연속 판정 횟수 (dispenseTask 50ms 주기)
#define BOTTLE_SWAP_REMOVE_SETTLE_MS 800 // 회수 확인 후 TARE 전 기계적 반동 안정화
#define BOTTLE_SWAP_SETTLE_MS      500    // TARE 뒤 안정화 대기
#define BOTTLE_SWAP_INSTALL_MIN_G  2.0f   // TARE 후 이 이상 상승 → 새병 설치
#define BOTTLE_SWAP_INSTALL_COUNT  3      // 새병 설치 연속 확인 횟수
#define BOTTLE_SWAP_ADVANCE_DELAY_MS 2000 // 새병 확인 후 다음 작업 전 안내 대기
volatile bool g_bottleSwapPending = false;
bool g_bottleSwapBlocked = false;   // 보류 안내를 HMI에 띄운 상태
float g_lastFillGram = 0.f;         // 마지막 세그먼트 분주 무게(g)
long g_lastFillTareRaw = 0;         // 그 무게를 잰 TARE 기준 raw

enum State { IDLE, FIXED_PUMP };
State currentState = IDLE;

uint32_t g_steps30  = 5140;  // 30 mL 초기값
uint32_t g_steps60  = 3470;  // 60 mL 초기값
uint32_t g_steps100 = 1505;  // 100 mL 초기값
// 전역 위치값 (기본값은 기존 6000 스텝 가정)
uint32_t g_stepsPg = 6000;

const uint16_t STEP_US = 100;
// 홈 기준 절대 스텝(조그/이동 시 갱신, homing 시 0으로 리셋)
volatile int32_t g_absSteps = 0;

// DRV8871: IN1=GPIO26, IN2=GPIO27 (정방향=IN1 PWM, 역방향=IN2 PWM, 정지=둘 다 LOW)
#define PUMP_IN1   26
#define PUMP_IN2   27

enum PumpDir { PUMP_STOPPED = 0, PUMP_FORWARD, PUMP_REVERSE };
volatile PumpDir g_pumpDir = PUMP_STOPPED;
// 목표 분주량(덤 제외) 이하일 때 사용자 펌프 속도 무시·최저속도 (병원용과 동일)
// 목표 분주량(덤 제외) 이하일 때 사용자 펌프 속도 무시·최저속도 (병원용과 동일)
// Q5(가장 느림)는 p{n}first 로 조절. Q1(가장 빠름)=100% 고정.
#define PUMP_DUTY_Q1                 1.0f
#define PUMP_DUTY_Q2                 0.95f
#define PUMP_DUTY_Q3                 0.9f
#define PUMP_DUTY_Q4                 0.85f
#define PUMP_DUTY_Q5_DEFAULT         0.8f   // 5단계 기본 80%
#define PUMP_DUTY_Q5_PCT_DEFAULT     80     // speed.n0 / EEPROM 없을 때 기본 %
#define SMALL_DISPENSE_FORCE_SLOW_ML 30
// 연속 분주 중단 → 미세 펄스 시작 지점: 목표의 FINE_ZONE_START_RATIO 지점과
// 목표까지 FINE_ZONE_BEFORE_ML 남은 지점 중 더 늦은 쪽
#define FINE_ZONE_BEFORE_ML        3.0f
#define FINE_ZONE_START_RATIO      0.90f
#define FINE_APPROACH_PULSE_MS     90
#define FINE_APPROACH_SETTLE_MS    180
#define FINE_APPROACH_MAX_PULSES   120
// 목표까지 남은 액량이 이 mL 이하일 때만 펄스 후 대기 연장 + 평균 판정
#define NEAR_TARGET_BAND_ML        1.0f
#define NEAR_TARGET_SETTLE_MS      220
#define NEAR_TARGET_AVG_SAMPLES    3
#define FINAL_STABLE_CHECK_MS      600
#define FINAL_STABLE_AVG_SAMPLES   5     // 최종 판정용 평균 샘플 수
#define STABLE_SAMPLE_INTERVAL_MS  25    // weightTask 갱신 주기(~20ms+읽기)보다 약간 길게
#define FINAL_STABLE_MAX_DIFF_G    0.20f // 연속 두 평균값 차이가 이 이하이면 안정
#define FINAL_STABLE_MAX_READS     4     // 안정 판정용 평균값 최대 읽기 횟수
#define FINAL_STABLE_ROUNDS        3     // 최종 확인 + 보충 펄스 라운드 수
float g_pumpDuty = PUMP_DUTY_Q1;
float g_manualPumpDuty = PUMP_DUTY_Q4;  // 수동펌프(청소) 기본: Q4
uint8_t g_pumpDutyQ5Pct = PUMP_DUTY_Q5_PCT_DEFAULT;  // HMI speed.n0 / p{n}first (정수 %)
float g_pumpDutyQ5 = PUMP_DUTY_Q5_DEFAULT;  // 5단계 실제 duty (0.01~1.0)

struct Job {
  int volume;
  int margin;
  String patient_name;
  bool isUrgent;
  int split_remaining_mL;       // 0=일반, >0=이어하기(덤 포함 잔량)
  int split_series_total_mL;    // 시리즈 전체 총량 (0=미사용)
  int split_series_done_mL;     // 시리즈 중 누적 완료량
  String split_series_vols;     // 완료된 분주량 누적 "100+100+" (최종 표시용)
  // 세그먼트 중도 중단 후 재시도: 같은 병 위치에서 남은 양만 분주
  uint32_t resume_steps;        // 0=자동 계획, >0=첫 세그먼트 병 위치 고정
  float resume_g_per_ml;
  int resume_first_vol_mL;      // 중단된 세그먼트의 남은 mL (첫 세그먼트 목표)
};
std::queue<Job> jobQueue;

SemaphoreHandle_t jobQueueMutex;
TaskHandle_t dispenseTaskHandle;
TaskHandle_t httpTaskHandle;
TaskHandle_t hmiTaskHandle;

// ── OTA 업데이트 관련 전역 변수 ────────────────────────────────────────────────
String otaStatus = "idle";  // idle, downloading, installing, completed, failed
int otaProgress = 0;
String otaMessage = "";

// ── HMI LCD OTA 관련 전역 변수 ─────────────────────────────────────────────────
String g_hmiVersion = HMI_VERSION_DEFAULT;
String hmiOtaStatus = "idle";  // idle, downloading, uploading, completed, failed
int hmiOtaProgress = 0;
String hmiOtaMessage = "";
volatile bool g_hmiUploadInProgress = false;

// ── Water sensor & Buzzer helpers ─────────────────────────
inline void buzzerOn(){ digitalWrite(BUZZER_PIN, HIGH); }
inline void buzzerOff(){ digitalWrite(BUZZER_PIN, LOW); }

bool waterSensed(){
#if !WATER_SENSOR_ENABLED
  return true;  // 센서 미사용: 항상 "충분"으로 처리
#else
  int v = digitalRead(WATER_SENSOR_PIN);
  return WATER_ACTIVE_HIGH ? (v == HIGH) : (v == LOW);
#endif
}

#if DEBUG_WATER
void dbgPrintWater(const char* tag){
  int raw = digitalRead(WATER_SENSOR_PIN);
  WLOGF("[WATER][%s] raw=%d, sensed=%s (ACTIVE_HIGH=%d)\n",
                tag, raw, waterSensed() ? "true" : "false", WATER_ACTIVE_HIGH);
}
#else
inline void dbgPrintWater(const char*){}
#endif

void buzzerAlertTask(void*){
  for(int i=0;i<BUZZ_REPEAT;i++){
    buzzerOn();
    vTaskDelay(pdMS_TO_TICKS(BUZZ_ON_MS));
    buzzerOff();
    if(i < BUZZ_REPEAT-1) vTaskDelay(pdMS_TO_TICKS(BUZZ_OFF_MS));
  }
  vTaskDelete(NULL);
}

void startBuzzerAlertPattern(){
  // 코어1 권장(다른 태스크와 동일 코어로 맞춤)
  xTaskCreatePinnedToCore(buzzerAlertTask, "BuzzerAlert",
                          2048, nullptr, 1, nullptr, 1);
}
void showLowWaterAlert(){
#if WATER_SENSOR_ENABLED
  // 여기서는 메시지 전송 안 함: 완료 화면에서 보낼 것
  g_lowWaterAlertActive = true;   // 완료 단계에서 HMI에 표시할지 판단
  startBuzzerAlertPattern();      // 부저 패턴은 그대로
#else
  (void)0;
#endif
}


// forward declarations
void handleClient(WiFiClient &client);
void doHoming();
void moveSteps(uint32_t steps, bool forward);
void moveToAbsoluteSteps(uint32_t targetSteps);
inline void stepPulse();
void pumpSetDuty(float duty01);
void pumpForwardAtDuty(float duty01);
void pumpOn();
void pumpReverse();
void pumpOff();
void triggerEmergencyStop();
void flushNextionRxAfterMotion();
void serviceManualPumpWatchdog();
bool canAcceptManualPumpCommand();
void taskWdtInit();
void taskWdtSubscribe(const char *name);
void taskWdtKick();

void switchPage(const String &pageName);
void updateJobQueueDisplay();

// ── Task Watchdog helpers ───────────────────────────────────────────────────
void taskWdtInit() {
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
  esp_task_wdt_config_t cfg = {
      .timeout_ms = (uint32_t)TASK_WDT_TIMEOUT_S * 1000U,
      .idle_core_mask = 0,   // idle 태스크는 감시하지 않음
      .trigger_panic = true, // 타임아웃 시 패닉 → 리셋
  };
  esp_err_t err = esp_task_wdt_reconfigure(&cfg);
  if (err != ESP_OK) {
    err = esp_task_wdt_init(&cfg);
  }
  WLOGF("🐕 TWDT ready: %s (timeout %d s)\n", esp_err_to_name(err), TASK_WDT_TIMEOUT_S);
#else
  esp_err_t err = esp_task_wdt_init(TASK_WDT_TIMEOUT_S, true);
  if (err == ESP_ERR_INVALID_STATE) {
    SLOG("🐕 TWDT already initialized (framework)");
  } else {
    WLOGF("🐕 TWDT init: %s (timeout %d s)\n", esp_err_to_name(err), TASK_WDT_TIMEOUT_S);
  }
#endif
}

void taskWdtSubscribe(const char *name) {
  esp_err_t err = esp_task_wdt_add(NULL);  // 현재 태스크
  WLOGF("🐕 TWDT subscribe %s: %s\n", name ? name : "?", esp_err_to_name(err));
}

void taskWdtKick() {
  (void)esp_task_wdt_reset();
}

// ── NAU7802 / I2C 자동 복구 ─────────────────────────────────────────────────
void i2cBusRecover() {
  // 슬레이브가 SDA를 붙잡은 경우: SCL 9클럭 + STOP 후 Wire 재시작
  Wire.end();
  delay(2);

  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);

  for (int i = 0; i < 9; i++) {
    if (digitalRead(I2C_SDA_PIN) == HIGH) break;
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }

  // STOP: SDA low → SCL high → SDA high
  pinMode(I2C_SDA_PIN, OUTPUT);
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(I2C_SDA_PIN, HIGH);
  delayMicroseconds(5);

  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  delay(2);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);
}

bool initNau7802Hardware() {
  if (!scale.begin()) {
    // 드물게 ACK 실패 → 1회 재시도
    delay(20);
    if (!scale.begin()) return false;
  }
  scale.setLDO(NAU7802_LDO_3V3);
  scale.setGain(NAU7802_GAIN_128);
  scale.setSampleRate(NAU7802_SPS_80);
  if (!scale.calibrateAFE()) {
    delay(20);
    if (!scale.calibrateAFE()) return false;
  }
  return scale.isConnected();
}

bool recoverNau7802(const char *reason) {
  static unsigned long lastRecoverMs = 0;
  static portMUX_TYPE recoverMux = portMUX_INITIALIZER_UNLOCKED;
  unsigned long now = millis();

  portENTER_CRITICAL(&recoverMux);
  bool inCooldown = (lastRecoverMs != 0 && (now - lastRecoverMs) < SCALE_RECOVER_COOLDOWN_MS);
  if (!inCooldown) lastRecoverMs = now;
  portEXIT_CRITICAL(&recoverMux);

  if (inCooldown) {
    SLOG("⏭ NAU7802 복구 쿨다운 중 — 스킵");
    return g_scaleHealthy;
  }

  WLOGF("🔧 NAU7802 자동복구 시작 (%s)\n", reason ? reason : "?");
  g_scaleHealthy = false;

  if (i2cMutex == NULL ||
      xSemaphoreTakeRecursive(i2cMutex, pdMS_TO_TICKS(800)) != pdTRUE) {
    SLOG("❌ NAU7802 복구: I2C mutex 실패");
    return false;
  }

  i2cBusRecover();
  delay(30);
  bool ok = initNau7802Hardware();

  if (ok) {
    // 변환 파이프라인 워밍업
    for (int i = 0; i < 6; i++) {
      taskWdtKick();
      unsigned long t0 = millis();
      while (!scale.available() && (millis() - t0) < 300) {
        delay(2);
        taskWdtKick();
      }
      if (scale.available()) {
        (void)scale.getReading();
      } else {
        ok = false;
        break;
      }
    }
    ok = ok && scale.isConnected();
  }

  xSemaphoreGiveRecursive(i2cMutex);

  g_scaleHealthy = ok;
  if (ok) {
    g_weightLastOkMs = millis();
    SLOG("✅ NAU7802 자동복구 성공");
  } else {
    SLOG("❌ NAU7802 자동복구 실패 — 전원 리셋이 필요할 수 있음");
  }
  return ok;
}

bool scaleWaitAndReadRaw(long &rawOut, uint32_t waitMs) {
  unsigned long t0 = millis();
  while ((millis() - t0) < waitMs) {
    if (i2cMutex != NULL &&
        xSemaphoreTakeRecursive(i2cMutex, pdMS_TO_TICKS(40)) == pdTRUE) {
      bool ready = scale.available();
      if (ready) {
        rawOut = scale.getReading();
        xSemaphoreGiveRecursive(i2cMutex);
        return true;
      }
      xSemaphoreGiveRecursive(i2cMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  return false;
}

bool scaleReadRawReliable(long &rawOut, const char *context) {
  if (scaleWaitAndReadRaw(rawOut, SCALE_READ_WAIT_MS)) {
    g_scaleHealthy = true;
    g_weightLastOkMs = millis();
    return true;
  }

  WLOGF("⚠ 로드셀 읽기 실패 → 복구 시도 (%s)\n", context ? context : "?");
  if (!recoverNau7802(context ? context : "read")) return false;
  if (scaleWaitAndReadRaw(rawOut, SCALE_READ_WAIT_MS + 100)) {
    g_scaleHealthy = true;
    g_weightLastOkMs = millis();
    return true;
  }
  g_scaleHealthy = false;
  return false;
}

void weightTask(void* pvParameters)
{
  const TickType_t delayTicks = pdMS_TO_TICKS(20);
  int lastSentG = -1;
  unsigned long lastSendMs = 0;
  bool everSent = false;
  int failStreak = 0;
  int sameStreak = 0;
  long lastRaw = 0;
  bool hasLastRaw = false;
  taskWdtSubscribe("WeightTask");
  SLOG("✅ WeightTask started");

  while (true)
  {
    taskWdtKick();
    long raw = 0;
    bool got = scaleWaitAndReadRaw(raw, 40);

    if (!got) {
      failStreak++;
      sameStreak = 0;
      // 분주 루프가 오래된 무게로 계속 돌지 않도록 조기 unhealthy 표시
      if (failStreak >= SCALE_WEIGHT_FAIL_UNHEALTHY) {
        g_scaleHealthy = false;
      }
      if (failStreak >= SCALE_WEIGHT_FAIL_RECOVER) {
        recoverNau7802("weightTask timeout");
        failStreak = 0;
        hasLastRaw = false;
      }
    } else {
      failStreak = 0;
      g_scaleHealthy = true;
      g_weightLastOkMs = millis();

      if (hasLastRaw && raw == lastRaw) {
        sameStreak++;
        if (sameStreak >= SCALE_STUCK_SAME_COUNT) {
          bool connected = false;
          if (xSemaphoreTakeRecursive(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            connected = scale.isConnected();
            xSemaphoreGiveRecursive(i2cMutex);
          }
          // ACK 실패이거나, 장시간(약 1초+) raw가 완전 고정이면 ADC 정체로 보고 복구
          if (!connected || sameStreak >= (SCALE_STUCK_SAME_COUNT * 4)) {
            recoverNau7802(connected ? "weightTask stuck raw" : "weightTask disconnect");
            sameStreak = 0;
            hasLastRaw = false;
            vTaskDelay(delayTicks);
            continue;
          }
        }
      } else {
        sameStreak = 0;
      }
      lastRaw = raw;
      hasLastRaw = true;

      float g = rawToGrams(raw);
      g_currentWeight = g;

      int gInt = (int)roundf(g);
      if (gInt < 0) gInt = 0;

      // UART 대역폭을 넘겨서 보내면 TX 버퍼에 쌓여 화면이 뒤늦게 따라온다.
      // 값이 바뀔 때만, 최소 간격을 지켜서 한 번에 묶어 전송한다.
      const unsigned long minInterval =
          (g_nextionBaud >= NEXTION_BAUD_UPLOAD) ? HMI_WEIGHT_INTERVAL_FAST_MS
                                                 : HMI_WEIGHT_INTERVAL_SLOW_MS;
      unsigned long now = millis();
      unsigned long since = now - lastSendMs;
      bool changed = (!everSent) || (gInt != lastSentG);
      bool resyncDue = (since >= HMI_WEIGHT_RESYNC_MS);

      if ((changed && since >= minInterval) || resyncDue)
      {
        String v = String(gInt);
        String batch;
        batch.reserve(160);
        appendNextionCmd(batch, "weight100.n0.val=" + v);
        appendNextionCmd(batch, "weight60.n0.val=" + v);
        appendNextionCmd(batch, "weight30.n0.val=" + v);
        appendNextionCmd(batch, "loadcell.n0.val=" + v);
        if (g_currentPage == "process") {
          appendNextionCmd(batch, "process.n0.val=" + v);
        }
        sendToNextionBatch(batch);

        lastSentG = gInt;
        lastSendMs = now;
        everSent = true;
      }
    }

    vTaskDelay(delayTicks);
  }
}



void saveCalToEEPROM()
{
  cal.magic     = EEPROM_MAGIC;
  cal.offsetRaw = offsetRaw;
  cal.k         = k;
  cal.signDir   = signDir;

  EEPROM.put(ADDR_CAL_DATA, cal);
  EEPROM.commit();
}
bool loadCalFromEEPROM()
{
  EEPROM.get(ADDR_CAL_DATA, cal);

  if (cal.magic != EEPROM_MAGIC) {
    SLOG("📭 No calibration data");
    return false;
  }

  offsetRaw = cal.offsetRaw;
  k         = cal.k;
  signDir   = cal.signDir;

  SLOG("📥 Calibration loaded");
  return true;
}
void switchPage(const String &pageName) {
  g_currentPage = pageName;
  g_jobQueueDisplayDirty = true;

  if (xSemaphoreTakeRecursive(nextionMutex, portMAX_DELAY) == pdTRUE)
  {
    nextion.print("page " + pageName);
    nextion.write(0xFF);
    nextion.write(0xFF);
    nextion.write(0xFF);
    xSemaphoreGiveRecursive(nextionMutex);
  }
}
// complete 페이지의 "다음 작업" 라벨을 갱신 (길면 t2 + t5로 분할)
void updateCompleteNextLabel() {
  String txt = "없음";
  bool gotQueue = false;
  for (int attempt = 0; attempt < 5 && !gotQueue; attempt++) {
    if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      if (!jobQueue.empty()) {
        txt = buildSplitNextJobText(jobQueue.front());
      }
      xSemaphoreGiveRecursive(jobQueueMutex);
      gotQueue = true;
    } else {
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }
  if (!gotQueue) {
    SLOG("⚠ updateCompleteNextLabel: jobQueue 뮤텍스 실패");
    return;
  }

  // UART 전송은 뮤텍스 밖에서 (대기열 잠금을 짧게 유지)
  // t0/t4, t1/t3 과 동일: 앞 maxChars → t2, 나머지 → t5
  String line1, line2;
  if (txt == "없음" || txt.length() == 0) {
    line1 = txt;
    line2 = "";
  } else {
    splitUtf8HeadTail(txt, COMPLETE_T2_MAX_CHARS, line1, line2);
  }
  sendToNextion("complete.t2.txt=\"" + escapeNextionQuoted(line1) + "\"");
  sendToNextion("complete.t5.txt=\"" + escapeNextionQuoted(line2) + "\"");
  if (g_currentPage == "complete") {
    vTaskDelay(pdMS_TO_TICKS(20));
    sendToNextion("t2.txt=\"" + escapeNextionQuoted(line1) + "\"");
    sendToNextion("t5.txt=\"" + escapeNextionQuoted(line2) + "\"");
  }
}

// complete 화면 '다음 작업' 삭제 (큐 맨 앞 제거)
void deleteNextQueuedJob() {
  if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (!jobQueue.empty()) {
      Job removed = jobQueue.front();
      jobQueue.pop();
      WLOGF("🗑 다음 작업 삭제: %s %d mL\n",
                    removed.patient_name.c_str(), jobTotal_mL(removed));
    } else {
      SLOG("🗑 삭제 요청: 대기열 비어 있음");
    }
    xSemaphoreGiveRecursive(jobQueueMutex);
  } else {
    SLOG("⚠ 삭제 실패: 대기열 뮤텍스 획득 실패");
  }
  updateJobQueueDisplay();
  updateCompleteNextLabel();
}
long readRawBlocking()
{
  long raw = 0;
  if (!scaleReadRawReliable(raw, "readRawBlocking")) {
    SLOG("❌ readRawBlocking: 로드셀 복구 후에도 실패");
    return 0;
  }
  return raw;
}

bool scalePreflightOkOnce() {
  int ok = 0;
  int zeroLike = 0;
  long prev = 0;
  bool hasPrev = false;
  int sameCount = 0;
  float minG = 1e9f;
  float maxG = -1e9f;

  for (int i = 0; i < SCALE_PREFLIGHT_ATTEMPTS; i++) {
    long raw = 0;
    if (!scaleWaitAndReadRaw(raw, SCALE_READ_WAIT_MS)) {
      SLOG("❌ 프리플라이트: 로드셀 응답 타임아웃");
      continue;
    }

    float g = rawToGrams(raw);
    if (!isfinite(g) || g < -200.0f || g > 5000.0f) {
      WLOGF("❌ 프리플라이트: 비정상 g=%.2f\n", g);
      vTaskDelay(pdMS_TO_TICKS(SCALE_PREFLIGHT_SAMPLE_DELAY_MS));
      continue;
    }

    if (raw == 0 || raw == -1) {
      zeroLike++;
    }
    if (hasPrev) {
      if (raw == prev) sameCount++;
    } else {
      hasPrev = true;
    }
    prev = raw;

    if (g < minG) minG = g;
    if (g > maxG) maxG = g;
    ok++;
    vTaskDelay(pdMS_TO_TICKS(SCALE_PREFLIGHT_SAMPLE_DELAY_MS));
  }

  if (ok < SCALE_PREFLIGHT_MIN_OK) {
    SLOG("❌ 프리플라이트 실패: 유효 샘플 부족");
    return false;
  }
  if (zeroLike >= ok) {
    SLOG("❌ 프리플라이트 실패: 값이 0/고정 패턴");
    return false;
  }
  if (sameCount >= (ok - 1)) {
    SLOG("❌ 프리플라이트 실패: raw 값 고정");
    return false;
  }

  float span = maxG - minG;
  if (span < 0.01f) {
    SLOG("❌ 프리플라이트 실패: 샘플 변화 없음");
    return false;
  }
  if (span > 300.0f) {
    WLOGF("❌ 프리플라이트 실패: 샘플 분산 과다(%.2fg)\n", span);
    return false;
  }

  WLOGF("✅ 프리플라이트 통과: ok=%d span=%.2fg\n", ok, span);
  g_scaleHealthy = true;
  g_weightLastOkMs = millis();
  return true;
}

bool scalePreflightOk() {
  if (scalePreflightOkOnce()) return true;

  SLOG("🔧 프리플라이트 실패 → NAU7802 복구 후 재시도");
  if (!recoverNau7802("preflight")) return false;
  vTaskDelay(pdMS_TO_TICKS(100));
  return scalePreflightOkOnce();
}

int getMaxAllowedTotalVolume() {
  if (g_splitDispenseEnabled) {
  // 나눠담기: 병별 최대량 합산이 아니라 100cc 병 반복 분주 (세그먼트 수 상한)
    return MAX_DISPENSE_SEGMENTS * maxBottle100;
  }
  return maxBottle100;
}

bool isInSplitExceptionRange(int total_mL) {
  if (g_splitExceptionStart <= 0 || g_splitExceptionEnd <= 0) return false;
  int lo = g_splitExceptionStart;
  int hi = g_splitExceptionEnd;
  if (lo > hi) {
    int tmp = lo; lo = hi; hi = tmp;
  }
  return total_mL >= lo && total_mL <= hi;
}

// 나눠담기 제외는 "최초 분주 총량" 기준 (이어하기 잔량에는 적용하지 않음)
bool isRejectedBySplitException(int originalTotal_mL) {
  return g_splitDispenseEnabled &&
         isInSplitExceptionRange(originalTotal_mL) &&
         originalTotal_mL > maxBottle100;
}

int getMaxAllowedTotalVolume(int total_mL) {
  // 나눠담기 ON이어도 제외 구간이면 단병(100cc) 한도로 제한
  if (g_splitDispenseEnabled && !isInSplitExceptionRange(total_mL)) {
    return MAX_DISPENSE_SEGMENTS * maxBottle100;
  }
  return maxBottle100;
}

bool isTotalVolumeWithinMax(int total_mL) {
  if (total_mL <= 0) return false;
  if (isRejectedBySplitException(total_mL)) return false;
  return total_mL <= getMaxAllowedTotalVolume(total_mL);
}

bool isJobVolumeAllowed(const Job &job, bool *rejectedByException) {
  if (rejectedByException) *rejectedByException = false;

  const int pour_mL = jobTotal_mL(job);
  if (pour_mL <= 0) return false;

  // 이어하기(잔량): 제외구간은 최초 총량으로 이미 판정됨 → 잔량에 재적용하지 않음
  if (job.split_remaining_mL > 0) {
    const int maxAllow = g_splitDispenseEnabled
                             ? (MAX_DISPENSE_SEGMENTS * maxBottle100)
                             : maxBottle100;
    return pour_mL <= maxAllow;
  }

  const int original_mL = max(0, job.volume + job.margin);
  if (isRejectedBySplitException(original_mL)) {
    if (rejectedByException) *rejectedByException = true;
    return false;
  }
  return original_mL <= getMaxAllowedTotalVolume(original_mL);
}

bool isMarginPercentMode() {
  return g_marginModePercent != 0;
}

// marginSetting: mL 모드면 고정 덤(mL), % 모드면 분주량 대비 백분율
int computeMarginMlForVolume(int volume_mL, int marginSetting) {
  if (volume_mL < 0) volume_mL = 0;
  if (marginSetting <= 0) return 0;
  if (isMarginPercentMode()) {
    return (volume_mL * marginSetting + 50) / 100;  // 반올림
  }
  return marginSetting;
}

int computeMarginMlForVolume(int volume_mL) {
  return computeMarginMlForVolume(volume_mL, marginFlag);
}

int jobTotal_mL(const Job &job) {
  if (job.split_remaining_mL > 0) return job.split_remaining_mL;
  return max(0, job.volume + job.margin);
}

int jobNextPourVolume_mL(const Job &job) {
  if (job.resume_steps != 0 && job.resume_first_vol_mL > 0) {
    return job.resume_first_vol_mL;
  }
  DispenseSegment segs[4];
  const int rem = job.split_remaining_mL > 0 ? job.split_remaining_mL : jobTotal_mL(job);
  const int basis = (job.split_series_total_mL > 0) ? job.split_series_total_mL : rem;
  const int cnt = buildDispensePlan(rem, segs, 4, basis);
  return (cnt > 0) ? segs[0].volume_mL : rem;
}

String buildSplitPartialDoneText(const Job &job, int justDone_mL) {
  const int total = (job.split_series_total_mL > 0)
                        ? job.split_series_total_mL
                        : (job.split_series_done_mL + justDone_mL);
  const int doneNow = job.split_series_done_mL + justDone_mL;
  String txt = job.patient_name + " " + String(total) + "mL중 " +
               String(doneNow) + "mL 완료";
  if (job.isUrgent) txt += " [긴급]";
  return txt;
}

String buildSplitNextJobText(const Job &job) {
  if (job.split_series_total_mL > 0) {
    const int nextPour = jobNextPourVolume_mL(job);
    String txt = job.patient_name + " " + String(job.split_series_total_mL) +
                   "mL중 " + String(nextPour) + "mL 조제";
    if (job.isUrgent) txt += " [긴급]";
    return txt;
  }
  String txt = job.patient_name + " " + String(jobTotal_mL(job)) + "mL";
  if (job.isUrgent) txt += " [긴급]";
  return txt;
}

bool needsNew100ccBottleBeforeNext(const DispenseSegment *segments, int nextSegmentIndex) {
  if (!segments || nextSegmentIndex <= 0) return false;
  return segments[nextSegmentIndex - 1].steps == g_steps100 &&
         segments[nextSegmentIndex].steps == g_steps100;
}

void enqueueSplitContinuationJob(const Job &source, int remaining_mL, int lastPour_mL) {
  if (remaining_mL <= 0 || lastPour_mL <= 0) return;
  if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
    SLOG("⚠ 나눠담기 이어하기 큐 추가 실패(뮤텍스)");
    return;
  }
  if (!jobQueue.empty()) jobQueue.pop();
  Job cont;
  cont.volume = 0;
  cont.margin = 0;
  cont.patient_name = source.patient_name;
  cont.isUrgent = source.isUrgent;
  cont.split_remaining_mL = remaining_mL;
  cont.split_series_total_mL = (source.split_series_total_mL > 0)
                                   ? source.split_series_total_mL
                                   : (source.split_series_done_mL + lastPour_mL + remaining_mL);
  cont.split_series_done_mL = source.split_series_done_mL + lastPour_mL;
  cont.split_series_vols = source.split_series_vols;
  if (cont.split_series_vols.length() > 0) cont.split_series_vols += "+";
  cont.split_series_vols += String(lastPour_mL);
  cont.resume_steps = 0;
  cont.resume_g_per_ml = 0.f;
  cont.resume_first_vol_mL = 0;
  std::queue<Job> temp;
  temp.push(cont);
  while (!jobQueue.empty()) {
    temp.push(jobQueue.front());
    jobQueue.pop();
  }
  jobQueue = temp;
  xSemaphoreGiveRecursive(jobQueueMutex);
  WLOGF("📋 100cc 병 교체 후 이어하기: %s %d/%d mL 완료, 남은 %d mL\n",
                source.patient_name.c_str(),
                cont.split_series_done_mL,
                cont.split_series_total_mL,
                remaining_mL);
  updateJobQueueDisplay();
  updateCompleteNextLabel();
}

bool pauseSplitContinuationAfterPartial(const Job &source,
                                        const DispenseSegment *segments,
                                        int segmentCount,
                                        int segmentIndex,
                                        const char *reason) {
  if (!segments || segmentIndex <= 0 || segmentIndex > segmentCount) return false;

  int rem_mL = 0;
  for (int i = segmentIndex; i < segmentCount; i++) {
    rem_mL += segments[i].volume_mL;
  }
  if (rem_mL <= 0) return false;

  g_splitPartialDone_mL = segments[segmentIndex - 1].volume_mL;
  enqueueSplitContinuationJob(source, rem_mL, g_splitPartialDone_mL);
  g_splitPartialPause = true;
  g_splitPartialSyrupRefill = false;
  WLOGF("⏸ %s: %d mL 완료, 남은 %d mL (pR 후 계속)\n",
                reason, g_splitPartialDone_mL, rem_mL);
  return true;
}

// 세그먼트 중도 중단(시럽 고갈 등): 이미 분주된 양을 제외한 잔량만 같은 병 위치에서 이어분주
bool enqueuePartialDispenseResume(const Job &source,
                                  const DispenseSegment *segments,
                                  int segmentCount,
                                  int segmentIndex,
                                  int dispensed_mL_in_segment,
                                  const char *reason) {
  if (!segments || segmentIndex < 0 || segmentIndex >= segmentCount) return false;

  const int segVol = segments[segmentIndex].volume_mL;
  if (dispensed_mL_in_segment < 0) dispensed_mL_in_segment = 0;
  if (dispensed_mL_in_segment > segVol) dispensed_mL_in_segment = segVol;

  const int remaining_in_seg = segVol - dispensed_mL_in_segment;
  int rem_mL = remaining_in_seg;
  for (int i = segmentIndex + 1; i < segmentCount; i++) {
    rem_mL += segments[i].volume_mL;
  }
  if (rem_mL <= 0) return false;

  if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
    SLOG("⚠ 부분분주 이어하기 큐 추가 실패(뮤텍스)");
    return false;
  }
  if (!jobQueue.empty()) jobQueue.pop();

  Job cont;
  cont.volume = 0;
  cont.margin = 0;
  cont.patient_name = source.patient_name;
  cont.isUrgent = source.isUrgent;
  cont.split_remaining_mL = rem_mL;
  cont.split_series_total_mL = (source.split_series_total_mL > 0)
                                   ? source.split_series_total_mL
                                   : (source.split_series_done_mL + dispensed_mL_in_segment + rem_mL);
  cont.split_series_done_mL = source.split_series_done_mL + dispensed_mL_in_segment;
  cont.split_series_vols = source.split_series_vols;
  if (remaining_in_seg > 0) {
    cont.resume_steps = segments[segmentIndex].steps;
    cont.resume_g_per_ml = segments[segmentIndex].g_per_ml;
    cont.resume_first_vol_mL = remaining_in_seg;
  } else {
    cont.resume_steps = 0;
    cont.resume_g_per_ml = 0.f;
    cont.resume_first_vol_mL = 0;
  }

  std::queue<Job> temp;
  temp.push(cont);
  while (!jobQueue.empty()) {
    temp.push(jobQueue.front());
    jobQueue.pop();
  }
  jobQueue = temp;
  xSemaphoreGiveRecursive(jobQueueMutex);

  g_splitPartialDone_mL = dispensed_mL_in_segment;
  g_splitPartialPause = true;
  g_splitPartialSyrupRefill = true;

  WLOGF("⏸ %s: 이번 %d/%d mL 분주, 누적 %d/%d mL, 남은 %d mL (같은 병 이어분주)\n",
                reason ? reason : "부분분주",
                dispensed_mL_in_segment, segVol,
                cont.split_series_done_mL, cont.split_series_total_mL,
                rem_mL);
  updateJobQueueDisplay();
  updateCompleteNextLabel();
  return true;
}

String buildSplitPartialInstallHint(int remaining_mL) {
  if (remaining_mL <= 0) return "시럽병을 설치하세요";
  DispenseSegment segs[4];
  // 잔량 힌트용: 제외구간은 최초 총량 기준이므로 잔량에는 적용하지 않음(basis=0 강제 비제외)
  const int n = buildDispensePlan(remaining_mL, segs, 4, /*exceptionBasis*/ 0);
  if (n > 0 && segs[0].steps == g_steps100) {
    return "새 100cc 시럽병 설치 후 확인";
  }
  return "시럽병을 설치하세요";
}

// 용량(g/ml) 통일 시 30ml 설정을 60/100에도 적용
static float effectiveGPerMl30()  { return g_per_ml_30; }
static float effectiveGPerMl60()  { return g_volumeCalSync ? g_per_ml_30 : g_per_ml_60; }
static float effectiveGPerMl100() { return g_volumeCalSync ? g_per_ml_30 : g_per_ml_100; }

// 단일 병 또는 나눠담기 세그먼트 목록 생성
// 나눠담기: 100cc 병에 최대량(반복) → 나머지가 60cc 초과면 다시 100cc, 이하이면 60/30cc
// exceptionBasis_mL: 제외구간 판단용 최초 총량. <=0 이면 제외 미적용(이어하기 잔량용)
int buildDispensePlan(int total_mL, DispenseSegment *segments, int maxSeg) {
  return buildDispensePlan(total_mL, segments, maxSeg, total_mL);
}

int buildDispensePlan(int total_mL, DispenseSegment *segments, int maxSeg, int exceptionBasis_mL) {
  if (!segments || maxSeg < 1 || total_mL <= 0) return 0;

  // 제외구간은 최초 분주 총량(exceptionBasis)으로만 판단
  const bool inException =
      (exceptionBasis_mL > 0) && isInSplitExceptionRange(exceptionBasis_mL);
  const bool needSplit =
      g_splitDispenseEnabled &&
      (total_mL > maxBottle100) &&
      !inException;

  if (!needSplit) {
    if (total_mL <= maxBottle30) {
      segments[0] = {g_steps30, total_mL, effectiveGPerMl30()};
    } else if (total_mL <= maxBottle60) {
      segments[0] = {g_steps60, total_mL, effectiveGPerMl60()};
    } else {
      segments[0] = {g_steps100, total_mL, effectiveGPerMl100()};
    }
    return 1;
  }

  int remaining = total_mL;
  int count = 0;

  while (remaining > maxBottle100 && count < maxSeg) {
    segments[count++] = {g_steps100, maxBottle100, effectiveGPerMl100()};
    remaining -= maxBottle100;
  }

  if (remaining > 0 && count < maxSeg) {
    if (remaining > maxBottle60) {
      segments[count++] = {g_steps100, remaining, effectiveGPerMl100()};
    } else if (remaining > maxBottle30) {
      segments[count++] = {g_steps60, remaining, effectiveGPerMl60()};
    } else {
      segments[count++] = {g_steps30, remaining, effectiveGPerMl30()};
    }
    remaining = 0;
  }

  return (remaining == 0 && count > 0) ? count : 0;
}

String buildCompletePatientText(const Job &job, int total_mL,
                                const DispenseSegment *segments, int segmentCount) {
  String txt = job.patient_name + "  ";
  bool showSplitVols =
      (job.split_series_vols.length() > 0) || (segmentCount > 1 && segments);
  if (showSplitVols) {
    String volPart = job.split_series_vols;
    if (segments) {
      for (int i = 0; i < segmentCount; i++) {
        if (volPart.length() > 0) volPart += "+";
        volPart += String(segments[i].volume_mL);
      }
    }
    txt += volPart + "mL";
  } else {
    txt += String(total_mL) + "mL";
  }
  if (job.isUrgent) txt += " [긴급]";
  return txt;
}

float readAveragedWeight(int samples) {
  if (samples < 1) samples = 1;
  float sum = 0.f;
  for (int i = 0; i < samples; i++) {
    if (i > 0) vTaskDelay(pdMS_TO_TICKS(STABLE_SAMPLE_INTERVAL_MS));
    sum += g_currentWeight;
  }
  return sum / (float)samples;
}

// 연속 두 평균값이 FINAL_STABLE_MAX_DIFF_G 이내로 일치할 때까지(최대 FINAL_STABLE_MAX_READS회) 측정
float waitStableWeight() {
  taskWdtKick();
  vTaskDelay(pdMS_TO_TICKS(FINAL_STABLE_CHECK_MS));
  taskWdtKick();
  float prev = readAveragedWeight(FINAL_STABLE_AVG_SAMPLES);
  for (int i = 1; i < FINAL_STABLE_MAX_READS; i++) {
    taskWdtKick();
    if (g_emergencyStopRequested) break;
    float cur = readAveragedWeight(FINAL_STABLE_AVG_SAMPLES);
    if (fabsf(cur - prev) <= FINAL_STABLE_MAX_DIFF_G) {
      return (prev + cur) * 0.5f;
    }
    prev = cur;
  }
  WLOGF("⚠ 무게 안정 판정 미달(최대 %d회) → 마지막 평균 %.2fg 사용\n",
        FINAL_STABLE_MAX_READS, (double)prev);
  return prev;
}

// 분주 중 로드셀이 오래 unhealthy면 true (오래된 무게로 펌프 유지 방지)
static bool dispenseScaleUnhealthyTooLong() {
  if (g_scaleHealthy) return false;
  unsigned long lastOk = g_weightLastOkMs;
  if (lastOk == 0) return true;
  return (millis() - lastOk) >= SCALE_DISPENSE_UNHEALTHY_ABORT_MS;
}

static unsigned long dispenseSafetyDeadlineMs(int volume_mL, unsigned long startMs) {
  unsigned long span = DISPENSE_SAFETY_BASE_MS +
                       (unsigned long)volume_mL * DISPENSE_SAFETY_PER_ML_MS;
  if (span > DISPENSE_SAFETY_MAX_MS) span = DISPENSE_SAFETY_MAX_MS;
  return startMs + span;
}

// 로드셀 기반 분주 (한 병·한 세그먼트). 성공 시 true. dispensed_g_out에 실제 분주 무게(g) 기록
// stagnationAbort: 무게 정체(시럽 고갈 등). 센서 통신 실패/타임아웃은 false + return false.
bool runLoadcellDispenseSegment(int volume_mL, float g_per_ml,
                                bool &stagnationAbort, float *dispensed_g_out) {
  stagnationAbort = false;
  if (dispensed_g_out) *dispensed_g_out = 0.f;
  if (volume_mL <= 0 || g_per_ml <= 0.f) return false;

  float targetGram = volume_mL * g_per_ml;
  float fineStartGram = fmaxf(targetGram * FINE_ZONE_START_RATIO,
                              targetGram - FINE_ZONE_BEFORE_ML * g_per_ml);
  if (fineStartGram < 0.f) fineStartGram = 0.f;
  const float overshootAbortGram =
      targetGram + OVERSHOOT_HARD_ABORT_ML * g_per_ml;

  const bool forceSlowestRecipe =
      (volume_mL > 0 && volume_mL <= SMALL_DISPENSE_FORCE_SLOW_ML);
  if (forceSlowestRecipe) {
    WLOGF(
        "🐢 세그먼트 %d mL ≤ %d mL → 분주속도 최저(%.0f%%)\n",
        volume_mL,
        SMALL_DISPENSE_FORCE_SLOW_ML,
        (double)(g_pumpDutyQ5 * 100.0f));
  }
  WLOGF(
      "🎯 세그먼트 %d mL: 목표 %.2fg, 미세구간 %.2fg\n",
      volume_mL,
      (double)targetGram,
      (double)fineStartGram);

  if (!scalePreflightOk()) {
    SLOG("🚫 분주 중단: 로드셀 프리플라이트 실패");
    if (dispensed_g_out) *dispensed_g_out = fmaxf(0.f, g_currentWeight);
    return false;
  }

  const float pumpDutyStart =
      forceSlowestRecipe ? g_pumpDutyQ5 : g_pumpDuty;
  SLOG("🟢 펌프 ON (연속 분주)");
  pumpForwardAtDuty(pumpDutyStart);

  unsigned long startTime = millis();
  unsigned long pumpStartMs = millis();
  const unsigned long safetyDeadline =
      dispenseSafetyDeadlineMs(volume_mL, startTime);
  bool stagnationCheckInit = false;
  float stagnationMinG = 0.f;
  float stagnationMaxG = 0.f;
  unsigned long stagnationLastChangeMs = millis();
  bool stagnationRecoverTried = false;
  bool scaleFaultAbort = false;   // I2C/헬스 실패 → 실패 반환 (시럽잔량 이어분주 금지)
  bool safetyTimeoutAbort = false;

  while (1) {
    taskWdtKick();
    if (g_emergencyStopRequested) {
      SLOG("🚨 비상정지: 로드셀 분주 루프 중단");
      break;
    }

    // 무게 갱신 실패·불건전 지속 → 즉시 펌프 차단 (넘침 1순위 방지)
    if (dispenseScaleUnhealthyTooLong()) {
      pumpOff();
      WLOGF("🛑 분주 중단: 로드셀 unhealthy ≥ %lu ms (마지막정상 %lu)\n",
            (unsigned long)SCALE_DISPENSE_UNHEALTHY_ABORT_MS,
            (unsigned long)g_weightLastOkMs);
      scaleFaultAbort = true;
      break;
    }

    float g = g_currentWeight;

    // 목표+여유 초과 시 하드컷 (읽기 지연·오버슛)
    if (g >= overshootAbortGram) {
      WLOGF("🛑 목표 초과 하드컷: %.2fg ≥ %.2fg (목표+%.1f mL)\n",
            (double)g, (double)overshootAbortGram,
            (double)OVERSHOOT_HARD_ABORT_ML);
      break;
    }

    if (millis() - pumpStartMs >= SCALE_STAGNATION_GRACE_MS && g < fineStartGram) {
      if (!stagnationCheckInit) {
        stagnationCheckInit = true;
        stagnationMinG = stagnationMaxG = g;
        stagnationLastChangeMs = millis();
      }
      stagnationMinG = fminf(stagnationMinG, g);
      stagnationMaxG = fmaxf(stagnationMaxG, g);
      if ((stagnationMaxG - stagnationMinG) >= SCALE_STAGNATION_MIN_CHANGE_G) {
        stagnationMinG = stagnationMaxG = g;
        stagnationLastChangeMs = millis();
      } else if (millis() - stagnationLastChangeMs >= SCALE_STAGNATION_MS) {
        if (!stagnationRecoverTried) {
          stagnationRecoverTried = true;
          SLOG("⚠ 분주 중 무게 정체 → 로드셀 1회 복구 시도");
          pumpOff();
          if (recoverNau7802("dispense stagnation")) {
            SLOG("🟢 펌프 ON (정체 복구 후 재개)");
            pumpForwardAtDuty(pumpDutyStart);
            stagnationCheckInit = false;
            stagnationLastChangeMs = millis();
            continue;
          }
          // 복구 실패 시 펌프를 다시 켜지 않음 (이전: 재기동 후 break → 넘침 위험)
          pumpOff();
          SLOG("🛑 정체 복구 실패 → 펌프 유지 OFF, 분주 중단");
          scaleFaultAbort = true;
          break;
        }
        WLOGF("⚠ 분주 중 %u ms 동안 %.0fg 미만 변화—펌프 정지\n",
                      (unsigned)SCALE_STAGNATION_MS,
                      (double)SCALE_STAGNATION_MIN_CHANGE_G);
        stagnationAbort = true;
        break;
      }
    }

    if (g >= fineStartGram) {
      SLOG("⏸ 미세구간 진입: 1차 정지 후 짧은 펄스 분주");
      break;
    }
    if (g >= targetGram) break;
    if (millis() >= safetyDeadline) {
      WLOGF("⚠ 분주 안전 타임아웃 (%d mL, %lu ms)\n",
            volume_mL,
            (unsigned long)(safetyDeadline - startTime));
      safetyTimeoutAbort = true;
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  pumpOff();
  SLOG("🔴 펌프 OFF (연속 구간 종료)");
  vTaskDelay(pdMS_TO_TICKS(300));

  if (scaleFaultAbort || safetyTimeoutAbort) {
    float w = fmaxf(0.f, g_currentWeight);
    if (dispensed_g_out) *dispensed_g_out = w;
    WLOGF("📊 분주 실패 종료: 목표 %.2fg / 측정 %.2fg, fault=%d timeout=%d\n",
          (double)targetGram, (double)w,
          (int)scaleFaultAbort, (int)safetyTimeoutAbort);
    return false;
  }

  float finalWeight = 0.f;
  bool finalMeasured = false;
  if (!stagnationAbort) {
    // 부족(-) 오차는 허용하지 않음: 목표 무게 이상이 될 때까지 펄스
    const float nearTargetGram = targetGram - NEAR_TARGET_BAND_ML * g_per_ml;
    for (int round = 0; round < FINAL_STABLE_ROUNDS; round++) {
      if (g_emergencyStopRequested) break;
      int pulseCount = 0;
      while (pulseCount < FINE_APPROACH_MAX_PULSES) {
        taskWdtKick();
        if (dispenseScaleUnhealthyTooLong()) {
          pumpOff();
          SLOG("🛑 미세분주 중단: 로드셀 unhealthy");
          scaleFaultAbort = true;
          break;
        }
        float g = g_currentWeight;
        if (g >= overshootAbortGram) {
          WLOGF("🛑 미세분주 목표 초과 하드컷: %.2fg\n", (double)g);
          break;
        }
        const bool nearTarget = (g >= nearTargetGram);
        if (nearTarget) g = readAveragedWeight(NEAR_TARGET_AVG_SAMPLES);
        if (g >= targetGram) break;
        if (g_emergencyStopRequested) break;
        if (millis() >= safetyDeadline) {
          SLOG("⚠ 미세 분주 안전 타임아웃");
          safetyTimeoutAbort = true;
          break;
        }
        pumpForwardAtDuty(g_pumpDutyQ5);
        vTaskDelay(pdMS_TO_TICKS(FINE_APPROACH_PULSE_MS));
        pumpOff();
        vTaskDelay(pdMS_TO_TICKS(nearTarget ? NEAR_TARGET_SETTLE_MS
                                            : FINE_APPROACH_SETTLE_MS));
        pulseCount++;
      }
      if (scaleFaultAbort || safetyTimeoutAbort) break;

      finalWeight = waitStableWeight();
      finalMeasured = true;
      if (finalWeight >= targetGram) break;
      if (millis() >= safetyDeadline) {
        safetyTimeoutAbort = true;
        break;
      }
      if (round + 1 < FINAL_STABLE_ROUNDS) {
        WLOGF("🔁 최종 확인 %d/%d: %.2fg < 목표 %.2fg → 보충 펄스\n",
              round + 1, FINAL_STABLE_ROUNDS,
              (double)finalWeight, (double)targetGram);
      }
    }
  }

  if (scaleFaultAbort || safetyTimeoutAbort) {
    pumpOff();
    if (!finalMeasured) {
      vTaskDelay(pdMS_TO_TICKS(200));
      finalWeight = fmaxf(0.f, g_currentWeight);
    }
    if (dispensed_g_out) *dispensed_g_out = fmaxf(0.f, finalWeight);
    WLOGF("📊 분주 실패(미세): 목표 %.2fg / 측정 %.2fg, fault=%d timeout=%d\n",
          (double)targetGram, (double)finalWeight,
          (int)scaleFaultAbort, (int)safetyTimeoutAbort);
    return false;
  }

  if (!finalMeasured) {
    vTaskDelay(pdMS_TO_TICKS(300));
    finalWeight = readAveragedWeight(FINAL_STABLE_AVG_SAMPLES);
  }
  WLOGF("📊 분주 결과: 목표 %.2fg / 측정 %.2fg (%.1f mL), %lu ms\n",
        (double)targetGram, (double)finalWeight,
        (double)(finalWeight / g_per_ml),
        (unsigned long)(millis() - pumpStartMs));
  if (dispensed_g_out) *dispensed_g_out = fmaxf(0.f, finalWeight);
  return !stagnationAbort;
}

float rawToGrams(long raw)
{
  return (float)(raw - offsetRaw) * k * (float)signDir;
}

// 마지막 분주 때의 TARE 기준으로 환산한 현재 무게 (그 사이 TARE가 다시 되어도 일관)
float weightInLastFillFrame() {
  return g_currentWeight +
         (float)(offsetRaw - g_lastFillTareRaw) * k * (float)signDir;
}

void recordLastFill(float dispensed_g) {
  g_lastFillGram = dispensed_g;
  g_lastFillTareRaw = offsetRaw;
}

void pollBottleSwapRemoval() {
  // p0auto: 회수 감시만 (LEMON_ERROR) — 회수 시 pending 해제, 다음작업은 pR
  // p1auto: 회수 → 안정화 → TARE → 새병(+2g) → 안내 후 자동 진행
  // phase: 0=회수대기 → 1=TARE 전 안정화 → 2=TARE 후 안정화
  //        → 3=새병 대기 → 4=안내 후 자동 진행
  static int dropCount = 0;
  static int installCount = 0;
  static uint8_t phase = 0;
  static unsigned long phaseStartMs = 0;

  // p0auto로 전환 시 자동진행 phase 중이면 이미 회수된 상태로 정리
  if (!g_bottleAutoAdvance && phase > 0) {
    dropCount = 0;
    installCount = 0;
    phase = 0;
    g_bottleSwapPending = false;
    if (g_bottleSwapBlocked) {
      g_bottleSwapBlocked = false;
      if (g_currentPage == "complete") {
        sendCompleteT0Text("시럽병 교체 확인");
        sendCompleteT1Text("확인을 누르면 분주를 시작합니다");
      }
    }
    return;
  }

  if (!g_bottleSwapPending) {
    dropCount = 0;
    installCount = 0;
    phase = 0;
    return;
  }
  if (!g_scaleHealthy && phase < 4) return;

  // ── 회수 감지 (p0/p1 공통) ──
  if (phase == 0) {
    const float dropG = fmaxf(BOTTLE_SWAP_MIN_DROP_G,
                              g_lastFillGram * BOTTLE_SWAP_DROP_RATIO);
    const float w = weightInLastFillFrame();
    if (w > g_lastFillGram - dropG) {
      dropCount = 0;
      return;
    }
    if (++dropCount < BOTTLE_SWAP_CONFIRM_COUNT) return;

    dropCount = 0;

    // p0auto: 회수 확인 + HMI 안내 후 pending 해제 (다음 진행은 pR)
    if (!g_bottleAutoAdvance) {
      g_bottleSwapPending = false;
      WLOGF("✅ 완료 시럽병 회수 확인 (%.1fg → %.1fg)\n",
            (double)g_lastFillGram, (double)w);
      if (g_currentPage == "complete") {
        sendCompleteT0Text("시럽병 회수 확인");
        if (g_bottleSwapBlocked) {
          sendCompleteT1Text("확인을 누르면 분주를 시작합니다");
        } else {
          sendCompleteT1Text("확인을 누르면 다음으로 진행합니다");
        }
      }
      g_bottleSwapBlocked = false;
      return;
    }

    // p1auto: 안정화 → TARE → 새병 자동진행
    unsigned long removeSettleMs = BOTTLE_SWAP_REMOVE_SETTLE_MS;
    if (g_lastFillGram >= 40.f) {
      removeSettleMs = 500;
    }
    WLOGF("✅ 완료 시럽병 회수 확인 (%.1fg → %.1fg) → %lu ms 안정화 후 TARE\n",
          (double)g_lastFillGram, (double)w, removeSettleMs);
    if (g_currentPage == "complete") {
      sendCompleteT0Text("병 회수 확인");
      sendCompleteT1Text("안정화 중...");
    }
    phaseStartMs = millis();
    phase = 1;
    return;
  }

  if (phase == 1) {
    unsigned long removeSettleMs = BOTTLE_SWAP_REMOVE_SETTLE_MS;
    if (g_lastFillGram >= 40.f) {
      removeSettleMs = 500;
    }
    if ((millis() - phaseStartMs) < removeSettleMs) return;

    if (g_currentPage == "complete") {
      sendCompleteT0Text("병 회수 확인");
      sendCompleteT1Text("영점 조정 중...");
    }
    doTare();
    phaseStartMs = millis();
    phase = 2;
    if (g_currentPage == "complete") {
      sendCompleteT0Text("영점 완료");
      sendCompleteT1Text("빈 시럽병을 올려주세요");
    }
    return;
  }

  if (phase == 2) {
    if ((millis() - phaseStartMs) < BOTTLE_SWAP_SETTLE_MS) return;
    phase = 3;
    installCount = 0;
    SLOG("👁 새 시럽병 설치 감시 시작 (≥2g)");
    if (g_currentPage == "complete") {
      sendCompleteT0Text("빈 시럽병을 올려주세요");
      sendCompleteT1Text("감지되면 자동으로 진행됩니다");
    }
    return;
  }

  if (phase == 3) {
    // TARE 기준 현재 무게가 2g 이상이면 새병
    const float w = g_currentWeight;
    if (!isfinite(w) || w < BOTTLE_SWAP_INSTALL_MIN_G) {
      installCount = 0;
      return;
    }
    if (++installCount < BOTTLE_SWAP_INSTALL_COUNT) return;

    installCount = 0;
    phaseStartMs = millis();
    phase = 4;
    WLOGF("✅ 새 시럽병 설치 확인 (%.1fg) → %d ms 후 자동 진행\n",
          (double)w, (int)BOTTLE_SWAP_ADVANCE_DELAY_MS);

    bool queueEmpty = true;
    if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      queueEmpty = jobQueue.empty();
      xSemaphoreGiveRecursive(jobQueueMutex);
    }
    if (g_currentPage == "complete") {
      sendCompleteT0Text("빈 시럽병 확인");
      if (queueEmpty) {
        sendCompleteT1Text("잠시 후 키패드로 이동합니다");
      } else {
        sendCompleteT1Text("잠시 후 다음 분주를 시작합니다");
      }
      updateCompleteNextLabel();
    }
    return;
  }

  // phase == 4: 안내 문구 표시 후 2초 대기 → 진행
  if ((millis() - phaseStartMs) < BOTTLE_SWAP_ADVANCE_DELAY_MS) return;

  phase = 0;
  g_bottleSwapPending = false;
  g_bottleSwapBlocked = false;
  SLOG("➡ 새병 확인 대기 완료 → 자동 진행");
  confirmCompleteAndAdvance("bottle-install");
}

void doTare()
{
  SLOG("🔄 TARE 시작...");

  long sum = 0;
  int count = 0;

  for (int i = 0; i < 8; i++)
  {
    long raw = 0;
    if (scaleWaitAndReadRaw(raw, SCALE_READ_WAIT_MS)) {
      sum += raw;
      count++;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }

  if (count < 3) {
    SLOG("⚠ TARE 샘플 부족 → 로드셀 복구 후 재시도");
    if (recoverNau7802("tare")) {
      sum = 0;
      count = 0;
      for (int i = 0; i < 8; i++) {
        long raw = 0;
        if (scaleWaitAndReadRaw(raw, SCALE_READ_WAIT_MS)) {
          sum += raw;
          count++;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    }
  }

  if (count > 0)
  {
    offsetRaw = sum / count;
    SLOG("✅ TARE 완료: " + String(offsetRaw));
  }
  else
  {
    SLOG("⚠ TARE 실패 (데이터 없음)");
  }
}

void calibrate100g()
{
  SLOG("⚖ 100g Calibration 시작");
  delay(1000);

  long raw100 = 0;
  if (!scaleReadRawReliable(raw100, "calibrate100g")) {
    SLOG("❌ Calibration 실패: 로드셀 읽기 불가");
    return;
  }

  long diff = raw100 - offsetRaw;

  if (abs(diff) < 100) {
    SLOG("❌ 변화량이 너무 작음.");
    return;
  }

  k = 100.0f / (float)diff;

  saveCalToEEPROM();

  SLOG("✅ Calibration 완료");
}



// ── 현재 작업을 큐 맨 앞에 되돌리기 ─────────────────────────────────────────
void requeueFront(const Job& job) {
  if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    std::queue<Job> temp;
    temp.push(job);                   // 먼저 현재 작업
    while (!jobQueue.empty()) {
      temp.push(jobQueue.front());    // 기존 큐 뒤에 이어붙임
      jobQueue.pop();
    }
    jobQueue = temp;
    xSemaphoreGiveRecursive(jobQueueMutex);
  }
  updateJobQueueDisplay();
  updateCompleteNextLabel();
}

// ── 작업 대기열 Nextion 표시 갱신 ────────────────────────────────────────────
void updateJobQueueDisplay() {
  String lines[7];
  for (int i = 0; i < 7; i++) lines[i] = "";

  bool gotQueue = false;
  for (int attempt = 0; attempt < 5 && !gotQueue; attempt++) {
    if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      std::queue<Job> tmp = jobQueue;
      for (int i = 0; i < 7; i++) {
        if (tmp.empty()) break;
        Job j = tmp.front();
        tmp.pop();
        String label = (i == 0 ? "1st" :
                        i == 1 ? "2nd" :
                        i == 2 ? "3rd" :
                        String(i + 1) + "th");
        String urgentMark = j.isUrgent ? " [긴급]" : "";
        int dispVol = jobTotal_mL(j);
        lines[i] = label + " " + j.patient_name + " " + String(dispVol) + "mL" + urgentMark;
      }
      xSemaphoreGiveRecursive(jobQueueMutex);
      gotQueue = true;
    } else {
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }
  if (!gotQueue) return;

  // 내용이 그대로면 보내지 않는다 (0.5초마다 같은 텍스트를 재전송하면 UART가 밀린다)
  static String lastLines[7];
  static bool lastValid = false;
  const bool forceAll = g_jobQueueDisplayDirty || !lastValid;
  g_jobQueueDisplayDirty = false;

  String batch;
  batch.reserve(256);
  for (int i = 0; i < 7; i++) {
    if (!forceAll && lines[i] == lastLines[i]) continue;
    appendNextionCmd(batch, "process.t" + String(i + 2) + ".txt=\"" + lines[i] + "\"");
    lastLines[i] = lines[i];
  }
  lastValid = true;
  sendToNextionBatch(batch);
}


bool isKeypadOriginJob(const Job &job) {
  if (job.patient_name == "수동조제") return true;
  if (job.patient_name.startsWith("예제 ")) return true;
  return false;
}

void sendPrescriptionCheckToHMI() {
  const int c0val = g_prescriptionConfirmCheck ? 1 : 0;
  // admin.c0 은 local → 해당 페이지에 있을 때만 확실히 반영
  if (g_currentPage == HMI_PAGE_ADMIN) {
    sendToNextion("c0.val=" + String(c0val));
  }
  sendToNextion(String(HMI_PAGE_ADMIN) + ".c0.val=" + String(c0val));
  WLOGF("📺 HMI 처방확인모드: admin.c0.val=%d\n", c0val);
}

void sendStandbyPositionToHMI() {
  const int c1val = g_standbyAtManualPos ? 1 : 0;
  if (g_currentPage == HMI_PAGE_ADMIN) {
    sendToNextion("c1.val=" + String(c1val));
  }
  sendToNextion(String(HMI_PAGE_ADMIN) + ".c1.val=" + String(c1val));
  WLOGF("📺 HMI 시럽병안쪽대기: admin.c1.val=%d\n", c1val);
}

void sendBottleAutoAdvanceToHMI() {
  const int c2val = g_bottleAutoAdvance ? 1 : 0;
  if (g_currentPage == HMI_PAGE_ADMIN) {
    sendToNextion("c2.val=" + String(c2val));
  }
  sendToNextion(String(HMI_PAGE_ADMIN) + ".c2.val=" + String(c2val));
  WLOGF("📺 HMI 빈병자동진행: admin.c2.val=%d\n", c2val);
}

// sync ON: 30ml g/ml 환산값 표시 / OFF: 병별 EEPROM 저장값
static int displayCal30Ml() { return g_cal_30ml; }
static int displayCal60Ml() {
  return g_volumeCalSync ? (int)(g_per_ml_30 * 60.0f + 0.5f) : g_cal_60ml;
}
static int displayCal100Ml() {
  return g_volumeCalSync ? (int)(g_per_ml_30 * 100.0f + 0.5f) : g_cal_100ml;
}

void sendWeightCalValuesToHMI() {
  sendToNextion("weight30.n1.val=" + String(displayCal30Ml()));
  sendToNextion("weight60.n1.val=" + String(displayCal60Ml()));
  sendToNextion("weight100.n1.val=" + String(displayCal100Ml()));
}

void sendVolumeCalSyncToHMI() {
  // sync 체크박스는 weight30.c1 만 사용
  const int c1val = g_volumeCalSync ? 1 : 0;
  sendToNextion("weight30.c1.val=" + String(c1val));
  // sync 토글 시 60/100 n1 도 환산값↔EEPROM값으로 즉시 갱신
  sendWeightCalValuesToHMI();
  WLOGF("📺 HMI 용량설정통일: weight30.c1.val=%d  n1(30/60/100)=%d/%d/%d\n",
        c1val, displayCal30Ml(), displayCal60Ml(), displayCal100Ml());
}

// 대기 중(IDLE/WAIT_CONFIRM)일 때 설정에 맞는 홀더 위치로 이동
void applyStandbyPosition() {
  if (dspState != DSP_IDLE && dspState != DSP_WAIT_CONFIRM) return;
  if (g_standbyAtManualPos) {
    SLOG("➡ 대기위치: 수동조제(pG)로 이동 (" + String(g_stepsPg) + " steps)");
    doHoming();
    moveSteps(g_stepsPg, true);
  } else {
    SLOG("➡ 대기위치: home 복귀");
    doHoming();
  }
}

void sendBottleThresholdToHMI() {
  sendToNextion("TOF.n1.val=" + String(g_bottlePresentMm));
  WLOGF("📺 HMI TOF 역치: TOF.n1.val=%d\n", g_bottlePresentMm);
}

// complete 대기로 들어갈 때 잔여 pR 허가를 폐기 (분주 중 pR이 다음 작업을 자동 시작하는 레이스 방지)
void enterWaitConfirm() {
  isDispenseReady = false;
  g_confirmToStart = false;
  dspState = DSP_WAIT_CONFIRM;
}

// complete 화면에서 확인(pR) 또는 새병 자동감지 시 공통 진행
void confirmCompleteAndAdvance(const char *reason) {
  const char *why = (reason && reason[0]) ? reason : "confirm";
  // complete 대기 중에서만 다음 작업 허가. 분주 중 호출은 무시해 sticky 플래그 레이스를 막음.
  if (dspState != DSP_WAIT_CONFIRM) {
    WLOGF("⏭ %s 무시 (complete 대기 중이 아님, state=%d)\n",
          why, (int)dspState);
    updateJobQueueDisplay();
    return;
  }

  isDispenseReady = true;

  // 처방연동 확인모드: 대기열 앞에 "확인 필요한 작업"이 있을 때만 1회 시작 허가.
  // (빈 큐에서 키패드 복귀할 때 토큰이 남으면 이후 처방전송이 바로 시작되는 버그 방지)
  g_confirmToStart = false;
  bool queueEmpty = true;
  if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    queueEmpty = jobQueue.empty();
    if (g_prescriptionConfirmCheck &&
        !queueEmpty && !isKeypadOriginJob(jobQueue.front())) {
      g_confirmToStart = true;
    }
    xSemaphoreGiveRecursive(jobQueueMutex);
  }

  // 다음 작업 없고 안쪽대기 ON이면, 병 교체 후 수동조제 위치로 이동
  if (queueEmpty && g_standbyAtManualPos) {
    WLOGF("➡ %s: 대기열 없음 → 수동조제(pG) 대기위치\n", why);
    if (g_absSteps != 0) doHoming();
    moveSteps(g_stepsPg, true);
  } else if (queueEmpty) {
    WLOGF("➡ %s: 대기열 없음 → KEYPAD\n", why);
  } else {
    WLOGF("➡ %s: 다음 작업 진행\n", why);
  }

  updateJobQueueDisplay();
}

void handleNextionPR() {
  confirmCompleteAndAdvance("pR");
}
void saveStepsPositions() {
  EEPROM.write(ADDR_STEPS_FLAG, STEPS_VALID_FLAG);
  EEPROM.put(ADDR_STEPS30,  g_steps30);
  EEPROM.put(ADDR_STEPS60,  g_steps60);
  EEPROM.put(ADDR_STEPS100, g_steps100);
  EEPROM.put(ADDR_STEPSPG,  g_stepsPg); 
  EEPROM.commit();
}

bool loadStepsPositions() {
  if (EEPROM.read(ADDR_STEPS_FLAG) != STEPS_VALID_FLAG) return false;
  EEPROM.get(ADDR_STEPS30,  g_steps30);
  EEPROM.get(ADDR_STEPS60,  g_steps60);
  EEPROM.get(ADDR_STEPS100, g_steps100);
  EEPROM.get(ADDR_STEPSPG,  g_stepsPg);
  return true;
}

// ── HTTP 서버 태스크 ─────────────────────────────────────────────────────────
void httpServerTask(void* pvParameters) {
  for (;;) {
    WiFiClient client = server.available();
    if (client) handleClient(client);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void scanWiFi() {
  //WiFi.disconnect(true, true);
  //delay(100);
  //WiFi.mode(WIFI_STA);  
  SLOG("📡 WiFi 스캔 시작");
  int n = WiFi.scanNetworks(false, true);
  SLOG("📡 스캔 완료, 네트워크 수: " + String(n));
  if (n == 0) {
    sendToNextion("page0.t1.txt=\"No networks\"");
  } else {
    for (int i = 0; i < n && i < 6; i++) {
      ssidList[i] = WiFi.SSID(i);
      sendToNextion("page0.t" + String(i+1) + ".txt=\"" + ssidList[i] + "\"");
      sendToNextion("page0.t" + String(i+1) + ".style=3");
    }
  }
}

// "p65K"처럼 p와 마지막 글자 사이가 숫자뿐인지 (pBACK 같은 문자 명령 오인 방지)
static bool isNumericCommandBody(const String& cmd) {
  if (cmd.length() < 3) return false;
  for (int i = 1; i < (int)cmd.length() - 1; i++) {
    if (!isDigit(cmd[i])) return false;
  }
  return true;
}

// ── HMI(Nextion) 처리 태스크 ─────────────────────────────────────────────────
void hmiTask(void* pvParameters) {
  taskWdtSubscribe("HMITask");
  for (;;) {
    taskWdtKick();
    bool handled = false;

    if (g_hmiUploadInProgress) {
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    // Nextion으로부터 들어오는 바이트 처리
    int rxBytes = 0;
    while (nextion.available()) {
      if ((++rxBytes & 0x3F) == 0) taskWdtKick();
      uint8_t c = nextion.read();

      // 터치 노이즈 등 제어문자(0x00~0x1F) 무시, 단 종료 바이트(0xFF)는 처리
      if (c < 0x20 && c != 0xFF) {
        ffCount = 0;
        continue;
      }

      if (c == 0xFF) {
        // 0xFF 세 번 연속 수신 시 커맨드 끝
        if (++ffCount == 3) {
          ffCount = 0;

          // 완성된 명령어 파싱
          inputBuffer.trim();
          inputBuffer.replace("\r", "");
          inputBuffer.replace("\n", "");
          inputBuffer.replace("\0", "");

          if (inputBuffer.length() > 0) {
            SLOG("📩 수신된 명령: " + inputBuffer);

            // ── 병별 무게보정 p{n}G / p{n}n / p{n}m — BLACK_BOX와 동일 저장 ──
            // sync 상태와 무관하게 수신값을 EEPROM에 저장하고 n1에 그대로 반영.
            // (숫자 body만 허용. 접미사 일치 시 범위 밖이어도 여기서 소비 — 원본과 동일)
            if (inputBuffer.startsWith("p") && inputBuffer.length() > 2 &&
                isNumericCommandBody(inputBuffer)) {
              const char suf = inputBuffer.charAt(inputBuffer.length() - 1);
              const int val = inputBuffer.substring(1, inputBuffer.length() - 1).toInt();

              if (suf == 'G') {
                // p50G 허용: 기존 val>50 이면 50이 조용히 무시되어 n1이 안 바뀜
                if (val >= 50 && val < 200) {
                  g_cal_100ml = val;
                  g_per_ml_100 = (float)g_cal_100ml / 100.0f;
                  EEPROM.put(ADDR_CAL_100ML, g_cal_100ml);
                  EEPROM.commit();
                  sendToNextion("weight100.n1.val=" + String(val));
                  Serial.print("💧 100mL 당 g 설정: ");
                  SLOG(g_cal_100ml);
                } else {
                  WLOGF("⚠ 100mL g 범위 오류: %d (허용 50~199)\n", val);
                }
                inputBuffer = "";
                ffCount = 0;
                continue;
              }
              if (suf == 'n') {
                if (val > 30 && val < 150) {
                  g_cal_60ml = val;
                  g_per_ml_60 = (float)g_cal_60ml / 60.0f;
                  EEPROM.put(ADDR_CAL_60ML, g_cal_60ml);
                  EEPROM.commit();
                  sendToNextion("weight60.n1.val=" + String(val));
                  Serial.print("💧 60mL 당 g 설정: ");
                  SLOG(g_cal_60ml);
                } else {
                  WLOGF("⚠ 60mL g 범위 오류: %d (허용 31~149)\n", val);
                }
                inputBuffer = "";
                ffCount = 0;
                continue;
              }
              if (suf == 'm') {
                if (val > 10 && val < 100) {
                  g_cal_30ml = val;
                  g_per_ml_30 = (float)g_cal_30ml / 30.0f;
                  EEPROM.put(ADDR_CAL_30ML, g_cal_30ml);
                  EEPROM.commit();
                  sendToNextion("weight30.n1.val=" + String(val));
                  Serial.print("💧 30mL 당 g 설정: ");
                  SLOG(g_cal_30ml);
                } else {
                  WLOGF("⚠ 30mL g 범위 오류: %d (허용 11~99)\n", val);
                }
                inputBuffer = "";
                ffCount = 0;
                continue;
              }
            }

            // ── 여기에 pG 처리 추가 ─────────────────────────
            // ── pH: 단순 홈 복귀 ───────────────────────────────
            if (inputBuffer == "pH") {
              SLOG("▶ pH 수신: HOMING 실행");
              doHoming();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pEMERGENCY") {
              SLOG("🚨 pEMERGENCY 수신: 비상정지");
              triggerEmergencyStop();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pT") {
              g_steps30 = (uint32_t)max(0, (int)g_absSteps);
              saveStepsPositions();
              SLOG("📌 Saved 30mL pos = " + String(g_steps30) + " steps");
              inputBuffer = ""; ffCount = 0; continue;
            }
            if (inputBuffer == "pY") {
              g_steps60 = (uint32_t)max(0, (int)g_absSteps);
              saveStepsPositions();
              SLOG("📌 Saved 60mL pos = " + String(g_steps60) + " steps");
              inputBuffer = ""; ffCount = 0; continue;
            }
            if (inputBuffer == "pO") {  
              g_steps100 = (uint32_t)max(0, (int)g_absSteps);
              saveStepsPositions();
              SLOG("📌 Saved 100mL pos = " + String(g_steps100) + " steps");
              inputBuffer = ""; ffCount = 0; continue;
            }
            if (inputBuffer == "pM") {
              g_stepsPg = (uint32_t)max(0, (int)g_absSteps);
              saveStepsPositions();
              SLOG("📌 Saved pG target = " + String(g_stepsPg) + " steps");
              inputBuffer = ""; ffCount = 0; continue;
            }
            if (inputBuffer == "pC") {
              SLOG("▶ pC 수신: 100mL 위치 분주(5초) 시퀀스 실행");

              // 안전장치: 현재 자동 분주 중이면 무시 (원하면 큐에 넣도록 변경 가능)
              if (dspState != DSP_IDLE && dspState != DSP_WAIT_CONFIRM) {
                SLOG("⚠ 현재 작업 중이므로 pC 시퀀스 무시");
                inputBuffer = "";
                ffCount = 0;
                continue;
              }

              // 1) 홈 복귀
              doHoming();

              // 2) 100mL 병 위치로 이동 (기존 로직에서 100mL는 STEPS3 사용)
              moveSteps(g_steps100, true);
              delay(1000);

              // 3) 병 유무 체크 (LOW = 병 있음)
              bool bottleDetected = bottleDetectedByVL53_1s();
              if (bottleDetected) {
                SLOG("✅ pC: 병 감지됨 → 5초간 펌프 구동");
                runPumpForMs(5000);   // 5초 펌프
              } else {
                SLOG("⚠ pC: 병 미감지 → 펌프 동작 없이 홈 복귀");
              }
              delay(1000);

              // 4) 홈 복귀
              doHoming();
              flushNextionRxAfterMotion();

              // 필요시 HMI 표시 업데이트(선택)
              // sendToNextion("complete.t0.txt=\"100mL  5s dispense\"");

              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pX") {
              SLOG("▶ pX 수신: 60mL 위치 분주(3초) 시퀀스 실행");

              // 안전장치: 현재 자동 분주 중이면 무시 (원하면 큐에 넣도록 변경 가능)
              if (dspState != DSP_IDLE && dspState != DSP_WAIT_CONFIRM) {
                SLOG("⚠ 현재 작업 중이므로 pX 시퀀스 무시");
                inputBuffer = "";
                ffCount = 0;
                continue;
              }

              // 1) 홈 복귀
              doHoming();

              // 2) 60mL 병 위치로 이동 (기존 로직에서 60mL는 STEPS2 사용)
              moveSteps(g_steps60, true);
              delay(1000);

              // 3) 병 유무 체크 (LOW = 병 있음)
              bool bottleDetected = bottleDetectedByVL53_1s();
              if (bottleDetected) {
                SLOG("✅ pX: 병 감지됨 → 3초간 펌프 구동");
                runPumpForMs(3000);   // 3초 펌프
              } else {
                SLOG("⚠ pX: 병 미감지 → 펌프 동작 없이 홈 복귀");
              }
              delay(1000);

              // 4) 홈 복귀
              doHoming();
              flushNextionRxAfterMotion();

              // 필요시 HMI 표시 업데이트(선택)
              // sendToNextion("complete.t0.txt=\"100mL  5s dispense\"");

              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pE") {
              SLOG("▶ pE 수신: 30mL 위치 분주(1초) 시퀀스 실행");

              // 안전장치: 현재 자동 분주 중이면 무시 (원하면 큐에 넣도록 변경 가능)
              if (dspState != DSP_IDLE && dspState != DSP_WAIT_CONFIRM) {
                SLOG("⚠ 현재 작업 중이므로 pE 시퀀스 무시");
                inputBuffer = "";
                ffCount = 0;
                continue;
              }

              // 1) 홈 복귀
              doHoming();

              // 2) 30mL 병 위치로 이동 (기존 로직에서 30mL는 STEPS1 사용)
              moveSteps(g_steps30, true);
              delay(1000);

              // 3) 병 유무 체크 (LOW = 병 있음)
              bool bottleDetected = bottleDetectedByVL53_1s();
              if (bottleDetected) {
                SLOG("✅ pE: 병 감지됨 → 1초간 펌프 구동");
                runPumpForMs(1000);   // 1초 펌프
              } else {
                SLOG("⚠ pE: 병 미감지 → 펌프 동작 없이 홈 복귀");
              }
              delay(1000);

              // 4) 홈 복귀
              doHoming();
              flushNextionRxAfterMotion();

              // 필요시 HMI 표시 업데이트(선택)
              // sendToNextion("complete.t0.txt=\"100mL  5s dispense\"");

              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            
            if (inputBuffer == "pG" || inputBuffer == "pg") {
              SLOG("▶ pG 수신: HOMING 후 저장 위치로 이동 (" + String(g_stepsPg) + " steps)");
              doHoming();
              moveSteps(g_stepsPg, true);
              flushNextionRxAfterMotion();
              inputBuffer = ""; ffCount = 0; continue;
            }
            if (inputBuffer == "pS") {
              if (!canAcceptManualPumpCommand()) {
                SLOG("⚠ 분주 중 pS 무시");
                inputBuffer = "";
                ffCount = 0;
                continue;
              }
              SLOG("▶ pS 수신: DC 펌프 정방향 시작");
              dbgPrintWater("pS_before");
              pumpOn();
              dbgPrintWater("pS_after");
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            else if (inputBuffer == "pREVERSE" || inputBuffer == "pBACK") {
              if (!canAcceptManualPumpCommand()) {
                SLOG("⚠ 분주 중 " + inputBuffer + " 무시");
                inputBuffer = "";
                ffCount = 0;
                continue;
              }
              SLOG("◀ " + inputBuffer + " 수신: DC 펌프 역방향 시작");
              pumpReverse();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            else if (inputBuffer == "pI") {
              SLOG("■ pI 수신: DC 펌프 정지");
              pumpOff();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 수동펌프 속도: HMI MSPEED 페이지 pMQ1~pMQ5
            else if (inputBuffer.startsWith("pMQ") && inputBuffer.length() >= 4) {
              char level = inputBuffer.charAt(3);
              switch (level) {
                case '5': g_manualPumpDuty = g_pumpDutyQ5; break;
                case '4': g_manualPumpDuty = PUMP_DUTY_Q4; break;
                case '3': g_manualPumpDuty = PUMP_DUTY_Q3; break;
                case '2': g_manualPumpDuty = PUMP_DUTY_Q2; break;
                case '1': g_manualPumpDuty = PUMP_DUTY_Q1; break;
                default:
                  break;
              }
              saveFlagsToEEPROM();
              WLOGF("⚙️ 수동펌프 듀티 변경: MQ%c → %.2f\n", level, g_manualPumpDuty);

              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 펌프 속도: HMI 저장 시 get "Q1"~"Q5" 또는 pQ1~pQ5
            else if ((inputBuffer.startsWith("pQ") && inputBuffer.length() >= 3) ||
                     (inputBuffer.length() == 2 && inputBuffer.charAt(0) == 'Q')) {
              char level = inputBuffer.startsWith("pQ")
                             ? inputBuffer.charAt(2)
                             : inputBuffer.charAt(1);
              switch (level) {
                case '5': g_pumpDuty = g_pumpDutyQ5; break;
                case '4': g_pumpDuty = PUMP_DUTY_Q4; break;
                case '3': g_pumpDuty = PUMP_DUTY_Q3; break;
                case '2': g_pumpDuty = PUMP_DUTY_Q2; break;
                case '1': g_pumpDuty = PUMP_DUTY_Q1; break;
                default:
                  break;
              }
              saveFlagsToEEPROM();
              WLOGF("⚙️ 펌프 듀티 변경: Q%c → %.2f\n", level, g_pumpDuty);

              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 5단계(가장 느림) 펌프속도 %: p50first → 50% (EEPROM 저장, speed.n0 동기화)
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("first") &&
                     inputBuffer.length() > 6) {
              int pct = inputBuffer.substring(1, inputBuffer.length() - 5).toInt();
              if (pct < 1) pct = 1;
              if (pct > 100) pct = 100;
              const int wasLevel = dutyToPumpSpeedLevel(g_pumpDuty);
              const int wasManualLevel = dutyToPumpSpeedLevel(g_manualPumpDuty);
              g_pumpDutyQ5Pct = (uint8_t)pct;
              g_pumpDutyQ5 = (float)pct / 100.0f;
              if (wasLevel == 5) g_pumpDuty = g_pumpDutyQ5;
              if (wasManualLevel == 5) g_manualPumpDuty = g_pumpDutyQ5;
              saveFlagsToEEPROM();
              sendPumpQ5PctToHMI();
              WLOGF("⚙️ 5단계 펌프속도 설정: %d%% (duty=%.2f)\n",
                            (int)g_pumpDutyQ5Pct, (double)g_pumpDutyQ5);
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pSPEED") {
              g_currentPage = "speed";
              SLOG("📺 pSPEED 수신 → speed 라디오 동기화");
              sendPumpSpeedToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pMSPEED") {
              g_currentPage = "MSPEED";
              SLOG("📺 pMSPEED 수신 → MSPEED 라디오 동기화");
              sendManualPumpSpeedToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // vol 페이지 진입 시 덤 mL/% 모드·값 동기화 (HMI: pVOL) — pSPEED와 동일 방식
            if (inputBuffer == "pVOL" || inputBuffer == "pVOLUME") {
              g_currentPage = "vol";
              SLOG("📺 pVOL 수신 → vol 덤모드 동기화");
              sendMarginModeToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // distriubution 페이지 진입 시 나눠담기 표시 동기화 (HMI: pDISTRIBUTION)
            if (inputBuffer == "pDISTRIBUTION") {
              g_currentPage = HMI_PAGE_DISTRIBUTION;
              SLOG("📺 pDISTRIBUTION 수신 → distriubution 나눠담기 동기화");
              sendSplitDistModeToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // admin 페이지 진입: c0 처방확인 / c1 대기위치 / c2 빈병자동진행 동기화
            if (inputBuffer == "padmin") {
              g_currentPage = HMI_PAGE_ADMIN;
              SLOG("📺 padmin 수신 → admin.c0/c1/c2 동기화");
              sendPrescriptionCheckToHMI();
              sendStandbyPositionToHMI();
              sendBottleAutoAdvanceToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 처방연동 확인모드 ON/OFF
            // HMI 변형 허용: print "p1check" / get("1check")->p1check / get("check1")->pcheck1
            if (inputBuffer == "p1check" || inputBuffer == "pcheck1" || inputBuffer == "check1") {
              g_prescriptionConfirmCheck = true;
              saveFlagsToEEPROM();
              SLOG("✅ 처방연동 확인모드 ON (EEPROM 저장)");
              sendPrescriptionCheckToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "p0check" || inputBuffer == "pcheck0" || inputBuffer == "check0") {
              g_prescriptionConfirmCheck = false;
              saveFlagsToEEPROM();
              SLOG("✅ 처방연동 확인모드 OFF — 대기열 즉시시작 (EEPROM 저장)");
              sendPrescriptionCheckToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 시럽병 안쪽(수동조제 위치) 대기 ON/OFF
            if (inputBuffer == "p1position" || inputBuffer == "pposition1" || inputBuffer == "position1") {
              g_standbyAtManualPos = true;
              saveFlagsToEEPROM();
              SLOG("✅ 대기위치: 수동조제(pG) (EEPROM 저장)");
              sendStandbyPositionToHMI();
              applyStandbyPosition();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "p0position" || inputBuffer == "pposition0" || inputBuffer == "position0") {
              g_standbyAtManualPos = false;
              saveFlagsToEEPROM();
              SLOG("✅ 대기위치: home (EEPROM 저장)");
              sendStandbyPositionToHMI();
              applyStandbyPosition();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 빈병 장착 시 자동 다음작업 ON/OFF
            if (inputBuffer == "p1auto" || inputBuffer == "pauto1" || inputBuffer == "auto1") {
              g_bottleAutoAdvance = true;
              saveFlagsToEEPROM();
              SLOG("✅ 빈병 장착 시 자동 진행 ON (EEPROM 저장)");
              sendBottleAutoAdvanceToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "p0auto" || inputBuffer == "pauto0" || inputBuffer == "auto0") {
              g_bottleAutoAdvance = false;
              saveFlagsToEEPROM();
              SLOG("✅ 빈병 장착 시 자동 진행 OFF — 회수감시 유지, pR 확인 후 진행 (EEPROM 저장)");
              sendBottleAutoAdvanceToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 용량(g/ml) 통일 ON/OFF — p1i/p0i 또는 p1sync/p0sync (HMI 둘 다 허용)
            if (inputBuffer == "p1i" || inputBuffer == "p1sync" ||
                inputBuffer == "psync1" || inputBuffer == "sync1") {
              g_volumeCalSync = true;
              saveFlagsToEEPROM();
              SLOG("✅ 용량설정 통일 ON — 분주 시 30ml g/ml 공용 (EEPROM 저장)");
              sendVolumeCalSyncToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "p0i" || inputBuffer == "p0sync" ||
                inputBuffer == "psync0" || inputBuffer == "sync0") {
              g_volumeCalSync = false;
              saveFlagsToEEPROM();
              SLOG("✅ 용량설정 통일 OFF — 병별 g/ml 사용 (EEPROM 저장)");
              sendVolumeCalSyncToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 나눠담기 ON/OFF (print p1DIST / get 변형 pDIST1 등)
            if (inputBuffer == "p1DIST" || inputBuffer == "pDIST1" || inputBuffer == "DIST1") {
              g_splitDispenseEnabled = true;
              saveFlagsToEEPROM();
              SLOG("✅ 나눠담기 모드 ON (EEPROM 저장)");
              sendSplitDistModeToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "p0DIST" || inputBuffer == "pDIST0" || inputBuffer == "DIST0") {
              g_splitDispenseEnabled = false;
              saveFlagsToEEPROM();
              SLOG("✅ 나눠담기 모드 OFF (EEPROM 저장)");
              sendSplitDistModeToHMI();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // 나눠담기 제외 구간: p{n}es (시작) / p{n}ee (끝)
            if (inputBuffer.startsWith("p") &&
                inputBuffer.endsWith("es") &&
                inputBuffer.length() > 3) {
              g_splitExceptionStart = inputBuffer.substring(1, inputBuffer.length() - 2).toInt();
              if (g_splitExceptionStart < 0) g_splitExceptionStart = 0;
              saveFlagsToEEPROM();
              // 키패드 입력 후 HMI가 체크를 리셋하는 경우 대비 → 재동기화
              g_currentPage = HMI_PAGE_DISTRIBUTION;
              sendSplitDistModeToHMI();
              WLOGF("💾 나눠담기 제외 시작: %d mL\n", g_splitExceptionStart);
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer.startsWith("p") &&
                inputBuffer.endsWith("ee") &&
                inputBuffer.length() > 3) {
              g_splitExceptionEnd = inputBuffer.substring(1, inputBuffer.length() - 2).toInt();
              if (g_splitExceptionEnd < 0) g_splitExceptionEnd = 0;
              saveFlagsToEEPROM();
              g_currentPage = HMI_PAGE_DISTRIBUTION;
              sendSplitDistModeToHMI();
              WLOGF("💾 나눠담기 제외 끝: %d mL\n", g_splitExceptionEnd);
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pR") {
              SLOG("🔁 pR 수신");
              handleNextionPR();
                // ★ HMI 경고 메시지와 플래그 초기화
              sendCompleteT1Text("");
              g_lowWaterAlertActive = false;
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pDELETE") {
              SLOG("🗑 pDELETE 수신: 다음 작업 삭제");
              deleteNextQueuedJob();
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            // ── 조그: pV(정방향 시작), pB(역방향 시작), pN(정지) ──────────────────────
            if (inputBuffer == "pV") {       // forward press
              if (dspState == DSP_IDLE || dspState == DSP_WAIT_CONFIRM) g_jogDir = 1;
              inputBuffer = ""; ffCount = 0; continue;
            }
            if (inputBuffer == "pB") {       // backward press
              if (dspState == DSP_IDLE || dspState == DSP_WAIT_CONFIRM) g_jogDir = 2;
              inputBuffer = ""; ffCount = 0; continue;
            }
            // ── pb: TOF 5회 측정 → TOF.t1.txt 표시 ──────────────────────────
            if (inputBuffer == "pb") {
              SLOG("▶ pb 수신: TOF 5회 측정");
              int avg = measureTofMmAverage(TOF_MEASURE_SAMPLES);
              if (avg >= 0) {
                sendToNextion("TOF.t1.txt=\"" + String(avg) + "\"");
                SLOG("📺 TOF.t1.txt=" + String(avg));
              } else {
                SLOG("⚠ TOF 측정 실패");
              }
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            if (inputBuffer == "pN") {       // button release → stop
              g_jogDir = 0;
              inputBuffer = ""; ffCount = 0; continue;
            }

            // --- 예제조제: p{n}Uprep / p{n}Sprep / p{n}prepnum (endsWith U/S/n 보다 먼저) ---
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("Uprep") &&
                     inputBuffer.length() > 6) {
              g_prepVolume = inputBuffer.substring(1, inputBuffer.length() - 5).toInt();
              if (g_prepVolume < 0) g_prepVolume = 0;
              SLOG("🧪 예제 목표 분주량: " + String(g_prepVolume) + " mL");
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("Sprep") &&
                     inputBuffer.length() > 6) {
              g_prepMargin = inputBuffer.substring(1, inputBuffer.length() - 5).toInt();
              if (g_prepMargin < 0) g_prepMargin = 0;
              WLOGF("🧪 예제 덤 설정: %d%s\n",
                            g_prepMargin, isMarginPercentMode() ? "%" : "mL");
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("prepnum") &&
                     inputBuffer.length() > 8) {
              int prepCount = inputBuffer.substring(1, inputBuffer.length() - 7).toInt();
              if (prepCount < 1) prepCount = 1;
              if (prepCount > PREP_NUM_MAX) prepCount = PREP_NUM_MAX;

              if (g_prepVolume <= 0) {
                SLOG("⚠ 예제조제: 목표량(Uprep)이 없습니다");
              } else {
                int prepMarginMl = computeMarginMlForVolume(g_prepVolume, g_prepMargin);
                int totalEach = g_prepVolume + prepMarginMl;
                WLOGF("🧪 예제조제 시작: %d+%d=%dmL × %d회 (덤=%d%s, 1회 즉시, 나머지 대기열)\n",
                              g_prepVolume, prepMarginMl, totalEach, prepCount,
                              g_prepMargin, isMarginPercentMode() ? "%" : "mL");

                if (xSemaphoreTakeRecursive(jobQueueMutex, portMAX_DELAY) == pdTRUE) {
                  for (int i = 0; i < prepCount; i++) {
                    Job prepJob = {
                      g_prepVolume,
                      prepMarginMl,
                      "예제 " + String(i + 1) + "/" + String(prepCount),
                      false, 0, 0, 0, ""
                    };
                    jobQueue.push(prepJob);
                  }
                  xSemaphoreGiveRecursive(jobQueueMutex);
                }

                // HMI가 prepnum과 함께 pP를 보내는 경우 수동조제 1건 중복 방지
                g_ignoreNextManualStart = true;

                // IDLE이면 큐만 넣으면 첫 작업이 바로 시작됨.
                // WAIT_CONFIRM일 때만 isDispenseReady로 재개 (IDLE에서 true로 두면
                // 1회 완료 후 플래그가 남아 2회째가 pR 없이 자동 진행됨)
                if (dspState == DSP_WAIT_CONFIRM) {
                  isDispenseReady = true;
                } else {
                  isDispenseReady = false;
                }
                updateCompleteNextLabel();
                updateJobQueueDisplay();
              }

              inputBuffer = "";
              ffCount = 0;
              continue;
            }

            // --- pU : 목표 분주량 설정 ---
            else if (inputBuffer.endsWith("U")) {
              U_volume = inputBuffer.substring(1, inputBuffer.length() - 1).toInt();
              SLOG("📐 목표 분주량: " + String(U_volume) + " mL");
            }
                        // ★★★ 새로 추가: p숫자Y → 30cc 병 최대 분주량 설정 (예: p34Y) ★★★
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("Y") &&
                     isNumericCommandBody(inputBuffer)) {
              int val = inputBuffer.substring(1, inputBuffer.length() - 1).toInt();
              if (val < 1) val = 1;
              if (val > 100) val = 100;   // 안전 범위
              maxBottle30 = val;
              saveFlagsToEEPROM();
              SLOG("🧪 30cc 병 최대 분주량 설정: " + String(maxBottle30) + " mL");
            }

            // ★★★ 새로 추가: p숫자K → 60cc 병 최대 분주량 설정 (예: p65K) ★★★
            // (※ p65U는 이미 '목표 분주량'으로 쓰고 있어서 충돌, 그래서 K로 회피)
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("K") &&
                     isNumericCommandBody(inputBuffer)) {
              int val = inputBuffer.substring(1, inputBuffer.length() - 1).toInt();
              if (val < maxBottle30 + 1) val = maxBottle30 + 1; // 최소 30병보다 크게
              if (val > 100) val = 100;
              maxBottle60 = val;
              saveFlagsToEEPROM();
              SLOG("🧪 60cc 병 최대 분주량 설정: " + String(maxBottle60) + " mL");
            }

            // ★ p숫자A → 100cc 병 최대 분주량 설정 (예: p100A)
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("A") &&
                     isNumericCommandBody(inputBuffer)) {
              int val = inputBuffer.substring(1, inputBuffer.length() - 1).toInt();
              if (val < maxBottle60 + 1) val = maxBottle60 + 1;
              if (val > 150) val = 150;
              maxBottle100 = val;
              saveFlagsToEEPROM();
              SLOG("🧪 100cc 병 최대 분주량 설정: " + String(maxBottle100) + " mL");
              inputBuffer = "";
              ffCount = 0;
              continue;
            }

            // ★ p숫자a → 시럽병 TOF 역치(mm) 설정 (예: p50a) — 대문자 A와 구분
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("a") &&
                     inputBuffer.length() > 2) {
              int val = inputBuffer.substring(1, inputBuffer.length() - 1).toInt();
              if (val < 1) val = 1;
              if (val > 500) val = 500;
              g_bottlePresentMm = val;
              saveFlagsToEEPROM();
              sendBottleThresholdToHMI();
              SLOG("📏 시럽병 TOF 역치 설정: " + String(g_bottlePresentMm) + " mm");
              inputBuffer = "";
              ffCount = 0;
              continue;
            }

            // --- pS : 오프셋 설정 ---
            else if (inputBuffer.endsWith("S")) {
              S_offset = inputBuffer.substring(1, inputBuffer.length() - 1).toInt();
              SLOG("➕ Offset: " + String(S_offset) + " mL");
            }
            // --- pF : WiFi 리스트 새로고침 ---
            else if (inputBuffer == "pF") {
              SLOG("♻️ WiFi 리스트 새로고침 요청");
              scanWiFi();
            }
            if (inputBuffer == "pZ")
            {
              // UI 먼저 — sync OFF: EEPROM값 / ON: 30ml 환산 표시만 (저장은 p{n}G)
              sendToNextion("weight100.n1.val=" + String(
                  g_volumeCalSync ? displayCal100Ml() : g_cal_100ml));
              doHoming();
              vTaskDelay(pdMS_TO_TICKS(200));
              moveSteps(g_steps100, true);
              vTaskDelay(pdMS_TO_TICKS(1000));
              doTare();
              // 이동 중 눌린 펌프 버튼(pS/pI)이 버퍼에 남아 이동 후 무한 펌프 되는 것 방지
              flushNextionRxAfterMotion();
            }
            if (inputBuffer == "ps")
            {
              sendToNextion("weight60.n1.val=" + String(
                  g_volumeCalSync ? displayCal60Ml() : g_cal_60ml));
              doHoming();
              vTaskDelay(pdMS_TO_TICKS(200));
              moveSteps(g_steps60, true);
              vTaskDelay(pdMS_TO_TICKS(1000));
              doTare();
              flushNextionRxAfterMotion();
            }
            if (inputBuffer == "pt")
            {
              sendToNextion("weight30.c1.val=" + String(g_volumeCalSync ? 1 : 0));
              sendToNextion("weight30.n1.val=" + String(g_cal_30ml));
              doHoming();
              vTaskDelay(pdMS_TO_TICKS(200));
              moveSteps(g_steps30, true);
              vTaskDelay(pdMS_TO_TICKS(1000));
              doTare();
              flushNextionRxAfterMotion();
            }
            if (inputBuffer == "pJ") {
                doTare();
            }
            if (inputBuffer == "pD") {
                calibrate100g();
            }
            // ── pL : 현재 g_per_ml 전송 ─────────────────────────
            else if (inputBuffer == "pL")
            {
              doHoming();
              vTaskDelay(pdMS_TO_TICKS(200));
              flushNextionRxAfterMotion();
            }
            // 병별 무게보정 p{n}G/n/m 은 수신 직후 최상단에서 처리함

            // --- pP : 수동 분주 시작 ---
            else if (inputBuffer == "pP") {
              SLOG("🟢 pP 진입");

              if (g_ignoreNextManualStart) {
                g_ignoreNextManualStart = false;
                SLOG("⏭ 예제조제 직후 pP 무시 (수동조제 중복 방지)");
                inputBuffer = "";
                ffCount = 0;
                continue;
              }

              // 목표량 없이 들어온 pP(유령 터치 등)는 덤만 분주되므로 무시
              if (U_volume <= 0) {
                WLOGF("⏭ pP 무시: 목표 분주량 %d mL (덤만 분주 방지)\n", U_volume);
                // HMI가 pP 전송 직후 스스로 process로 넘어가므로, 대기 중이면 키패드로 되돌림
                if (dspState == DSP_IDLE || dspState == DSP_WAIT_CONFIRM) {
                  vTaskDelay(pdMS_TO_TICKS(150));
                  switchPage("keypad");
                }
                inputBuffer = "";
                ffCount = 0;
                continue;
              }

              if (jobQueueMutex == NULL) {
                SLOG("❌ jobQueueMutex NULL!");
              }
              int manualMargin = computeMarginMlForVolume(U_volume);
              Job newJob = { U_volume, manualMargin, "수동조제", false, 0, 0, 0, "" };
              if (xSemaphoreTakeRecursive(jobQueueMutex, portMAX_DELAY) == pdTRUE) {
                jobQueue.push(newJob);
                xSemaphoreGiveRecursive(jobQueueMutex);
              }
              WLOGF("✅ 수동 작업 대기열 추가: %d+%d=%dmL (%s)\n",
                            U_volume, manualMargin, U_volume + manualMargin,
                            isMarginPercentMode() ? "%" : "mL");
              // 수동조제는 확인모드와 무관하게 즉시 시작
              if (dspState == DSP_WAIT_CONFIRM) {
                Job front;
                bool hasFront = false;
                if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                  if (!jobQueue.empty()) {
                    front = jobQueue.front();
                    hasFront = true;
                  }
                  xSemaphoreGiveRecursive(jobQueueMutex);
                }
                if (hasFront && isKeypadOriginJob(front)) {
                  isDispenseReady = true;
                }
              }

              updateCompleteNextLabel();
            }

            // ── hmiTask() 내부, pSSID/password 처리 바로 아래에 추가 ────────────────────
            else if (inputBuffer == "pWIFI") {
              // "연결" 버튼이 눌렸을 때 이 명령이 들어온다고 가정
              SLOG("🔑 pWIFI 수신 → 실제 WiFi 연결 시도");
              connectToWiFi();
              // 초기화
              readyToConnect = false;
            }
            

            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("mL") &&
                     inputBuffer.length() > 3) {
              int v = inputBuffer.substring(1, inputBuffer.length() - 2).toInt();
              g_marginModeMl = (v != 0) ? 1 : 0;
              if (g_marginModeMl) g_marginModePercent = 0;
              saveFlagsToEEPROM();
              // 버튼 터치로 이미 화면 반영됨 — click 재전송 시 이벤트 루프 방지 (pQ와 동일)
              WLOGF("💾 덤 모드 mL=%d percent=%d\n",
                            (int)g_marginModeMl, (int)g_marginModePercent);
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            else if (inputBuffer.startsWith("p") &&
                     inputBuffer.endsWith("percent") &&
                     inputBuffer.length() > 8) {
              int v = inputBuffer.substring(1, inputBuffer.length() - 7).toInt();
              g_marginModePercent = (v != 0) ? 1 : 0;
              if (g_marginModePercent) g_marginModeMl = 0;
              saveFlagsToEEPROM();
              WLOGF("💾 덤 모드 mL=%d percent=%d\n",
                            (int)g_marginModeMl, (int)g_marginModePercent);
              inputBuffer = "";
              ffCount = 0;
              continue;
            }
            else if (inputBuffer.endsWith("W")) {
              marginFlag = inputBuffer.substring(1, inputBuffer.length() - 1).toInt();
              if (marginFlag < 0) marginFlag = 0;
              saveFlagsToEEPROM();
              sendToNextion("n1.val=" + String(marginFlag));
              WLOGF("💾 Margin 저장: %d%s\n",
                            marginFlag, isMarginPercentMode() ? "%" : "mL");
            }

            // --- SSID 선택 / 비번 입력 처리 ---
            else if (inputBuffer.startsWith("pSSID")) {
              int idx = inputBuffer.substring(5).toInt();
              if (idx >= 1 && idx <= 6) {
                selectedSSID = ssidList[idx - 1];
                SLOG("🔑 SSID 선택: " + selectedSSID);
              }
            }
            else if (inputBuffer.endsWith("password")) {
              wifiPassword = inputBuffer.substring(1, inputBuffer.length() - 8);
              wifiPassword.trim();
              readyToConnect = true;
              SLOG("🔐 Password 입력 완료");
            }
          } // if inputBuffer.length > 0

          // 버퍼 초기화
          inputBuffer = "";
        } // if ffCount == 3
      }
      else {
        // 0xFF가 아닌 데이터 바이트는 명령어 버퍼에 저장
        inputBuffer += (char)c;
        ffCount = 0;
      }

      if (handled) break;
    } // while nextion.available()

    // 짧게 대기하여 다른 태스크에 CPU 양보
    vTaskDelay(pdMS_TO_TICKS(10));
  } // for(;;)
}

void dispenseTask(void* parameter) {
  DispenseSegment segments[MAX_DISPENSE_SEGMENTS];
  int segmentCount = 0;
  int segmentIndex = 0;
  taskWdtSubscribe("DispenseTask");

  while (true) {
    taskWdtKick();
    pollBottleSwapRemoval();

    // 1) 준비 신호(pS) 올 때까지 대기
    // 1️⃣ WAIT_CONFIRM 상태에서 pR 들어온 경우만 IDLE로 전환
    if (dspState == DSP_WAIT_CONFIRM && isDispenseReady) {
        dspState = DSP_IDLE;
        isDispenseReady = false;

    }

    // 2️⃣ IDLE 상태일 때만 큐 확인
    if (dspState != DSP_IDLE) {
        vTaskDelay(pdMS_TO_TICKS(50));
        continue;
    }

    // 3️⃣ 큐에서 작업 꺼내기
    Job currentJob;
    bool hasJob = false;

    if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (!jobQueue.empty()) {
            currentJob = jobQueue.front();
            hasJob = true;
        }
        xSemaphoreGiveRecursive(jobQueueMutex);
    }

    if (!hasJob) {
        g_confirmToStart = false;  // 빈 대기열에서는 시작 허가 토큰 폐기

        // ★ 여기 추가
        if (g_currentPage == "complete") {
            switchPage("keypad");
        }

        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
    }

    // 처방연동 확인모드: HTTP 처방 작업은 complete에서 pR 확인 후에만 시작
    // (수동조제/예제조제는 즉시 시작)
    if (g_prescriptionConfirmCheck &&
        !isKeypadOriginJob(currentJob) &&
        !g_confirmToStart) {
      WLOGF("⏸ 처방확인모드: '%s' complete에서 확인 대기\n",
                    currentJob.patient_name.c_str());
      if (g_currentPage != "complete") {
        switchPage("complete");
        vTaskDelay(pdMS_TO_TICKS(80));
      }
      updateCompleteNextLabel();
      updateJobQueueDisplay();
      enterWaitConfirm();
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }
    if (g_prescriptionConfirmCheck && !isKeypadOriginJob(currentJob)) {
      WLOGF("▶ 처방확인모드: '%s' 사용자 확인 후 시작\n",
                    currentJob.patient_name.c_str());
    }
    g_confirmToStart = false;

    if (g_bottleSwapPending) {
      WLOGF("🚫 완료된 시럽병 미회수 (현재 %.1fg / 직전 분주 %.1fg) → '%s' 분주 보류\n",
            (double)weightInLastFillFrame(), (double)g_lastFillGram,
            currentJob.patient_name.c_str());
      startBuzzerAlertPattern();
      switchPage("complete");
      vTaskDelay(pdMS_TO_TICKS(100));
      sendCompleteT0Text("완료된 시럽병을 꺼내세요");
      if (g_bottleAutoAdvance) {
        sendCompleteT1Text("새 병을 올리면 자동으로 진행됩니다");
      } else {
        sendCompleteT1Text("빈 시럽병을 넣은 후 확인을 누르세요");
      }
      updateCompleteNextLabel();
      updateJobQueueDisplay();
      g_bottleSwapBlocked = true;
      enterWaitConfirm();
      continue;
    }

    if (hasJob) {
        updateJobQueueDisplay();
        updateCompleteNextLabel();
    }

    // 3) 실제 분주 로직 시작
    U_volume = currentJob.volume;
    S_offset = currentJob.margin;
    {
      bool rejectedByException = false;
      if (!isJobVolumeAllowed(currentJob, &rejectedByException)) {
        const int total_mL_check = jobTotal_mL(currentJob);
        const int original_mL = (currentJob.split_series_total_mL > 0)
                                    ? currentJob.split_series_total_mL
                                    : max(0, currentJob.volume + currentJob.margin);
        WLOGF("🚫 분주 거부: pour=%d original=%d (나눠담기=%s, 제외=%d~%d, byExc=%d)\n",
                      total_mL_check, original_mL,
                      g_splitDispenseEnabled ? "ON" : "OFF",
                      g_splitExceptionStart, g_splitExceptionEnd,
                      rejectedByException ? 1 : 0);
        if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
          if (!jobQueue.empty()) jobQueue.pop();
          xSemaphoreGiveRecursive(jobQueueMutex);
        }
        switchPage("complete");
        vTaskDelay(pdMS_TO_TICKS(100));
        if (rejectedByException) {
          sendCompleteT1Text("분주량이 나눠담기 제외구간에 해당됩니다");
        } else {
          sendCompleteT1Text(
            "분주량이 최대 허용량(" + String(getMaxAllowedTotalVolume(original_mL)) + "mL)을 초과합니다");
        }
        updateCompleteNextLabel();
        updateJobQueueDisplay();
        enterWaitConfirm();
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }
    }
    doTare();
    vTaskDelay(pdMS_TO_TICKS(200));
    switchPage("process");
        // ← 이 줄 다음에 추가
        // ★ 덤 포함 총량으로 표시
    int total_mL;
    if (currentJob.split_remaining_mL > 0) {
      total_mL = currentJob.split_remaining_mL;
    } else {
      total_mL = max(0, U_volume + S_offset);
    }
    sendToNextion(
      "process.g0.txt=\"" +
      currentJob.patient_name +
      "  " +
      String(total_mL) +
      "mL" +
      (currentJob.isUrgent ? " [긴급]" : "") +
      "\""
    );
    // 중도 중단 재개: 같은 병 위치에서 남은 첫 세그먼트 + 이후 계획
    // 제외구간 판단은 최초 시리즈 총량 기준
    const int exceptionBasis = (currentJob.split_series_total_mL > 0)
                                   ? currentJob.split_series_total_mL
                                   : total_mL;
    if (currentJob.resume_steps != 0 && currentJob.resume_first_vol_mL > 0) {
      segments[0] = {
        currentJob.resume_steps,
        currentJob.resume_first_vol_mL,
        currentJob.resume_g_per_ml
      };
      segmentCount = 1;
      const int rest_mL = total_mL - currentJob.resume_first_vol_mL;
      if (rest_mL > 0) {
        DispenseSegment restSegs[MAX_DISPENSE_SEGMENTS];
        const int nRest = buildDispensePlan(rest_mL, restSegs, MAX_DISPENSE_SEGMENTS - 1, exceptionBasis);
        for (int i = 0; i < nRest; i++) {
          segments[segmentCount++] = restSegs[i];
        }
      }
      WLOGF("🔁 이어분주: 같은 병(%u steps)에서 먼저 %d mL, 총 잔량 %d mL\n",
                    (unsigned)currentJob.resume_steps,
                    currentJob.resume_first_vol_mL,
                    total_mL);
    } else {
      segmentCount = buildDispensePlan(total_mL, segments, MAX_DISPENSE_SEGMENTS, exceptionBasis);
    }
    if (currentJob.split_remaining_mL == 0 && g_splitDispenseEnabled && segmentCount > 1) {
      currentJob.split_series_total_mL = total_mL;
      currentJob.split_series_done_mL = 0;
      currentJob.split_series_vols = "";
    }
    if (segmentCount <= 0) {
      SLOG("🚫 분주 계획 생성 실패");
      if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (!jobQueue.empty()) jobQueue.pop();
        xSemaphoreGiveRecursive(jobQueueMutex);
      }
      switchPage("complete");
      vTaskDelay(pdMS_TO_TICKS(100));
      sendCompleteT1Text("분주 계획을 만들 수 없습니다");
      updateCompleteNextLabel();
      enterWaitConfirm();
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    segmentIndex = 0;
    if (segmentCount > 1) {
      WLOGF("📦 나눠담기: %d mL → %d단계 분주\n", total_mL, segmentCount);
      for (int si = 0; si < segmentCount; si++) {
        WLOGF("   [%d] %d mL\n", si + 1, segments[si].volume_mL);
      }
    }

    g_lastFillGram = 0.f;
    dspState = DSP_HOMING;
    updateJobQueueDisplay();
    while (dspState != DSP_IDLE && dspState != DSP_WAIT_CONFIRM) {
      taskWdtKick();
      if (g_emergencyStopRequested) {
        SLOG("🚨 비상정지: 남은 분주 건너뛰고 완료 처리");
        pumpOff();
        digitalWrite(EN_PIN, HIGH);
        g_emergencyStopRequested = false;
        g_splitPartialPause = false;
        g_splitPartialSyrupRefill = false;
        segmentIndex = segmentCount;
        dspState = DSP_RETURN;
        vTaskDelay(pdMS_TO_TICKS(10));
        continue;
      }
      switch (dspState) {
        case DSP_HOMING:
          doHoming();
          dspTimer = millis();
          dspState = DSP_HOMED_WAIT;
          SLOG("➡ DSP_HOMING");
          break;

        case DSP_HOMED_WAIT:
          if (millis() - dspTimer >= 200) dspState = DSP_MOVE;
          break;

        case DSP_MOVE: {
            if (segmentIndex >= segmentCount) {
              dspState = DSP_RETURN;
              break;
            }
            moveSteps(segments[segmentIndex].steps, true);
            dspTimer = millis();
            dspState = DSP_MOVE_WAIT;
            SLOG("➡ DSP_MOVE");
          }
          break;

        case DSP_MOVE_WAIT:
          if (millis() - dspTimer >= 500) {

            bool bottleDetected = bottleDetectedByVL53_1s();

            if (g_emergencyStopRequested) {
              SLOG("🚨 비상정지: 병 감지 단계 중단 → 완료 처리");
              pumpOff();
              digitalWrite(EN_PIN, HIGH);
              g_emergencyStopRequested = false;
              g_splitPartialPause = false;
              g_splitPartialSyrupRefill = false;
              segmentIndex = segmentCount;
              dspState = DSP_RETURN;
            } else if (bottleDetected) {

              // 대기열 표시 갱신
              updateJobQueueDisplay();
              updateCompleteNextLabel();              
              if (WATER_SENSOR_ENABLED && !waterSensed()) {
                SLOG("🚨 수위 부족 감지 (분주 전)");
                showLowWaterAlert();   // 부저 3회 + 플래그 세팅
              }
              // ✅ 자동 분주 직전 TARE
              doTare();
              vTaskDelay(pdMS_TO_TICKS(200));

              const int segVol = segments[segmentIndex].volume_mL;
              const float segGPerMl = segments[segmentIndex].g_per_ml;
              WLOGF("▶ 분주 단계 %d/%d: %d mL\n",
                            segmentIndex + 1, segmentCount, segVol);

              bool stagnationAbort = false;
              float dispensed_g = 0.f;
              bool dispenseOk = runLoadcellDispenseSegment(
                  segVol, segGPerMl, stagnationAbort, &dispensed_g);
              recordLastFill(dispensed_g);

              if (g_emergencyStopRequested) {
                SLOG("🚨 비상정지: 분주 세그먼트 중단 → 완료 처리");
                pumpOff();
                digitalWrite(EN_PIN, HIGH);
                g_emergencyStopRequested = false;
                g_splitPartialPause = false;
                g_splitPartialSyrupRefill = false;
                segmentIndex = segmentCount;
                dspState = DSP_RETURN;
              } else if (!dispenseOk) {
                startBuzzerAlertPattern();
                int dispensed_mL = 0;
                if (segGPerMl > 0.f) {
                  dispensed_mL = (int)lroundf(dispensed_g / segGPerMl);
                }
                if (dispensed_mL < 0) dispensed_mL = 0;
                if (dispensed_mL > segVol) dispensed_mL = segVol;

                if (stagnationAbort &&
                    enqueuePartialDispenseResume(
                        currentJob, segments, segmentCount, segmentIndex,
                        dispensed_mL, "시럽잔량 부족")) {
                  segmentIndex = segmentCount;
                  dspState = DSP_RETURN;
                } else if (pauseSplitContinuationAfterPartial(
                        currentJob, segments, segmentCount, segmentIndex,
                        stagnationAbort ? "분주 중단(로드셀)" : "분주 오류")) {
                  segmentIndex = segmentCount;
                  dspState = DSP_RETURN;
                } else {
                  doHoming();
                  switchPage("complete");
                  if (stagnationAbort) {
                    sendCompleteT0Text("분주 중단 (로드셀 무변화)");
                    sendCompleteT1Text("목표 미달—확인 후 재시도");
                  } else {
                    sendCompleteT1Text("로드셀 오류: 센서 점검 후 다시 시도");
                  }
                  updateCompleteNextLabel();
                  enterWaitConfirm();
                }
              } else {
                segmentIndex++;
                if (segmentIndex < segmentCount) {
                  if (needsNew100ccBottleBeforeNext(segments, segmentIndex)) {
                    pauseSplitContinuationAfterPartial(
                        currentJob, segments, segmentCount, segmentIndex,
                        "100cc 병 교체 대기");
                    segmentIndex = segmentCount;
                    dspState = DSP_RETURN;
                  } else {
                    WLOGF("➡ 다음 병 위치로 직행 (%ld → %u steps)\n",
                                  (long)g_absSteps,
                                  (unsigned)segments[segmentIndex].steps);
                    moveToAbsoluteSteps(segments[segmentIndex].steps);
                    dspTimer = millis();
                    dspState = DSP_MOVE_WAIT;
                  }
                } else {
                  dspState = DSP_RETURN;
                }
              }
            }
            else
            {
              startBuzzerAlertPattern();
              if (pauseSplitContinuationAfterPartial(
                      currentJob, segments, segmentCount, segmentIndex,
                      "병 미설치")) {
                segmentIndex = segmentCount;
                dspState = DSP_RETURN;
              } else {
                doHoming();
                switchPage("complete");
                sendCompleteT1Text("시럽병을 설치하세요");
                updateCompleteNextLabel();
                enterWaitConfirm();
              }
            }
          }
          // 매 루프 SLOG 금지 — 10ms마다 LittleFS/로그 폭주 → hang 유발
          break;

        case DSP_PUMP_WAIT:
          if (millis() - dspTimer >= dspPumpDuration) {
            pumpOff();                       // ★ 펌프 OFF
            //시럽이 다 떨어질 수 있도록 1초 대기 (FreeRTOS 방식)
            vTaskDelay(pdMS_TO_TICKS(1000));  // 1000ms = 1초
            dspState = DSP_RETURN;
          }
          break;

        case DSP_RETURN:
          // 완료 시에는 항상 홈으로 (사용자가 병을 꺼낼 수 있게). 
          // 수동조제 대기위치 이동은 pR + 대기열 비어 있을 때 handleNextionPR에서 수행.
          doHoming();
          dspTimer = millis();
          dspState = DSP_RETURN_WAIT;
          SLOG("➡ DSP_RETURN (홈 복귀)");
          break;

        case DSP_RETURN_WAIT:
          if (millis() - dspTimer >= 200) dspState = DSP_COMPLETE;
          break;

        case DSP_COMPLETE: {
          // 시럽 보충 후 같은 병에 이어 분주하는 경우는 병 교체 대상이 아님
          // 회수 감시·미회수 보류는 p0/p1 공통. 자동 진행만 p1auto.
          if (!(g_splitPartialPause && g_splitPartialSyrupRefill) &&
              g_lastFillGram >= BOTTLE_SWAP_MIN_FILL_G) {
            g_bottleSwapPending = true;
            g_bottleSwapBlocked = false;
            WLOGF("🍼 시럽병 교체 대기: 분주 %.1fg (%s)\n",
                  (double)g_lastFillGram,
                  g_bottleAutoAdvance
                      ? "회수→TARE→새병≥2g 시 자동 진행"
                      : "회수 감시, 미회수 시 다음작업 보류");
          }
          bool popped = false;
          if (!g_splitPartialPause) {
            for (int retry = 0; retry < 30 && !popped; retry++) {
              if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                if (!jobQueue.empty()) {
                  jobQueue.pop();
                  popped = true;
                } else {
                  xSemaphoreGiveRecursive(jobQueueMutex);
                  break;
                }
                xSemaphoreGiveRecursive(jobQueueMutex);
                break;
              }
              vTaskDelay(pdMS_TO_TICKS(50));
            }
            if (!popped && !jobQueue.empty()) {
              SLOG("⚠ DSP_COMPLETE pop 재시도 실패 - 다음 루프에서 재시도");
            }
          } else {
            SLOG("⏸ 부분 완료: 큐는 이어하기 작업으로 갱신됨 (pop 생략)");
          }
          switchPage("complete");
          // Nextion 페이지 전환 직후 명령 유실 완화
          vTaskDelay(pdMS_TO_TICKS(150));
          if (g_splitPartialPause) {
            Job displayJob = currentJob;
            int justDoneForText = g_splitPartialDone_mL;
            int remHint = 0;
            if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
              if (!jobQueue.empty()) {
                // 이어하기 작업에 이미 누적 완료량이 반영되어 있음
                displayJob = jobQueue.front();
                justDoneForText = 0;
                remHint = jobQueue.front().split_remaining_mL;
              }
              xSemaphoreGiveRecursive(jobQueueMutex);
            }
            sendCompleteT0Text(buildSplitPartialDoneText(displayJob, justDoneForText));
            if (g_splitPartialSyrupRefill) {
              sendCompleteT1Text(
                remHint > 0
                  ? ("시럽 보충 후 남은 " + String(remHint) + "mL 재시도")
                  : "시럽 보충 후 재시도");
            } else {
              sendCompleteT1Text(buildSplitPartialInstallHint(remHint));
            }
            g_splitPartialPause = false;
            g_splitPartialSyrupRefill = false;
          } else {
            int doneTotal_mL = (currentJob.split_series_total_mL > 0)
                                   ? currentJob.split_series_total_mL
                                   : jobTotal_mL(currentJob);
            String completeTxt = buildCompletePatientText(
              currentJob, doneTotal_mL, segments, segmentCount);
            sendCompleteJobDoneText(completeTxt);
          }
          updateCompleteNextLabel();
          vTaskDelay(pdMS_TO_TICKS(50));
          updateCompleteNextLabel();  // complete.t2 유실 대비 재전송
            // ★ 수위 경고가 이번 사이클에 있었으면 메시지 표시
          if (WATER_SENSOR_ENABLED && g_lowWaterAlertActive) {
            sendCompleteT1Text("시럽 잔량이 부족합니다");
          }
          enterWaitConfirm();  // 잔여 pR 허가 폐기 후 대기
          SLOG("➡ DSP_COMPLETE");
          break;
        }
      }
      vTaskDelay(pdMS_TO_TICKS(10));
      
    }
  }
}

// ===== Part 2: 헬퍼 함수, handleClient(), setup(), loop() =====

// ── homing ───────────────────────────────────────────────────
void doHoming() {
  pinMode(LIMIT_PIN, INPUT);   // 외부 6.8kΩ로 3.3V에 풀업했기 때문에 INPUT
  uint32_t stepCount = 0;
  while (!homeTriggered()) {   // 트리거될 때까지 이동
    if (g_emergencyStopRequested) {
      digitalWrite(EN_PIN, HIGH);
      return;
    }
    digitalWrite(EN_PIN, LOW);
    digitalWrite(DIR_PIN, HIGH);
    stepPulse();
    // 긴 홈 이동 중 hang 오탐 방지 + 실제 정지 시 WDT 발화
    if ((++stepCount & 0xFF) == 0) taskWdtKick();
  }
  digitalWrite(EN_PIN, HIGH);
  delay(200);
  taskWdtKick();
  g_absSteps = 0;   // ★ 홈 기준 0
}

// ── 스텝 구동 ───────────────────────────────────────────────
void moveSteps(uint32_t steps, bool forward) {
  digitalWrite(EN_PIN, LOW);
  digitalWrite(DIR_PIN, forward?LOW:HIGH);
  for (uint32_t i=0;i<steps;i++) {
    if (g_emergencyStopRequested) break;
    stepPulse();
    if (forward) g_absSteps++;
    else if (g_absSteps > 0) g_absSteps--;  // 0 미만 방지
    if ((i & 0xFF) == 0) taskWdtKick();
  }

  digitalWrite(EN_PIN, HIGH);
}

// 홈 복귀 없이 현재 절대 위치에서 목표 스텝으로 이동 (나눠담기 연속 이동용)
void moveToAbsoluteSteps(uint32_t targetSteps) {
  int32_t cur = g_absSteps;
  int32_t tgt = (int32_t)targetSteps;
  if (cur == tgt) return;
  if (cur > tgt) {
    moveSteps((uint32_t)(cur - tgt), false);
  } else {
    moveSteps((uint32_t)(tgt - cur), true);
  }
}

// ── 펄스 ────────────────────────────────────────────────────
inline void stepPulse() {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_US);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(STEP_US);
}





// ── DRV8871 펌프 듀티 (0.0~1.0): 방향에 따라 IN1 또는 IN2에 PWM ─────────────
void pumpSetDuty(float duty01) {
  if (duty01 < 0.0f) duty01 = 0.0f;
  if (duty01 > 1.0f) duty01 = 1.0f;

  uint8_t pwmVal = (uint8_t)(duty01 * 255.0f + 0.5f);

  if (g_pumpDir == PUMP_FORWARD) {
    digitalWrite(PUMP_IN2, LOW);
    analogWrite(PUMP_IN1, pwmVal);
    analogWrite(PUMP_IN2, 0);
  } else if (g_pumpDir == PUMP_REVERSE) {
    digitalWrite(PUMP_IN1, LOW);
    analogWrite(PUMP_IN2, pwmVal);
    analogWrite(PUMP_IN1, 0);
  } else {
    analogWrite(PUMP_IN1, 0);
    analogWrite(PUMP_IN2, 0);
    digitalWrite(PUMP_IN1, LOW);
    digitalWrite(PUMP_IN2, LOW);
  }
}

void pumpForwardAtDuty(float duty01) {
  g_bbPauseFsFlush = true;  // 펌프 ON 전 FS flush 차단
  g_pumpDir = PUMP_REVERSE;
  pumpSetDuty(duty01);
}

void pumpOn() {
  pumpForwardAtDuty(g_manualPumpDuty);  // 수동(pS): 청소용 속도
  g_manualPumpDeadlineMs = millis() + MANUAL_PUMP_MAX_MS;
}

void pumpReverse() {
  g_bbPauseFsFlush = true;
  g_pumpDir = PUMP_FORWARD;
  pumpSetDuty(g_manualPumpDuty);        // 수동 역방향도 동일
  g_manualPumpDeadlineMs = millis() + MANUAL_PUMP_MAX_MS;
}

void pumpOff() {
  g_pumpDir = PUMP_STOPPED;
  analogWrite(PUMP_IN1, 0);
  analogWrite(PUMP_IN2, 0);
  digitalWrite(PUMP_IN1, LOW);
  digitalWrite(PUMP_IN2, LOW);
  g_manualPumpDeadlineMs = 0;
  g_bbPauseFsFlush = false;
  bbFlushPending(true);  // 분주 중 버퍼링된 로그를 펌프 OFF 직후 기록
}

// hmiTask가 doHoming/moveSteps로 막힌 동안 쌓인 pS/pI 등 잔여 바이트 폐기
void flushNextionRxAfterMotion() {
  int n = 0;
  while (nextion.available()) {
    (void)nextion.read();
    n++;
  }
  inputBuffer = "";
  ffCount = 0;
  if (n > 0) {
    WLOGF("🧹 이동/TARE 후 Nextion RX %d바이트 폐기 (잔여 pS/pI 방지)\n", n);
  }
}

bool canAcceptManualPumpCommand() {
  // 자동 분주 상태머신 진행 중에는 수동 연속펌프 금지
  if (dspState != DSP_IDLE && dspState != DSP_WAIT_CONFIRM) {
    return false;
  }
  return true;
}

void serviceManualPumpWatchdog() {
  unsigned long deadline = g_manualPumpDeadlineMs;
  if (deadline == 0) return;
  // 자동 분주 중에는 수동 데드라인을 폐기 (분주 펌프를 끊지 않음)
  if (dspState != DSP_IDLE && dspState != DSP_WAIT_CONFIRM) {
    g_manualPumpDeadlineMs = 0;
    return;
  }
  if ((long)(millis() - deadline) >= 0) {
    SLOG("⚠ 수동펌프(pS) 최대시간 초과 → 강제 정지");
    pumpOff();
  }
}

// HMI pEMERGENCY: 펌프·스텝모터 즉시 정지 후 분주 태스크가 완료 처리
void triggerEmergencyStop() {
  pumpOff();
  digitalWrite(EN_PIN, HIGH);
  if (dspState == DSP_IDLE || dspState == DSP_WAIT_CONFIRM) {
    SLOG("🚨 비상정지 (대기 중 — 펌프·모터만 정지)");
    return;
  }
  g_emergencyStopRequested = true;
  SLOG("🚨 비상정지 트리거 (펌프·모터 OFF, 작업 완료 처리 예정)");
}

// ── 펌프를 지정 시간(ms) 동안 구동 ─────────────────────────────────────────
void runPumpForMs(uint32_t ms) {
  pumpForwardAtDuty(g_pumpDuty);  // 캘리브레이션: 분주 속도

  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    taskWdtKick();
    vTaskDelay(pdMS_TO_TICKS(10)); // 다른 태스크에 양보
  }

  pumpOff();                    // ★ 끄기

  // 시럽이 다 떨어질 시간 1초 확보
  vTaskDelay(pdMS_TO_TICKS(1000));
}

// ── EEPROM 유틸 ────────────────────────────────────────────
void saveNetworkCredentials(const String &ssid,const String &pass){
  for(int i=0;i<32;i++){
    EEPROM.write(ADDR_SSID+i,     i<ssid.length()?ssid[i]:0);
    EEPROM.write(ADDR_PASSWORD+i, i<pass.length()?pass[i]:0);
  }
  EEPROM.write(ADDR_FLAG, VALID_FLAG);
  EEPROM.commit();
}
bool loadNetworkCredentials(String &ssid,String &pass){
  if(EEPROM.read(ADDR_FLAG)!=VALID_FLAG) return false;
  char s[33],p[33];
  for(int i=0;i<32;i++){ s[i]=EEPROM.read(ADDR_SSID+i); p[i]=EEPROM.read(ADDR_PASSWORD+i); }
  s[32]=p[32]=0; ssid=String(s); ssid.trim(); pass=String(p); pass.trim();
  return true;
}
void saveFlagsToEEPROM(){
  EEPROM.put(ADDR_VOLUME, volumeFlag);
  EEPROM.put(ADDR_MARGIN, marginFlag);

  EEPROM.put(ADDR_PUMP_DUTY, g_pumpDuty);
  EEPROM.put(ADDR_MANUAL_PUMP_DUTY, g_manualPumpDuty);
    // ★ 새로 추가: 병별 최대 분주량 저장
  EEPROM.put(ADDR_MAX30, maxBottle30);
  EEPROM.put(ADDR_MAX60, maxBottle60);
  EEPROM.put(ADDR_MAX100, maxBottle100);
  EEPROM.put(ADDR_CAL_100ML, g_cal_100ml);
  EEPROM.put(ADDR_CAL_60ML,  g_cal_60ml);
  EEPROM.put(ADDR_CAL_30ML,  g_cal_30ml);

  uint8_t splitFlag = g_splitDispenseEnabled ? 1 : 0;
  EEPROM.write(ADDR_SPLIT_DIST, splitFlag);
  EEPROM.write(ADDR_SPLIT_DIST + 1, SPLIT_DIST_VALID);

  EEPROM.write(ADDR_MARGIN_MODE_ML, g_marginModeMl ? 1 : 0);
  EEPROM.write(ADDR_MARGIN_MODE_PCT, g_marginModePercent ? 1 : 0);
  EEPROM.write(ADDR_MARGIN_MODE_FLAG, MARGIN_MODE_VALID);

  EEPROM.put(ADDR_SPLIT_EXC_START, g_splitExceptionStart);
  EEPROM.put(ADDR_SPLIT_EXC_END, g_splitExceptionEnd);
  EEPROM.write(ADDR_SPLIT_EXC_FLAG, SPLIT_EXC_VALID);

  EEPROM.write(ADDR_RX_CHECK, g_prescriptionConfirmCheck ? 1 : 0);
  EEPROM.write(ADDR_RX_CHECK_FLAG, RX_CHECK_VALID);

  EEPROM.write(ADDR_STANDBY_POS, g_standbyAtManualPos ? 1 : 0);
  EEPROM.write(ADDR_STANDBY_POS_FLAG, STANDBY_POS_VALID);

  EEPROM.write(ADDR_VOL_SYNC, g_volumeCalSync ? 1 : 0);
  EEPROM.write(ADDR_VOL_SYNC_FLAG, VOL_SYNC_VALID);

  EEPROM.write(ADDR_BOTTLE_AUTO, g_bottleAutoAdvance ? 1 : 0);
  EEPROM.write(ADDR_BOTTLE_AUTO_FLAG, BOTTLE_AUTO_VALID);

  EEPROM.put(ADDR_BOTTLE_THRESH, g_bottlePresentMm);
  EEPROM.write(ADDR_BOTTLE_THRESH_FLAG, BOTTLE_THRESH_VALID);

  EEPROM.write(ADDR_PUMP_Q5_PCT, g_pumpDutyQ5Pct);
  EEPROM.write(ADDR_PUMP_Q5_PCT_FLAG, PUMP_Q5_PCT_VALID);

  EEPROM.commit();
}
void loadFlagsFromEEPROM(){
  EEPROM.get(ADDR_VOLUME,  volumeFlag);
  EEPROM.get(ADDR_MARGIN,  marginFlag);

  EEPROM.get(ADDR_PUMP_DUTY, g_pumpDuty);   // ★ 듀티 로드
  EEPROM.get(ADDR_MANUAL_PUMP_DUTY, g_manualPumpDuty);

  // ★ 새로 추가: 병별 최대 분주량 로드
  EEPROM.get(ADDR_MAX30, maxBottle30);
  EEPROM.get(ADDR_MAX60, maxBottle60);
  EEPROM.get(ADDR_MAX100, maxBottle100);
  EEPROM.get(ADDR_CAL_100ML, g_cal_100ml);
  EEPROM.get(ADDR_CAL_60ML,  g_cal_60ml);
  EEPROM.get(ADDR_CAL_30ML,  g_cal_30ml);

  if (g_cal_100ml < 50 || g_cal_100ml > 200) g_cal_100ml = 100;
  if (g_cal_60ml  < 30 || g_cal_60ml  > 120) g_cal_60ml  = 60;
  if (g_cal_30ml  < 10 || g_cal_30ml  > 80 ) g_cal_30ml  = 30;

  g_per_ml_100 = g_cal_100ml / 100.0f;
  g_per_ml_60  = g_cal_60ml  / 60.0f;
  g_per_ml_30  = g_cal_30ml  / 30.0f;

  // ★ 듀티 값 검증
  if (g_pumpDuty < 0.1f || g_pumpDuty > 1.0f) {
    g_pumpDuty = 1.0f;
  }
  if (g_manualPumpDuty < 0.1f || g_manualPumpDuty > 1.0f) {
    g_manualPumpDuty = PUMP_DUTY_Q4;
  }

  // ★ 병 최대값 검증 (EEPROM 초기 쓰레기 값 방지)
  if (maxBottle30 < 1 || maxBottle30 > 100) {
    maxBottle30 = 30;
  }
  if (maxBottle60 <= maxBottle30 || maxBottle60 > 100) {
    maxBottle60 = 60;
  }
  if (maxBottle100 <= maxBottle60 || maxBottle100 > 150) {
    maxBottle100 = 100;
  }

  if (EEPROM.read(ADDR_SPLIT_DIST + 1) == SPLIT_DIST_VALID) {
    g_splitDispenseEnabled = (EEPROM.read(ADDR_SPLIT_DIST) != 0);
  } else {
    g_splitDispenseEnabled = false;
  }

  if (EEPROM.read(ADDR_MARGIN_MODE_FLAG) == MARGIN_MODE_VALID) {
    g_marginModeMl = EEPROM.read(ADDR_MARGIN_MODE_ML) ? 1 : 0;
    g_marginModePercent = EEPROM.read(ADDR_MARGIN_MODE_PCT) ? 1 : 0;
    if (g_marginModePercent) g_marginModeMl = 0;
    else if (!g_marginModeMl) g_marginModeMl = 1;  // 둘 다 0이면 mL 기본
  } else {
    g_marginModeMl = 1;
    g_marginModePercent = 0;
  }

  if (EEPROM.read(ADDR_SPLIT_EXC_FLAG) == SPLIT_EXC_VALID) {
    EEPROM.get(ADDR_SPLIT_EXC_START, g_splitExceptionStart);
    EEPROM.get(ADDR_SPLIT_EXC_END, g_splitExceptionEnd);
    if (g_splitExceptionStart < 0) g_splitExceptionStart = 0;
    if (g_splitExceptionEnd < 0) g_splitExceptionEnd = 0;
    if (g_splitExceptionStart > 5000) g_splitExceptionStart = 0;
    if (g_splitExceptionEnd > 5000) g_splitExceptionEnd = 0;
  } else {
    g_splitExceptionStart = 0;
    g_splitExceptionEnd = 0;
  }

  if (EEPROM.read(ADDR_RX_CHECK_FLAG) == RX_CHECK_VALID) {
    g_prescriptionConfirmCheck = (EEPROM.read(ADDR_RX_CHECK) != 0);
  } else {
    g_prescriptionConfirmCheck = false;  // 기본: 기존 즉시시작
  }

  if (EEPROM.read(ADDR_STANDBY_POS_FLAG) == STANDBY_POS_VALID) {
    g_standbyAtManualPos = (EEPROM.read(ADDR_STANDBY_POS) != 0);
  } else {
    g_standbyAtManualPos = false;  // 기본: home 대기
  }

  if (EEPROM.read(ADDR_VOL_SYNC_FLAG) == VOL_SYNC_VALID) {
    g_volumeCalSync = (EEPROM.read(ADDR_VOL_SYNC) != 0);
  } else {
    g_volumeCalSync = false;  // 기본: 병별 용량설정
  }

  if (EEPROM.read(ADDR_BOTTLE_AUTO_FLAG) == BOTTLE_AUTO_VALID) {
    g_bottleAutoAdvance = (EEPROM.read(ADDR_BOTTLE_AUTO) != 0);
  } else {
    g_bottleAutoAdvance = false;  // 기본: pR 확인 후 진행
  }

  WLOGF("📥 CAL load: 30=%d 60=%d 100=%d | g/ml60=%.4f | sync=%d\n",
        g_cal_30ml, g_cal_60ml, g_cal_100ml, (double)g_per_ml_60,
        (int)g_volumeCalSync);

  if (EEPROM.read(ADDR_BOTTLE_THRESH_FLAG) == BOTTLE_THRESH_VALID) {
    int thr = BOTTLE_PRESENT_MM_DEFAULT;
    EEPROM.get(ADDR_BOTTLE_THRESH, thr);
    if (thr < 1 || thr > 500) thr = BOTTLE_PRESENT_MM_DEFAULT;
    g_bottlePresentMm = thr;
  } else {
    g_bottlePresentMm = BOTTLE_PRESENT_MM_DEFAULT;
  }
  WLOGF("📏 시럽병 TOF 역치: %d mm\n", g_bottlePresentMm);

  if (EEPROM.read(ADDR_PUMP_Q5_PCT_FLAG) == PUMP_Q5_PCT_VALID) {
    uint8_t pct = EEPROM.read(ADDR_PUMP_Q5_PCT);
    if (pct < 1 || pct > 100) pct = PUMP_DUTY_Q5_PCT_DEFAULT;
    g_pumpDutyQ5Pct = pct;
    g_pumpDutyQ5 = (float)g_pumpDutyQ5Pct / 100.0f;
    WLOGF("⚙️ 5단계 펌프속도(EEPROM): %d%% (duty=%.2f)\n",
                  (int)g_pumpDutyQ5Pct, (double)g_pumpDutyQ5);
  } else {
    // 저장값 없음 → 코드 기본 Q5
    g_pumpDutyQ5Pct = PUMP_DUTY_Q5_PCT_DEFAULT;
    g_pumpDutyQ5 = PUMP_DUTY_Q5_DEFAULT;
    WLOGF("⚙️ 5단계 펌프속도(기본 Q5): %d%% (duty=%.2f)\n",
                  (int)g_pumpDutyQ5Pct, (double)g_pumpDutyQ5);
  }
}

// 나눠담기 HMI 동기화
// HMI 페이지 objname 은 "distriubution"(오타). 체크박스는 전역 cSplit.
void sendSplitDistModeToHMI() {
  const int splitVal = g_splitDispenseEnabled ? 1 : 0;
  const String page = String(HMI_PAGE_DISTRIBUTION);
  // 전역 컴포넌트는 페이지 접두사로만 갱신 (bare c0.val 금지)
  sendToNextion(page + ".cSplit.val=" + String(splitVal));
  if (g_currentPage == HMI_PAGE_DISTRIBUTION) {
    sendToNextion("cSplit.val=" + String(splitVal));
  }
  if (!g_splitDispenseEnabled) {
    sendToNextion("dist.sw0.val=0");
  }
  WLOGF("📺 HMI 나눠담기: %s.cSplit.val=%d\n", HMI_PAGE_DISTRIBUTION, splitVal);

  sendToNextion(page + ".n0.val=" + String(g_splitExceptionStart));
  sendToNextion(page + ".n1.val=" + String(g_splitExceptionEnd));
  if (g_currentPage == HMI_PAGE_DISTRIBUTION) {
    sendToNextion("n0.val=" + String(g_splitExceptionStart));
    sendToNextion("n1.val=" + String(g_splitExceptionEnd));
  }
  WLOGF("📺 HMI 나눠담기 제외구간: %d~%d mL\n",
                g_splitExceptionStart, g_splitExceptionEnd);
}

// vol 페이지 진입 시 HMI가 pVOL 전송 → 듀얼버튼 표시 동기화
// ※ click btX,1은 "값 설정"이 아니라 "한 번 누르기(토글)"라서, 버튼 상태가
//   유지된 채 재진입하거나 pVOL이 중복 수신되면 켜진 버튼이 도로 꺼진다.
//   그래서 .val 직접 대입으로 멱등하게 동기화한다 (이벤트도 발생하지 않음).
void sendMarginModeToHMI() {
  // vol 페이지가 활성일 때만 유효 (페이지 접두사 불가)
  sendToNextion("n1.val=" + String(marginFlag));
  if (g_marginModePercent) {
    sendToNextion("bt0.val=0");
    sendToNextion("bt1.val=1");
    WLOGF("📺 HMI 덤모드: %% → bt1.val=1 (값=%d)\n", marginFlag);
  } else {
    sendToNextion("bt0.val=1");
    sendToNextion("bt1.val=0");
    WLOGF("📺 HMI 덤모드: mL → bt0.val=1 (값=%d)\n", marginFlag);
  }
}


// ── 헬퍼 ───────────────────────────────────────────────────
String getMacAddressString(){
  uint8_t mac[6]; WiFi.macAddress(mac);
  char buf[18];
  sprintf(buf,"%02X:%02X:%02X:%02X:%02X:%02X",
          mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
  return String(buf);
}
void sendToNextion(const String &cmd)
{
  if (g_hmiUploadInProgress) return;

  if (xSemaphoreTakeRecursive(nextionMutex, portMAX_DELAY) == pdTRUE)
  {
    nextion.print(cmd);
    nextion.write(0xFF);
    nextion.write(0xFF);
    nextion.write(0xFF);

    xSemaphoreGiveRecursive(nextionMutex);
  }
}

// 여러 명령을 한 버퍼에 모아 뮤텍스 1회로 전송 (명령마다 뮤텍스를 잡으면 지연이 커짐)
void appendNextionCmd(String &out, const String &cmd)
{
  out += cmd;
  out += (char)0xFF;
  out += (char)0xFF;
  out += (char)0xFF;
}

void sendToNextionBatch(const String &payload)
{
  if (g_hmiUploadInProgress || payload.length() == 0) return;

  if (xSemaphoreTakeRecursive(nextionMutex, portMAX_DELAY) == pdTRUE)
  {
    nextion.write((const uint8_t*)payload.c_str(), payload.length());
    xSemaphoreGiveRecursive(nextionMutex);
  }
}

// 현재 baud로 HMI와 실제 통신이 되는지 확인.
// 성공 응답(0x01 FF FF FF) 또는 get 결과(0x71 + 4바이트 + FF FF FF) 수신 시 정상 판정.
static bool nextionAckAlive(uint32_t timeoutMs)
{
  drainNextionRx();
  nextionSendCmdRaw("bkcmd=3");
  nextionSendCmdRaw("get 1");

  uint8_t prefix = 0;     // 0x01 또는 0x71
  int payloadLeft = 0;
  int ffSeen = 0;

  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (nextion.available()) {
      uint8_t b = nextion.read();

      if (prefix == 0) {
        if (b == 0x01 || b == 0x71) {
          prefix = b;
          payloadLeft = (b == 0x71) ? 4 : 0;
          ffSeen = 0;
        }
        continue;
      }

      if (payloadLeft > 0) {
        payloadLeft--;
        continue;
      }

      if (b == 0xFF) {
        if (++ffSeen == 3) return true;
      } else {
        prefix = (b == 0x01 || b == 0x71) ? b : 0;
        payloadLeft = (b == 0x71) ? 4 : 0;
        ffSeen = 0;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return false;
}

// 평상시 통신 속도를 NEXTION_BAUD_RUNTIME으로 올린다.
// baud 명령은 휘발성이라 HMI 재부팅 시 9600으로 돌아가고, 실패하면 그대로 9600 유지.
bool tryUpgradeNextionBaud()
{
  if (NEXTION_BAUD_RUNTIME == NEXTION_BAUD_NORMAL) return false;

  bool ok = false;
  if (xSemaphoreTakeRecursive(nextionMutex, pdMS_TO_TICKS(3000)) != pdTRUE) {
    SLOG("⚠ HMI baud 상향: 뮤텍스 실패");
    return false;
  }

  // ESP32만 재부팅되어 HMI가 이미 고속인 경우도 있으므로 양쪽 baud를 모두 확인
  nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
  vTaskDelay(pdMS_TO_TICKS(50));
  drainNextionRx();
  nextionSendCmdRaw("baud=" + String(NEXTION_BAUD_RUNTIME));
  nextion.flush();
  vTaskDelay(pdMS_TO_TICKS(80));

  nextion.updateBaudRate(NEXTION_BAUD_RUNTIME);
  vTaskDelay(pdMS_TO_TICKS(80));
  drainNextionRx();

  if (nextionAckAlive(400)) {
    g_nextionBaud = NEXTION_BAUD_RUNTIME;
    ok = true;
    WLOGF("✅ HMI 통신 속도 %u bps\n", (unsigned)NEXTION_BAUD_RUNTIME);
  } else {
    // 응답이 없으면 HMI가 이미 고속으로 바뀌었을 수도 있으므로
    // 고속 쪽에서 9600 복귀 명령을 보낸 뒤 기본 속도로 내려온다.
    nextionSendCmdRaw("baud=" + String(NEXTION_BAUD_NORMAL));
    nextion.flush();
    vTaskDelay(pdMS_TO_TICKS(80));
    nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
    g_nextionBaud = NEXTION_BAUD_NORMAL;
    vTaskDelay(pdMS_TO_TICKS(50));
    drainNextionRx();
    WLOGF("ℹ️ HMI 통신 속도 상향 실패 → %u bps 유지\n",
                  (unsigned)NEXTION_BAUD_NORMAL);
  }

  nextionSendCmdRaw("bkcmd=0");   // 확인용 응답 끄기 (RX 잡음 방지)
  vTaskDelay(pdMS_TO_TICKS(20));
  drainNextionRx();

  xSemaphoreGiveRecursive(nextionMutex);
  return ok;
}

// LCD OTA 등 9600을 전제로 하는 작업 전에 HMI/ESP32 양쪽을 기본 속도로 되돌린다.
void restoreNextionBaudNormal()
{
  if (g_nextionBaud == NEXTION_BAUD_NORMAL) return;

  nextionSendCmdRaw("baud=" + String(NEXTION_BAUD_NORMAL));
  nextion.flush();
  vTaskDelay(pdMS_TO_TICKS(80));
  nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
  g_nextionBaud = NEXTION_BAUD_NORMAL;
  vTaskDelay(pdMS_TO_TICKS(50));
  drainNextionRx();
  SLOG("↩️ HMI 통신 속도 9600 복귀");
}

void saveHmiVersionToEEPROM(const String &ver) {
  String v = ver;
  v.trim();
  if (v.length() == 0) v = HMI_VERSION_DEFAULT;
  if (v.length() > HMI_VER_MAX_LEN) v = v.substring(0, HMI_VER_MAX_LEN);

  EEPROM.write(ADDR_HMI_VER_FLAG, HMI_VER_VALID_FLAG);
  for (int i = 0; i < HMI_VER_MAX_LEN; i++) {
    EEPROM.write(ADDR_HMI_VER + i, i < (int)v.length() ? v[i] : 0);
  }
  EEPROM.commit();
  g_hmiVersion = v;
  SLOG("💾 HMI 버전 EEPROM 저장: " + g_hmiVersion);
}

void loadHmiVersionFromEEPROM() {
  if (EEPROM.read(ADDR_HMI_VER_FLAG) != HMI_VER_VALID_FLAG) {
    g_hmiVersion = HMI_VERSION_DEFAULT;
    SLOG("📭 HMI 버전 EEPROM 없음 → 기본값 " + g_hmiVersion);
    return;
  }
  char buf[HMI_VER_MAX_LEN + 1];
  for (int i = 0; i < HMI_VER_MAX_LEN; i++) {
    buf[i] = (char)EEPROM.read(ADDR_HMI_VER + i);
  }
  buf[HMI_VER_MAX_LEN] = 0;
  String v = String(buf);
  v.trim();
  g_hmiVersion = (v.length() > 0) ? v : HMI_VERSION_DEFAULT;
  SLOG("📥 HMI 버전 로드: " + g_hmiVersion);
  // 버전 폴링(/version)은 로그하지 않음 — 부팅 시 1회만 요약
  SLOG("📋 버전: FW=" + String(FIRMWARE_VERSION) + " HMI=" + g_hmiVersion);
}

void saveHmiUploadBaudToEEPROM(uint32_t baud) {
  EEPROM.write(ADDR_HMI_BAUD_FLAG, HMI_BAUD_VALID_FLAG);
  EEPROM.put(ADDR_HMI_BAUD, baud);
  EEPROM.commit();
  WLOGF("💾 HMI OTA baud 저장: %u\n", (unsigned)baud);
}

uint32_t loadHmiUploadBaudFromEEPROM() {
  if (EEPROM.read(ADDR_HMI_BAUD_FLAG) != HMI_BAUD_VALID_FLAG) return 0;
  uint32_t baud = 0;
  EEPROM.get(ADDR_HMI_BAUD, baud);
  switch (baud) {
    case 9600: case 57600: case 115200: case 230400: case 256000: case 512000:
      return baud;
    default:
      return 0;
  }
}

#define COMPLETE_T0_MAX_CHARS 18
#define COMPLETE_T1_MAX_CHARS 18

static int utf8CharBytesAt(const String &s, unsigned idx) {
  if (idx >= s.length()) return 0;
  uint8_t c = (uint8_t)s[idx];
  if ((c & 0x80) == 0) return 1;
  if ((c & 0xE0) == 0xC0) return 2;
  if ((c & 0xF0) == 0xE0) return 3;
  if ((c & 0xF8) == 0xF0) return 4;
  return 1;
}

static String escapeNextionQuoted(const String &text) {
  String r;
  r.reserve(text.length() + 8);
  for (unsigned i = 0; i < text.length(); i++) {
    char c = text[i];
    if (c == '"') r += "\\\"";
    else if (c == '\\') r += "\\\\";
    else r += c;
  }
  return r;
}

static void splitUtf8HeadTail(const String &text, int maxChars, String &head, String &tail) {
  head = "";
  tail = "";
  int col = 0;
  for (unsigned i = 0; i < text.length(); ) {
    int n = utf8CharBytesAt(text, i);
    if (n <= 0) break;
    if (col < maxChars) {
      head += text.substring(i, i + (unsigned)n);
    } else {
      tail = text.substring(i);
      return;
    }
    i += (unsigned)n;
    col++;
  }
}

// 18자 초과 시 앞부분→t0, 나머지→t4
void sendCompleteT0Text(const String &msg) {
  if (msg.length() == 0) {
    sendToNextion("complete.t0.txt=\"\"");
    sendToNextion("complete.t4.txt=\"\"");
    return;
  }
  String line1, line2;
  splitUtf8HeadTail(msg, COMPLETE_T0_MAX_CHARS, line1, line2);
  sendToNextion("complete.t0.txt=\"" + escapeNextionQuoted(line1) + "\"");
  sendToNextion("complete.t4.txt=\"" + escapeNextionQuoted(line2) + "\"");
}

// 정상 분주 완료: t0=작업 정보, t4=고정 안내 문구
void sendCompleteJobDoneText(const String &jobMsg) {
  String line1, unused;
  splitUtf8HeadTail(jobMsg, COMPLETE_T0_MAX_CHARS, line1, unused);
  sendToNextion("complete.t0.txt=\"" + escapeNextionQuoted(line1) + "\"");
  sendToNextion("complete.t4.txt=\"" + escapeNextionQuoted("의 분주가 완료되었습니다") + "\"");
}

// 18자 초과 시 앞부분→t1, 나머지→t3
void sendCompleteT1Text(const String &msg) {
  if (msg.length() == 0) {
    sendToNextion("complete.t1.txt=\"\"");
    sendToNextion("complete.t3.txt=\"\"");
    return;
  }
  String line1, line2;
  splitUtf8HeadTail(msg, COMPLETE_T1_MAX_CHARS, line1, line2);
  sendToNextion("complete.t1.txt=\"" + escapeNextionQuoted(line1) + "\"");
  sendToNextion("complete.t3.txt=\"" + escapeNextionQuoted(line2) + "\"");
}

// pQ1(빠름)→r0 … pQ5(느림)→r4
// speed 페이지 진입 시 HMI가 pSPEED 전송 → click으로 Press 이벤트 실행(라디오 표시 동기화)
static int dutyToPumpSpeedLevel(float duty) {
  // Q5는 사용자 설정값이라 가장 가까운 단계 선택
  const float levels[5] = {
    PUMP_DUTY_Q1, PUMP_DUTY_Q2, PUMP_DUTY_Q3, PUMP_DUTY_Q4, g_pumpDutyQ5
  };
  int best = 1;
  float bestDiff = fabsf(duty - levels[0]);
  for (int i = 1; i < 5; i++) {
    float d = fabsf(duty - levels[i]);
    if (d < bestDiff) {
      bestDiff = d;
      best = i + 1;
    }
  }
  return best;
}

static int getPumpSpeedLevel() {
  return dutyToPumpSpeedLevel(g_pumpDuty);
}

static int getManualPumpSpeedLevel() {
  return dutyToPumpSpeedLevel(g_manualPumpDuty);
}

void sendPumpQ5PctToHMI() {
  sendToNextion("speed.n0.val=" + String((int)g_pumpDutyQ5Pct));
  if (g_currentPage == "speed") {
    sendToNextion("n0.val=" + String((int)g_pumpDutyQ5Pct));
  }
  WLOGF("📺 HMI 5단계 펌프속도: speed.n0.val=%d\n", (int)g_pumpDutyQ5Pct);
}

void sendPumpSpeedToHMI() {
  int level = getPumpSpeedLevel();
  int radioIdx = level - 1;
  // speed 페이지가 활성일 때만 유효 (페이지 접두사 불가)
  sendToNextion("click r" + String(radioIdx) + ",1");
  sendPumpQ5PctToHMI();
  WLOGF("📺 HMI 펌프속도: Q%d → click r%d,1 (duty=%.2f)\n",
                level, radioIdx, (double)g_pumpDuty);
}

// MSPEED 페이지 진입 시 HMI가 pMSPEED 전송 → click으로 라디오 표시 동기화
void sendManualPumpSpeedToHMI() {
  int level = getManualPumpSpeedLevel();
  int radioIdx = level - 1;
  sendToNextion("click r" + String(radioIdx) + ",1");
  WLOGF("📺 HMI 수동펌프속도: MQ%d → click r%d,1 (duty=%.2f)\n",
                level, radioIdx, (double)g_manualPumpDuty);
}

void jogTask(void* pvParameters) {
  for (;;) {
    // 분주 중이면 조그 금지
    if (!(dspState == DSP_IDLE || dspState == DSP_WAIT_CONFIRM)) {
      g_jogDir = 0;
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    if (g_jogDir == 0) {      // 버튼 안 눌림
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    // 조그 시작
    bool forward = (g_jogDir == 1);
    digitalWrite(EN_PIN, LOW);
    digitalWrite(DIR_PIN, forward ? LOW : HIGH);

    uint16_t us = JOG_US_START;   // 부드럽게 출발(가속 램프)
    uint32_t cnt = 0;

    // 버튼을 누르는 동안 연속 펄스 출력
    while (g_jogDir != 0) {
      // 반대방향으로 바뀌면 재설정 위해 빠져나감
      if ((forward && g_jogDir != 1) || (!forward && g_jogDir != 2)) break;

      // 홈쪽으로 갈 때는 센서 안전
      if (!forward && homeTriggered()) break;

      stepPulseJogVariable(us);
      if (forward) g_absSteps++;
      else if (g_absSteps > 0) g_absSteps--;


      // 가속: us를 TARGET까지 서서히 줄임(half-period ↓ → 속도 ↑)
      if (us > JOG_US_TARGET) {
        uint16_t next = us > JOG_ACCEL_PER_STEP ? us - JOG_ACCEL_PER_STEP : JOG_US_TARGET;
        us = (next < JOG_US_TARGET) ? JOG_US_TARGET : next;
      }

      // 다른 태스크에 주기적으로 양보
      if ((++cnt & 0xFF) == 0) vTaskDelay(1);
    }

    // (선택) 부드러운 정지: 버튼에서 손 떼면 잠깐 감속 펄스 몇 개 더
    // for (uint16_t s = 0; s < 100; ++s) {
    //   us += 3; if (us > 900) us = 900;
    //   stepPulseJogVariable(us);
    // }

    digitalWrite(EN_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ── OTA 업데이트 태스크 ────────────────────────────────────────────────────────
void otaUpdateTask(void* pvParameters) {
  String firmwareUrl = *((String*)pvParameters);
  delete (String*)pvParameters;

  // OTA 플래시 기록 중 LittleFS 블랙박스 쓰기 중지
  g_bbSuspendFs = true;
  if (webLogMutex && xSemaphoreTake(webLogMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_bbPendingLen = 0;
    xSemaphoreGive(webLogMutex);
  }

  SLOG("🔄 OTA 업데이트 시작: " + firmwareUrl);

  HTTPClient http;
  http.begin(firmwareUrl);
  http.setTimeout(30000);

  int httpCode = http.GET();
  if (httpCode == HTTP_CODE_OK) {
    int contentLength = http.getSize();
    SLOG("📦 펌웨어 크기: " + String(contentLength) + " bytes");
    otaMessage = "펌웨어 크기: " + String(contentLength) + " bytes";

    if (contentLength <= 0) {
      otaStatus = "failed";
      otaMessage = "펌웨어 크기 알 수 없음";
      SLOG("❌ OTA: Content-Length 없음/비정상");
      http.end();
      g_bbSuspendFs = false;
      vTaskDelete(NULL);
      return;
    }

    // 업데이트 시작
    if (Update.begin((size_t)contentLength)) {
      WiFiClient* stream = http.getStreamPtr();
      size_t written = 0;
      unsigned long lastUiMs = 0;

      while (written < (size_t)contentLength) {
        if (!http.connected() && stream->available() == 0) {
          break;
        }
        size_t available = stream->available();
        if (available) {
          uint8_t buffer[512];
          size_t toRead = available;
          if (toRead > sizeof(buffer)) toRead = sizeof(buffer);
          size_t remain = (size_t)contentLength - written;
          if (toRead > remain) toRead = remain;
          size_t read = stream->readBytes(buffer, toRead);
          if (read == 0) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
          }
          size_t w = Update.write(buffer, read);
          written += w;
          if (w != read) {
            SLOG("❌ OTA write 부족: " + String((unsigned long)w) + "/" + String((unsigned long)read));
            break;
          }

          int newProgress = (int)((written * 100UL) / (size_t)contentLength);
          if (newProgress != otaProgress) {
            otaProgress = newProgress;
            otaMessage = "다운로드 중... " + String(otaProgress) + "%";
            // Nextion 전송은 드물게·짧은 타임아웃만 (재부팅 직전 무한대기 방지)
            unsigned long nowMs = millis();
            if (nowMs - lastUiMs >= 500 || otaProgress == 100) {
              lastUiMs = nowMs;
              if (!g_hmiUploadInProgress && nextionMutex &&
                  xSemaphoreTakeRecursive(nextionMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                String cmd = "update.j0.val=" + String(otaProgress);
                nextion.print(cmd);
                nextion.write(0xFF);
                nextion.write(0xFF);
                nextion.write(0xFF);
                xSemaphoreGiveRecursive(nextionMutex);
              }
            }
            if (otaProgress % 10 == 0 || otaProgress == 100) {
              // Serial만 (LittleFS는 suspend)
              Serial.printf("📊 OTA 진행률: %d%% (%u/%d)\n",
                            otaProgress, (unsigned)written, contentLength);
            }
          }
        } else {
          vTaskDelay(pdMS_TO_TICKS(10));
        }
      }

      bool sizeOk = (written == (size_t)contentLength);
      // evenIfRemaining=false: 미완료면 end 실패. 성공 시 부팅 파티션 전환됨.
      if (sizeOk && Update.end(true)) {
        otaStatus = "installing";
        otaProgress = 100;
        otaMessage = "설치 완료, 재부팅 중...";
        Serial.println("✅ OTA 업데이트 완료! 재부팅합니다...");
        // 재부팅 전에는 sendToNextion/SLOG/LittleFS 금지 — 뮤텍스·플래시에 걸려 restart가 스킵되던 문제 수정
        http.end();
        vTaskDelay(pdMS_TO_TICKS(800));  // PC가 installing 상태를 읽을 짧은 여유
        ESP.restart();
        // 도달하지 않음
      } else {
        Update.abort();
        otaStatus = "failed";
        otaMessage = sizeOk
                         ? ("설치 실패: " + String(Update.errorString()))
                         : ("다운로드 불완전: " + String((unsigned long)written) + "/" + String(contentLength));
        Serial.println(String("❌ OTA 업데이트 실패: ") + otaMessage);
        SLOG(String("❌ OTA 업데이트 실패: ") + otaMessage);
      }
    } else {
      otaStatus = "failed";
      otaMessage = "OTA 시작 실패: 공간 부족";
      SLOG("❌ OTA 시작 실패: 공간 부족");
    }
  } else {
    otaStatus = "failed";
    otaMessage = "다운로드 실패: " + String(httpCode);
    SLOG("❌ 펌웨어 다운로드 실패: " + String(httpCode));
  }

  http.end();
  g_bbSuspendFs = false;
  vTaskDelete(NULL);
}

// ── Nextion/TJC ACK(0x05) 대기. 0x08+offset(v1.2 skip)은 skipTo에 기록 ─────────
bool waitNextionUploadAck(uint32_t timeoutMs, uint32_t *skipTo) {
  if (skipTo) *skipTo = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (nextion.available()) {
      uint8_t b = nextion.read();
      if (b == 0x05) return true;
      if (b == 0x08) {
        uint8_t off[4];
        int got = 0;
        unsigned long t1 = millis();
        while (got < 4 && millis() - t1 < timeoutMs) {
          if (nextion.available()) off[got++] = nextion.read();
          else vTaskDelay(pdMS_TO_TICKS(2));
        }
        if (got == 4 && skipTo) {
          *skipTo = (uint32_t)off[0]
                  | ((uint32_t)off[1] << 8)
                  | ((uint32_t)off[2] << 16)
                  | ((uint32_t)off[3] << 24);
        }
        return true;
      }
      if (b != 0xFF && b != 0x00) {
        WLOGF("📺 ACK 대기 중 바이트: 0x%02X\n", (unsigned)b);
      }
    } else {
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
  return false;
}

void drainNextionRx() {
  while (nextion.available()) nextion.read();
}

void nextionSendCmdRaw(const String &cmd) {
  nextion.print(cmd);
  nextion.write(0xFF);
  nextion.write(0xFF);
  nextion.write(0xFF);
  nextion.flush();
}

void exitNextionReparseMode() {
  nextion.print("DRAKJHSUYDGBNCJHGJKSHBDN");
  nextion.write(0xFF); nextion.write(0xFF); nextion.write(0xFF);
  nextion.flush();
  vTaskDelay(pdMS_TO_TICKS(50));
  drainNextionRx();
}

struct HmiOtaParams {
  String tftUrl;
  String targetVersion;
};

// ── HMI LCD(TFT) OTA: TJC 공식 whmi-wri 프로토콜 ─────────────────────────────
void hmiOtaUpdateTask(void* pvParameters) {
  HmiOtaParams *params = (HmiOtaParams*)pvParameters;
  String tftUrl = params->tftUrl;
  String targetVersion = params->targetVersion;
  delete params;

  SLOG("📺 HMI OTA 시작: " + tftUrl);
  g_hmiUploadInProgress = true;
  hmiOtaStatus = "downloading";
  hmiOtaProgress = 0;
  hmiOtaMessage = "TFT 다운로드 준비...";

  vTaskDelay(pdMS_TO_TICKS(300));

  if (xSemaphoreTakeRecursive(nextionMutex, pdMS_TO_TICKS(5000)) != pdTRUE) {
    hmiOtaStatus = "failed";
    hmiOtaMessage = "Nextion 뮤텍스 획득 실패";
    g_hmiUploadInProgress = false;
    SLOG("❌ HMI OTA: nextionMutex 실패");
    vTaskDelete(NULL);
    return;
  }

  restoreNextionBaudNormal();   // whmi-wri 절차는 9600 기준으로 시작

  HTTPClient http;
  WiFiClientSecure secureClient;
  bool ok = false;
  uint32_t uploadBauds[6];
  size_t baudCount = 0;
  auto addUploadBaud = [&](uint32_t b) {
    for (size_t i = 0; i < baudCount; i++) {
      if (uploadBauds[i] == b) return;
    }
    if (baudCount < (sizeof(uploadBauds) / sizeof(uploadBauds[0]))) {
      uploadBauds[baudCount++] = b;
    }
  };
  uint32_t rememberedBaud = loadHmiUploadBaudFromEEPROM();
  if (rememberedBaud >= NEXTION_BAUD_UPLOAD) addUploadBaud(rememberedBaud);
  addUploadBaud(NEXTION_BAUD_MAX);
  addUploadBaud(NEXTION_BAUD_FAST);
  addUploadBaud(NEXTION_BAUD_UPLOAD);
  addUploadBaud(NEXTION_BAUD_NORMAL);
  WLOGF("📺 HMI OTA baud 후보 %u개", (unsigned)baudCount);
  if (rememberedBaud) WLOGF(" (기억 baud=%u)", (unsigned)rememberedBaud);
  webLogLine();

  http.setTimeout(120000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  hmiOtaMessage = "TFT 다운로드 중...";

  bool useHttps = tftUrl.startsWith("https://");
  bool httpOk = false;
  if (useHttps) {
    secureClient.setInsecure();
    httpOk = http.begin(secureClient, tftUrl);
  } else {
    httpOk = http.begin(tftUrl);
  }

  if (!httpOk) {
    hmiOtaStatus = "failed";
    hmiOtaMessage = useHttps ? "HTTPS begin 실패" : "HTTP begin 실패";
    http.end();
    nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
    xSemaphoreGiveRecursive(nextionMutex);
    g_hmiUploadInProgress = false;
    vTaskDelete(NULL);
    return;
  }

  int httpCode = http.GET();
  if (httpCode != HTTP_CODE_OK && httpCode != HTTP_CODE_PARTIAL_CONTENT) {
    String errName = (httpCode < 0) ? HTTPClient::errorToString(httpCode) : String(httpCode);
    hmiOtaStatus = "failed";
    hmiOtaMessage = "다운로드 실패: HTTP " + String(httpCode) + " (" + errName + ")";
    SLOG("❌ HMI TFT 다운로드 실패: " + hmiOtaMessage);
    http.end();
    nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
    xSemaphoreGiveRecursive(nextionMutex);
    g_hmiUploadInProgress = false;
    vTaskDelete(NULL);
    return;
  }

  int contentLength = http.getSize();
  SLOG("📦 HMI TFT 크기: " + String(contentLength) + " bytes");
  if (contentLength < 4096) {
    hmiOtaStatus = "failed";
    hmiOtaMessage = "TFT 크기 비정상: " + String(contentLength);
    http.end();
    nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
    xSemaphoreGiveRecursive(nextionMutex);
    g_hmiUploadInProgress = false;
    vTaskDelete(NULL);
    return;
  }

  WiFiClient *stream = http.getStreamPtr();
  uint8_t *bufs[2] = {
    (uint8_t*)malloc(NEXTION_UPLOAD_CHUNK),
    (uint8_t*)malloc(NEXTION_UPLOAD_CHUNK)
  };
  if (!bufs[0] || !bufs[1]) {
    free(bufs[0]);
    free(bufs[1]);
    hmiOtaStatus = "failed";
    hmiOtaMessage = "버퍼 할당 실패";
    http.end();
    nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
    xSemaphoreGiveRecursive(nextionMutex);
    g_hmiUploadInProgress = false;
    vTaskDelete(NULL);
    return;
  }

  auto readExactChunk = [&](uint8_t *dst, int chunk) -> bool {
    int got = 0;
    unsigned long readDeadline = millis() + NEXTION_UPLOAD_READ_TIMEOUT_MS;
    while (got < chunk && millis() < readDeadline) {
      if (!http.connected() && !stream->available()) break;
      int n = stream->readBytes(dst + got, chunk - got);
      if (n > 0) got += n;
      else vTaskDelay(pdMS_TO_TICKS(1));
    }
    return got == chunk;
  };

  for (size_t bi = 0; bi < baudCount; bi++) {
    uint32_t uploadBaud = uploadBauds[bi];

    nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
    vTaskDelay(pdMS_TO_TICKS(80));
    exitNextionReparseMode();
    drainNextionRx();
    nextionSendCmdRaw("sleep=0");
    nextionSendCmdRaw("dim=100");
    vTaskDelay(pdMS_TO_TICKS(80));
    drainNextionRx();

    String cmd = "whmi-wri " + String(contentLength) + "," + String(uploadBaud) + ",0";
    hmiOtaMessage = "업로드 시작 (" + cmd + ")";
    SLOG("📺 업로드 명령: " + cmd);
    nextionSendCmdRaw(cmd);

    if (uploadBaud != NEXTION_BAUD_NORMAL) {
      nextion.updateBaudRate(uploadBaud);
      WLOGF("📺 baud %u → %u (즉시)\n",
                    (unsigned)NEXTION_BAUD_NORMAL, (unsigned)uploadBaud);
    }

    uint32_t skipTo = 0;
    if (!waitNextionUploadAck(5000, &skipTo)) {
      hmiOtaMessage = "준비 ACK 없음 (whmi-wri @" + String(uploadBaud) + ")";
      WLOGF("❌ 초기 0x05 없음 @%u\n", (unsigned)uploadBaud);
      http.end();
      if (useHttps) {
        secureClient.setInsecure();
        if (!http.begin(secureClient, tftUrl) || http.GET() != HTTP_CODE_OK) {
          hmiOtaMessage = "재다운로드 실패";
          break;
        }
      } else {
        if (!http.begin(tftUrl) || http.GET() != HTTP_CODE_OK) {
          hmiOtaMessage = "재다운로드 실패";
          break;
        }
      }
      contentLength = http.getSize();
      stream = http.getStreamPtr();
      continue;
    }
    WLOGF("✅ LCD 업로드 준비 ACK @%u\n", (unsigned)uploadBaud);

    hmiOtaStatus = "uploading";
    hmiOtaMessage = "LCD 전송 중... (" + String(uploadBaud) + "bps)";

    int written = 0;
    bool transferOk = true;
    bool partialCorruptRisk = false;
    int active = 0;
    int lens[2] = {0, 0};
    bool havePrefetch = false;

    if (skipTo > 0 && skipTo < (uint32_t)contentLength) {
      WLOGF("⏭ skip offset=%u\n", (unsigned)skipTo);
      int toSkip = (int)skipTo;
      while (toSkip > 0) {
        int n = stream->readBytes(bufs[0], min(toSkip, NEXTION_UPLOAD_CHUNK));
        if (n <= 0) break;
        toSkip -= n;
        written += n;
      }
    }

    if (written < contentLength) {
      int chunk = min(contentLength - written, NEXTION_UPLOAD_CHUNK);
      if (!readExactChunk(bufs[active], chunk)) {
        hmiOtaMessage = "다운로드 중단 (" + String(written) + "/" + String(contentLength) + ")";
        transferOk = false;
      } else {
        lens[active] = chunk;
        havePrefetch = true;
      }
    }

    while (transferOk && written < contentLength && havePrefetch) {
      int sendLen = lens[active];
      size_t sent = nextion.write(bufs[active], sendLen);
      if (sent != (size_t)sendLen) {
        hmiOtaMessage = "UART 송신 부족 @" + String(written);
        transferOk = false;
        partialCorruptRisk = true;
        break;
      }

      int other = 1 - active;
      int afterSend = written + sendLen;
      bool nextReady = false;
      if (afterSend < contentLength) {
        int nextChunk = min(contentLength - afterSend, NEXTION_UPLOAD_CHUNK);
        if (readExactChunk(bufs[other], nextChunk)) {
          lens[other] = nextChunk;
          nextReady = true;
        } else {
          hmiOtaMessage = "다운로드 중단 (" + String(afterSend) + "/" + String(contentLength) + ")";
          transferOk = false;
          partialCorruptRisk = (afterSend > 0);
          nextion.flush();
          break;
        }
      }

      nextion.flush();
      written = afterSend;

      uint32_t ackSkip = 0;
      if (!waitNextionUploadAck(NEXTION_UPLOAD_ACK_TIMEOUT_MS, &ackSkip)) {
        hmiOtaMessage = "전송 ACK 실패 @" + String(written);
        SLOG("❌ 청크 ACK 타임아웃 @ " + String(written));
        transferOk = false;
        partialCorruptRisk = true;
        break;
      }
      if (ackSkip > (uint32_t)written && ackSkip < (uint32_t)contentLength) {
        int discard = (int)ackSkip - written;
        while (discard > 0) {
          int n = stream->readBytes(bufs[0], min(discard, NEXTION_UPLOAD_CHUNK));
          if (n <= 0) break;
          discard -= n;
          written += n;
        }
        havePrefetch = false;
        if (written < contentLength) {
          int chunk = min(contentLength - written, NEXTION_UPLOAD_CHUNK);
          if (!readExactChunk(bufs[active], chunk)) {
            hmiOtaMessage = "다운로드 중단 (" + String(written) + "/" + String(contentLength) + ")";
            transferOk = false;
            partialCorruptRisk = true;
            break;
          }
          lens[active] = chunk;
          havePrefetch = true;
        }
      } else if (written < contentLength) {
        if (!nextReady) {
          transferOk = false;
          partialCorruptRisk = true;
          break;
        }
        active = other;
        havePrefetch = true;
      } else {
        havePrefetch = false;
      }

      int newProgress = (written * 100L) / contentLength;
      if (newProgress != hmiOtaProgress) {
        hmiOtaProgress = newProgress;
        if (hmiOtaProgress % 5 == 0 || hmiOtaProgress == 100) {
          WLOGF("📊 HMI OTA %d%% @%u\n", hmiOtaProgress, (unsigned)uploadBaud);
          hmiOtaMessage = "LCD 전송 중... " + String(hmiOtaProgress) + "% (" + String(uploadBaud) + ")";
        }
      }

      if (NEXTION_UPLOAD_INTERCHUNK_MS > 0) {
        vTaskDelay(pdMS_TO_TICKS(NEXTION_UPLOAD_INTERCHUNK_MS));
      }
    }

    if (transferOk && written >= contentLength) {
      ok = true;
      hmiOtaProgress = 100;
      hmiOtaStatus = "completed";
      hmiOtaMessage = "HMI 업데이트 완료 (" + String(uploadBaud) + "bps)";
      if (targetVersion.length() > 0) saveHmiVersionToEEPROM(targetVersion);
      saveHmiUploadBaudToEEPROM(uploadBaud);
      WLOGF("✅ HMI OTA 완료 @%u bps\n", (unsigned)uploadBaud);
      break;
    }

    if (partialCorruptRisk) {
      hmiOtaMessage = "전송 중단(플래시 손상 가능). SD카드로 display.tft 복구 후 재시도";
      SLOG("❌ 부분 전송 실패 - SD 복구 필요");
      break;
    }
  }

  free(bufs[0]);
  free(bufs[1]);
  http.end();

  nextion.updateBaudRate(NEXTION_BAUD_NORMAL);
  g_nextionBaud = NEXTION_BAUD_NORMAL;
  vTaskDelay(pdMS_TO_TICKS(500));
  drainNextionRx();

  xSemaphoreGiveRecursive(nextionMutex);
  g_hmiUploadInProgress = false;

  if (!ok && hmiOtaStatus != "completed") {
    tryUpgradeNextionBaud();   // 실패 시엔 재부팅하지 않으므로 통신 속도를 다시 올린다
    hmiOtaStatus = "failed";
    if (hmiOtaMessage.length() == 0) hmiOtaMessage = "HMI OTA 실패";
    SLOG("❌ HMI OTA 실패: " + hmiOtaMessage);
    vTaskDelete(NULL);
    return;
  }

  // PC가 /hmi-ota/status 의 completed 를 받을 시간을 준 뒤 ESP 재시작
  // (LCD 플래시 후 UART/페이지 상태 재동기화)
  if (ok && hmiOtaStatus == "completed") {
    hmiOtaMessage = "HMI 업데이트 완료, 재부팅 중...";
    SLOG("✅ HMI OTA 완료 → ESP32 재부팅합니다...");
    vTaskDelay(pdMS_TO_TICKS(4000));  // PC 폴링 주기(~1.5s)보다 여유 있게
    ESP.restart();
  }

  vTaskDelete(NULL);
}



// ── setup() 위쪽에 추가 ────────────────────────────────────────────────
void connectToWiFi() {
  webLogLine();
  SLOG("🚀 WiFi 연결 시도: " + selectedSSID);

  // WiFi 안정화를 위한 설정
  WiFi.persistent(true);  // WiFi 설정을 플래시에 저장
  WiFi.setAutoReconnect(true);  // 자동 재연결 활성화
  WiFi.setSleep(false);  // 전력 절약 모드 비활성화 (안정성 향상)

  // 완전히 연결 해제 후 재시도
  WiFi.disconnect(true, true);
  delay(500);  // 연결 해제 대기 시간 증가
  
  WiFi.mode(WIFI_STA);
  delay(100);
  
  WiFi.begin(selectedSSID.c_str(), wifiPassword.c_str());

  // 연결 대기 (타임아웃 30초로 증가)
  unsigned long t0 = millis();
  int dotCount = 0;
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 30000) {
    vTaskDelay(pdMS_TO_TICKS(500));
    Serial.print(".");
    dotCount++;
    if (dotCount % 10 == 0) {
      webLogLine();
      Serial.print("   상태: ");
      switch(WiFi.status()) {
        case WL_IDLE_STATUS: SLOG("IDLE"); break;
        case WL_NO_SSID_AVAIL: SLOG("SSID 없음"); break;
        case WL_CONNECT_FAILED: SLOG("연결 실패"); break;
        case WL_CONNECTION_LOST: SLOG("연결 끊김"); break;
        case WL_DISCONNECTED: SLOG("연결 해제됨"); break;
        default: SLOG("기타: " + String(WiFi.status())); break;
      }
    }
  }
  webLogLine();

  if (WiFi.status() == WL_CONNECTED) {
    // IP 할당 대기 (추가 안정화)
    delay(1000);
    
    SLOG("✅ 연결 성공, IP: " + WiFi.localIP().toString());
    SLOG("📡 신호 강도: " + String(WiFi.RSSI()) + " dBm");
    SLOG("⏱️ 연결 소요 시간: " + String(millis() - t0) + " ms");
    bbSyncTimeFromNtp();
    
    // IP가 제대로 할당되었는지 확인
    if (WiFi.localIP().toString() != "0.0.0.0") {
      // ← 여기에 EEPROM 저장
      saveNetworkCredentials(selectedSSID, wifiPassword);
      SLOG("💾 SSID·PW를 EEPROM에 저장했습니다");    
      // Nextion에 연결 성공 표시
      sendToNextion("page0.g0.txt=\"Connected to " + selectedSSID + "\"");
      sendToNextion("page0.t8.txt=\"" + WiFi.localIP().toString() + "\"");
      // HTTP 서버 시작
      server.begin();
      SLOG("▶️ HTTP 서버 시작됨");
    } else {
      SLOG("⚠️ IP 할당 실패");
      sendToNextion("page0.g0.txt=\"IP allocation failed\"");
    }
  } else {
    SLOG("❌ 연결 실패");
    Serial.print("   최종 상태: ");
    switch(WiFi.status()) {
      case WL_IDLE_STATUS: SLOG("IDLE"); break;
      case WL_NO_SSID_AVAIL: SLOG("SSID 없음"); break;
      case WL_CONNECT_FAILED: SLOG("연결 실패"); break;
      case WL_CONNECTION_LOST: SLOG("연결 끊김"); break;
      case WL_DISCONNECTED: SLOG("연결 해제됨"); break;
      default: SLOG("기타: " + String(WiFi.status())); break;
    }
    sendToNextion("page0.g0.txt=\"Connection failed\"");
  }
}

// ── HTTP 요청 처리 ─────────────────────────────────────────
void handleClient(WiFiClient &client){
  String req = client.readStringUntil('\r');
  client.read(); req.trim();
  // 연결확인·버전폴링·상태폴링은 로그에 남기지 않음 (문제사항 로그 도배 방지)
  bool quietHttp =
      req.length() == 0 ||
      req.startsWith("GET / ") ||
      req.startsWith("GET /HTTP") ||
      req == "GET /" ||
      req.startsWith("GET /version") ||
      req.startsWith("GET /ota/status") ||
      req.startsWith("GET /hmi-ota/status") ||
      req.startsWith("GET /logs");
  if (!quietHttp) {
    SLOG("🌐 요청: " + req);
  }

  if(req.startsWith("GET / ")){
    String body = "{\"status\":\"ready\",\"mac\":\""+getMacAddressString()+
                  "\",\"ip\":\""+WiFi.localIP().toString()+
                  "\",\"deviceType\":\"시럽조제기(로드셀)\",\"model\":\""+String(FIRMWARE_MODEL)+
                  "\",\"version\":\""+String(FIRMWARE_VERSION)+
                  "\",\"hmi_version\":\""+g_hmiVersion+
                  "\",\"hmi_model\":\""+String(HMI_MODEL)+"\"}";
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: application/json");
    client.print("Content-Length: "); client.println(body.length());
    client.println("Connection: close");
    client.println(); client.print(body);
    client.stop();
    return;
  }

  // ── GET /version 처리 ─────────────────────────────────────────────────────────
  if (req.startsWith("GET /version")) {
    String body = "{\"version\":\"" + String(FIRMWARE_VERSION) +
                  "\",\"model\":\"" + String(FIRMWARE_MODEL) +
                  "\",\"deviceType\":\"시럽조제기(로드셀)\"" +
                  ",\"hmi_version\":\"" + g_hmiVersion +
                  "\",\"hmi_model\":\"" + String(HMI_MODEL) + "\"}";
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: application/json");
    client.print("Content-Length: "); client.println(body.length());
    client.println("Connection: close");
    client.println(); client.print(body);
    client.stop();
    // 버전 폴링은 응답만 — SLOG 하지 않음 (부팅 시 1회 기록됨)
    return;
  }

  // ── GET /logs : plain text (당일 LittleFS + RAM / ?date= / ?tail= / ?meta=1) ──
  if (req.startsWith("GET /logs") &&
      (req.length() <= 9 || req.charAt(9) == ' ' || req.charAt(9) == '?')) {
    String body = webLogBuildResponse(req);
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: text/plain; charset=utf-8");
    client.print("Content-Length: "); client.println(body.length());
    client.println("Connection: close");
    client.println();
    client.print(body);
    client.stop();
    return;
  }

  // ── GET /ota/status 처리 ──────────────────────────────────────────────────────
  if (req.startsWith("GET /ota/status")) {
    String body = "{\"status\":\"" + otaStatus + 
                  "\",\"progress\":" + String(otaProgress) + 
                  ",\"message\":\"" + otaMessage + "\"}";
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: application/json");
    client.print("Content-Length: "); client.println(body.length());
    client.println("Connection: close");
    client.println(); client.print(body);
    client.stop();
    return;
  }

  // ── GET /hmi-ota/status 처리 ──────────────────────────────────────────────────
  if (req.startsWith("GET /hmi-ota/status")) {
    String body = "{\"status\":\"" + hmiOtaStatus +
                  "\",\"progress\":" + String(hmiOtaProgress) +
                  ",\"message\":\"" + hmiOtaMessage +
                  "\",\"hmi_version\":\"" + g_hmiVersion + "\"}";
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: application/json");
    client.print("Content-Length: "); client.println(body.length());
    client.println("Connection: close");
    client.println(); client.print(body);
    client.stop();
    return;
  }

  // ── POST /hmi-ota/start 처리 ──────────────────────────────────────────────────
  if (req.startsWith("POST /hmi-ota/start")) {
    int contentLength = 0;
    while (client.connected()) {
      String h = client.readStringUntil('\r');
      client.read();
      h.trim();
      if (h.length() == 0) break;
      if (h.startsWith("Content-Length:"))
        contentLength = h.substring(15).toInt();
    }

    char body[512];
    int index = 0;
    while (index < contentLength && index < (int)sizeof(body) - 1) {
      if (client.available()) body[index++] = client.read();
    }
    body[index] = '\0';

    StaticJsonDocument<512> doc;
    DeserializationError err = deserializeJson(doc, body);
    if (!err && doc.containsKey("tft_url")) {
      if (g_hmiUploadInProgress || hmiOtaStatus == "downloading" || hmiOtaStatus == "uploading") {
        client.println("HTTP/1.1 409 Conflict");
        client.println("Content-Type: application/json");
        client.println("Connection: close");
        client.println();
        client.print("{\"status\":\"busy\"}");
        client.stop();
        return;
      }
      if (otaStatus == "downloading" || otaStatus == "installing") {
        client.println("HTTP/1.1 409 Conflict");
        client.println("Content-Type: application/json");
        client.println("Connection: close");
        client.println();
        client.print("{\"status\":\"fw_ota_busy\"}");
        client.stop();
        return;
      }

      String tftUrl = doc["tft_url"] | "";
      String targetVersion = doc["version"] | "";
      SLOG("📺 HMI OTA 시작 요청: " + tftUrl + " → " + targetVersion);

      hmiOtaStatus = "downloading";
      hmiOtaProgress = 0;
      hmiOtaMessage = "HMI 업데이트 시작...";

      HmiOtaParams *p = new HmiOtaParams{tftUrl, targetVersion};
      xTaskCreate(hmiOtaUpdateTask, "HmiOTA", 24576, p, 1, NULL);

      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: application/json");
      client.println("Connection: close");
      client.println();
      client.print("{\"status\":\"started\"}");
      client.stop();
      return;
    }

    client.println("HTTP/1.1 400 Bad Request");
    client.println("Content-Type: text/plain");
    client.print("Content-Length: 12");
    client.println();
    client.print("Invalid JSON");
    client.stop();
    return;
  }

  // ── POST /ota/start 처리 ──────────────────────────────────────────────────────
  if (req.startsWith("POST /ota/start")) {
    // Content-Length 읽기
    int contentLength = 0;
    while (client.connected()) {
      String h = client.readStringUntil('\r');
      client.read();
      h.trim();
      if (h.length() == 0) break;
      if (h.startsWith("Content-Length:"))
        contentLength = h.substring(15).toInt();
    }
    
    char body[512];
    int index = 0;

    while (index < contentLength && index < sizeof(body) - 1) {
        if (client.available()) {
            body[index++] = client.read();
        }
    }
    body[index] = '\0';

    StaticJsonDocument<512> doc;
    DeserializationError err = deserializeJson(doc, body);
    if (!err && doc.containsKey("firmware_url")) {
      String firmwareUrl = doc["firmware_url"] | "";
      String targetVersion = doc["version"] | "";
      
      SLOG("🔄 OTA 업데이트 시작 요청: " + firmwareUrl);
      
      // OTA 상태 초기화
      otaStatus = "downloading";
      otaProgress = 0;
      otaMessage = "펌웨어 다운로드 시작...";
      
      // HMI 화면을 update 페이지로 전환
      switchPage("update");
      sendToNextion("update.j0.val=0");  // 진행률 초기화
      
      // OTA 업데이트 태스크 시작 (문자열을 동적으로 할당)
      String* urlPtr = new String(firmwareUrl);
      xTaskCreate(otaUpdateTask, "OTAUpdate", 16384, urlPtr, 1, NULL);
      
      // 응답 전송
      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: application/json");
      client.println("Connection: close");
      client.println();
      client.print("{\"status\":\"started\"}");
      client.stop();
      return;
    }
    
    // 잘못된 JSON
    client.println("HTTP/1.1 400 Bad Request");
    client.println("Content-Type: text/plain");
    client.print("Content-Length: 12");
    client.println();
    client.print("Invalid JSON");
    client.stop();
    return;
  }

    // ── POST /dispense 처리 ───────────────────────────────────────────────
  if (req.startsWith("POST /dispense")) {
      int contentLength = 0;
      while (client.connected()) {
          String h = client.readStringUntil('\r'); client.read();
          h.trim();
          if (h.length() == 0) break;
          if (h.startsWith("Content-Length:"))
              contentLength = h.substring(15).toInt();
      }
      // JSON 본문 읽기 (힙 안전 버전)
      char body[512];
      int index = 0;

      while (index < contentLength && index < sizeof(body) - 1) {
          if (client.available()) {
              body[index++] = client.read();
          }
      }
      body[index] = '\0';

      SLOG("📥 JSON:");
      SLOG(body);

      // JSON 파싱 (버퍼 증가)
      StaticJsonDocument<512> doc;
      DeserializationError err = deserializeJson(doc, body);
      if (!err && doc.containsKey("total_volume")) {
          int vol = doc["total_volume"];
          String name = doc["patient_name"] | "Unknown";
          bool urgent = doc["urgent"] | false;  // 긴급 플래그 추가
          int jobMargin = computeMarginMlForVolume(vol);
          int totalVol = max(0, vol + jobMargin);
          WLOGF("📥 환자: %s, vol=%d, margin=%d (%s), urgent=%d\n",
                        name.c_str(), vol, jobMargin,
                        isMarginPercentMode() ? "%" : "mL", urgent ? 1 : 0);

          if (isRejectedBySplitException(totalVol)) {
            WLOGF("🚫 HTTP 분주 거부: %d mL는 나눠담기 제외구간(%d~%d)\n",
                          totalVol, g_splitExceptionStart, g_splitExceptionEnd);
            client.println("HTTP/1.1 400 Bad Request");
            client.println("Content-Type: text/plain");
            client.println("Connection: close");
            client.println();
            client.print("Volume in split exception range");
            client.stop();
            return;
          }
          if (!isTotalVolumeWithinMax(totalVol)) {
            WLOGF("🚫 HTTP 분주 거부: 총량 %d mL > 최대 %d mL (제외=%d~%d)\n",
                          totalVol, getMaxAllowedTotalVolume(totalVol),
                          g_splitExceptionStart, g_splitExceptionEnd);
            client.println("HTTP/1.1 400 Bad Request");
            client.println("Content-Type: text/plain");
            client.println("Connection: close");
            client.println();
            client.print("Volume exceeds max (" + String(getMaxAllowedTotalVolume(totalVol)) + "mL)");
            client.stop();
            return;
          }

          // 1) 큐에 추가 (뮤텍스 획득 후에만 push — 미획득 시 pop 경쟁 방지)
          bool queueAdded = false;
          if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
            if (urgent) {
              std::queue<Job> tempQueue;
              tempQueue.push({vol, jobMargin, name, true, 0, 0, 0, ""});
              while (!jobQueue.empty()) {
                tempQueue.push(jobQueue.front());
                jobQueue.pop();
              }
              jobQueue = tempQueue;
              SLOG("🚨 긴급 작업이 대기열 맨 앞에 추가됨");
            } else {
              jobQueue.push({vol, jobMargin, name, false, 0, 0, 0, ""});
            }
            size_t qsize = jobQueue.size();
            xSemaphoreGiveRecursive(jobQueueMutex);
            updateCompleteNextLabel();
            queueAdded = true;
          } else {
            SLOG("⚠ 대기열 뮤텍스 획득 실패, 작업 추가 안 함");
          }

          if (queueAdded) {
            // PC 수동조제도 HMI pP와 같이 WAIT_CONFIRM이면 즉시 시작 허가
            if (dspState == DSP_WAIT_CONFIRM && name == "수동조제") {
              isDispenseReady = true;
            }
            updateJobQueueDisplay();
            client.println("HTTP/1.1 200 OK");
            client.println("Content-Type: text/plain");
            client.println("Connection: close");
            client.println();
            if (dspState == DSP_IDLE) {
              client.print("OK");
              SLOG("✅ 대기열 추가됨, 응답: OK");
            } else {
              client.print("BUSY");
              SLOG("✅ 대기열 추가됨, 응답: BUSY");
            }
          } else {
            client.println("HTTP/1.1 503 Service Unavailable");
            client.println("Content-Type: text/plain");
            client.println("Connection: close");
            client.println();
            client.print("Queue busy");
            SLOG("❌ 대기열 추가 실패, 응답: 503");
          }
          client.stop();
          return;
      }

      // 잘못된 JSON
      client.println("HTTP/1.1 400 Bad Request");
      client.println("Content-Type: text/plain");
      client.print("Content-Length: 12"); client.println();
      client.print("Invalid JSON");
      client.stop();
      return;
  }

    String nf="404 Not Found";
    client.println("HTTP/1.1 404 Not Found");
    client.println("Content-Type: text/plain");
    client.print("Content-Length: "); client.println(nf.length());
    client.println("Connection: close");
    client.println(); client.print(nf);
    client.stop();
  }

// ── setup() ────────────────────────────────────────────────────────────────
void setup(){
  Serial.begin(115200); delay(1000);
  webLogInit();
  EEPROM.begin(512); delay(500);
  esp_reset_reason_t reason = esp_reset_reason();
  WLOGF("=== BOOT reset_reason=%d fw=%s model=%s fs=%s ===\n",
        (int)reason, FIRMWARE_VERSION, FIRMWARE_MODEL,
        g_bbFsReady ? "LittleFS" : "RAM-only");
  SLOG("🚀 ESP32 부팅");
  bbEnsureDayFile();
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  i2cMutex = xSemaphoreCreateRecursiveMutex();
  Wire.setClock(100000);   // I2C 안정화 (VL53L0X + NAU7802 동시 사용 시 필수)
  nextionMutex = xSemaphoreCreateRecursiveMutex();
  jobQueueMutex = xSemaphoreCreateRecursiveMutex();

  if (!initNau7802Hardware())
  {
    SLOG("❌ NAU7802 not detected — 버스 복구 후 재시도");
    if (recoverNau7802("boot")) {
      SLOG("✅ NAU7802 ready (복구 후)");
    } else {
      SLOG("❌ NAU7802 init failed");
      g_scaleHealthy = false;
    }
  }
  else
  {
    g_scaleHealthy = true;
    g_weightLastOkMs = millis();
    SLOG("✅ NAU7802 ready");
  }

  if (g_scaleHealthy) {
    g_weightLastOkMs = millis();
    if (loadCalFromEEPROM()) {
      SLOG("📥 Calibration loaded");
    } else {
      SLOG("📭 No calibration data");
    }
  }


  if (!lox.begin()) {
    SLOG("❌ VL53L0X init failed");
    // 센서 실패 시: 안전하게 병 없음으로만 동작하게 두거나,
    // 필요하면 여기서 buzzer/Nextion 경고 넣어도 됨.
  } else {
    SLOG("✅ VL53L0X ready");
  }

  // TMC2209 init
  // TMC2209 init
  pinMode(EN_PIN, OUTPUT); 
  digitalWrite(EN_PIN, HIGH);
  pinMode(DIR_PIN, OUTPUT); 
  pinMode(STEP_PIN, OUTPUT);

  // ── DRV8871 펌프 핀 초기화 ───────────────────────────────────────
  pinMode(PUMP_IN1, OUTPUT);
  pinMode(PUMP_IN2, OUTPUT);
  pumpOff();




  pinMode(LIMIT_PIN, INPUT);   // 광센서 외부 풀업환경 → INPUT
  TMCserial.begin(115200, SERIAL_8N1, -1, UART_TX);  // rxPin=-1(미사용), txPin=17
  driver.begin();
  driver.rms_current(1200,0.0);
  driver.pdn_disable(true);        // PDN 핀 기능 비활성 → UART 우선
  driver.mstep_reg_select(true);   // MS1/MS2 핀 무시, 레지스터 MRES 사용
  driver.microsteps(16);           // 1/16 (원하는 값으로: 2/4/8/16/32/64/128/256)
  driver.intpol(true);             // 256분해능 인터폴레이션(가능한 버전에서)
  driver.pwm_autoscale(true);      // (권장) 스텔스촙 튜닝에 도움
  driver.en_spreadCycle(false);
  driver.TPOWERDOWN(10);
  nextion.setRxBufferSize(NEXTION_UART_RX_BUF);
  nextion.setTxBufferSize(NEXTION_UART_TX_BUF);
  nextion.begin(NEXTION_BAUD_NORMAL, SERIAL_8N1, NEXTION_RX, NEXTION_TX);
  g_nextionBaud = NEXTION_BAUD_NORMAL;
  tryUpgradeNextionBaud();   // 다른 HMI 전송보다 먼저 통신 속도 확정

  loadFlagsFromEEPROM();
  loadHmiVersionFromEEPROM();
  sendBottleThresholdToHMI();  // 부팅 시 TOF.n1.val에 현재 역치 전달
  sendCompleteT0Text("");   // ★ 완료 환자 텍스트 초기화 (t0·t4)
  sendCompleteT1Text("");   // ★ 경고 텍스트 초기화 (t1·t3)
  g_lowWaterAlertActive = false;          // ★ 플래그도 초기화

    // Water sensor / Buzzer
  #if WATER_USE_INTERNAL_PULLUP
    pinMode(WATER_SENSOR_PIN, INPUT_PULLUP);
  #else
    pinMode(WATER_SENSOR_PIN, INPUT);
  #endif
    pinMode(BUZZER_PIN, OUTPUT);
    buzzerOff(); // 부팅 시 무음
  #if DEBUG_WATER
    WLOGF("WATER pin=%d, mode=%s, ACTIVE_HIGH=%d\n",
                  WATER_SENSOR_PIN,
                  WATER_USE_INTERNAL_PULLUP ? "INPUT_PULLUP" : "INPUT",
                  WATER_ACTIVE_HIGH);
    dbgPrintWater("setup");
  #endif

  if (loadStepsPositions()) {
  SLOG("📥 Pos from EEPROM: 30=" + String(g_steps30) +
                 ", 60=" + String(g_steps60) +
                 ", 100=" + String(g_steps100));
  } else {
  SLOG("ℹ️ Pos default used (no EEPROM calib)");
  }
  // 2) 안정화 대기 (드라이버/전원/시리얼 안정화용)
  vTaskDelay(pdMS_TO_TICKS(800));

  // 3) 홈
  doHoming();

  // 4) pG 위치 확인 후, 대기위치 설정에 따라 home 또는 수동조제 위치에 대기
  vTaskDelay(pdMS_TO_TICKS(200));
  moveSteps(g_stepsPg, true);
  vTaskDelay(pdMS_TO_TICKS(200));
  if (g_standbyAtManualPos) {
    SLOG("➡ 부팅 대기위치: 수동조제(pG)");
  } else {
    doHoming();
    SLOG("➡ 부팅 대기위치: home");
  }
  U_volume=volumeFlag; S_offset=marginFlag;

  // 덤 모드 버튼은 pVOL 진입 시 click으로 동기화 (펌프속도=pSPEED와 동일)
  sendToNextion("vol.n1.val="+String(marginFlag));

  sendToNextion("max_vol.n2.val=" + String(maxBottle30));
  sendToNextion("max_vol.n0.val=" + String(maxBottle60));
  sendToNextion("max_vol.n1.val=" + String(maxBottle100));
  sendWeightCalValuesToHMI();
  Serial.print("📺 HMI n1 표시 100/60/30 = ");
  SLOG(String(displayCal100Ml()) + "/" + String(displayCal60Ml()) + "/" + String(displayCal30Ml()));
  WLOGF("📺 HMI max_vol: 30=%d, 60=%d, 100=%d mL\n",
                maxBottle30, maxBottle60, maxBottle100);
  WLOGF("📺 나눠담기 모드: %s (EEPROM)\n",
                g_splitDispenseEnabled ? "ON" : "OFF");
  WLOGF("📺 나눠담기 제외구간: %d~%d mL (EEPROM)\n",
                g_splitExceptionStart, g_splitExceptionEnd);
  WLOGF("📺 EEPROM 덤 모드: %s, 값=%d (bt0=%d bt1=%d) — vol 진입 시 pVOL로 동기화\n",
                isMarginPercentMode() ? "percent" : "mL", marginFlag,
                (int)g_marginModeMl, (int)g_marginModePercent);
  WLOGF("📺 처방연동 확인모드: %s (p1check=ON / p0check=OFF)\n",
                g_prescriptionConfirmCheck ? "ON(complete확인후시작)" : "OFF(대기열즉시시작)");
  WLOGF("📺 시럽병안쪽대기: %s (p1position=수동조제 / p0position=home)\n",
                g_standbyAtManualPos ? "ON(수동조제위치)" : "OFF(home)");
  WLOGF("📺 빈병자동진행: %s (p1auto=ON / p0auto=OFF·pR)\n",
                g_bottleAutoAdvance ? "ON(빈병장착시자동)" : "OFF(pR확인후진행)");
  WLOGF("📺 용량설정통일: %s (p1i=30ml공용 / p0i=병별)\n",
                g_volumeCalSync ? "ON(30ml g/ml 공용)" : "OFF(병별 설정)");
  sendSplitDistModeToHMI();
  sendStandbyPositionToHMI();
  sendBottleAutoAdvanceToHMI();
  sendVolumeCalSyncToHMI();
  sendPumpQ5PctToHMI();
  String ss,sq;
  if(loadNetworkCredentials(ss,sq)){
    selectedSSID=ss; wifiPassword=sq;
    SLOG("📶 SSID:"+selectedSSID);
    SLOG("🔐 PW:"+wifiPassword);
    
    // WiFi 안정화를 위한 설정
    WiFi.persistent(true);  // WiFi 설정을 플래시에 저장
    WiFi.setAutoReconnect(true);  // 자동 재연결 활성화
    WiFi.setSleep(false);  // 전력 절약 모드 비활성화 (안정성 향상)
    
    // WiFi 연결 시도 (최대 3회 재시도)
    bool connected = false;
    int maxRetries = 3;
    int retryCount = 0;
    
    while (!connected && retryCount < maxRetries) {
      retryCount++;
      SLOG("🔄 WiFi 연결 시도 " + String(retryCount) + "/" + String(maxRetries));
      
      // 완전히 연결 해제 후 재시도
      WiFi.disconnect(true, true);
      delay(500);  // 연결 해제 대기 시간 증가
      
      WiFi.mode(WIFI_STA);
      delay(100);
      
      // WiFi 시작
      WiFi.begin(selectedSSID.c_str(), wifiPassword.c_str());
      
      // 연결 대기 (타임아웃 30초로 증가)
      unsigned long t0 = millis();
      int dotCount = 0;
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < 30000) {
        delay(500);
        Serial.print(".");
        dotCount++;
        if (dotCount % 10 == 0) {
          webLogLine();
          Serial.print("   상태: ");
          switch(WiFi.status()) {
            case WL_IDLE_STATUS: SLOG("IDLE"); break;
            case WL_NO_SSID_AVAIL: SLOG("SSID 없음"); break;
            case WL_CONNECT_FAILED: SLOG("연결 실패"); break;
            case WL_CONNECTION_LOST: SLOG("연결 끊김"); break;
            case WL_DISCONNECTED: SLOG("연결 해제됨"); break;
            default: SLOG("기타: " + String(WiFi.status())); break;
          }
        }
      }
      webLogLine();
      
      if (WiFi.status() == WL_CONNECTED) {
        connected = true;
        SLOG("✅ WiFi 연결 성공: " + selectedSSID);
        SLOG("🌐 IP 주소: " + WiFi.localIP().toString());
        SLOG("📡 신호 강도: " + String(WiFi.RSSI()) + " dBm");
        SLOG("⏱️ 연결 소요 시간: " + String(millis() - t0) + " ms");
        bbSyncTimeFromNtp();
        
        // IP 할당 대기 (추가 안정화)
        delay(1000);
        
        // IP가 제대로 할당되었는지 확인
        if (WiFi.localIP().toString() != "0.0.0.0") {
          sendToNextion("page0.g0.txt=\"Connected to "+selectedSSID+"\"");
          sendToNextion("page0.t8.txt=\""+WiFi.localIP().toString()+"\"");
          server.begin();
          SLOG("▶️ HTTP 서버 시작됨");
        } else {
          SLOG("⚠️ IP 할당 실패, 재시도...");
          connected = false;
        }
      } else {
        SLOG("❌ WiFi 연결 실패 (시도 " + String(retryCount) + "/" + String(maxRetries) + ")");
        if (retryCount < maxRetries) {
          SLOG("⏳ 2초 후 재시도...");
          delay(2000);
        }
      }
    }
    
    if (!connected) {
      SLOG("❌ WiFi 연결 최종 실패 - 모든 재시도 소진");
      sendToNextion("page0.g0.txt=\"Connection failed\"");
      WiFi.disconnect(true, true);
      WiFi.mode(WIFI_OFF);
      delay(100);
      WiFi.mode(WIFI_STA);
    }
  } else {
    SLOG("📭 WiFi 정보 없음");
  }
  scanWiFi();

  // hang 시 강제 리셋 (HMI/분주/로드셀 태스크 구독은 각 태스크 진입 시)
  taskWdtInit();

  xTaskCreatePinnedToCore(
    dispenseTask,
    "DispenseTask",
    8192,
    NULL,
    1,
    &dispenseTaskHandle,
    1
  );

  xTaskCreatePinnedToCore(
    httpServerTask,
    "HTTPServerTask",
    8192,
    NULL,
    2,
    &httpTaskHandle,
    0
  );

  xTaskCreatePinnedToCore(
    hmiTask,
    "HMITask",
    4096,
    NULL,
    1,
    &hmiTaskHandle,
    0
  );

  xTaskCreatePinnedToCore(
    jogTask,
    "JogTask",
    4096,
    NULL,
    1,
    &jogTaskHandle,
    1
  );
  xTaskCreatePinnedToCore(
    weightTask,
    "WeightTask",
    4096,
    NULL,
    1,
    NULL,
    1
  );

  switchPage("confirm");
}

void loop(){
  static unsigned long lastHMIUpdate = 0;
  static int lastQueueSizeShownOnComplete = -1;   // ★ 추가

  // Arduino loopTask도 TWDT에 올라가 있으면 타임아웃 방지
  taskWdtKick();

  // pS 수동펌프: pI 유실 시에도 최대시간 후 강제 OFF
  serviceManualPumpWatchdog();

  if (millis() - lastHMIUpdate >= 500) {
    lastHMIUpdate = millis();

    // 기존 process 페이지 카운터 갱신
    if (xSemaphoreTakeRecursive(jobQueueMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      int qsize = (int)jobQueue.size();
      xSemaphoreGiveRecursive(jobQueueMutex);
      updateJobQueueDisplay();

      // ★ complete 페이지가 열려 있고, 대기열 크기 변화가 있으면 라벨 갱신
      if (g_currentPage == "complete") {
        if (qsize != lastQueueSizeShownOnComplete) {
          updateCompleteNextLabel();
          lastQueueSizeShownOnComplete = qsize;
        }
      } else {
        // 다른 페이지면 트래킹만 초기화
        lastQueueSizeShownOnComplete = -1;
      }
    }
  }


  delay(10);
}
