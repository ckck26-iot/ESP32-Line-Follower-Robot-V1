#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <driver/gpio.h>
#include "secrets.h"

// =========================================================================
// PROJECT: ne_vat_co_dich (SA BÀN ĐẦY ĐỦ: DÒ LINE + NÉ VẬT + NHẬP LÀN + ĐÍCH)
// - Đầy đủ State Machine: Dò line PD -> Quét & né vật cản -> Nhập làn ngã 3 -> Dừng đích
// - Ghi đủ 100% mẫu PD qua Ring Buffer Core 1 -> Core 0 (có fw_ver, sample_id, dt_us)
// - Thông số PD đồng bộ hoàn toàn với project ko_dich_test_PD
// =========================================================================

// ================= 0. CẤU HÌNH WI-FI, TELEPLOT & PHIÊN BẢN =================
#define FW_VERSION "V1_FULL_100Hz"

const char*    TELEPLOT_IP   = "192.168.139.236"; // IP laptop hiện tại trên Wi-Fi 2.4GHz
const uint16_t TELEPLOT_PORT = 47269;             // Cổng mặc định của extension Teleplot
const uint16_t CSV_LOG_PORT  = 47270;             // Cổng hộp đen record_log.py

// ================= 1. KHAI BÁO CHÂN (KHỚP 100% BO 1) =================
#define PIN_SDA    21
#define PIN_SCL    22
#define PIN_TRIG   4
#define PIN_ECHO   16
#define PIN_SERVO  18
#define PIN_BUZZER 23

const int LINE_PINS[5] = {36, 39, 34, 35, 32};

#define PIN_ENA 25
#define PIN_IN1 26
#define PIN_IN2 27
#define PIN_IN3 13
#define PIN_IN4 33
#define PIN_ENB 14

// ================= 2. THÔNG SỐ CHẠY ÊM (CHUẨN 100Hz) =================
#define LINE_BLACK       1
#define OBSTACLE_CM      25.0f  // Dừng sớm hơn chút (~22-24cm) để không húc chai tròn nhỏ
#define SIDE_CLEAR_CM    35.0f  // <= 35cm bên trái/phải -> coi là bị chặn (nhận chắc chai chặn bên hông)

#define SERVO_CENTER     90
#define SERVO_LEFT_MID   130    // Góc quét chéo trái 40° (chống lọt khe chai tròn)
#define SERVO_LEFT       150    // Góc quét trái 60°
#define SERVO_RIGHT_MID  50     // Góc quét chéo phải 40°
#define SERVO_RIGHT      30     // Góc quét phải 60°

// 0 = Ưu tiên TRÁI | 1 = Ưu tiên PHẢI | 2 = NGẪU NHIÊN
#define BOTH_CLEAR_MODE  1      // Sa bàn hiện tại nhánh tắt bên phải -> ưu tiên rẽ PHẢI khi cả 2 bên thoáng

// Tốc độ & PID khóa nhịp 100Hz (10ms) - Đồng bộ với ko_dich_test_PD cho áp Buck ~8.2V
#define BASE_SPEED       132
#define CURVE_SPEED      112
#define MAX_SPEED        185
#define TURN_SPEED       142    // Bánh ngoài xoay tìm line đủ khỏe ở áp 8.2V
#define TURN_REV_SPEED   145    // Bánh trong lùi dứt khoát để xoay tại chỗ ôm cua gắt
#define MOTOR_MIN_PWM    85     // Vùng chết động cơ vàng TT (dưới 85 dễ bị ghì chết)
#define RIGHT_MOTOR_TRIM 0.94f  // Bù lệch cơ khí nhẹ 6% cho bánh phải
#define PID_SAMPLE_MS    10     // 100Hz (10ms)

// Công tắc chuẩn hóa đạo hàm theo thời gian thực dt (0 = Baseline 100Hz, 1 = Chuẩn hóa dt)
#define USE_TIME_NORMALIZED_D 0

float Kp = 20.0f;
#if USE_TIME_NORMALIZED_D
float Kd_time = 1.45f;
const float TAU_D_SEC = 0.045f;
#else
float Kd = 145.0f;
#endif

// Thông số né vật cản tối ưu cho sa bàn Trái 39cm / Phải 33cm
#define AVOID_TURN_SPEED    155   // Lực xoay riêng đủ khỏe để thắng ma sát bánh
#define AVOID_TURN_MS       380   // Xoay dứt khoát ~50-55° thoát khỏi line giữa
#define AVOID_FWD_SPEED     125   // Tốc độ lao chéo sang nhánh phụ
#define AVOID_BLIND_MS      320   // Đi "nhắm mắt" 320ms để rời hẳn line giữa + bắt sớm nhánh tắt
#define AVOID_PASS_LEFT_MS  1350  // Nhánh trái cách tâm 39cm
#define AVOID_PASS_RIGHT_MS 1150  // Nhánh phải cách tâm 33cm

#define LOST_COAST_MS    40
#define LOST_LINE_MAX_MS 1300

// =============================================================
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Servo scanServo;
WiFiUDP udp;
bool wifiConnected = false;

float lastError      = 0.0f;
float dFiltered      = 0.0f;
bool  firstPidSample = true;
int   lastTurnDir    = 0;
int   crossScoreMs   = 0;   // Tích lũy thời gian vạch ngang theo ms (độc lập với PID_SAMPLE_MS!)

unsigned long runStartMs          = 0;
unsigned long lastPidMs           = 0;
uint32_t      lastPidTickUs       = 0;
unsigned long lostLineStartMs     = 0;
unsigned long afterAvoidSlowUntil = 0;
unsigned long drivingAccumMs      = 0;     // Thời gian đã chạy thực tế (phân biệt vạch xuất phát vs vạch đích)
bool          finishLatched       = false; // Khóa dừng hẳn khi đã về đích (không bao giờ tự quay đầu 180°)
int           unlockWaveHits      = 0;     // Vẫy tay sát siêu âm (<12cm) để mở khóa chạy lượt mới khỏi tắt nguồn
bool          needMerge           = false; // State Machine: đang đi trên nhánh tránh vật cản -> gặp ngã 3 chữ T đầu tiên thì nhập làn, KHÔNG dừng đích!
int           mergeDir            = 1;     // Hướng xoay nhập làn tại ngã 3 (+1: rẽ Phải, -1: rẽ Trái)
unsigned long mergeReadyAt        = 0;     // Thời điểm bắt đầu cho phép nhận ngã 3 nhập làn (sau khi ổn định trên nhánh tắt)
uint32_t      sampleCounter       = 0;

// --- Siêu âm Non-blocking (ngắt phần cứng IRAM-safe, 0ms trễ) ---
volatile uint32_t echoStartUs      = 0;
volatile uint32_t echoDurationUs   = 0;
volatile bool     echoReady        = false;
bool              usTriggered      = false;
unsigned long     lastUltrasonicMs = 0;
float             currentDist      = 999.0f;
int               obstacleHits     = 0;
bool              isDriving        = false; // Chỉ cho phép né vật cản khi xe ĐANG CHẠY (khóa khi đậu đích / mất line)

void IRAM_ATTR echoISR() {
  if (gpio_get_level((gpio_num_t)PIN_ECHO) == 1) {
    echoStartUs = micros();
  } else {
    uint32_t dur = micros() - echoStartUs;
    if (dur < 25000) {
      echoDurationUs = dur;
      echoReady = true;
    }
  }
}

// --- Dữ liệu dùng chung & Ring Buffer Core 1 -> Core 0 (đồng bộ 100% cùng 1 nhịp mẫu) ---
portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;

struct TelemetrySample {
  uint32_t sampleId;
  uint32_t timeMs;
  uint32_t dtUs;
  uint8_t  s[5];
  uint8_t  active;
  int8_t   turnDir;
  float    error;
  float    dFilt;
  float    corr;
  float    dist;
  int16_t  pwmL;
  int16_t  pwmR;
  char     state[14];
};

#define RING_BUF_SIZE 64
TelemetrySample ringBuf[RING_BUF_SIZE];
volatile uint16_t ringHead = 0;
volatile uint16_t ringTail = 0;
TelemetrySample latestSample = {};

char  oledStatusBuf[22] = "KHOI DONG...";
int   oledLineBuf[5]    = {0, 0, 0, 0, 0};
float oledDistFront     = 999.0f;
float oledDistL         = -1.0f;
float oledDistR         = -1.0f;
int   oledTurnDir       = 0;

int lastAppliedPwmL = 0;
int lastAppliedPwmR = 0;

void pushTelemetrySample(uint32_t timeMs, uint32_t dtUs, const int s[5], int active,
                         float err, float dF, float corr, const char* st) {
  TelemetrySample item;
  item.sampleId = ++sampleCounter;
  item.timeMs   = timeMs;
  item.dtUs     = dtUs;
  for (int i = 0; i < 5; i++) item.s[i] = (uint8_t)s[i];
  item.active   = (uint8_t)active;
  item.turnDir  = (int8_t)lastTurnDir;
  item.error    = err;
  item.dFilt    = dF;
  item.corr     = corr;
  item.dist     = (currentDist > 150.0f) ? 150.0f : currentDist;
  item.pwmL     = (int16_t)lastAppliedPwmL;
  item.pwmR     = (int16_t)lastAppliedPwmR;
  strncpy(item.state, st, sizeof(item.state) - 1);
  item.state[sizeof(item.state) - 1] = '\0';

  portENTER_CRITICAL(&sharedMux);
  uint16_t nextHead = (ringHead + 1) % RING_BUF_SIZE;
  if (nextHead == ringTail) {
    ringTail = (ringTail + 1) % RING_BUF_SIZE;
  }
  ringBuf[ringHead] = item;
  ringHead = nextHead;
  latestSample = item;
  for (int i = 0; i < 5; i++) oledLineBuf[i] = s[i];
  oledDistFront = currentDist;
  oledTurnDir   = lastTurnDir;
  portEXIT_CRITICAL(&sharedMux);
}

void showOled(const char* status, const int s[5], float dFront, float dL = -1.0f, float dR = -1.0f) {
  portENTER_CRITICAL(&sharedMux);
  strncpy(oledStatusBuf, status, sizeof(oledStatusBuf) - 1);
  oledStatusBuf[sizeof(oledStatusBuf) - 1] = '\0';
  for (int i = 0; i < 5; i++) oledLineBuf[i] = s[i];
  oledDistFront = dFront;
  oledDistL     = dL;
  oledDistR     = dR;
  oledTurnDir   = lastTurnDir;
  portEXIT_CRITICAL(&sharedMux);
}

// --- Core 0 Task 1: Cập nhật OLED (không chặn vòng lặp lái) ---
void oledTask(void* pvParameters) {
  char  st[22];
  int   s[5];
  float dF, dL, dR;
  int   nhoHuong;

  for (;;) {
    portENTER_CRITICAL(&sharedMux);
    memcpy(st, oledStatusBuf, sizeof(st));
    for (int i = 0; i < 5; i++) s[i] = oledLineBuf[i];
    dF       = oledDistFront;
    dL       = oledDistL;
    dR       = oledDistR;
    nhoHuong = oledTurnDir;
    portEXIT_CRITICAL(&sharedMux);

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    display.setCursor(0, 0);
    display.print("TT: ");
    display.println(st);
    display.drawLine(0, 11, 128, 11, SSD1306_WHITE);

    display.setCursor(0, 18);
    display.printf("LINE: %d %d %d %d %d", s[0], s[1], s[2], s[3], s[4]);

    display.setCursor(0, 34);
    if (dF >= 900) display.print("DIST:>400");
    else           display.printf("DIST:%.1f", dF);
    display.setCursor(86, 34);
    display.print(wifiConnected ? "W:OK" : "W:--");

    display.setCursor(0, 50);
    if (dL >= 0 && dR >= 0) {
      display.printf("L:%.0fcm   R:%.0fcm", dL > 400 ? 400 : dL, dR > 400 ? 400 : dR);
    } else {
      display.printf("NHO HUONG: %d", nhoHuong);
    }
    display.display();

    vTaskDelay(pdMS_TO_TICKS(180));
  }
}

// --- Core 0 Task 2: Teleplot 40Hz + Xả toàn bộ Ring Buffer CSV (100% mẫu PD) ---
void telemetryTask(void* pvParameters) {
  char tpBuf[200];
  char csvPacket[1200];
  TelemetrySample batch[10];
  TelemetrySample snap;

  TickType_t lastWakeTime = xTaskGetTickCount();

  for (;;) {
    wifiConnected = (WiFi.status() == WL_CONNECTED);

    if (wifiConnected) {
      // 1. Gửi mẫu mới nhất lên Teleplot ở 40Hz ổn định
      portENTER_CRITICAL(&sharedMux);
      snap = latestSample;
      portEXIT_CRITICAL(&sharedMux);

      if (snap.sampleId > 0) {
        int n1 = snprintf(
          tpBuf, sizeof(tpBuf),
          "error:%.2f\ncorr:%.1f\npwmL:%d\npwmR:%d\nactive:%u\ndist:%.1f\ndt_ms:%.2f\nstate:%s|t\n",
          snap.error, snap.corr, (int)snap.pwmL, (int)snap.pwmR,
          (unsigned)snap.active, snap.dist, snap.dtUs / 1000.0f, snap.state
        );
        if (n1 > 0) {
          udp.beginPacket(TELEPLOT_IP, TELEPLOT_PORT);
          udp.write((const uint8_t*)tpBuf, n1);
          udp.endPacket();
        }
      }

      // 2. Xả toàn bộ mẫu trong Ring Buffer thành gói multi-line gửi record_log.py (không mất mẫu PD!)
      while (true) {
        int count = 0;
        portENTER_CRITICAL(&sharedMux);
        while (ringTail != ringHead && count < 10) {
          batch[count++] = ringBuf[ringTail];
          ringTail = (ringTail + 1) % RING_BUF_SIZE;
        }
        portEXIT_CRITICAL(&sharedMux);

        if (count == 0) break;

        int offset = 0;
        for (int i = 0; i < count; i++) {
          const TelemetrySample& m = batch[i];
          int n = snprintf(
            csvPacket + offset, sizeof(csvPacket) - offset,
            "%s,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%.2f,%.3f,%.1f,%d,%d,%.1f,%d,%s\n",
            FW_VERSION,
            (unsigned long)m.sampleId,
            (unsigned long)m.timeMs,
            (unsigned long)m.dtUs,
            (unsigned)m.s[0], (unsigned)m.s[1], (unsigned)m.s[2], (unsigned)m.s[3], (unsigned)m.s[4],
            (unsigned)m.active, m.error, m.dFilt, m.corr,
            (int)m.pwmL, (int)m.pwmR, m.dist, (int)m.turnDir, m.state
          );
          if (n > 0 && offset + n < (int)sizeof(csvPacket)) {
            offset += n;
          }
        }

        if (offset > 0) {
          udp.beginPacket(TELEPLOT_IP, CSV_LOG_PORT);
          udp.write((const uint8_t*)csvPacket, offset);
          udp.endPacket();
        }
      }
    }

    // Khóa chu kỳ cứng đúng 25ms (40.0Hz) cho Core 0
    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(25));
  }
}

// ================= CÁC HÀM PHẦN CỨNG =================
void beep(int count, int onMs = 100, int offMs = 80) {
  for (int i = 0; i < count; i++) {
    digitalWrite(PIN_BUZZER, HIGH);
    delay(onMs);
    digitalWrite(PIN_BUZZER, LOW);
    if (i < count - 1) delay(offMs);
  }
}

void setMotors(int leftSpeed, int rightSpeed) {
  // Bù lệch cơ khí 2 động cơ vàng, nhưng KHÔNG bao giờ kéo bánh phải tụt xuống dưới vùng chết MOTOR_MIN_PWM (85)!
  if (rightSpeed > 0) {
    rightSpeed = (int)(rightSpeed * RIGHT_MOTOR_TRIM);
    if (rightSpeed < MOTOR_MIN_PWM) rightSpeed = MOTOR_MIN_PWM;
  } else if (rightSpeed < 0) {
    rightSpeed = (int)(rightSpeed * RIGHT_MOTOR_TRIM);
    if (rightSpeed > -MOTOR_MIN_PWM) rightSpeed = -MOTOR_MIN_PWM;
  }

  leftSpeed  = constrain(leftSpeed,  -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  lastAppliedPwmL = leftSpeed;
  lastAppliedPwmR = rightSpeed;

  if (leftSpeed >= 0) {
    digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
  } else {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
  }
  analogWrite(PIN_ENA, abs(leftSpeed));

  if (rightSpeed >= 0) {
    digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
  } else {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
  }
  analogWrite(PIN_ENB, abs(rightSpeed));
}

void stopMotors() {
  setMotors(0, 0);
}

float readDistOnceBlocking() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  long dur = pulseIn(PIN_ECHO, HIGH, 25000);
  if (dur == 0) return 999.0f;
  float cm = dur * 0.0343f / 2.0f;
  if (cm < 3.0f) return 999.0f;
  return cm;
}

float readDistMedian() {
  float a = readDistOnceBlocking(); delay(25);
  float b = readDistOnceBlocking(); delay(25);
  float c = readDistOnceBlocking();
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

bool anyLineDetected() {
  for (int i = 0; i < 5; i++) {
    if (digitalRead(LINE_PINS[i]) == LINE_BLACK) return true;
  }
  return false;
}

// ================= NÉ VẬT CẢN (TỐI ƯU NHÁNH TRÁI 39cm / PHẢI 33cm) =================
void executeAvoid(int dir) {
  int s[5] = {0, 0, 0, 0, 0};
  const char* avoidTag = (dir < 0) ? "NE_TRAI" : "NE_PHAI";
  showOled(dir < 0 ? "NE SANG TRAI" : "NE SANG PHAI", s, currentDist);

  // Bước 1: Xoay dứt khoát ~50-55° bằng lực riêng AVOID_TURN_SPEED
  if (dir < 0) setMotors(-AVOID_TURN_SPEED, AVOID_TURN_SPEED);
  else         setMotors(AVOID_TURN_SPEED, -AVOID_TURN_SPEED);
  pushTelemetrySample(millis(), 0, s, 0, 0.0f, 0.0f, 0.0f, avoidTag);
  delay(AVOID_TURN_MS);

  // Bước 2: Lao chéo thẳng ra nhánh phụ (320ms đầu bỏ qua line giữa cũ)
  unsigned long passMaxMs = (dir < 0) ? AVOID_PASS_LEFT_MS : AVOID_PASS_RIGHT_MS;
  setMotors(AVOID_FWD_SPEED, AVOID_FWD_SPEED);
  unsigned long t0 = millis();
  bool caughtLine = false;

  while (millis() - t0 < passMaxMs) {
    if (millis() - t0 > AVOID_BLIND_MS && anyLineDetected()) {
      caughtLine = true;
      break;
    }
    delay(2);
  }

  // Bước 3: Nếu chưa chạm nhánh phụ -> bẻ cong nhẹ hướng lên phía trước để đón line
  if (!caughtLine) {
    if (dir < 0) setMotors(AVOID_FWD_SPEED + 15, MOTOR_MIN_PWM + 5);
    else         setMotors(MOTOR_MIN_PWM + 5, AVOID_FWD_SPEED + 15);
    pushTelemetrySample(millis(), 0, s, 0, 0.0f, 0.0f, 0.0f, "DON_NHANH");

    t0 = millis();
    while (millis() - t0 < 1200) {
      if (anyLineDetected()) {
        caughtLine = true;
        break;
      }
      delay(2);
    }
  }

  stopMotors();
  delay(50);

  lastError           = 0.0f;
  dFiltered           = 0.0f;
  firstPidSample      = true;
  crossScoreMs        = 0;
  lastTurnDir         = (dir < 0) ? +1 : -1;
  lostLineStartMs     = 0;
  afterAvoidSlowUntil = millis() + 450;

  // Bật cờ State Machine: đang đi trên nhánh tránh vật cản -> ngã 3 chữ T kế tiếp sẽ tự xoay nhập làn!
  needMerge    = true;
  mergeDir     = dir;              // Né Phải (+1) -> tới ngã 3 chữ T xoay Phải (+1) hướng về Đích
  mergeReadyAt = millis() + 350;   // Sẵn sàng nhận ngã 3 sớm sau 350ms (tránh lỡ ngã 3 trên nhánh tắt ngắn)
}

// ================= NHẬP LÀN TẠI NGÃ 3 CHỮ T SAU KHI NÉ VẬT CẢN =================
void executeMerge(int dir) {
  int s[5] = {0, 0, 0, 0, 0};
  showOled(dir > 0 ? "NGA 3 -> RE PHAI" : "NGA 3 -> RE TRAI", s, currentDist);

  // 1. Nhích nhẹ tiến để trục bánh vào sát tâm ngã 3
  setMotors(110, 110);
  pushTelemetrySample(millis(), 0, s, 0, 0.0f, 0.0f, 0.0f, "NHAP_LAN");
  delay(130);

  // 2. Xoay dứt khoát ~55-60° thoát hẳn góc vuông 90° của nhánh tắt (không bị mắt bắt nhầm vạch cũ)
  if (dir > 0) setMotors(155, -155);
  else         setMotors(-155, 155);
  delay(360);

  // 3. Tiếp tục xoay nhẹ cho tới khi mắt giữa (S3) hoặc mắt mép hướng về đích bắt trúng đường chính
  if (dir > 0) setMotors(130, -130);
  else         setMotors(-130, 130);
  unsigned long t0 = millis();
  while (millis() - t0 < 850) {
    bool c3 = (digitalRead(LINE_PINS[2]) == LINE_BLACK);
    bool cSide = (dir > 0) ? (digitalRead(LINE_PINS[3]) == LINE_BLACK)
                           : (digitalRead(LINE_PINS[1]) == LINE_BLACK);
    if (c3 || cSide) break;
    delay(2);
  }

  stopMotors();
  delay(40);

  // Tắt cờ State Machine -> vạch ngang tiếp theo mới là ĐÍCH THẬT!
  needMerge           = false;
  crossScoreMs        = 0;
  lastError           = 0.0f;
  dFiltered           = 0.0f;
  firstPidSample      = true;
  lostLineStartMs     = 0;
  afterAvoidSlowUntil = millis() + 350;
  lastPidMs           = millis();
  lastPidTickUs       = micros();
  lastUltrasonicMs    = millis();
}

void handleObstacle() {
  stopMotors();
  int s[5];
  for (int i = 0; i < 5; i++) s[i] = (digitalRead(LINE_PINS[i]) == LINE_BLACK) ? 1 : 0;

  showOled("PHAT HIEN VAT CAN!", s, currentDist);
  pushTelemetrySample(millis(), 0, s, 0, 0.0f, 0.0f, 0.0f, "VAT_CAN");
  beep(2, 120, 80);

  // Quét 2 góc mỗi bên (chéo 40° + ngang 60°) lấy giá trị nhỏ nhất -> không bao giờ lọt khe chai nước tròn!
  scanServo.write(SERVO_LEFT_MID);
  delay(300);
  float dL1 = readDistMedian();
  scanServo.write(SERVO_LEFT);
  delay(250);
  float dL2 = readDistMedian();
  float distLeft = min(dL1, dL2);

  scanServo.write(SERVO_RIGHT_MID);
  delay(400);
  float dR1 = readDistMedian();
  scanServo.write(SERVO_RIGHT);
  delay(250);
  float dR2 = readDistMedian();
  float distRight = min(dR1, dR2);

  scanServo.write(SERVO_CENTER);
  delay(350);

  showOled("KET QUA QUET", s, currentDist, distLeft, distRight);
  delay(250);

  bool leftClear  = (distLeft  > SIDE_CLEAR_CM);
  bool rightClear = (distRight > SIDE_CLEAR_CM);

  if (leftClear && !rightClear) {
    executeAvoid(-1);
  } else if (!leftClear && rightClear) {
    executeAvoid(1);
  } else if (leftClear && rightClear) {
    int dir = -1;
    if (BOTH_CLEAR_MODE == 0)      dir = -1;
    else if (BOTH_CLEAR_MODE == 1) dir = 1;
    else                           dir = (random(0, 2) == 0) ? -1 : 1;
    executeAvoid(dir);
  } else {
    showOled("BI CHAN 3 HUONG!", s, currentDist, distLeft, distRight);
    pushTelemetrySample(millis(), 0, s, 0, 0.0f, 0.0f, 0.0f, "BI_CHAN");
    beep(3, 80, 60);
    delay(500);
  }

  echoReady        = false;
  usTriggered      = false;
  obstacleHits     = 0;
  currentDist      = 999.0f;
  lastUltrasonicMs = millis();
  lastPidMs        = millis();
  lastPidTickUs    = micros();
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  randomSeed(esp_random());

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  for (int i = 0; i < 5; i++) pinMode(LINE_PINS[i], INPUT);
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoISR, CHANGE);

  ESP32PWM::allocateTimer(3);
  scanServo.setPeriodHertz(50);
  scanServo.attach(PIN_SERVO, 500, 2400);
  scanServo.write(SERVO_CENTER);

  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENB, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  stopMotors();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.display();

  // Kết nối Wi-Fi tối đa 2.5s (nếu không có mạng xe vẫn chạy bình thường)
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long w0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - w0 < 2500) {
    delay(50);
  }
  wifiConnected = (WiFi.status() == WL_CONNECTED);

  xTaskCreatePinnedToCore(oledTask,      "OLED_Task", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(telemetryTask, "Tele_Task", 4096, NULL, 1, NULL, 0);

  beep(1, 100, 0);
  runStartMs       = millis();
  lastPidMs        = millis();
  lastPidTickUs    = micros();
  lastUltrasonicMs = millis();
}

// ================= LOOP CHÍNH (KHÓA NHỊP PID + RING BUFFER 100% MẪU) =================
void loop() {
  unsigned long now = millis();

  // 1. Siêu âm Non-blocking mỗi 40ms (25Hz, chỉ kích hoạt né khi xe ĐANG CHẠY!)
  if (now - runStartMs > 300 && now - lastUltrasonicMs >= 40) {
    lastUltrasonicMs = now;

    if (usTriggered) {
      if (echoReady) {
        noInterrupts();
        uint32_t dur = echoDurationUs;
        echoReady = false;
        interrupts();
        float cm = dur * 0.0343f / 2.0f;
        currentDist = (cm >= 2.5f) ? cm : 999.0f;
      } else {
        currentDist = 999.0f;
      }

      if (finishLatched) {
        // Khi đã dừng về đích: đưa tay sát trước siêu âm (<12cm) ~0.2s để mở khóa chạy lượt mới!
        if (currentDist >= 4.5f && currentDist <= 12.0f) {
          unlockWaveHits++;
          if (unlockWaveHits >= 4) {
            finishLatched  = false;
            needMerge      = false;
            unlockWaveHits = 0;
            drivingAccumMs = 0;
            crossScoreMs   = 0;
            beep(1, 100, 0);
          }
        } else {
          unlockWaveHits = 0;
        }
      } else if (isDriving && currentDist <= OBSTACLE_CM) {
        obstacleHits++;
        if (obstacleHits >= 2) {
          usTriggered = false;
          handleObstacle();
          return;
        }
      } else if (!isDriving) {
        obstacleHits = 0;
      } else if (obstacleHits > 0) {
        obstacleHits--;
      }
    }

    echoReady = false;
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    usTriggered = true;
  }

  // 2. Khóa nhịp lấy mẫu PID cố định (không trôi pha) & đo chu kỳ thực tế dt_us
  unsigned long elapsedPidMs = now - lastPidMs;
  if (elapsedPidMs < PID_SAMPLE_MS) return;
  if (elapsedPidMs >= 2 * PID_SAMPLE_MS) lastPidMs = now;
  else                                   lastPidMs += PID_SAMPLE_MS;

  uint32_t nowUs = micros();
  uint32_t dtUs  = nowUs - lastPidTickUs;
  lastPidTickUs  = nowUs;

  int s[5];
  const int weights[5] = {-2, -1, 0, 1, 2};
  int sumWeight   = 0;
  int activeCount = 0;

  for (int i = 0; i < 5; i++) {
    s[i] = (digitalRead(LINE_PINS[i]) == LINE_BLACK) ? 1 : 0;
    if (s[i] == 1) {
      sumWeight += weights[i];
      activeCount++;
    }
  }

  const char* statusText = "DO LINE";
  const char* telTag     = "DO_LINE";
  float curError = 0.0f;
  float curCorr  = 0.0f;

  // 3. Xác nhận vạch ngang theo thời gian thực ms (độc lập với PID_SAMPLE_MS):
  // - Đủ 5 mắt (+3*Ts/nhịp -> ngưỡng 60) => luôn dừng sau đúng 20ms
  // - 4 mắt (+2*Ts/nhịp -> ngưỡng 60)    => luôn dừng sau đúng 30ms
  if (activeCount >= 5 && now > afterAvoidSlowUntil) {
    crossScoreMs = min(crossScoreMs + 3 * PID_SAMPLE_MS, 120);
  } else if (activeCount == 4 && now > afterAvoidSlowUntil) {
    crossScoreMs = min(crossScoreMs + 2 * PID_SAMPLE_MS, 120);
  } else {
    crossScoreMs = 0;
  }

  if (finishLatched) {
    statusText      = "VE DICH! (VAY TAY)";
    telTag          = "VACH_NGANG";
    isDriving       = false;
    obstacleHits    = 0;
    lostLineStartMs = 0;
    firstPidSample  = true;
    dFiltered       = 0.0f;
    stopMotors();

  } else if (crossScoreMs >= 60) {
    // STATE MACHINE: Nếu đang đi trên nhánh tránh vật cản -> gặp ngã 3 chữ T đầu tiên thì NHẬP LÀN, KHÔNG dừng đích!
    if (needMerge && now >= mergeReadyAt) {
      executeMerge(mergeDir);
      return;
    }

    statusText      = "DUNG (VACH NGANG)";
    telTag          = "VACH_NGANG";
    isDriving       = false;
    obstacleHits    = 0;
    lostLineStartMs = 0;
    firstPidSample  = true;
    dFiltered       = 0.0f;
    stopMotors();
    if (drivingAccumMs >= 3000) {
      // Đã chạy >3s và KHÔNG phải ngã 3 nhập làn -> CHẮC CHẮN LÀ VẠCH ĐÍCH -> khóa dừng hẳn + kêu tít tít!
      finishLatched  = true;
      needMerge      = false;
      unlockWaveHits = 0;
      drivingAccumMs = 0;
      showOled("VE DICH! (DUNG)", s, currentDist);
      beep(2, 120, 80);
    }

  } else if (activeCount > 0) {
    isDriving       = true;
    drivingAccumMs += PID_SAMPLE_MS;
    lostLineStartMs = 0;

    // Ngay sau khi né vật cản: nếu đâm ngang qua nhánh phụ (>=4 mắt đen) -> bẻ lái nhập làn ngay, không lao xuyên qua!
    if (now < afterAvoidSlowUntil && activeCount >= 4) {
      statusText = "NHAP LAN NHANH";
      telTag     = "DO_LINE";
      if (lastTurnDir < 0) setMotors(0, 130);
      else                 setMotors(130, 0);
      pushTelemetrySample(now, dtUs, s, activeCount, 0.0f, 0.0f, 0.0f, telTag);
      showOled(statusText, s, currentDist);
      return;
    }

    curError = (float)sumWeight / activeCount;

    if (curError < -0.2f)      lastTurnDir = -1;
    else if (curError > 0.2f)  lastTurnDir = +1;

    if (firstPidSample) {
      lastError      = curError;
      dFiltered      = 0.0f;
      firstPidSample = false;
    }

#if USE_TIME_NORMALIZED_D
    float dtSec = constrain(dtUs * 1e-6f, 0.001f, 0.1f);
    float rawDeriv = (curError - lastError) / dtSec;
    float alpha = TAU_D_SEC / (TAU_D_SEC + dtSec);
    dFiltered = alpha * dFiltered + (1.0f - alpha) * rawDeriv;
    lastError = curError;
    curCorr   = Kp * curError + Kd_time * dFiltered;
#else
    float rawDeriv = curError - lastError;
    dFiltered      = 0.82f * dFiltered + 0.18f * rawDeriv;
    lastError      = curError;
    curCorr        = Kp * curError + Kd * dFiltered;
#endif

    int baseSpd = BASE_SPEED;
    if (now < afterAvoidSlowUntil)   baseSpd = 98;
    else if (abs(curError) >= 1.4f)  baseSpd = CURVE_SPEED;

    int leftSpd  = constrain(baseSpd + (int)curCorr, -MAX_SPEED, MAX_SPEED);
    int rightSpd = constrain(baseSpd - (int)curCorr, -MAX_SPEED, MAX_SPEED);

    // Chống giật nảy trên đường thẳng & chống trôi cua gắt:
    if (abs(curError) >= 1.8f) {
      if (curError > 0) {
        if (leftSpd < 145) leftSpd = 145;
        rightSpd = 0;
      } else {
        if (rightSpd < 145) rightSpd = 145;
        leftSpd = 0;
      }
    } else {
      if (leftSpd  > 0 && leftSpd  < MOTOR_MIN_PWM) leftSpd  = MOTOR_MIN_PWM;
      if (rightSpd > 0 && rightSpd < MOTOR_MIN_PWM) rightSpd = MOTOR_MIN_PWM;
      if (leftSpd  < 0) leftSpd  = MOTOR_MIN_PWM;
      if (rightSpd < 0) rightSpd = MOTOR_MIN_PWM;
    }

    setMotors(leftSpd, rightSpd);

  } else {
    if (lostLineStartMs == 0) lostLineStartMs = now;
    unsigned long lostMs = now - lostLineStartMs;

    // Nếu mất line từ mép cua gắt (|lastError| >= 1.2) -> bỏ lướt khe, xoay tại chỗ bắt lại ngay!
    unsigned long coastLimit = (abs(lastError) >= 1.2f) ? 0 : LOST_COAST_MS;

    if (lostMs <= coastLimit) {
      isDriving  = true;
      statusText = "LUOT KHE LINE";
      telTag     = "LUOT_KHE";
      if (lastTurnDir < 0)      setMotors(MOTOR_MIN_PWM, 130);
      else if (lastTurnDir > 0) setMotors(130, MOTOR_MIN_PWM);
      else                      setMotors(BASE_SPEED, BASE_SPEED);
    } else if (lostMs <= LOST_LINE_MAX_MS) {
      isDriving      = false;
      obstacleHits   = 0;
      firstPidSample = true;
      dFiltered      = 0.0f;
      statusText     = "TIM LAI LINE";
      telTag         = "TIM_LINE";
      if (lastTurnDir < 0)      setMotors(-TURN_REV_SPEED, TURN_SPEED);
      else if (lastTurnDir > 0) setMotors(TURN_SPEED, -TURN_REV_SPEED);
      else                      setMotors(MOTOR_MIN_PWM, MOTOR_MIN_PWM);
    } else {
      isDriving      = false;
      obstacleHits   = 0;
      drivingAccumMs = 0;
      firstPidSample = true;
      dFiltered      = 0.0f;
      statusText     = "MAT LINE -> DUNG";
      telTag         = "MAT_LINE";
      stopMotors();
    }
  }

  pushTelemetrySample(now, dtUs, s, activeCount, curError, dFiltered, curCorr, telTag);
  showOled(statusText, s, currentDist);
}
