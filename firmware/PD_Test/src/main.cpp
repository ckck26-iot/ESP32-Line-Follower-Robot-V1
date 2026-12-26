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
// PROJECT: ko_dich_test_PD (SA BÀN VÒNG KÍN - CHUYÊN TỐI ƯU PD & TẦN SỐ fs)
// - Tắt dừng vạch đích & tắt tự né vật cản để không nhiễu thực nghiệm PD
// - TEST03: thấy lại line ở BẤT KỲ mắt nào thì trả về PD ngay trong chu kỳ đó
// - Sửa TEST02 tiếp tục xoay ngược hai bánh dù mắt ngoài đã thấy lại line
// - Giữ Ts/Kp/Kd/tốc độ và giữ lệnh qua khe ngắn để thử riêng điều kiện bắt lại line
// - Mỗi chu kỳ đưa một mẫu vào Ring Buffer; UDP/bộ đệm vẫn có thể mất mẫu
// - Hỗ trợ công tắc USE_TIME_NORMALIZED_D cho thực nghiệm đổi PID_SAMPLE_MS
// =========================================================================

// ================= 0. CẤU HÌNH WI-FI, TELEPLOT & PHIÊN BẢN =================
#define FW_VERSION "V1_T03_100Hz"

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

// ================= 2. THÔNG SỐ CHẠY PD & THỰC NGHIỆM TẦN SỐ LẤY MẪU =================
#define LINE_BLACK          1
#define SERVO_CENTER        90

// An toàn phần cứng cho sa bàn vòng kín: KHÔNG tự né vật cản, chỉ dừng khẩn cấp nếu vật sát đầu xe
#define ENABLE_SAFETY_STOP  1      // 1 = Bật dừng an toàn khi sát vật <= 7cm | 0 = Tắt hẳn siêu âm
#define EMERGENCY_STOP_CM   7.0f   // Chỉ dừng khi vật/chân sát <= 7cm (nhấc ra xe tự chạy tiếp)

// Tốc độ & PID khóa nhịp cố định (áp Buck ~8.2V)
#define BASE_SPEED          132
#define CURVE_SPEED         112
#define MAX_SPEED           185
#define TURN_SPEED          142    // Bánh ngoài xoay tìm line đủ khỏe ở áp 8.2V
#define TURN_REV_SPEED      145    // Bánh trong lùi dứt khoát để xoay tại chỗ ôm cua gắt
#define MOTOR_MIN_PWM       85     // Vùng chết động cơ vàng TT (dưới 85 dễ bị ghì chết)
#define RIGHT_MOTOR_TRIM    0.94f  // Bù lệch cơ khí nhẹ 6% cho bánh phải

// Chu kỳ lấy mẫu PD (ms): 50ms=20Hz | 20ms=50Hz | 10ms=100Hz (chuẩn) | 5ms=200Hz
#define PID_SAMPLE_MS       10

// Công tắc chuẩn hóa đạo hàm theo thời gian thực dt:
// 0 = Giữ công thức D của TEST01/TEST02; chưa đổi gain hoặc chuẩn hóa D
// 1 = Chuẩn hóa theo dt & hằng số thời gian tau_d (bật khi khảo sát 50/20/10/5ms)
#define USE_TIME_NORMALIZED_D 0

float Kp = 20.0f;
#if USE_TIME_NORMALIZED_D
float Kd_time = 1.45f;   // Tương đương Kd = 145.0 tại dt = 0.01s (145 * 0.01 = 1.45)
const float TAU_D_SEC = 0.045f; // Tương đương alpha = 0.82 tại dt = 0.01s
#else
float Kd = 145.0f;
#endif

#define LOST_COAST_MS        40   // Giữ nguyên đầu ra khi mất từ vùng trong
#define EDGE_LOST_HOLD_MS    20   // Giữ nguyên đầu ra ngắn khi mất từ vùng mép
#define LOST_LINE_MAX_MS     1300 // Dừng sau 1300ms LIÊN TỤC không mắt nào thấy line


// =============================================================
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Servo scanServo;
WiFiUDP udp;
bool wifiConnected = false;

float lastError      = 0.0f;
float dFiltered      = 0.0f;
bool  firstPidSample = true;
int   lastTurnDir    = 0;

unsigned long runStartMs      = 0;
unsigned long lastPidMs       = 0;
uint32_t      lastPidTickUs   = 0;
unsigned long lostLineStartMs = 0;
uint32_t      sampleCounter   = 0;

// Không dùng lostLineStartMs == 0 làm cờ, để làm việc đúng khi millis() tràn.
bool          lineLossActive    = false;
bool          recoverySearching = false;
int           recoveryDir       = 0;
unsigned long lossHoldMs        = LOST_COAST_MS;


// --- Siêu âm Non-blocking (chỉ dùng cho dừng an toàn khẩn cấp & hiển thị OLED) ---
volatile uint32_t echoStartUs      = 0;
volatile uint32_t echoDurationUs   = 0;
volatile bool     echoReady        = false;
bool              usTriggered      = false;
unsigned long     lastUltrasonicMs = 0;
float             currentDist      = 999.0f;
int               safetyHits       = 0;
bool              safetyStopped    = false;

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

// --- Dữ liệu dùng chung: mỗi mẫu có sample_id, thời gian và lệnh PWM cùng chu kỳ ---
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

char  oledStatusBuf[22] = "TEST03 100Hz";
int   oledLineBuf[5]    = {0, 0, 0, 0, 0};
float oledDistFront     = 999.0f;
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
    ringTail = (ringTail + 1) % RING_BUF_SIZE; // Ghi đè mẫu cũ nhất nếu Wi-Fi nghẽn
  }
  ringBuf[ringHead] = item;
  ringHead = nextHead;
  latestSample = item;
  for (int i = 0; i < 5; i++) oledLineBuf[i] = s[i];
  oledDistFront = currentDist;
  oledTurnDir   = lastTurnDir;
  portEXIT_CRITICAL(&sharedMux);
}

void showOled(const char* status, const int s[5], float dFront) {
  portENTER_CRITICAL(&sharedMux);
  strncpy(oledStatusBuf, status, sizeof(oledStatusBuf) - 1);
  oledStatusBuf[sizeof(oledStatusBuf) - 1] = '\0';
  for (int i = 0; i < 5; i++) oledLineBuf[i] = s[i];
  oledDistFront = dFront;
  oledTurnDir   = lastTurnDir;
  portEXIT_CRITICAL(&sharedMux);
}

// --- Core 0 Task 1: Cập nhật OLED (không chặn vòng lặp lái) ---
void oledTask(void* pvParameters) {
  char  st[22];
  int   s[5];
  float dF;
  int   nhoHuong;

  for (;;) {
    portENTER_CRITICAL(&sharedMux);
    memcpy(st, oledStatusBuf, sizeof(st));
    for (int i = 0; i < 5; i++) s[i] = oledLineBuf[i];
    dF       = oledDistFront;
    nhoHuong = oledTurnDir;
    portEXIT_CRITICAL(&sharedMux);

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    display.setCursor(0, 0);
    display.print("PD: ");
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
    display.printf("Ts:%dms DIR:%d", PID_SAMPLE_MS, nhoHuong);
    display.display();

    vTaskDelay(pdMS_TO_TICKS(180));
  }
}

// --- Core 0 Task 2: Teleplot danh định 40Hz + xả các mẫu còn trong Ring Buffer ---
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

      // 2. Gửi các mẫu đang có thành gói multi-line; dùng sample_id để kiểm tra mẫu thiếu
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

    // Chu kỳ đặt 25ms cho Core 0; thời gian thực còn phụ thuộc lịch chạy và mạng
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

// ================= TEST03: MẤT LINE NGẮN & TRẢ VỀ PD NGAY KHI THẤY LINE =================
void resetLineRecovery() {
  lineLossActive    = false;
  recoverySearching = false;
  recoveryDir       = 0;
  lostLineStartMs   = 0;
  lossHoldMs        = LOST_COAST_MS;
}

void beginLineLoss(unsigned long now) {
  lineLossActive    = true;
  recoverySearching = false;
  lostLineStartMs   = now;
  recoveryDir       = lastTurnDir; // Chốt một hướng cho cả lần mất line
  lossHoldMs = (abs(lastError) >= 1.2f) ? EDGE_LOST_HOLD_MS : LOST_COAST_MS;
}

// Hàm này chạy đúng một lần mỗi chu kỳ PD. Không có delay hoặc gửi Wi-Fi ở đây.
void controlStep(unsigned long now, uint32_t dtUs, const int s[5],
                 int activeCount, int sumWeight) {
  const char* statusText = "DO LINE";
  const char* telTag     = "DO_LINE";
  float curError = 0.0f;
  float curCorr  = 0.0f;
  const float measuredError = activeCount > 0 ? (float)sumWeight / activeCount : 0.0f;
  bool runPD = false;

  if (safetyStopped) {
    // Dừng ngay; không trì hoãn qua khoảng giữ lệnh hay xác nhận line.
    resetLineRecovery();
    firstPidSample = true;
    dFiltered = 0.0f;
    statusText = "AN TOAN (SAT VAT)";
    telTag = "SAFETY_STOP";
    stopMotors();
  } else if (activeCount > 0) {
    // TEST03: không bỏ qua S1/S5 hay S1+S2/S4+S5 khi đang xoay tìm.
    // Cả trường hợp đang giữ lệnh, đang tìm hoặc đã dừng vì mất line đều
    // trở về phản hồi PD ngay. Không đợi mắt trong và không giữ lệnh lùi cũ.
    // D được khởi tạo tại phép đo đầu tiên, rồi theo dõi các mẫu hợp lệ tiếp theo.
    if (lineLossActive) resetLineRecovery();
    runPD = true;
  } else {
    // Chỉ xử lý tìm line khi CẢ NĂM mắt đều không thấy line.
    if (!lineLossActive) beginLineLoss(now);
    const uint32_t lostMs = (uint32_t)(now - lostLineStartMs);
    // Không tính D xuyên qua khoảng không có phép đo vị trí line hợp lệ.
    firstPidSample = true;
    dFiltered = 0.0f;

    // Giữ ranh giới <= như TEST02: 40ms giữ tại 0/10/20/30/40ms;
    // mất từ mép giữ tại 0/10/20ms, bắt đầu xoay ở chu kỳ tiếp theo.
    if (!recoverySearching && lostMs > lossHoldMs) recoverySearching = true;

    if (lostMs >= LOST_LINE_MAX_MS) {
      statusText = "MAT LINE -> DUNG";
      telTag = "MAT_LINE";
      stopMotors();
      // Chờ thấy lại line để chạy tiếp; không khóa vĩnh viễn.
    } else if (!recoverySearching) {
      statusText = "GIU LENH QUA KHE";
      telTag = "LUOT_KHE";
      // KHÔNG gọi setMotors(): hardware PWM tiếp tục lệnh cũ.
      // Tránh trim 0.94 lặp lại nếu lấy lastAppliedPwmR rồi đưa qua setMotors.
    } else if (recoveryDir == 0) {
      statusText = "DAT XE VAO LINE";
      telTag = "WAIT_LINE";
      stopMotors(); // Chưa có hướng tin cậy: chờ line, không bò thẳng mù.
    } else {
      statusText = "TIM LAI LINE";
      telTag = "TIM_LINE";
      if (recoveryDir < 0) setMotors(-TURN_REV_SPEED, TURN_SPEED);
      else                 setMotors(TURN_SPEED, -TURN_REV_SPEED);
    }
  }

  if (runPD) {
    curError = measuredError;
    if (curError < -0.2f)      lastTurnDir = -1;
    else if (curError > 0.2f)  lastTurnDir = +1;

    if (firstPidSample) {
      lastError = curError;
      dFiltered = 0.0f;
      firstPidSample = false;
    }

#if USE_TIME_NORMALIZED_D
    float dtSec = constrain(dtUs * 1e-6f, 0.001f, 0.1f);
    float rawDeriv = (curError - lastError) / dtSec;
    float alpha = TAU_D_SEC / (TAU_D_SEC + dtSec);
    dFiltered = alpha * dFiltered + (1.0f - alpha) * rawDeriv;
    lastError = curError;
    curCorr = Kp * curError + Kd_time * dFiltered;
#else
    float rawDeriv = curError - lastError;
    dFiltered = 0.82f * dFiltered + 0.18f * rawDeriv;
    lastError = curError;
    curCorr = Kp * curError + Kd * dFiltered;
#endif

    // Giữ luật PD/cua gắt và các gain của TEST01/TEST02 trong lượt TEST03 này.
    int baseSpd = (abs(curError) >= 1.4f) ? CURVE_SPEED : BASE_SPEED;
    int leftSpd  = constrain(baseSpd + (int)curCorr, -MAX_SPEED, MAX_SPEED);
    int rightSpd = constrain(baseSpd - (int)curCorr, -MAX_SPEED, MAX_SPEED);
    if (abs(curError) >= 1.8f) {
      if (curError > 0) {
        if (leftSpd < 145) leftSpd = 145;
        rightSpd = 0;
      } else {
        if (rightSpd < 145) rightSpd = 145;
        leftSpd = 0;
      }
    } else {
      if (leftSpd > 0 && leftSpd < MOTOR_MIN_PWM) leftSpd = MOTOR_MIN_PWM;
      if (rightSpd > 0 && rightSpd < MOTOR_MIN_PWM) rightSpd = MOTOR_MIN_PWM;
      if (leftSpd < 0) leftSpd = MOTOR_MIN_PWM;
      if (rightSpd < 0) rightSpd = MOTOR_MIN_PWM;
    }
    setMotors(leftSpd, rightSpd);
  }

  // Giữ đủ 18 cột. Error/corr chỉ có nghĩa vị trí/PD trong DO_LINE.
  // TEST03 không còn BAT_LAI; TIM_LINE chỉ xuất hiện khi activeCount == 0.
  pushTelemetrySample(now, dtUs, s, activeCount, curError, dFiltered, curCorr, telTag);
  showOled(statusText, s, currentDist);
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);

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

// ================= LOOP CHÍNH (NHỊP PD + ĐO dt_us + RING BUFFER) =================
void loop() {
  unsigned long now = millis();

  // 1. Siêu âm Non-blocking mỗi 40ms (chỉ dừng an toàn khẩn cấp <= 7cm, KHÔNG tự né vật!)
#if ENABLE_SAFETY_STOP
  if (now - runStartMs > 300 && now - lastUltrasonicMs >= 40) {
    lastUltrasonicMs = now;

    if (usTriggered) {
      if (echoReady) {
        noInterrupts();
        uint32_t dur = echoDurationUs;
        echoReady = false;
        interrupts();
        float cm = dur * 0.0343f / 2.0f;
        currentDist = (cm >= 2.0f) ? cm : 999.0f;
      } else {
        currentDist = 999.0f;
      }

      if (currentDist <= EMERGENCY_STOP_CM) {
        safetyHits = min(safetyHits + 1, 5);
        if (safetyHits >= 2) safetyStopped = true;
      } else {
        if (safetyHits > 0) safetyHits--;
        if (safetyHits == 0) safetyStopped = false;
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
#endif

  // 2. Khóa nhịp lấy mẫu PD cố định (không trôi pha) & đo chu kỳ thực tế dt_us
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

  controlStep(now, dtUs, s, activeCount, sumWeight);
}
