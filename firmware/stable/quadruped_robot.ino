#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "BluetoothSerial.h"

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
BluetoothSerial SerialBT;

#define SERVO_FREQ 50
#define PLOT_MODE  true  // true = Xuất đồ thị Serial Plotter chuẩn theo ảnh mẫu

// Thông số chuẩn của đồ thị mẫu (CENTER = 325, AMPLITUDE = 50)
#define PLOT_CENTER      325.0f
#define PLOT_KNEE_OFFSET -100.0f // Nền của Servo1 ở mức 325 - 100 = 225

// Dải xung chuẩn 0° - 180°
#define MG90S_MIN  110.0f
#define MG90S_MAX  500.0f
#define SG90_MIN   115.0f
#define SG90_MAX   490.0f

// Sơ đồ 8 kênh chân + 1 kênh cổ trên PCA9685
#define RR_HIP     0   // Hông sau phải   (MG90S)
#define RR_KNEE    1   // Gối sau phải    (MG90S)
#define FR_HIP     2   // Hông trước phải (MG90S)
#define FR_KNEE    3   // Gối trước phải  (SG90)
#define RL_HIP     4   // Hông sau trái   (MG90S)
#define RL_KNEE    5   // Gối sau trái    (MG90S)
#define FL_HIP     6   // Hông trước trái (MG90S)
#define FL_KNEE    7   // Gối trước trái  (SG90)
#define NECK_SERVO 12  // Servo SG90 quay đầu gắn HC-SR04

// Chân cắm cảm biến siêu âm HC-SR04 trên ESP32
#define TRIG_PIN   18
#define ECHO_PIN   19

// Ngưỡng khoảng cách đi theo vật (đã thu gọn về 32cm để không bắn trúng mặt bàn)
#define DIST_TOO_CLOSE 10.0f // < 10cm: Quá gần -> Đi lùi ('B')
#define DIST_STOP_MAX  16.0f // 10cm - 16cm: Vừa tầm -> Đứng yên ('1')
#define DIST_FOLLOW    32.0f // 16cm - 32cm: Có vật -> Đi tiến/rẽ bám theo

// 1. MẢNG GÓC TRẠNG THÁI NGỒI (SIT POSE)
const float sitAngles[8] = {
  0.0f,   // Kênh 0: RR_HIP
  180.0f, // Kênh 1: RR_KNEE
  0.0f,   // Kênh 2: FR_HIP
  180.0f, // Kênh 3: FR_KNEE
  180.0f, // Kênh 4: RL_HIP
  10.0f,  // Kênh 5: RL_KNEE
  180.0f, // Kênh 6: FL_HIP
  0.0f    // Kênh 7: FL_KNEE
};

// 2. MẢNG GÓC TRẠNG THÁI ĐỨNG (STAND POSE)
float standAngles[8] = {
  55.0f,  // Kênh 0: RR_HIP
  40.0f,  // Kênh 1: RR_KNEE
  83.0f,  // Kênh 2: FR_HIP
  38.0f,  // Kênh 3: FR_KNEE
  125.0f, // Kênh 4: RL_HIP
  155.0f, // Kênh 5: RL_KNEE
  115.0f, // Kênh 6: FL_HIP
  95.0f   // Kênh 7: FL_KNEE
};

// 3. THÔNG SỐ SÓNG ĐÃ CHUẨN HÓA THEO HÌNH MẪU
float ampHipFront = 18.0f;  // Biên độ 2 khớp Hông TRƯỚC
float ampHipRear  = 23.08f; // Biên độ 2 khớp Hông SAU (~50 xung PWM như đồ thị)
float ampKnee     = 23.08f; // Biên độ nhấc Gối (~50 xung PWM, từ 225 lên 275)
float phaseSpeed  = 0.18f;  // Tốc độ pha chuẩn (~42 mẫu / 1 chu kỳ sóng như hình)
float phase       = 0.0f;
float walkBlend   = 0.0f;

int forwardHipSign = 1;
char currentMode = '1';
float currentAngles[8];

// Biến điều khiển Servo cổ (Kênh 12) và đo siêu âm bằng Ngắt (Không làm giật servo)
bool autoFollow = true;
float neckAngle = 90.0f;
float neckSweepStep = 3.0f; // Tốc độ quét cổ
unsigned long lastSonarMs = 0;
float filteredDistance = 999.0f;
int detectCount = 0;        // Đếm xác nhận vật cản thật (chống nhiễu nguồn)

volatile unsigned long echoStartUs = 0;
volatile unsigned long echoDurationUs = 0;
volatile bool echoDone = false;

// Hàm ngắt phần cứng đọc xung ECHO ngầm (0ms delay, tuyệt đối không làm giật chân)
void IRAM_ATTR echoISR() {
  if (digitalRead(ECHO_PIN) == HIGH) {
    echoStartUs = micros();
  } else {
    echoDurationUs = micros() - echoStartUs;
    echoDone = true;
  }
}

// Biến lưu độ lệch xung thực tế của bước đi để vẽ đồ thị quanh mốc 325 và 225
float plotServo0 = PLOT_CENTER;
float plotServo1 = PLOT_CENTER + PLOT_KNEE_OFFSET;

void printPlotterData() {
  if (PLOT_MODE) {
    Serial.print("Servo0:");
    Serial.print((int)roundf(plotServo0));
    Serial.print(",Servo1:");
    Serial.println((int)roundf(plotServo1));
  }
}

// Chuyển từ 1 số thực thành tín hiệu xung PWM (Hỗ trợ cả Kênh 12 SG90)
void writeServoFloat(int channel, float angle) {
  angle = constrain(angle, 0.0f, 180.0f);

  bool isSG90 = (channel == FR_KNEE || channel == FL_KNEE || channel == NECK_SERVO);
  float minP = isSG90 ? SG90_MIN : MG90S_MIN;
  float maxP = isSG90 ? SG90_MAX : MG90S_MAX;

  float exactPulse = minP + (angle / 180.0f) * (maxP - minP);
  pwm.setPWM(channel, 0, (uint16_t)roundf(exactPulse));
}

// Phát xung kích TRIG và cập nhật khoảng cách đã lọc nhiễu
void updateSonarNonBlocking() {
  if (millis() - lastSonarMs >= 60) {
    lastSonarMs = millis();

    // 1. Kiểm tra kết quả từ lần bắn sóng trước
    float rawDist = 999.0f;
    if (echoDone) {
      unsigned long dur = echoDurationUs;
      echoDone = false;
      // Chỉ nhận xung hợp lệ từ 3cm (175us) đến 80cm (4660us)
      if (dur >= 175 && dur <= 4660) {
        rawDist = (dur * 0.0343f) / 2.0f;
      }
    }

    // 2. Bộ lọc chống nhảy số ảo do sụt áp nguồn
    if (rawDist <= DIST_FOLLOW) {
      detectCount = min(5, detectCount + 1);
      if (filteredDistance > 100.0f) {
        filteredDistance = rawDist;
      } else {
        filteredDistance = filteredDistance * 0.6f + rawDist * 0.4f;
      }
    } else {
      detectCount = max(0, detectCount - 1);
      if (detectCount == 0) {
        filteredDistance = 999.0f;
      }
    }

    // 3. Bắn xung TRIG mới (chỉ tốn 10 micro-giây)
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
  }
}

void moveSmoothToPose(const float targetPose[8], int durationMs) {
  float startPose[8];
  for (int i = 0; i < 8; i++) {
    startPose[i] = currentAngles[i];
  }

  int steps = durationMs / 25;
  for (int s = 1; s <= steps; s++) {
    float t = (float)s / (float)steps;
    float smoothT = t * t * (3.0f - 2.0f * t);

    for (int i = 0; i < 8; i++) {
      currentAngles[i] = startPose[i] + (targetPose[i] - startPose[i]) * smoothT;
      writeServoFloat(i, currentAngles[i]);
    }
    printPlotterData();
    delay(25);
  }
}

void updateSingleLeg(int hipCh, int kneeCh, float legPhase, float hipAmp, float kneeAmp, int walkDir) {
  int sideHipSign = (hipCh < 4) ? 1 : -1;
  float hipWave = -cosf(legPhase) * walkDir * forwardHipSign;
  float hipOffset = hipWave * hipAmp * sideHipSign;

  float sinWave = sinf(legPhase);
  float liftWave = (sinWave > 0.0f) ? sinWave : 0.0f;

  int sideKneeLiftSign = (kneeCh < 4) ? 1 : -1;
  float kneeOffset = liftWave * kneeAmp * sideKneeLiftSign;

  currentAngles[hipCh]  = standAngles[hipCh]  + (hipOffset * walkBlend);
  currentAngles[kneeCh] = standAngles[kneeCh] + (kneeOffset * walkBlend);

  writeServoFloat(hipCh,  currentAngles[hipCh]);
  writeServoFloat(kneeCh, currentAngles[kneeCh]);

  if (hipCh == RR_HIP) {
    float pulsePerDeg = (MG90S_MAX - MG90S_MIN) / 180.0f;
    float hipPulseDelta  = (hipWave * hipAmp * walkBlend) * pulsePerDeg;
    float kneePulseDelta = (liftWave * kneeAmp * walkBlend) * pulsePerDeg;

    plotServo0 = PLOT_CENTER + hipPulseDelta;
    plotServo1 = (PLOT_CENTER + PLOT_KNEE_OFFSET) + kneePulseDelta;
  }
}

// Hàm xử lý Quét đầu (Kênh 12) + Bám theo vật cản đã lọc nhiễu
void updateAutoFollow() {
  updateSonarNonBlocking();

  // Khi thấy vật cản trong tầm (<= 32cm) -> Cấp điện lại cho 4 khớp Hông để bước đi
  if (detectCount >= 2 && filteredDistance <= DIST_FOLLOW) {
    if (filteredDistance < DIST_TOO_CLOSE) {
      currentMode = 'B';
      neckAngle += (90.0f - neckAngle) * 0.2f;
    } else if (filteredDistance <= DIST_STOP_MAX) {
      currentMode = '1';
      neckAngle += (90.0f - neckAngle) * 0.2f;
    } else {
      if (neckAngle > 110.0f) {
        currentMode = 'L';
        neckAngle -= 1.5f;
      } else if (neckAngle < 70.0f) {
        currentMode = 'R';
        neckAngle += 1.5f;
      } else {
        currentMode = 'F';
        neckAngle += (90.0f - neckAngle) * 0.2f;
      }
    }
  } 
  // Khi đứng yên quét cổ tìm vật -> Ngắt xung 4 khớp Hông (0, 2, 4, 6) để dồn nguồn cho Cổ Kênh 12
  else {
    currentMode = '1';
    if (walkBlend == 0.0f) {
      pwm.setPWM(RR_HIP, 0, 0);
      pwm.setPWM(FR_HIP, 0, 0);
      pwm.setPWM(RL_HIP, 0, 0);
      pwm.setPWM(FL_HIP, 0, 0);
    }

    neckAngle += neckSweepStep;
    if (neckAngle >= 145.0f) {
      neckAngle = 145.0f;
      neckSweepStep = -3.0f;
    } else if (neckAngle <= 35.0f) {
      neckAngle = 35.0f;
      neckSweepStep = 3.0f;
    }
  }

  writeServoFloat(NECK_SERVO, neckAngle);
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin("QUADRUPED ROBOT");

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), echoISR, CHANGE);

  Wire.begin(21, 22);
  Wire.setClock(400000);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);
  delay(100);

  // Test quét nhẹ đầu Kênh 12 ngay lúc khởi động để kiểm tra nguồn servo cổ
  writeServoFloat(NECK_SERVO, 90.0f);
  for (int i = 0; i < 8; i++) {
    currentAngles[i] = sitAngles[i];
    writeServoFloat(i, currentAngles[i]);
  }
  delay(1500);

  moveSmoothToPose(standAngles, 1000);
  delay(500);

  currentMode = '1';
  walkBlend = 0.0f;
}

void loop() {
  while (Serial.available() || SerialBT.available()) {
    char c = Serial.available() ? toupper(Serial.read()) : toupper(SerialBT.read());

    if (c == 'A') {
      autoFollow = true;
    } else if (c == '0') {
      autoFollow = false;
      currentMode = '0';
      walkBlend = 0.0f;
      writeServoFloat(NECK_SERVO, 90.0f);
      moveSmoothToPose(sitAngles, 1000);
    } else if (c == '1') {
      autoFollow = false;
      currentMode = '1';
      walkBlend = 0.0f;
      writeServoFloat(NECK_SERVO, 90.0f);
      moveSmoothToPose(standAngles, 800);
    } else if (c == 'F' || c == 'B' || c == 'L' || c == 'R') {
      autoFollow = false;
      if (currentMode == '0') {
        moveSmoothToPose(standAngles, 1000);
      }
      currentMode = c;
    } else if (c == '+') {
      ampHipRear = min(35.0f, ampHipRear + 2.0f);
    } else if (c == '-') {
      ampHipRear = max(10.0f, ampHipRear - 2.0f);
    } else if (c == 'I') {
      forwardHipSign *= -1;
    }
  }

  if (autoFollow && currentMode != '0') {
    updateAutoFollow();
  }

  if (currentMode == 'F' || currentMode == 'B' || currentMode == 'L' || currentMode == 'R') {
    if (walkBlend < 1.0f) {
      walkBlend = min(1.0f, walkBlend + 0.08f);
    }

    int walkDir = (currentMode == 'B') ? -1 : 1;
    float leftScale  = 1.0f;
    float rightScale = 1.0f;

    if (currentMode == 'L') {
      leftScale  = 0.3f;
      rightScale = 1.2f;
    } else if (currentMode == 'R') {
      rightScale = 0.3f;
      leftScale  = 1.2f;
    }

    updateSingleLeg(FR_HIP, FR_KNEE, phase, ampHipFront * rightScale, ampKnee, walkDir);
    updateSingleLeg(RL_HIP, RL_KNEE, phase, ampHipRear  * leftScale,  ampKnee, walkDir);

    updateSingleLeg(FL_HIP, FL_KNEE, phase + PI, ampHipFront * leftScale,  ampKnee, walkDir);
    updateSingleLeg(RR_HIP, RR_KNEE, phase + PI, ampHipRear  * rightScale, ampKnee, walkDir);

    phase += phaseSpeed;
    if (phase >= TWO_PI) {
      phase -= TWO_PI;
    }
  } else if (currentMode == '1' && walkBlend > 0.0f) {
    walkBlend = max(0.0f, walkBlend - 0.1f);
    updateSingleLeg(FR_HIP, FR_KNEE, phase, ampHipFront, ampKnee, 1);
    updateSingleLeg(RL_HIP, RL_KNEE, phase, ampHipRear,  ampKnee, 1);
    updateSingleLeg(FL_HIP, FL_KNEE, phase + PI, ampHipFront, ampKnee, 1);
    updateSingleLeg(RR_HIP, RR_KNEE, phase + PI, ampHipRear,  ampKnee, 1);
  }

  printPlotterData();
  delay(25);
}