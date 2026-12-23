#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

#define SERVO_FREQ  50
#define PCA_SDA_PIN 21
#define PCA_SCL_PIN 22
#define AUX_SDA_PIN 32
#define AUX_SCL_PIN 33
#define OLED_ADDR   0x3C
#define MPU_ADDR    0x68

#define MG90S_MIN 110.0f
#define MG90S_MAX 500.0f
#define SG90_MIN  115.0f
#define SG90_MAX  490.0f

#define RR_HIP  0
#define RR_KNEE 1
#define FR_HIP  2
#define FR_KNEE 3
#define RL_HIP  4
#define RL_KNEE 5
#define FL_HIP  6
#define FL_KNEE 7

static constexpr float F_PI = 3.14159265f;
static constexpr float F_2PI = 6.28318531f;
static constexpr float F_RAD2DEG = 57.2957795f;

Adafruit_PWMServoDriver pwm(0x40, Wire);
Adafruit_SSD1306 display(128, 64, &Wire1, -1);

void initWebController();
void loopWebController();
int getWifiClientCount();

const float sitAngles[8] = {0, 180, 0, 180, 180, 10, 180, 0};
float standAngles[8] = {55, 40, 83, 38, 125, 155, 115, 95};

const float FWD_HIP_FRONT = 20.78f, FWD_HIP_REAR = 16.62f;
const float FWD_KNEE_FRONT = 26.80f, FWD_KNEE_REAR = 29.21f;
const float FWD_SPEED = 0.195f, FWD_DUTY = 0.735f, FWD_STANCE = -1.84f;
const float FWD_HIP_BIAS = 1.09f, FWD_REAR_BIAS = 0.67f, FWD_PITCH_TRIM = 0.17f;

const float BWD_HIP_FRONT = 21.50f, BWD_HIP_REAR = 21.02f;
const float BWD_KNEE_FRONT = 31.13f, BWD_KNEE_REAR = 28.28f;
const float BWD_SPEED = 0.173f, BWD_DUTY = 0.631f, BWD_STANCE = -0.93f;
const float BWD_HIP_BIAS = 0.08f, BWD_REAR_BIAS = 0.15f, BWD_KNEE_BOOST = 0.99f, BWD_PITCH_TRIM = 1.69f;

const float TURN_IN_SCALE = 0.932f, TURN_OUT_SCALE = 1.025f, TURN_REAR_RAT = 1.031f;
const float TURN_IN_KNEE = 26.27f, TURN_OUT_KNEE = 25.00f;
const float TURN_SPEED = 0.180f, TURN_DUTY = 0.646f, TURN_STANCE = 0.18f, TURN_HIP_BIAS = 3.13f;

const float MAX_HIP_WALK = 24.0f, MAX_HIP_TURN = 25.0f, MAX_KNEE_SWING = 35.0f;

const float strideScale = 1.00f;
float phase = 0.0f, walkBlend = 0.0f;
char currentMode = '1', lastMotionMode = 'F';
float currentAngles[8];
uint16_t lastPwm[8];

bool oledReady = false, oledInfoMode = false, oledDirty = true;
int lastClientCount = -1;

bool mpuReady = false;
float gxBias = 0.0f, gyBias = 0.0f, gzBias = 0.0f;
float imuZSign = 1.0f, rollZero = 0.0f, pitchZero = 0.0f;
float imuRoll = 0.0f, imuPitch = 0.0f, imuYawRate = 0.0f, imuYawErr = 0.0f;

unsigned long lastGaitMs = 0, lastOledUpdateMs = 0, nextBlinkMs = 3200;
bool isBlinking = false;
int idleLookOffset = 0;

void mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(MPU_ADDR);
  Wire1.write(reg);
  Wire1.write(val);
  Wire1.endTransmission();
}

bool mpuReadRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire1.beginTransmission(MPU_ADDR);
  Wire1.write(0x3B);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom(MPU_ADDR, 14) != 14) return false;
  ax = (int16_t)((Wire1.read() << 8) | Wire1.read());
  ay = (int16_t)((Wire1.read() << 8) | Wire1.read());
  az = (int16_t)((Wire1.read() << 8) | Wire1.read());
  Wire1.read();
  Wire1.read();
  gx = (int16_t)((Wire1.read() << 8) | Wire1.read());
  gy = (int16_t)((Wire1.read() << 8) | Wire1.read());
  gz = (int16_t)((Wire1.read() << 8) | Wire1.read());
  return true;
}

void initAuxBus() {
  Wire1.begin(AUX_SDA_PIN, AUX_SCL_PIN, 400000);
  Wire1.setTimeOut(12);
  delay(15);
  oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);

  Wire1.beginTransmission(MPU_ADDR);
  mpuReady = (Wire1.endTransmission() == 0);
  if (mpuReady) {
    mpuWriteReg(0x6B, 0x01);
    delay(20);
    mpuWriteReg(0x1A, 0x03);
    mpuWriteReg(0x19, 0x04);
    mpuWriteReg(0x1B, 0x00);
    mpuWriteReg(0x1C, 0x00);
  }
}

void calibrateMpu6050() {
  if (!mpuReady) return;
  float sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  int ok = 0;
  for (int i = 0; i < 50; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) {
      sax += ax * (1.0f / 16384.0f);
      say += ay * (1.0f / 16384.0f);
      saz += az * (1.0f / 16384.0f);
      sgx += gx * (1.0f / 131.0f);
      sgy += gy * (1.0f / 131.0f);
      sgz += gz * (1.0f / 131.0f);
      ok++;
    }
    delay(5);
  }
  if (ok < 15) return;
  float inv = 1.0f / (float)ok;
  float ax0 = sax * inv, ay0 = say * inv, az0 = saz * inv;
  gxBias = sgx * inv;
  gyBias = sgy * inv;
  gzBias = sgz * inv;
  imuZSign = (az0 < 0.0f) ? -1.0f : 1.0f;
  rollZero = atan2f(ay0, az0 * imuZSign) * F_RAD2DEG;
  pitchZero = atan2f(-ax0, sqrtf(ay0 * ay0 + az0 * az0)) * F_RAD2DEG;
  imuRoll = imuPitch = imuYawRate = imuYawErr = 0.0f;
  oledDirty = true;
}

void updateMpu6050() {
  if (!mpuReady) return;
  int16_t axr, ayr, azr, gxr, gyr, gzr;
  if (!mpuReadRaw(axr, ayr, azr, gxr, gyr, gzr)) return;

  float ax = axr * (1.0f / 16384.0f);
  float ay = ayr * (1.0f / 16384.0f);
  float az = azr * (1.0f / 16384.0f);
  float gxRaw = gxr * (1.0f / 131.0f);
  float gyRaw = gyr * (1.0f / 131.0f);
  float gzRaw = gzr * (1.0f / 131.0f);

  if (currentMode == '1' && walkBlend == 0.0f && fabsf(gzRaw - gzBias) < 4.0f) {
    gxBias += 0.05f * (gxRaw - gxBias);
    gyBias += 0.05f * (gyRaw - gyBias);
    gzBias += 0.05f * (gzRaw - gzBias);
    imuYawErr = 0.0f;
  }

  float gx = gxRaw - gxBias;
  float gy = gyRaw - gyBias;
  float gz = gzRaw - gzBias;
  float rollAcc = atan2f(ay, az * imuZSign) * F_RAD2DEG - rollZero;
  float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az)) * F_RAD2DEG - pitchZero;

  imuRoll = 0.94f * (imuRoll + gx * imuZSign * 0.020f) + 0.06f * rollAcc;
  imuPitch = 0.94f * (imuPitch + gy * 0.020f) + 0.06f * pitchAcc;
  imuYawRate = gz * imuZSign;
}

void writeServoFloat(int ch, float angle) {
  angle = constrain(angle, 0.0f, 180.0f);
  bool sg = (ch == FR_KNEE || ch == FL_KNEE);
  float minP = sg ? SG90_MIN : MG90S_MIN;
  float maxP = sg ? SG90_MAX : MG90S_MAX;
  uint16_t tick = (uint16_t)roundf(minP + angle * ((maxP - minP) * (1.0f / 180.0f)));
  if (tick != lastPwm[ch]) {
    lastPwm[ch] = tick;
    pwm.setPWM(ch, 0, tick);
  }
}

void moveSmoothToPose(const float target[8], int durationMs) {
  float start[8];
  memcpy(start, currentAngles, sizeof(start));
  int steps = max(1, durationMs / 20);
  float invSteps = 1.0f / (float)steps;
  for (int s = 1; s <= steps; s++) {
    float t = (float)s * invSteps;
    float k = t * t * (3.0f - 2.0f * t);
    for (int i = 0; i < 8; i++) {
      currentAngles[i] = start[i] + (target[i] - start[i]) * k;
      writeServoFloat(i, currentAngles[i]);
    }
    unsigned long waitEnd = millis() + 20;
    while (millis() < waitEnd) {
      loopWebController();
      delay(1);
    }
  }
}

void standUpSafe() {
  float mid[8];
  for (int i = 0; i < 8; i++) {
    bool isRear = (i == RR_HIP || i == RR_KNEE || i == RL_HIP || i == RL_KNEE);
    mid[i] = currentAngles[i] + (standAngles[i] - currentAngles[i]) * (isRear ? 0.75f : 0.20f);
  }
  moveSmoothToPose(mid, 450);
  moveSmoothToPose(standAngles, 650);
}

void sitDownSafe() {
  float mid[8];
  for (int i = 0; i < 8; i++) {
    bool isFront = (i == FR_HIP || i == FR_KNEE || i == FL_HIP || i == FL_KNEE);
    mid[i] = currentAngles[i] + (sitAngles[i] - currentAngles[i]) * (isFront ? 0.75f : 0.35f);
  }
  moveSmoothToPose(mid, 450);
  moveSmoothToPose(sitAngles, 550);
}

const char *modeLabel(char m) {
  switch (m) {
    case 'F': return "DI TIEN";
    case 'B': return "DI LUI";
    case 'L': return "RE TRAI";
    case 'R': return "RE PHAI";
    case '0': return "NGOI NGHI";
    default:  return "DUNG YEN";
  }
}

void drawEyePair(int dx, int w, int h, int r) {
  display.fillRoundRect(36 + dx - w / 2, 26 - h / 2, w, h, r, SSD1306_WHITE);
  display.fillRoundRect(92 + dx - w / 2, 26 - h / 2, w, h, r, SSD1306_WHITE);
}

void drawOledSplash() {
  if (!oledReady) return;
  display.clearDisplay();
  display.drawRoundRect(2, 2, 124, 60, 6, SSD1306_WHITE);
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(10, 8);
  display.print("QUADRUPED");
  display.setTextSize(1);
  display.setCursor(90, 15);
  display.print("DOG");
  display.drawFastHLine(10, 29, 108, SSD1306_WHITE);
  display.setCursor(10, 35);
  display.printf("BUS:32/33 MPU:%s", mpuReady ? "OK" : "OFF");
  display.setCursor(10, 48);
  display.print("192.168.4.1");
  display.display();
}

void drawCuteEyes() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  if (currentMode == '0') {
    drawEyePair(0, 32, 5, 2);
    display.setCursor(104, 6);
    display.print("zZz");
  } else if (isBlinking && currentMode == '1') {
    drawEyePair(0, 30, 4, 2);
  } else if (currentMode == 'F') {
    drawEyePair(0, 30, 28, 10);
    display.fillCircle(36, 42, 13, SSD1306_BLACK);
    display.fillCircle(92, 42, 13, SSD1306_BLACK);
  } else if (currentMode == 'B') {
    drawEyePair(0, 30, 16, 5);
    display.fillCircle(36, 28, 3, SSD1306_BLACK);
    display.fillCircle(92, 28, 3, SSD1306_BLACK);
  } else if (currentMode == 'L' || currentMode == 'R') {
    int dx = (currentMode == 'L') ? -9 : 9;
    int px = (dx > 0) ? 5 : -5;
    drawEyePair(dx, 28, 28, 9);
    display.fillCircle(36 + dx + px, 22, 4, SSD1306_BLACK);
    display.fillCircle(92 + dx + px, 22, 4, SSD1306_BLACK);
  } else {
    drawEyePair(idleLookOffset, 28, 30, 10);
    display.fillCircle(31 + idleLookOffset, 20, 3, SSD1306_BLACK);
    display.fillCircle(87 + idleLookOffset, 20, 3, SSD1306_BLACK);
  }
  display.drawFastHLine(0, 51, 128, SSD1306_WHITE);
  display.setCursor(2, 55);
  display.printf("WF:%d", getWifiClientCount());
  display.setCursor(44, 55);
  display.print(modeLabel(currentMode));
  display.display();
}

void drawInfoScreen() {
  display.clearDisplay();
  display.fillRect(0, 0, 128, 14, SSD1306_WHITE);
  display.setTextSize(1);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(4, 3);
  display.print("QUADRUPED ROBOT");
  display.setCursor(84, 3);
  display.printf("WF:%d", getWifiClientCount());
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(2, 18);
  display.print("192.168.4.1 32/33");
  display.setCursor(2, 30);
  display.printf("Mode:%s", modeLabel(currentMode));
  display.setCursor(2, 42);
  display.print("50Hz Hybrid");
  display.setCursor(2, 54);
  if (mpuReady) display.printf("R%+.0f P%+.0f Y%+.0f", imuRoll, imuPitch, imuYawRate);
  else          display.print("MPU:OFF 32/33");
  display.display();
}

void updateOled() {
  if (!oledReady) return;
  unsigned long now = millis();
  int clients = getWifiClientCount();
  if (clients != lastClientCount) { lastClientCount = clients; oledDirty = true; }

  if (!oledInfoMode && currentMode == '1') {
    if (!isBlinking && now >= nextBlinkMs) {
      isBlinking = true; oledDirty = true; nextBlinkMs = now + 140;
    } else if (isBlinking && now >= nextBlinkMs) {
      isBlinking = false;
      int r = (now / 137) % 3;
      idleLookOffset = (r == 0) ? -4 : (r == 1 ? 0 : 4);
      oledDirty = true;
      nextBlinkMs = now + 2600 + (now % 1800);
    }
  } else if (isBlinking) {
    isBlinking = false; oledDirty = true;
  }

  if (oledInfoMode && (now - lastOledUpdateMs >= 500UL)) oledDirty = true;
  if (!oledDirty) return;

  bool moving = (currentMode == 'F' || currentMode == 'B' || currentMode == 'L' || currentMode == 'R');
  if (oledInfoMode && moving && (now - lastOledUpdateMs < 500UL)) return;

  lastOledUpdateMs = now;
  oledDirty = false;
  if (oledInfoMode) drawInfoScreen();
  else              drawCuteEyes();
}

void updateSingleLeg(int hipCh, int kneeCh, float legPhase, float hipAmp, float kneeAmp,
                     int walkDir, float duty, float stanceCompAmp, float hipBiasDeg,
                     float rearBias, float dirPitch, float hipLim) {
  bool isRight = (hipCh < 4);
  bool isFront = (hipCh == FR_HIP || hipCh == FL_HIP);
  int sideSign = isRight ? 1 : -1;

  float wrapped = fmodf(legPhase, F_2PI);
  if (wrapped < 0.0f) wrapped += F_2PI;
  float u = wrapped * (1.0f / F_2PI);
  float swingFrac = 1.0f - duty;
  float hipWave, liftWave, stanceComp;

  if (u < swingFrac) {
    float s = u / swingFrac;
    float sHip = s - sinf(F_2PI * s) * (1.0f / F_2PI);
    hipWave = -cosf(F_PI * sHip) * walkDir;
    liftWave = 0.5f * (1.0f - cosf(F_2PI * s));
    stanceComp = 0.0f;
  } else {
    float s = (u - swingFrac) / duty;
    float ssN = s - sinf(F_2PI * s) * 0.04f;
    hipWave = (1.0f - 2.0f * ssN) * walkDir;
    liftWave = 0.0f;
    stanceComp = stanceCompAmp * 0.5f * (1.0f - cosf(F_2PI * s));
  }

  float hipBias = -hipBiasDeg;
  float dirTrim = dirPitch * walkDir;
  float biasBase = isFront ? (-rearBias + dirTrim) : (rearBias - dirTrim);
  float hipDelta = constrain((hipWave * hipAmp + hipBias + biasBase * 0.35f) * walkBlend, -hipLim, hipLim);
  float kneeDelta = constrain((liftWave * kneeAmp + stanceComp + biasBase * 0.45f) * walkBlend, -5.0f, MAX_KNEE_SWING);

  currentAngles[hipCh] = constrain(standAngles[hipCh] + hipDelta * sideSign, 20.0f, 162.0f);
  currentAngles[kneeCh] = constrain(standAngles[kneeCh] + kneeDelta * sideSign, 20.0f, 162.0f);
  writeServoFloat(hipCh, currentAngles[hipCh]);
  writeServoFloat(kneeCh, currentAngles[kneeCh]);
}

float calcYawCorrection(bool active) {
  if (!active || !mpuReady) return 0.0f;
  imuYawErr = constrain(imuYawErr + imuYawRate * 0.020f, -25.0f, 25.0f);
  return constrain(0.012f * imuYawErr + 0.0022f * imuYawRate, -0.22f, 0.22f);
}

void stepGait() {
  bool active = (currentMode == 'F' || currentMode == 'B' || currentMode == 'L' || currentMode == 'R');
  if (active) {
    if (walkBlend < 1.0f) walkBlend = min(1.0f, walkBlend + 0.064f);
  } else if (currentMode == '1' && walkBlend > 0.0f) {
    imuYawErr = 0.0f;
    walkBlend = max(0.0f, walkBlend - 0.08f);
  } else {
    return;
  }

  char effMode = active ? currentMode : lastMotionMode;

  if (effMode == 'L' || effMode == 'R') {
    imuYawErr = 0.0f;
    bool turnLeft = (effMode == 'L');
    int leftDir = turnLeft ? -1 : 1, rightDir = -leftDir;
    float leftS = turnLeft ? TURN_IN_SCALE : TURN_OUT_SCALE;
    float rightS = turnLeft ? TURN_OUT_SCALE : TURN_IN_SCALE;
    float leftK = turnLeft ? TURN_IN_KNEE : TURN_OUT_KNEE;
    float rightK = turnLeft ? TURN_OUT_KNEE : TURN_IN_KNEE;

    updateSingleLeg(FR_HIP, FR_KNEE, phase, BWD_HIP_FRONT * rightS, rightK, rightDir, TURN_DUTY, TURN_STANCE, TURN_HIP_BIAS, 0.0f, 0.0f, MAX_HIP_TURN);
    updateSingleLeg(RL_HIP, RL_KNEE, phase, BWD_HIP_REAR * TURN_REAR_RAT * leftS, leftK, leftDir, TURN_DUTY, TURN_STANCE, TURN_HIP_BIAS, 0.0f, 0.0f, MAX_HIP_TURN);
    updateSingleLeg(FL_HIP, FL_KNEE, phase + F_PI, BWD_HIP_FRONT * leftS, leftK, leftDir, TURN_DUTY, TURN_STANCE, TURN_HIP_BIAS, 0.0f, 0.0f, MAX_HIP_TURN);
    updateSingleLeg(RR_HIP, RR_KNEE, phase + F_PI, BWD_HIP_REAR * TURN_REAR_RAT * rightS, rightK, rightDir, TURN_DUTY, TURN_STANCE, TURN_HIP_BIAS, 0.0f, 0.0f, MAX_HIP_TURN);
    if (active) phase += TURN_SPEED;
  } else if (effMode == 'F') {
    float uYaw = calcYawCorrection(active);
    float leftS = constrain(1.0f + uYaw, 0.78f, 1.22f);
    float rightS = constrain(1.0f - uYaw, 0.78f, 1.22f);

    updateSingleLeg(RL_HIP, RL_KNEE, phase, FWD_HIP_REAR * leftS, FWD_KNEE_REAR, 1, FWD_DUTY, FWD_STANCE, FWD_HIP_BIAS, FWD_REAR_BIAS, FWD_PITCH_TRIM, MAX_HIP_WALK);
    updateSingleLeg(FL_HIP, FL_KNEE, phase + 1.5f * F_PI, FWD_HIP_FRONT * leftS, FWD_KNEE_FRONT, 1, FWD_DUTY, FWD_STANCE, FWD_HIP_BIAS, FWD_REAR_BIAS, FWD_PITCH_TRIM, MAX_HIP_WALK);
    updateSingleLeg(RR_HIP, RR_KNEE, phase + F_PI, FWD_HIP_REAR * rightS, FWD_KNEE_REAR, 1, FWD_DUTY, FWD_STANCE, FWD_HIP_BIAS, FWD_REAR_BIAS, FWD_PITCH_TRIM, MAX_HIP_WALK);
    updateSingleLeg(FR_HIP, FR_KNEE, phase + 0.5f * F_PI, FWD_HIP_FRONT * rightS, FWD_KNEE_FRONT, 1, FWD_DUTY, FWD_STANCE, FWD_HIP_BIAS, FWD_REAR_BIAS, FWD_PITCH_TRIM, MAX_HIP_WALK);
    if (active) phase += FWD_SPEED;
  } else {
    float uYaw = calcYawCorrection(active);
    float leftS = constrain(1.0f - uYaw, 0.78f, 1.22f);
    float rightS = constrain(1.0f + uYaw, 0.78f, 1.22f);
    float kF = BWD_KNEE_FRONT * BWD_KNEE_BOOST, kR = BWD_KNEE_REAR * BWD_KNEE_BOOST;

    updateSingleLeg(FR_HIP, FR_KNEE, phase, BWD_HIP_FRONT * rightS, kF, -1, BWD_DUTY, BWD_STANCE, BWD_HIP_BIAS, BWD_REAR_BIAS, BWD_PITCH_TRIM, MAX_HIP_WALK);
    updateSingleLeg(RL_HIP, RL_KNEE, phase, BWD_HIP_REAR * leftS, kR, -1, BWD_DUTY, BWD_STANCE, BWD_HIP_BIAS, BWD_REAR_BIAS, BWD_PITCH_TRIM, MAX_HIP_WALK);
    updateSingleLeg(FL_HIP, FL_KNEE, phase + F_PI, BWD_HIP_FRONT * leftS, kF, -1, BWD_DUTY, BWD_STANCE, BWD_HIP_BIAS, BWD_REAR_BIAS, BWD_PITCH_TRIM, MAX_HIP_WALK);
    updateSingleLeg(RR_HIP, RR_KNEE, phase + F_PI, BWD_HIP_REAR * rightS, kR, -1, BWD_DUTY, BWD_STANCE, BWD_HIP_BIAS, BWD_REAR_BIAS, BWD_PITCH_TRIM, MAX_HIP_WALK);
    if (active) phase += BWD_SPEED;
  }

  if (phase >= F_2PI) phase -= F_2PI;
}

void handleCommand(char c) {
  if (c == '\r' || c == '\n' || c == ' ') return;
  c = toupper(c);
  if (c == 'S') {
    if (currentMode != '0') currentMode = '1';
    imuYawErr = 0.0f; oledDirty = true;
  } else if (c == '0' || c == 'X') {
    currentMode = '0'; walkBlend = 0.0f; imuYawErr = 0.0f; oledDirty = true;
    updateOled(); sitDownSafe();
  } else if (c == '1') {
    bool fromSit = (currentMode == '0');
    currentMode = '1'; walkBlend = 0.0f; imuYawErr = 0.0f; oledDirty = true;
    updateOled();
    if (fromSit) standUpSafe(); else moveSmoothToPose(standAngles, 700);
  } else if (c == 'F' || c == 'B' || c == 'L' || c == 'R') {
    if (currentMode == '0') standUpSafe();
    if (currentMode != c) {
      if ((lastMotionMode == 'F') != (c == 'F') && walkBlend > 0.25f) walkBlend = 0.25f;
      currentMode = lastMotionMode = c; imuYawErr = 0.0f; oledDirty = true;
    }
  } else if (c == 'O') {
    oledInfoMode = !oledInfoMode; oledDirty = true;
  }
}

#include "WebController.h"

void setup() {
  Serial.begin(115200);
  delay(300);

  initAuxBus();
  drawOledSplash();
  initWebController();

  Wire.begin(PCA_SDA_PIN, PCA_SCL_PIN, 400000);
  Wire.setTimeOut(10);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);
  delay(100);

  for (int i = 0; i < 8; i++) {
    lastPwm[i] = 0xFFFF;
    currentAngles[i] = sitAngles[i];
    writeServoFloat(i, currentAngles[i]);
    delay(30);
  }
  delay(1000);
  standUpSafe();
  delay(700);
  calibrateMpu6050();

  currentMode = '1'; walkBlend = 0.0f; oledDirty = true;
  updateOled();
  lastGaitMs = millis();
}

void loop() {
  loopWebController();
  while (Serial.available()) handleCommand(Serial.read());

  unsigned long now = millis();
  if (now - lastGaitMs >= 20) {
    lastGaitMs = now;
    stepGait();
    updateMpu6050();
    updateOled();
  } else {
    delay(1);
  }
}
