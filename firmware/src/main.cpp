#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>

#if __has_include("secrets.h")
  #include "secrets.h"
#else
  #include "secrets.example.h"
#endif

// --- KONFIGURACJA WI-FI I UDP ---
const char* WIFI_SSID = WIFI_SSID_SECRET;
const char* WIFI_PASS = WIFI_PASS_SECRET;
const uint16_t UDP_RX_PORT = 4210; // Komendy z Pythona
const uint16_t UDP_TX_PORT = 4211; // Telemetria do Pythona

WiFiUDP udp;
IPAddress clientIP(255, 255, 255, 255);
bool hasClient = false;

// --- LOGIKA STEROWANIA BLDC ---
// true = 0V (hwDuty=0) to max predkosc, 3.3V (hwDuty=255) to STOP
const bool INVERT_PWM = true;

// Minimalne wypelnienie PWM (0-255), przy ktorym silnik BLDC plynnie rusza
const int MIN_PWM = 20;
// Martwa strefa komendy predkosci (-7..+7 traktowane jako STOP, eliminuje szarpanie na skosach)
const int DEADBAND_CMD = 8;

// Regulator predkosci PID na impulsach FG (40 Hz) + feedforward dopasowany do krzywej silnika
const unsigned long CTRL_PERIOD_MS = 25;
const float MAX_TICKS_PER_SEC = 660.0f;
const float FF_INTERCEPT_PWM = 12.0f;
const float FF_SLOPE_TPS_PER_PWM = 2.73f;
const float SPEED_EMA_ALPHA = 0.45f;
const float SPEED_I_LIMIT = 60.0f;
const float SPEED_D_LIMIT = 30.0f;
const float SPEED_CORR_LIMIT = 80.0f;
const unsigned long REVERSE_DEADTIME_MS = 60;

// Strojenie PID predkosci kol (mozna zmieniac na zywo przez UDP: PID,kp,ki,kd)
float pidKp = 0.18f;
float pidKi = 0.90f;
float pidKd = 0.012f;

// Zewnetrzna petla stabilizacji kursu (Yaw PID) dla jazdy bez skretu
bool yawPidEnabled = true;
float yawKp = 90.0f;
float yawKi = 15.0f;
float yawKd = 8.0f;
const float YAW_I_LIMIT = 15.0f;
const float YAW_OUT_LIMIT = 25.0f;
bool yawHoldActive = false;
float yawTargetTheta = 0.0f;
float yawITerm = 0.0f;
float prevYawTheta = 0.0f;

struct Motor {
  const char* name;
  uint8_t pwmPin;
  uint8_t dirPin;
  uint8_t fgPin;
  uint8_t ledcChan; // Osobny timer LEDC dla kazdego silnika (kanaly 0, 2, 4, 6 w Arduino-ESP32 v2)
  bool invertDir;
  volatile int8_t dirSign;
  volatile int32_t ticks;
  volatile uint32_t fgPulses;
  uint32_t lastCtrlPulses;
  int targetCmd;
  float iTerm;
  float measuredTps;
  float filteredTps;
  float prevFilteredTps;
  float lastDTerm;
  int8_t lastNonZeroSign;
  int8_t activeSign;
  bool reversing;
  unsigned long reverseUntilMs;
  int lastCmd;
  uint32_t lastHwDuty;
  bool lastDirLevel;
};

// Indeksy: 0 = LP, 1 = LT, 2 = PP, 3 = PT
// Uwaga sprzetowa ESP32-S3-DevKitC-1:
// - GPIO48 (LP FG) jest podlaczony do diody RGB na plytce
// - GPIO40/41/42 (LT) to piny JTAG (dzialaja jako GPIO, ale warto je docelowo przeniesc na zwykle piny)
Motor motors[4] = {
  {"LP", 47, 21, 48, 0, true,  1, 0, 0, 0, 0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1, false, 0, 0, 255, LOW}, // Lewy Przod
  {"LT", 41, 40, 42, 2, true,  1, 0, 0, 0, 0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1, false, 0, 0, 255, LOW}, // Lewy Tyl
  {"PP", 10,  9, 11, 4, false, 1, 0, 0, 0, 0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1, false, 0, 0, 255, LOW}, // Prawy Przod
  {"PT", 16, 15, 17, 6, false, 1, 0, 0, 0, 0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1, false, 0, 0, 255, LOW}  // Prawy Tyl
};

const uint32_t PWM_FREQ = 20000;
const uint8_t  PWM_RES  = 8;

// Parametry do odometrii
const float METERS_PER_TICK = 0.0005f;
const float WHEEL_BASE_SUM  = 0.25f;

// Zmienne stanu i bezpieczenstwa
float odoX = 0.0f, odoY = 0.0f, odoTheta = 0.0f;
int32_t lastTicks[4] = {0, 0, 0, 0};
int32_t curTicksSnapshot[4] = {0, 0, 0, 0};

unsigned long lastCmdMs = 0;
unsigned long lastCtrlMs = 0;
unsigned long lastTelemetryMs = 0;
unsigned long lastDiagMs = 0;
const unsigned long WATCHDOG_TIMEOUT_MS = 500;
bool motorsActive = false;

void pwmWriteDuty(uint8_t idx, uint32_t duty) {
  if (idx >= 4) return;
  if (duty > 255) duty = 255;
  uint32_t hwDuty = INVERT_PWM ? (255 - duty) : duty;
  motors[idx].lastHwDuty = hwDuty;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(motors[idx].pwmPin, hwDuty);
#else
  ledcWrite(motors[idx].ledcChan, hwDuty);
#endif
}

void pwmSetup(uint8_t idx, uint32_t freq, uint8_t res) {
  uint8_t pin = motors[idx].pwmPin;
  pinMode(pin, OUTPUT);
  digitalWrite(pin, INVERT_PWM ? HIGH : LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(pin, freq, res);
#else
  ledcSetup(motors[idx].ledcChan, freq, res);
  ledcAttachPin(pin, motors[idx].ledcChan);
#endif

  pwmWriteDuty(idx, 0);
}

// Przerwania FG
void IRAM_ATTR isr0() { motors[0].ticks += motors[0].dirSign; motors[0].fgPulses++; }
void IRAM_ATTR isr1() { motors[1].ticks += motors[1].dirSign; motors[1].fgPulses++; }
void IRAM_ATTR isr2() { motors[2].ticks += motors[2].dirSign; motors[2].fgPulses++; }
void IRAM_ATTR isr3() { motors[3].ticks += motors[3].dirSign; motors[3].fgPulses++; }

static float computeFeedforwardPwm(float targetTps) {
  return constrain(FF_INTERCEPT_PWM + (targetTps / FF_SLOPE_TPS_PER_PWM), (float)MIN_PWM, 255.0f);
}

static void applyMotorDir(uint8_t idx, int8_t sign) {
  motors[idx].dirSign = sign;
  motors[idx].activeSign = sign;
  motors[idx].lastNonZeroSign = sign;

  bool forward = (sign > 0);
  if (motors[idx].invertDir) forward = !forward;

  motors[idx].lastDirLevel = forward ? HIGH : LOW;
  digitalWrite(motors[idx].dirPin, motors[idx].lastDirLevel);
}

void setMotor(uint8_t idx, int speed) {
  if (idx >= 4) return;
  speed = constrain(speed, -255, 255);

  if (abs(speed) < DEADBAND_CMD) {
    motors[idx].targetCmd = 0;
    motors[idx].lastCmd = 0;
    motors[idx].iTerm = 0.0f;
    motors[idx].lastDTerm = 0.0f;
    motors[idx].reversing = false;
    pwmWriteDuty(idx, 0);
    return;
  }

  int8_t reqSign = (speed > 0) ? 1 : -1;
  motors[idx].targetCmd = speed;
  motors[idx].lastCmd = speed;

  uint32_t stoppedDuty = INVERT_PWM ? 255 : 0;
  float targetTps = ((float)abs(speed) / 255.0f) * MAX_TICKS_PER_SEC;
  int ffPwm = constrain((int)lroundf(computeFeedforwardPwm(targetTps)), MIN_PWM, 255);

  if (reqSign != motors[idx].activeSign) {
    // Bezpieczny nawrot: wybiegnij kolo przy PWM=0 bez zmiany dirPin zanim impulsy wygasna
    if (!motors[idx].reversing && (motors[idx].filteredTps > 15.0f || motors[idx].lastHwDuty != stoppedDuty)) {
      motors[idx].reversing = true;
      motors[idx].reverseUntilMs = millis() + REVERSE_DEADTIME_MS;
      motors[idx].iTerm = 0.0f;
      motors[idx].lastDTerm = 0.0f;
      pwmWriteDuty(idx, 0);
    } else if (!motors[idx].reversing) {
      applyMotorDir(idx, reqSign);
      motors[idx].iTerm = 0.0f;
      motors[idx].filteredTps = 0.0f;
      motors[idx].prevFilteredTps = 0.0f;
      motors[idx].lastDTerm = 0.0f;
      pwmWriteDuty(idx, (uint32_t)ffPwm);
    }
  } else {
    motors[idx].reversing = false;
    if (motors[idx].lastHwDuty == stoppedDuty) {
      pwmWriteDuty(idx, (uint32_t)ffPwm);
    }
  }
}

void stopAllMotors() {
  for (uint8_t i = 0; i < 4; i++) {
    motors[i].targetCmd = 0;
    motors[i].lastCmd = 0;
    motors[i].iTerm = 0.0f;
    motors[i].lastDTerm = 0.0f;
    motors[i].reversing = false;
    pwmWriteDuty(i, 0);
  }
  motorsActive = false;
  yawHoldActive = false;
  yawITerm = 0.0f;
}

void updateOdometry() {
  noInterrupts();
  for (int i = 0; i < 4; i++) curTicksSnapshot[i] = motors[i].ticks;
  interrupts();

  float d[4];
  for (int i = 0; i < 4; i++) {
    d[i] = (curTicksSnapshot[i] - lastTicks[i]) * METERS_PER_TICK;
    lastTicks[i] = curTicksSnapshot[i];
  }

  float dForward = (d[0] + d[1] + d[2] + d[3]) * 0.25f;
  float dStrafe  = (d[0] - d[1] - d[2] + d[3]) * 0.25f;
  float dTheta   = (d[0] + d[1] - d[2] - d[3]) * 0.25f / WHEEL_BASE_SUM;

  float midTheta = odoTheta + dTheta * 0.5f;
  odoX += dForward * sinf(midTheta) + dStrafe * cosf(midTheta);
  odoY += dForward * cosf(midTheta) - dStrafe * sinf(midTheta);
  odoTheta += dTheta;
}

void updateSpeedControl(float dtSec, unsigned long now) {
  int activeCount = 0;
  bool anyReversing = false;
  for (uint8_t i = 0; i < 4; i++) {
    if (abs(motors[i].targetCmd) >= DEADBAND_CMD) activeCount++;
    if (motors[i].reversing) anyReversing = true;
  }

  int cmdRot = motors[0].targetCmd + motors[1].targetCmd - motors[2].targetCmd - motors[3].targetCmd;
  bool wantYawHold = yawPidEnabled && motorsActive && (activeCount >= 2) && !anyReversing && (abs(cmdRot) <= 8);

  float yawCorr = 0.0f;
  if (wantYawHold) {
    if (!yawHoldActive) {
      yawHoldActive = true;
      yawTargetTheta = odoTheta;
      prevYawTheta = odoTheta;
      yawITerm = 0.0f;
    } else {
      float yawErr = yawTargetTheta - odoTheta;
      float yawD = (dtSec > 0.001f) ? (-yawKd * (odoTheta - prevYawTheta) / dtSec) : 0.0f;
      prevYawTheta = odoTheta;

      float rawYaw = yawKp * yawErr + yawITerm + yawD;
      if ((rawYaw < YAW_OUT_LIMIT || yawErr < 0.0f) && (rawYaw > -YAW_OUT_LIMIT || yawErr > 0.0f)) {
        yawITerm = constrain(yawITerm + yawErr * yawKi * dtSec, -YAW_I_LIMIT, YAW_I_LIMIT);
      }
      yawCorr = constrain(yawKp * yawErr + yawITerm + yawD, -YAW_OUT_LIMIT, YAW_OUT_LIMIT);
    }
  } else {
    yawHoldActive = false;
    yawITerm = 0.0f;
    prevYawTheta = odoTheta;
  }

  uint32_t curPulses[4];
  noInterrupts();
  for (int i = 0; i < 4; i++) curPulses[i] = motors[i].fgPulses;
  interrupts();

  for (uint8_t i = 0; i < 4; i++) {
    uint32_t dPulses = curPulses[i] - motors[i].lastCtrlPulses;
    motors[i].lastCtrlPulses = curPulses[i];

    float rawTps = (dtSec > 0.001f) ? (dPulses / dtSec) : 0.0f;
    motors[i].measuredTps = rawTps;
    motors[i].filteredTps = SPEED_EMA_ALPHA * rawTps + (1.0f - SPEED_EMA_ALPHA) * motors[i].filteredTps;

    if (abs(motors[i].targetCmd) < DEADBAND_CMD) {
      motors[i].iTerm = 0.0f;
      motors[i].lastDTerm = 0.0f;
      motors[i].reversing = false;
      motors[i].prevFilteredTps = motors[i].filteredTps;
      pwmWriteDuty(i, 0);
      continue;
    }

    if (motors[i].reversing) {
      if ((long)(now - motors[i].reverseUntilMs) < 0) {
        pwmWriteDuty(i, 0);
        motors[i].prevFilteredTps = motors[i].filteredTps;
        continue;
      }
      motors[i].reversing = false;
      applyMotorDir(i, (motors[i].targetCmd > 0) ? 1 : -1);
      motors[i].iTerm = 0.0f;
      motors[i].filteredTps = 0.0f;
      motors[i].prevFilteredTps = 0.0f;
      motors[i].lastDTerm = 0.0f;
      float targetTps = ((float)abs(motors[i].targetCmd) / 255.0f) * MAX_TICKS_PER_SEC;
      int ffPwm = constrain((int)lroundf(computeFeedforwardPwm(targetTps)), MIN_PWM, 255);
      pwmWriteDuty(i, (uint32_t)ffPwm);
      continue;
    }

    // Zastosuj korekte kursu Yaw PID bez zmiany znaku aktywnego kola i bez budzenia kola nieaktywnego
    float delta = (i < 2) ? yawCorr : -yawCorr;
    float effCmd = (float)motors[i].targetCmd + delta;
    if (motors[i].targetCmd > 0) {
      effCmd = constrain(effCmd, (float)DEADBAND_CMD, 255.0f);
    } else {
      effCmd = constrain(effCmd, -255.0f, -(float)DEADBAND_CMD);
    }

    float targetTps = (fabsf(effCmd) / 255.0f) * MAX_TICKS_PER_SEC;
    float ffPwm = computeFeedforwardPwm(targetTps);
    float err = targetTps - motors[i].filteredTps;
    float pTerm = pidKp * err;

    // Pochodna po pomiarze (eliminuje skok rozniczkujacy przy zmianie nastawy)
    float dTerm = (dtSec > 0.001f) ? (-pidKd * (motors[i].filteredTps - motors[i].prevFilteredTps) / dtSec) : 0.0f;
    dTerm = constrain(dTerm, -SPEED_D_LIMIT, SPEED_D_LIMIT);
    motors[i].lastDTerm = dTerm;
    motors[i].prevFilteredTps = motors[i].filteredTps;

    // Warunkowy anti-windup (clamping): calkuj tylko gdy wyjscie nie jest nasycone w strone bledu
    float rawCorr = pTerm + motors[i].iTerm + dTerm;
    float rawOut = ffPwm + rawCorr;
    bool satHigh = (rawOut >= 255.0f) || (rawCorr >= SPEED_CORR_LIMIT);
    bool satLow = (rawOut <= (float)MIN_PWM) || (rawCorr <= -SPEED_CORR_LIMIT);
    if ((!satHigh || err < 0.0f) && (!satLow || err > 0.0f)) {
      motors[i].iTerm = constrain(motors[i].iTerm + err * pidKi * dtSec, -SPEED_I_LIMIT, SPEED_I_LIMIT);
    }

    float corr = constrain(pTerm + motors[i].iTerm + dTerm, -SPEED_CORR_LIMIT, SPEED_CORR_LIMIT);
    int outPwm = constrain((int)lroundf(ffPwm + corr), MIN_PWM, 255);
    pwmWriteDuty(i, (uint32_t)outPwm);
  }
}

void printDiagnostics() {
  int32_t t[4];
  noInterrupts();
  for (int i = 0; i < 4; i++) t[i] = motors[i].ticks;
  interrupts();

  Serial.printf(
    "[DIAG] CMD:(%4d,%4d,%4d,%4d) | TPS:(%3.0f,%3.0f,%3.0f,%3.0f) | HW_PWM:(%3lu,%3lu,%3lu,%3lu) | DIR:(%d,%d,%d,%d) | FG:(%ld,%ld,%ld,%ld) | ODO:(%.3f, %.3f, %.1f deg) | YAW:%d\n",
    motors[0].lastCmd, motors[1].lastCmd, motors[2].lastCmd, motors[3].lastCmd,
    motors[0].filteredTps, motors[1].filteredTps, motors[2].filteredTps, motors[3].filteredTps,
    (unsigned long)motors[0].lastHwDuty, (unsigned long)motors[1].lastHwDuty,
    (unsigned long)motors[2].lastHwDuty, (unsigned long)motors[3].lastHwDuty,
    motors[0].lastDirLevel, motors[1].lastDirLevel, motors[2].lastDirLevel, motors[3].lastDirLevel,
    (long)t[0], (long)t[1], (long)t[2], (long)t[3],
    odoX, odoY, odoTheta * 180.0f / (float)PI,
    yawHoldActive ? 1 : 0
  );
}

void parseUdpPacket(const char* msg) {
  String s(msg);
  s.trim();

  if (s == "RESET") {
    noInterrupts();
    for (int i = 0; i < 4; i++) {
      motors[i].ticks = 0;
      motors[i].fgPulses = 0;
      motors[i].lastCtrlPulses = 0;
      motors[i].iTerm = 0.0f;
      motors[i].measuredTps = 0.0f;
      motors[i].filteredTps = 0.0f;
      motors[i].prevFilteredTps = 0.0f;
      motors[i].lastDTerm = 0.0f;
      motors[i].reversing = false;
      motors[i].reverseUntilMs = 0;
      lastTicks[i] = 0;
      curTicksSnapshot[i] = 0;
    }
    interrupts();
    odoX = 0.0f;
    odoY = 0.0f;
    odoTheta = 0.0f;
    yawHoldActive = false;
    yawITerm = 0.0f;
    yawTargetTheta = 0.0f;
    prevYawTheta = 0.0f;
    stopAllMotors();
    Serial.println("[CMD] RESET odometrii i silnikow");
    return;
  }

  if (s.startsWith("PID,")) {
    int p1 = s.indexOf(',', 4);
    int p2 = (p1 > 0) ? s.indexOf(',', p1 + 1) : -1;
    if (p1 > 4 && p2 > p1 + 1 && s.length() > (unsigned int)(p2 + 1)) {
      float kp = s.substring(4, p1).toFloat();
      float ki = s.substring(p1 + 1, p2).toFloat();
      float kd = s.substring(p2 + 1).toFloat();
      if (isfinite(kp) && isfinite(ki) && isfinite(kd) &&
          kp >= 0.0f && kp <= 5.0f &&
          ki >= 0.0f && ki <= 20.0f &&
          kd >= 0.0f && kd <= 1.0f) {
        pidKp = kp;
        pidKi = ki;
        pidKd = kd;
        for (int i = 0; i < 4; i++) {
          motors[i].iTerm = 0.0f;
          motors[i].lastDTerm = 0.0f;
        }
        Serial.printf("[CMD] PID: Kp=%.3f Ki=%.3f Kd=%.4f\n", pidKp, pidKi, pidKd);
      }
    }
    return;
  }

  if (s.startsWith("YAW,")) {
    int en = s.substring(4).toInt();
    yawPidEnabled = (en != 0);
    yawHoldActive = false;
    yawITerm = 0.0f;
    Serial.printf("[CMD] YAW PID: %s\n", yawPidEnabled ? "ON" : "OFF");
    return;
  }

  int c1 = s.indexOf(',');
  int c2 = s.indexOf(',', c1 + 1);
  int c3 = s.indexOf(',', c2 + 1);

  if (c1 > 0 && c2 > c1 && c3 > c2) {
    int lp = s.substring(0, c1).toInt();
    int lt = s.substring(c1 + 1, c2).toInt();
    int pp = s.substring(c2 + 1, c3).toInt();
    int pt = s.substring(c3 + 1).toInt();

    setMotor(0, lp);
    setMotor(1, lt);
    setMotor(2, pp);
    setMotor(3, pt);
    motorsActive = (abs(lp) >= DEADBAND_CMD || abs(lt) >= DEADBAND_CMD ||
                    abs(pp) >= DEADBAND_CMD || abs(pt) >= DEADBAND_CMD);
    lastCmdMs = millis();
  }
}

void setup() {
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(motors[i].dirPin, OUTPUT);
    digitalWrite(motors[i].dirPin, LOW);
    pinMode(motors[i].fgPin, INPUT_PULLUP);
    pwmSetup(i, PWM_FREQ, PWM_RES);
  }

  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== AGV v2 ESP32-S3 BLDC PID START ===");
  for (uint8_t i = 0; i < 4; i++) {
    Serial.printf("  %s: PWM=GPIO%u (LEDC ch %u), DIR=GPIO%u, FG=GPIO%u, invDir=%d\n",
                  motors[i].name, motors[i].pwmPin, motors[i].ledcChan,
                  motors[i].dirPin, motors[i].fgPin, motors[i].invertDir ? 1 : 0);
  }

  attachInterrupt(digitalPinToInterrupt(motors[0].fgPin), isr0, RISING);
  attachInterrupt(digitalPinToInterrupt(motors[1].fgPin), isr1, RISING);
  attachInterrupt(digitalPinToInterrupt(motors[2].fgPin), isr2, RISING);
  attachInterrupt(digitalPinToInterrupt(motors[3].fgPin), isr3, RISING);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Laczenie z Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  WiFi.setSleep(false);
  Serial.println();
  Serial.print("IP ESP32-S3: ");
  Serial.println(WiFi.localIP());

  udp.begin(UDP_RX_PORT);
  lastCmdMs = millis();
  lastCtrlMs = millis();
}

void loop() {
  // Odbierz wszystkie oczekujace pakiety UDP: komendy (RESET/PID/YAW) wykonaj od razu,
  // a dla ramek predkosci zastosuj tylko najnowsza
  char latestDriveBuf[128];
  bool gotDrivePacket = false;
  int packetSize;
  while ((packetSize = udp.parsePacket()) > 0) {
    clientIP = udp.remoteIP();
    hasClient = true;

    char buf[128];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      if (strncmp(buf, "RESET", 5) == 0) {
        parseUdpPacket(buf);
        gotDrivePacket = false;
      } else if (strncmp(buf, "PID,", 4) == 0 || strncmp(buf, "YAW,", 4) == 0) {
        parseUdpPacket(buf);
      } else {
        strncpy(latestDriveBuf, buf, sizeof(latestDriveBuf));
        latestDriveBuf[sizeof(latestDriveBuf) - 1] = '\0';
        gotDrivePacket = true;
      }
    }
  }
  if (gotDrivePacket) {
    parseUdpPacket(latestDriveBuf);
  }

  // Watchdog: zatrzymaj silniki tylko raz po przekroczeniu timeoutu
  unsigned long now = millis();
  if (motorsActive && (now - lastCmdMs > WATCHDOG_TIMEOUT_MS)) {
    stopAllMotors();
    Serial.println("[WATCHDOG] Brak komend UDP > 500 ms -> STOP");
  }

  // Odometria i regulatory PID co CTRL_PERIOD_MS (25 ms = 40 Hz)
  if (now - lastCtrlMs >= CTRL_PERIOD_MS) {
    float dtSec = (now - lastCtrlMs) / 1000.0f;
    lastCtrlMs = now;
    updateOdometry();
    updateSpeedControl(dtSec, now);
  }

  // Telemetria UDP co 100 ms (odometria + liczniki FG + aktywne PID/Yaw)
  if (now - lastTelemetryMs >= 100) {
    lastTelemetryMs = now;

    char jsonBuf[256];
    snprintf(jsonBuf, sizeof(jsonBuf),
             "{\"x\":%.4f,\"y\":%.4f,\"theta\":%.4f,\"t\":[%ld,%ld,%ld,%ld],\"pid\":[%.3f,%.3f,%.4f],\"yaw\":%d}",
             odoX, odoY, odoTheta,
             (long)curTicksSnapshot[0], (long)curTicksSnapshot[1],
             (long)curTicksSnapshot[2], (long)curTicksSnapshot[3],
             pidKp, pidKi, pidKd,
             yawPidEnabled ? 1 : 0);

    IPAddress target = hasClient ? clientIP : WiFi.broadcastIP();
    udp.beginPacket(target, UDP_TX_PORT);
    udp.print(jsonBuf);
    udp.endPacket();
  }

  // Diagnostyka na Serial co 500 ms podczas ruchu (lub co 2 s na postoju)
  unsigned long diagInterval = motorsActive ? 500 : 2000;
  if (now - lastDiagMs >= diagInterval) {
    lastDiagMs = now;
    printDiagnostics();
  }
}