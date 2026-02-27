/*
  DC Motor Speed Control with Hall Sensor (PI) + Feedforward + Soft-Start Cap
  --------------------------------------------------------------------------
  - Clean restart (resets timing state on RUN)
  - CSV output for logging/plotting
  - Run markers + parameter snapshot printed into the log
  - Feedforward baseline + PI trim
  - Soft-start / large-error cap to avoid full-throttle overshoot when RPM estimator lags

  Serial commands:
    r  -> RUN (enable control + reset state + print snapshot)
    s  -> STOP (disable control + PWM=0 + print marker)
    +  -> targetRPM += 100
    -  -> targetRPM -= 100

  Wiring (UNO + L298N-like):
    IN1=D8, IN2=D9, ENA(PWM)=D10
    Hall: S->D2, +->5V, -->GND
    All grounds common (Arduino GND, driver GND, battery -)
*/

#include <math.h>

/////////////////////// PINS ///////////////////////
const int IN1 = 8;
const int IN2 = 9;
const int ENA = 10;     // PWM output
const int HALL_PIN = 2; // interrupt pin on UNO

/////////////////////// PARAMETERS (SNAPSHOT) ///////////////////////
// Encoder
const int PULSES_PER_REV = 2; // 2 magnets -> 2 pulses/rev

// Control loop timing
const unsigned long CONTROL_PERIOD_MS = 100;

// Target
float targetRPM = 2000.0f;

// PI gains (FF mode: these should be "trim")
float Kp = 0.07f;   // PWM per RPM error
float Ki = 0.009f;  // PWM per (RPM error * second)

// RPM filter (EMA): rpmFilt = alpha*rpmFilt + (1-alpha)*rpmRaw
float rpmAlpha = 0.7f;

// Output limits
const int PWM_MIN = 0;
const int PWM_MAX = 255;
const int PWM_FLOOR = 40; // minimum PWM when targetRPM>0 (helps overcome static friction)

/////////////////////// FEEDFORWARD (FF) ///////////////////////
struct FFPoint { float rpm; int pwm; };
const FFPoint FF_TABLE[] = {
  {   0.0f,   0 },
  {1200.0f,  60 },
  {1800.0f, 100 },
  {2000.0f, 120 },
};
const uint8_t FF_N = sizeof(FF_TABLE) / sizeof(FF_TABLE[0]);

int pwmFeedforward(float rpmTarget) {
  if (rpmTarget <= FF_TABLE[0].rpm) return FF_TABLE[0].pwm;
  if (rpmTarget >= FF_TABLE[FF_N - 1].rpm) return FF_TABLE[FF_N - 1].pwm;

  for (uint8_t i = 0; i < FF_N - 1; i++) {
    float x0 = FF_TABLE[i].rpm;
    float x1 = FF_TABLE[i + 1].rpm;
    if (rpmTarget >= x0 && rpmTarget <= x1) {
      int y0 = FF_TABLE[i].pwm;
      int y1 = FF_TABLE[i + 1].pwm;
      float t = (rpmTarget - x0) / (x1 - x0);
      float y = (float)y0 + t * ((float)y1 - (float)y0);
      return (int)lroundf(y);
    }
  }
  return 0;
}

// Integrator clamp (anti-windup)
float integratorMin = -150.0f;
float integratorMax =  150.0f;

/////////////////////// SOFT-START / LARGE-ERROR CAP ///////////////////////
// Purpose: avoid huge overshoot caused by PWM saturation while RPM estimator (window+EMA) lags.
//
// When rpmFiltered is far below target, we:
// - use FF + limited P only
// - cap boost above FF (prevents full throttle)
// - do NOT integrate (avoids windup / long recovery)
//
// Once "near" target, switch to normal FF + PI.
//
// Tune knobs:
// - NEAR_RATIO: how close before we switch to normal PI (0.80 is a good start)
// - KP_START: smaller proportional gain used in far region
// - BOOST_MAX: maximum PWM added on top of FF in far region
const float NEAR_RATIO = 0.80f;
const float KP_START   = 0.04f;
const int   BOOST_MAX  = 60;

/////////////////////// ROLLING RPM WINDOW ///////////////////////
// Compute rpmRaw over last (RPM_WINDOW_TICKS * CONTROL_PERIOD_MS) to reduce quantization.
const uint8_t RPM_WINDOW_TICKS = 3; // 3 ticks @100ms => ~300ms window

unsigned long dpBuf[RPM_WINDOW_TICKS] = {0};
unsigned long dtBuf[RPM_WINDOW_TICKS] = {0};
uint8_t rpmWinIdx = 0;
unsigned long dpSum = 0;
unsigned long dtSumMs = 0;

/////////////////////// INTERRUPT STATE ///////////////////////
volatile unsigned long pulseCount = 0;
volatile unsigned long lastPulseMicros = 0;

void onPulse() {
  unsigned long now = micros();
  if (now - lastPulseMicros < 5000) return; // 5ms debounce (comment was wrong before)
  lastPulseMicros = now;
  pulseCount++;
}

/////////////////////// MOTOR HELPERS ///////////////////////
void motorForward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
}
void motorStopHard() {
  analogWrite(ENA, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
}
void setPWM(int pwm) {
  pwm = constrain(pwm, PWM_MIN, PWM_MAX);
  analogWrite(ENA, pwm);
}

/////////////////////// CONTROLLER STATE ///////////////////////
bool controlEnabled = false;
bool justEnabled = false; // skip first tick after enabling (optional)

float rpmFiltered = 0.0f;
float integrator = 0.0f;
int pwmCmd = 0;

// Timing state (must be reset on RUN for clean restart)
unsigned long lastControlMs = 0;
unsigned long lastPulseSnapshot = 0;

/////////////////////// LOGGING HELPERS ///////////////////////
void printParamSnapshot() {
  Serial.println("# PARAM_SNAPSHOT_BEGIN");
  Serial.print("# PULSES_PER_REV="); Serial.println(PULSES_PER_REV);
  Serial.print("# CONTROL_PERIOD_MS="); Serial.println(CONTROL_PERIOD_MS);
  Serial.print("# targetRPM="); Serial.println(targetRPM, 2);
  Serial.print("# Kp="); Serial.println(Kp, 6);
  Serial.print("# Ki="); Serial.println(Ki, 6);
  Serial.print("# rpmAlpha="); Serial.println(rpmAlpha, 6);
  Serial.print("# PWM_FLOOR="); Serial.println(PWM_FLOOR);
  Serial.print("# PWM_MIN="); Serial.println(PWM_MIN);
  Serial.print("# PWM_MAX="); Serial.println(PWM_MAX);
  Serial.print("# integratorMin="); Serial.println(integratorMin, 2);
  Serial.print("# integratorMax="); Serial.println(integratorMax, 2);
  Serial.print("# RPM_WINDOW_TICKS="); Serial.println(RPM_WINDOW_TICKS);
  Serial.print("# NEAR_RATIO="); Serial.println(NEAR_RATIO, 3);
  Serial.print("# KP_START="); Serial.println(KP_START, 6);
  Serial.print("# BOOST_MAX="); Serial.println(BOOST_MAX);
  Serial.println("# PARAM_SNAPSHOT_END");
}

void printCsvHeader() {
  Serial.println("# CSV_HEADER_BEGIN");
  Serial.println("time_ms,dt_ms,dp,target,rpmRaw,rpmFilt,error,pwm,integrator,ff,mode,enabled");
  Serial.println("# CSV_HEADER_END");
}

void resetControllerState() {
  rpmFiltered = 0.0f;
  integrator = 0.0f;
  pwmCmd = 0;

  // Reset rolling window buffers
  dpSum = 0;
  dtSumMs = 0;
  rpmWinIdx = 0;
  for (uint8_t i = 0; i < RPM_WINDOW_TICKS; i++) {
    dpBuf[i] = 0;
    dtBuf[i] = 0;
  }

  noInterrupts();
  pulseCount = 0;
  interrupts();

  lastControlMs = millis();
  lastPulseSnapshot = 0;
}

/////////////////////// SERIAL COMMANDS ///////////////////////
void handleSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == 'r') {
      controlEnabled = true;
      justEnabled = true;
      resetControllerState();

      Serial.println("# RUN_START");
      printParamSnapshot();
      printCsvHeader();
      Serial.println("# CONTROL_ENABLED");

    } else if (c == 's') {
      controlEnabled = false;
      setPWM(0);
      resetControllerState();

      Serial.println("# RUN_STOP");
      Serial.println("# CONTROL_DISABLED_PWM_0");

    } else if (c == '+') {
      targetRPM += 100.0f;
      Serial.print("# targetRPM="); Serial.println(targetRPM, 2);

    } else if (c == '-') {
      targetRPM = max(0.0f, targetRPM - 100.0f);
      Serial.print("# targetRPM="); Serial.println(targetRPM, 2);
    }
  }
}

/////////////////////// SETUP / LOOP ///////////////////////
void setup() {
  Serial.begin(115200);

  // Motor
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  motorForward();
  setPWM(0);

  // Hall sensor
  pinMode(HALL_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_PIN), onPulse, FALLING);

  Serial.println("# === PI Speed Control + FF + SoftStart Cap ===");
  Serial.println("# Commands: r=run, s=stop, +=target+100, -=target-100");
  Serial.println("# Tip: log to file and parse with pandas using comment='#'.");

  resetControllerState();
}

void loop() {
  handleSerialCommands();

  if (!controlEnabled) {
    setPWM(0);
    return;
  }

  unsigned long now = millis();
  if (now - lastControlMs >= CONTROL_PERIOD_MS) {
    unsigned long dtMs = now - lastControlMs;
    lastControlMs = now;

    // Optional: skip first tick after enabling
    if (justEnabled) {
      justEnabled = false;

      noInterrupts();
      unsigned long p0 = pulseCount;
      interrupts();
      lastPulseSnapshot = p0;

      setPWM(0);
      return;
    }

    // Snapshot pulse count atomically
    noInterrupts();
    unsigned long p = pulseCount;
    interrupts();

    // Pulses in this tick
    unsigned long dp = p - lastPulseSnapshot;
    lastPulseSnapshot = p;

    // Update rolling measurement window
    dpSum -= dpBuf[rpmWinIdx];
    dtSumMs -= dtBuf[rpmWinIdx];

    dpBuf[rpmWinIdx] = dp;
    dtBuf[rpmWinIdx] = dtMs;

    dpSum += dpBuf[rpmWinIdx];
    dtSumMs += dtBuf[rpmWinIdx];

    rpmWinIdx++;
    if (rpmWinIdx >= RPM_WINDOW_TICKS) rpmWinIdx = 0;

    float dtWindow = dtSumMs / 1000.0f;
    float revolutions = (float)dpSum / (float)PULSES_PER_REV;
    float rpmRaw = (dtWindow > 0.0f) ? (revolutions / dtWindow) * 60.0f : 0.0f;

    // EMA filter
    rpmFiltered = rpmAlpha * rpmFiltered + (1.0f - rpmAlpha) * rpmRaw;

    // Error
    float error = targetRPM - rpmFiltered;

    // Feedforward baseline
    int ff = pwmFeedforward(targetRPM);

    // Decide mode
    bool nearTarget = (targetRPM > 1.0f) && (rpmFiltered >= NEAR_RATIO * targetRPM);
    int mode = nearTarget ? 1 : 0; // 0=softstart(far), 1=normal(near)

    // Compute command
    float dt = dtMs / 1000.0f;

    if (!nearTarget) {
      // FAR MODE: FF + limited P only, no integration
      int pStart = (int)lroundf(KP_START * error);
      int cmd = ff + pStart;

      // cap boost above FF (prevents saturation-driven overshoot)
      cmd = constrain(cmd, PWM_MIN, ff + BOOST_MAX);

      // floor
      if (targetRPM > 0.0f && cmd > 0 && cmd < PWM_FLOOR) cmd = PWM_FLOOR;

      pwmCmd = constrain(cmd, PWM_MIN, PWM_MAX);
      setPWM(pwmCmd);

      // NOTE: integrator unchanged in far mode

    } else {
      // NEAR MODE: normal FF + PI with conditional integration (anti-windup)
      float pTerm = Kp * error;

      // preliminary output (before integration update)
      float u_pre = (float)ff + pTerm + integrator;
      int pwm_pre = (int)lroundf(u_pre);

      // floor + clamp (so saturation detection matches actual output)
      if (targetRPM > 0.0f && pwm_pre > 0 && pwm_pre < PWM_FLOOR) pwm_pre = PWM_FLOOR;
      pwm_pre = constrain(pwm_pre, PWM_MIN, PWM_MAX);

      bool satHigh = (pwm_pre >= PWM_MAX - 1);
      bool satLow  = (pwm_pre <= PWM_MIN + 1);

      float iDelta = Ki * error * dt;

      if ((!satHigh && !satLow) ||
          (satHigh && iDelta < 0) ||
          (satLow  && iDelta > 0)) {
        integrator += iDelta;
      }

      // clamp integrator
      if (integrator > integratorMax) integrator = integratorMax;
      if (integrator < integratorMin) integrator = integratorMin;

      // final output
      float u = (float)ff + pTerm + integrator;
      int cmd = (int)lroundf(u);

      if (targetRPM > 0.0f && cmd > 0 && cmd < PWM_FLOOR) cmd = PWM_FLOOR;
      pwmCmd = constrain(cmd, PWM_MIN, PWM_MAX);
      setPWM(pwmCmd);
    }

    // CSV
    Serial.print(now);
    Serial.print(",");
    Serial.print(dtMs);
    Serial.print(",");
    Serial.print(dp);
    Serial.print(",");
    Serial.print(targetRPM, 1);
    Serial.print(",");
    Serial.print(rpmRaw, 1);
    Serial.print(",");
    Serial.print(rpmFiltered, 1);
    Serial.print(",");
    Serial.print(error, 1);
    Serial.print(",");
    Serial.print(pwmCmd);
    Serial.print(",");
    Serial.print(integrator, 2);
    Serial.print(",");
    Serial.print(ff);
    Serial.print(",");
    Serial.print(mode);
    Serial.print(",");
    Serial.println(controlEnabled ? 1 : 0);
  }
}