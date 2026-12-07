// Robot arm firmware: receives "P a0 a1 a2 a3 a4 a5" from the laptop,
// clamps to joint limits, moves servos smoothly via a PCA9685, freezes if the laptop goes quiet.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ===== Calibration (tune these on the real arm, then re-upload) =====
// deg, deg, deg (stop if continuous), us, us, enabled?, 360-deg?, max deg/s, accel deg/s^2
struct Joint { int lo, hi, home, pulseMin, pulseMax; bool enabled, continuous; float maxSpd, accel; };
Joint J[6] = {
  { 0, 180, 90, 500, 2500, true,  true,  90, 200},  // 0 Base (HobbyPark 35kg 360° continuous: 90 = 1500 us STOP; adjust home +/-1 if it creeps)
  {20, 160, 90, 500, 2500, false, false, 40,  90},  // 1 Shoulder (removed / PWM off)
  {20, 160, 90, 500, 2500, true,  false, 40,  90},  // 2 Bicep / Elbow (DSServo 40kg digital positional, 500-2500 us, gentle ramp)
  {20, 160, 90, 500, 2500, true,  false, 65, 160},  // 3 Wrist
  { 0, 180, 90, 500, 2500, true,  false, 75, 180},  // 4 Claw rotate (needs the full half-turn for the flip)
  {20, 160, 90, 500, 2500, true,  false, 75, 180},  // 5 Claw grip
};
const long OSC_HZ = 27000000;     // PCA9685 oscillator; chips run a few % off, adjust if every joint is off equally
const int SERVO_HZ = 50;
const int MAX_MOVING = 2;         // at most 2 motors moving at once to limit peak current draw
const unsigned long WATCHDOG_MS = 500;
const long BAUD = 115200;
// ====================================================================

Adafruit_PWMServoDriver pwm;  // I2C address 0x40, SDA=A4, SCL=A5
const uint8_t PRESCALE = (uint8_t)(((OSC_HZ / (SERVO_HZ * 4096.0)) + 0.5) - 1);
const float US_PER_TICK = 1000000.0 * (PRESCALE + 1) / OSC_HZ;
float cur[6], tgt[6], vel[6];
uint16_t lastTicks[6];
bool moving[6];
char buf[48];
byte len = 0;
bool overflow = false, gotMsg = false;
unsigned long lastMsg = 0, lastStep = 0, lastI2cErr = 0;

void writeServo(int i, bool force = false) {
  if (!J[i].enabled) return;
  float us = J[i].pulseMin + (J[i].pulseMax - J[i].pulseMin) * cur[i] / 180.0;
  uint16_t ticks = constrain((int)(us / US_PER_TICK + 0.5), 1, 4095);
  if (!force && ticks == lastTicks[i]) return;
  // Stagger each channel's pulse start across the 20 ms frame so servos don't draw
  // switching spikes simultaneously, and use direct setPWM (no I2C readPrescale()).
  uint16_t on = (uint16_t)i * 680;
  uint16_t off = (on + ticks) & 4095;
  if (pwm.setPWM(i, on, off) == 0) {
    lastTicks[i] = ticks;
  } else {
    unsigned long now = millis();
    if (now - lastI2cErr >= 1000) {
      Serial.println("ERR PCA9685 I2C write failed (check VCC/GND/A4-SDA/A5-SCL)");
      lastI2cErr = now;
    }
  }
}

void printStatus() {  // "LIMITS lo hi home x6" then "POSE a0..a5" (where the servos are now)
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) {
    Serial.println("ERR PCA9685 not found on I2C (check VCC/GND/A4-SDA/A5-SCL)");
  }
  Serial.print("LIMITS");
  for (int i = 0; i < 6; i++) {
    Serial.print(' '); Serial.print(J[i].lo);
    Serial.print(' '); Serial.print(J[i].hi);
    Serial.print(' '); Serial.print(J[i].home);
  }
  Serial.println();
  Serial.print("POSE");
  for (int i = 0; i < 6; i++) { Serial.print(' '); Serial.print((int)(cur[i] + 0.5)); }
  Serial.println();
}

void handleLine() {
  if (strcmp(buf, "?") == 0) { printStatus(); return; }  // laptop asking where we are
  int a[6];
  if (sscanf(buf, "P %d %d %d %d %d %d", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5]) != 6) return;
  for (int i = 0; i < 6; i++) tgt[i] = constrain(a[i], J[i].lo, J[i].hi);
  lastMsg = millis();
  gotMsg = true;
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      buf[len] = 0;
      if (!overflow) handleLine();
      len = 0;
      overflow = false;
    } else if (c != '\r') {
      if (len < sizeof(buf) - 1) buf[len++] = c;
      else overflow = true;  // too long: drop the whole line
    }
  }
}

void setup() {
  Serial.begin(BAUD);
  pwm.begin();
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);  // recover if motor noise ever glitches I2C
#endif
  pwm.setOscillatorFrequency(OSC_HZ);
  pwm.setPWMFreq(SERVO_HZ);
  for (int i = 0; i < 6; i++) {
    J[i].home = constrain(J[i].home, J[i].lo, J[i].hi);  // home can never sit outside the limits
    cur[i] = tgt[i] = J[i].home;
    vel[i] = 0;
    lastTicks[i] = 0;
    moving[i] = false;
    if (J[i].enabled) writeServo(i, true);
    else pwm.setPWM(i, 0, 4096);  // disabled channel: keep PWM output completely off
  }
  Serial.println("READY");
  printStatus();
  lastStep = millis();
}

void loop() {
  readSerial();
  unsigned long now = millis();
  if (now - lastStep < 20) return;
  float dt = (now - lastStep) / 1000.0;
  if (dt > 0.1) dt = 0.1;  // clamp dt after any pause so motion stays smooth
  lastStep = now;
  if (gotMsg && now - lastMsg > WATCHDOG_MS)
    for (int i = 0; i < 6; i++) {
      tgt[i] = J[i].continuous ? J[i].home : cur[i];  // laptop went quiet: stop continuous, freeze positional
      vel[i] = 0;
      moving[i] = false;
    }

  // Always let a stopping continuous joint return to home (STOP) immediately.
  for (int i = 0; i < 6; i++) {
    if (J[i].continuous && tgt[i] == J[i].home && cur[i] != J[i].home) {
      cur[i] = J[i].home;
      writeServo(i);
    }
  }

  // Enforce at most MAX_MOVING motors moving simultaneously (sticky, Claw grip prioritized).
  bool wants[6];
  for (int i = 0; i < 6; i++) {
    if (!J[i].enabled) wants[i] = false;
    else if (J[i].continuous) wants[i] = (tgt[i] != J[i].home);
    else wants[i] = (fabs(tgt[i] - cur[i]) >= 0.05 || fabs(vel[i]) >= 1.0);
  }
  int activeCount = 0;
  for (int i = 0; i < 6; i++) {
    if (moving[i] && wants[i] && activeCount < MAX_MOVING) {
      activeCount++;
    } else {
      moving[i] = false;
    }
  }
  const int order[6] = {5, 0, 1, 2, 3, 4};
  for (int k = 0; k < 6 && activeCount < MAX_MOVING; k++) {
    int i = order[k];
    if (!moving[i] && wants[i]) {
      moving[i] = true;
      activeCount++;
    }
  }

  for (int i = 0; i < 6; i++) {
    if (!moving[i]) {
      if (J[i].continuous) {
        if (cur[i] != J[i].home) {
          cur[i] = J[i].home;
          writeServo(i);
        }
      } else {
        if (!wants[i] && cur[i] != tgt[i]) {
          cur[i] = tgt[i];
          writeServo(i);
        }
        vel[i] = 0;
      }
      continue;
    }
    if (J[i].continuous) {
      // Continuous-rotation servo: apply speed/stop immediately with no ramp lag.
      if (cur[i] != tgt[i]) {
        cur[i] = tgt[i];
        writeServo(i);
      }
      continue;
    }
    float err = tgt[i] - cur[i];
    // Smooth acceleration + deceleration curve (no stair-step jerks or bounce-back).
    float stopSpd = sqrt(2.0 * J[i].accel * fabs(err));
    float limSpd = min(J[i].maxSpd, stopSpd);
    float desVel = constrain(err * 6.0, -limSpd, limSpd);
    float maxDv = J[i].accel * dt;
    vel[i] += constrain(desVel - vel[i], -maxDv, maxDv);
    float step = vel[i] * dt;
    if ((err > 0 && step >= err) || (err < 0 && step <= err)) {
      cur[i] = tgt[i];
      vel[i] = 0;
    } else {
      cur[i] = constrain(cur[i] + step, (float)J[i].lo, (float)J[i].hi);
    }
    writeServo(i);
  }
}
