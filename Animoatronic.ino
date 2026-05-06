// ============================================================
//  Animatronic Eyes — Joystick Control
//  7 servos, 2 joysticks, EMA smoothing
//
//  JOYSTICK MAPPING
//    Left  Joy X (A0) — Neck pan  (side to side)
//    Left  Joy Y (A1) — Neck tilt (up/down, differential)
//    Right Joy X (A2) — Both eyes L/R together
//    Right Joy Y (A3) — Both eyes U/D together
//
//  SERVO MAP
//    servo1 pin 4  — Left  eye L/R  (micro)
//    servo2 pin 11 — Right eye L/R  (micro, mirrored)
//    servo3 pin 6  — Left  eye U/D  (micro, range 1500-2000)
//    servo4 pin 7  — Right eye U/D  (micro, mirrored, range 1500-2000)
//    servo5 pin 8  — Neck pan       (15kg)
//    servo6 pin 9  — Neck tilt L    (15kg, differential)
//    servo7 pin 10 — Neck tilt R    (15kg, differential)
// ============================================================

#include <Servo.h>

// ============================================================
//  PER-SERVO CONFIGURATION
//  Edit these values to match each servo's physical limits.
//  All servos start at 1500us (centre) on power-up.
// ============================================================

// servo1 — Left eye L/R (pin 4)
const int S1_CENTRE = 1500;
const int S1_MIN    = 1000;
const int S1_MAX    = 2000;

// servo2 — Right eye L/R (pin 11, mirrored)
const int S2_CENTRE = 1500;
const int S2_MIN    = 1000;
const int S2_MAX    = 2000;

// servo3 — Left eye U/D (pin 6)
const int S3_CENTRE = 1500;
const int S3_MIN    = 1500;   // restricted — only opens upward
const int S3_MAX    = 2000;

// servo4 — Right eye U/D (pin 7, mirrored)
const int S4_CENTRE = 1500;
const int S4_MIN    = 1250;   // restricted — only opens upward
const int S4_MAX    = 1750;

// servo5 — Neck pan (pin 8)
const int S5_CENTRE = 1500;
const int S5_MIN    = 1000;
const int S5_MAX    = 2000;

// servo6 — Neck tilt L (pin 9, differential)
const int S6_CENTRE = 1500;
const int S6_MIN    = 1000;
const int S6_MAX    = 2000;

// servo7 — Neck tilt R (pin 10, differential)
const int S7_CENTRE = 1500;
const int S7_MIN    = 750;  //1000
const int S7_MAX    = 2250;  //2000

// ============================================================
//  SMOOTHING & DEADBAND
// ============================================================

// EMA smoothing factors — higher = snappier, lower = smoother
const float EYE_SMOOTH  = 0.05;   // eyes: responsive
const float NECK_SMOOTH = 0.02;   // neck: slow and weighted

// Deadband — joystick jitter within +/-DEADBAND of centre is ignored
// Increase if servos buzz at rest
const int DEADBAND = 20;

// ============================================================
//  JOYSTICK SCALING
//  SCALE * 512 = max throw in us from centre.
//  Flip sign to reverse direction on any axis.
// ============================================================
const float SCALE_EYE_LR    = -1.0;
const float SCALE_EYE_UD    = -1.0;
const float SCALE_NECK_PAN  =  1.0;
const float SCALE_NECK_TILT =  1.0;

// ============================================================
//  PINS
// ============================================================
const int PIN_NECK_PAN  = A0;
const int PIN_NECK_TILT = A1;
const int PIN_EYE_LR    = A2;
const int PIN_EYE_UD    = A3;

// ============================================================
//  INTERNALS — no need to edit below here
// ============================================================

Servo servoEyeL_LR;    // servo1 pin 4
Servo servoEyeR_LR;    // servo2 pin 11
Servo servoEyeL_UD;    // servo3 pin 6
Servo servoEyeR_UD;    // servo4 pin 7
Servo servoNeckPan;    // servo5 pin 8
Servo servoNeckTiltL;  // servo6 pin 9
Servo servoNeckTiltR;  // servo7 pin 10

float eyeLRSmoothed    = S1_CENTRE;
float eyeUDSmoothed    = S3_CENTRE;
float neckPanSmoothed  = S5_CENTRE;
float neckTiltSmoothed = S6_CENTRE;

float eyeLRPrev    = S1_CENTRE;
float eyeUDPrev    = S3_CENTRE;
float neckPanPrev  = S5_CENTRE;
float neckTiltPrev = S6_CENTRE;

unsigned long previousMillis = 0;
const long LOOP_INTERVAL = 5;  // 5ms = 200Hz

// ---- Deadband helper ----------------------------------------
int applyDeadband(int raw) {
  if (abs(raw - 512) < DEADBAND) return 512;
  return raw;
}

// =============================================================
void setup() {
  Serial.begin(115200);

  servoEyeL_LR.attach(4);
  servoEyeR_LR.attach(11);
  servoEyeL_UD.attach(6);
  servoEyeR_UD.attach(7);
  servoNeckPan.attach(8);
  servoNeckTiltL.attach(9);
  servoNeckTiltR.attach(10);

  // All servos to centre on startup
  servoEyeL_LR.writeMicroseconds(S1_CENTRE);
  servoEyeR_LR.writeMicroseconds(S2_CENTRE);
  servoEyeL_UD.writeMicroseconds(S3_CENTRE);
  servoEyeR_UD.writeMicroseconds(S4_CENTRE);
  servoNeckPan.writeMicroseconds(S5_CENTRE);
  servoNeckTiltL.writeMicroseconds(S6_CENTRE);
  servoNeckTiltR.writeMicroseconds(S7_CENTRE);

  Serial.println("Animatronic eyes ready.");
}

// =============================================================
void loop() {
  unsigned long currentMillis = millis();

  if (currentMillis - previousMillis >= LOOP_INTERVAL) {
    previousMillis = currentMillis;

    // -- Read & deadband joysticks ----------------------------
    int rawEyeLR    = applyDeadband(analogRead(PIN_EYE_LR));
    int rawEyeUD    = applyDeadband(analogRead(PIN_EYE_UD));
    int rawNeckPan  = applyDeadband(analogRead(PIN_NECK_PAN));
    int rawNeckTilt = applyDeadband(analogRead(PIN_NECK_TILT));

    // -- Scale to microseconds --------------------------------
    float eyeLRTarget    = ((rawEyeLR    - 512) * SCALE_EYE_LR)    + S1_CENTRE;
    float eyeUDTarget    = ((rawEyeUD    - 512) * SCALE_EYE_UD)    + S3_CENTRE;
    float neckPanTarget  = ((rawNeckPan  - 512) * SCALE_NECK_PAN)  + S5_CENTRE;
    float neckTiltTarget = ((rawNeckTilt - 512) * SCALE_NECK_TILT) + S6_CENTRE;

    // -- Constrain to limits ----------------------------------
    eyeLRTarget    = constrain(eyeLRTarget,    S1_MIN, S1_MAX);
    eyeUDTarget    = constrain(eyeUDTarget,    S3_MIN, S3_MAX);
    neckPanTarget  = constrain(neckPanTarget,  S5_MIN, S5_MAX);
    neckTiltTarget = constrain(neckTiltTarget, S6_MIN, S6_MAX);

    // -- EMA smoothing ----------------------------------------
    eyeLRSmoothed   = (eyeLRTarget   * EYE_SMOOTH)  + (eyeLRPrev   * (1.0 - EYE_SMOOTH));
    eyeUDSmoothed   = (eyeUDTarget   * EYE_SMOOTH)  + (eyeUDPrev   * (1.0 - EYE_SMOOTH));
    neckPanSmoothed  = (neckPanTarget  * NECK_SMOOTH) + (neckPanPrev  * (1.0 - NECK_SMOOTH));
    neckTiltSmoothed = (neckTiltTarget * NECK_SMOOTH) + (neckTiltPrev * (1.0 - NECK_SMOOTH));

    eyeLRPrev   = eyeLRSmoothed;
    eyeUDPrev   = eyeUDSmoothed;
    neckPanPrev  = neckPanSmoothed;
    neckTiltPrev = neckTiltSmoothed;

    // -- Write servos -----------------------------------------

    // Left and right eye L/R — same value (mounting handles geometry)
    servoEyeL_LR.writeMicroseconds(constrain(eyeLRSmoothed, S1_MIN, S1_MAX));
    servoEyeR_LR.writeMicroseconds(constrain(eyeLRSmoothed, S2_MIN, S2_MAX));

    // Left and right eye U/D — right eye inverted due to opposite mount orientation
    servoEyeL_UD.writeMicroseconds(constrain(eyeUDSmoothed, S3_MIN, S3_MAX));
    int eyeR_UD = constrain(S4_CENTRE - (eyeUDSmoothed - S4_CENTRE), S4_MIN, S4_MAX);
    servoEyeR_UD.writeMicroseconds(eyeR_UD);

    // Neck pan
    servoNeckPan.writeMicroseconds(constrain(neckPanSmoothed, S5_MIN, S5_MAX));

    // Neck tilt — differential: L subtracts offset, R adds it
    int tiltOffset = neckTiltSmoothed - S6_CENTRE;
    servoNeckTiltL.writeMicroseconds(constrain(S6_CENTRE - tiltOffset, S6_MIN, S6_MAX));
    servoNeckTiltR.writeMicroseconds(constrain(S7_CENTRE + tiltOffset, S7_MIN, S7_MAX));

    // -- Debug serial (comment out once tuned) ----------------
    Serial.print("EyeLR: ");    Serial.print(eyeLRSmoothed);
    Serial.print(" | EyeUD: "); Serial.print(eyeUDSmoothed);
    Serial.print(" | Pan: ");   Serial.print(neckPanSmoothed);
    Serial.print(" | Tilt: ");  Serial.println(neckTiltSmoothed);
  }
}
