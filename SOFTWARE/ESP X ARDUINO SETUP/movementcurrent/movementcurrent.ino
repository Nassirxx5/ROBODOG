#include <math.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

//------------------------------ PCA9685 SERVO VALUES ------------------------------

#define SERVO_0_0 330     // LEFT FRONT hip 0
#define SERVO_M90_0 260   // LEFT FRONT hip -90
#define SERVO_M90_1 370   // LEFT FRONT femur -90
#define SERVO_M180_1 550  // LEFT FRONT femur -180
#define SERVO_90_2 310    // LEFT FRONT tibia 90
#define SERVO_180_2 520   // LEFT FRONT tibia 180

#define SERVO_0_3 330     // RIGHT FRONT hip 0
#define SERVO_M90_3 400   // RIGHT FRONT hip -90
#define SERVO_M90_4 320   // RIGHT FRONT femur -90
#define SERVO_M180_4 130  // RIGHT FRONT femur -180
#define SERVO_90_5 290    // RIGHT FRONT tibia 90
#define SERVO_180_5 90    // RIGHT FRONT tibia 180

#define SERVO_0_6 310     // LEFT BACK hip 0
#define SERVO_M90_6 390   // LEFT BACK hip -90
#define SERVO_M90_7 380   // LEFT BACK femur -90
#define SERVO_M180_7 570  // LEFT BACK femur -180
#define SERVO_90_8 375    // LEFT BACK tibia 90
#define SERVO_180_8 600   // LEFT BACK tibia 180

#define SERVO_0_9 380     // RIGHT BACK hip 0
#define SERVO_M90_9 300   // RIGHT BACK hip -90
#define SERVO_M90_10 260  // RIGHT BACK femur -90
#define SERVO_M180_10 90  // RIGHT BACK femur -180
#define SERVO_90_11 300   // RIGHT BACK tibia 90
#define SERVO_180_11 90   // RIGHT BACK tibia 180

//-------------------------------------------------------------------------------------------------

bool StartPos = false;
String activeCmd = "STOP"; // Defaults to STOP and holds standPose()

const float L1 = 5.6;   // hip vertical
const float L2 = 12.7;  // femur
const float L3 = 15.5;  // tibia
const float L4 = 10;    // hip horizontal offset

int servo1, servo2, servo3;

// Upright standing pose: X = L4 -> hip angle = 0
float StartX = L4;
float StartY = -23.5;
float StartZ = 0.0;

const float ZOFF = -6.4;

inline float HX(float v, float vMax) { return L4 + v - vMax; }

void computeIK(float footX, float footY, float footZ, int &servo1, int &servo2, int &servo3, int leg);
void interpolation(float OldPos[4][3], float NewPos[4][3], int steps, int stepDelay = 10);
void ReturnToStartPosition(float OldPos[4][3]);

void standPose() {
  for (int leg = 1; leg <= 4; leg++) {
    computeIK(StartX, StartY, StartZ, servo1, servo2, servo3, leg);
    pwm.setPWM(3 * (leg - 1),     0, servo1);
    pwm.setPWM(3 * (leg - 1) + 1, 0, servo2);
    pwm.setPWM(3 * (leg - 1) + 2, 0, servo3);
  }
  StartPos = true;
}

void sitPose() {
  float sitY = -14.5;
  for (int leg = 1; leg <= 4; leg++) {
    computeIK(StartX, sitY, StartZ, servo1, servo2, servo3, leg);
    pwm.setPWM(3 * (leg - 1),     0, servo1);
    pwm.setPWM(3 * (leg - 1) + 1, 0, servo2);
    pwm.setPWM(3 * (leg - 1) + 2, 0, servo3);
  }
  StartPos = false;
}

// Reads incoming commands from ESP32 GPIO 17 (TX2) -> Arduino Uno Pin 0 (RX)
void pollSerialCommand() {
  while (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();
    if (cmd.length() == 0) continue;

    if (cmd == "ESTOP") {
      activeCmd = "ESTOP";
      for (int ch = 0; ch < 12; ch++) pwm.setPWM(ch, 0, 0);
    } else if (cmd == "POWER" || cmd == "STAND" || cmd == "STOP") {
      if (activeCmd != "STOP") {
        activeCmd = "STOP";
        standPose();
      }
    } else if (cmd == "SIT") {
      if (activeCmd != "SIT") {
        activeCmd = "SIT";
        sitPose();
      }
    } else if (cmd == "FORWARD" || cmd == "BACKWARD" ||
               cmd == "TURN_LEFT" || cmd == "TURN_RIGHT") {
      activeCmd = cmd;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10); // Prevents 1-second stalls if a newline is dropped
  pwm.begin();
  pwm.setPWMFreq(50);

  if (fabs(StartY) <= L4) {
    Serial.println(F("WARNING: |StartY| must be larger than L4. Check your measurements."));
  }

  standPose();

  Serial.print(F("Stand servo values (leg 4): "));
  Serial.print(servo1); Serial.print(' ');
  Serial.print(servo2); Serial.print(' ');
  Serial.println(servo3);
}

void loop() {
  pollSerialCommand();

  if (activeCmd == "FORWARD") {
    TrotForward(5, 10);
  } else if (activeCmd == "BACKWARD") {
    TrotBackward(5, 10);
  } else if (activeCmd == "TURN_LEFT") {
    TurnLeft(3, 10);
  } else if (activeCmd == "TURN_RIGHT") {
    TurnRight(3, 10);
  }
  // STOP, SIT, and ESTOP are already held by the PCA9685 — no repeated I2C spam needed
}

//----------------------------------------------------
// Gait functions (t = speed delay, cycles = number of gait cycles)
//----------------------------------------------------

void TrotForward(int t, int cycles) {
  float X = L4;
  float BX = L4;
  float floorY = -26;
  int ST = 4;

  float AZ = -3;
  float BY = -22;
  float BZ = 2;
  float CZ = -1;
  float DZ = -1;

  float OldPos[4][3] = {
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ},
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ}
  };
  float NewPos[4][3] = {
    {X, floorY, CZ}, {X, floorY, AZ}, {X, floorY, AZ}, {X, floorY, CZ}
  };

  if (StartPos == true) {
    interpolation(OldPos, NewPos, ST);
    delay(t * 40);
    StartPos = false;
  }
  if (StartPos == false) {
    for (int i = 0; i < cycles; i++) {
      pollSerialCommand();
      if (activeCmd != "FORWARD") break;

      float NewPos1[4][3] = {
        {X, floorY, DZ}, {BX, BY, BZ}, {BX, BY, BZ}, {X, floorY, DZ}
      };
      interpolation(NewPos, NewPos1, ST);
      delay(t);

      float NewPos2[4][3] = {
        {X, floorY, AZ}, {X, floorY, CZ}, {X, floorY, CZ}, {X, floorY, AZ}
      };
      interpolation(NewPos1, NewPos2, ST);
      delay(t * 10);

      pollSerialCommand();
      if (activeCmd != "FORWARD") break;

      float NewPos3[4][3] = {
        {BX, BY, BZ}, {X, floorY, DZ}, {X, floorY, DZ}, {BX, BY, BZ}
      };
      interpolation(NewPos2, NewPos3, ST);
      delay(t);

      float NewPos4[4][3] = {
        {X, floorY, CZ}, {X, floorY, AZ}, {X, floorY, AZ}, {X, floorY, CZ}
      };
      interpolation(NewPos3, NewPos4, ST);
      delay(t * 10);
    }
    ReturnToStartPosition(NewPos);
  }
}

void TrotBackward(int t, int cycles) {
  float X = L4;
  float BX = L4;
  float floorY = -26.0; // matched to TrotForward so LB stops dragging under weight
  int ST = 4;

  // Steering trim to counter backward-right drift:
  // Shorten AZ_L or increase AZ_R if it still drifts right; flip if it drifts left.
  float AZ_L = 3.2;     // push stroke for LEFT legs (LF = 0, LB = 2)
  float AZ_R = 3.8;     // push stroke for RIGHT legs (RF = 1, RB = 3)
  float BY = -22;       // kept at -22 so LF leg clears the chassis
  float BZ = -3.0;
  float CZ = -0.5;
  float DZ = -0.5;

  float OldPos[4][3] = {
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ},
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ}
  };
  float NewPos[4][3] = {
    {X, floorY, CZ}, {X, floorY, AZ_R}, {X, floorY, AZ_L}, {X, floorY, CZ}
  };

  if (StartPos == true) {
    interpolation(OldPos, NewPos, ST);
    delay(t * 40);
    StartPos = false;
  }
  if (StartPos == false) {
    for (int i = 0; i < cycles; i++) {
      pollSerialCommand();
      if (activeCmd != "BACKWARD") break;

      float NewPos1[4][3] = {
        {X, floorY, DZ}, {BX, BY, BZ}, {BX, BY, BZ}, {X, floorY, DZ}
      };
      interpolation(NewPos, NewPos1, ST);
      delay(t);

      float NewPos2[4][3] = {
        {X, floorY, AZ_L}, {X, floorY, CZ}, {X, floorY, CZ}, {X, floorY, AZ_R}
      };
      interpolation(NewPos1, NewPos2, ST);
      delay(t * 13);

      pollSerialCommand();
      if (activeCmd != "BACKWARD") break;

      float NewPos3[4][3] = {
        {BX, BY, BZ}, {X, floorY, DZ}, {X, floorY, DZ}, {BX, BY, BZ}
      };
      interpolation(NewPos2, NewPos3, ST);
      delay(t);

      float NewPos4[4][3] = {
        {X, floorY, CZ}, {X, floorY, AZ_R}, {X, floorY, AZ_L}, {X, floorY, CZ}
      };
      interpolation(NewPos3, NewPos4, ST);
      delay(t * 13);
    }
    ReturnToStartPosition(NewPos);
  }
}

void TurnRight(int t, int cycles) {
  float FrontZ = -1;
  float BackZ = -3;
  float floorY = -25;
  int ST = 3;
  int SD = 3;
  int HOLD = 2;
  float AX = HX(2, 5);
  float BY = -22.5;
  float BX1 = HX(5, 5);  // swing past CX (4) toward 5
  float BX2 = HX(1, 5);  // swing past AX (2) toward 1
  float CX = HX(4, 5);
  float DX = HX(3, 5);

  float OldPos[4][3] = {
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ},
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ}
  };
  float NewPos[4][3] = {
    {AX, floorY, FrontZ}, {AX, floorY, FrontZ},
    {AX, floorY, BackZ},  {AX, floorY, BackZ}
  };

  if (StartPos == true) {
    interpolation(OldPos, NewPos, ST, SD);
    delay(t * 20);
    StartPos = false;
  }
  if (StartPos == false) {
    for (int i = 0; i < cycles; i++) {
      pollSerialCommand();
      if (activeCmd != "TURN_RIGHT") break;

      // RF & LB swing past CX (4) to BX1 (5) — exact mirror of TurnLeft
      float NewPos1[4][3] = {
        {DX, floorY, FrontZ}, {BX1, BY, FrontZ},
        {BX1, BY, BackZ},     {DX, floorY, BackZ}
      };
      interpolation(NewPos, NewPos1, ST, SD);
      delay(t);

      float NewPos2[4][3] = {
        {CX, floorY, FrontZ}, {CX, floorY, FrontZ},
        {CX, floorY, BackZ},  {CX, floorY, BackZ}
      };
      interpolation(NewPos1, NewPos2, ST, SD);
      delay(t * HOLD);

      pollSerialCommand();
      if (activeCmd != "TURN_RIGHT") break;

      // LF & RB swing past AX (2) to BX2 (1) — exact mirror of TurnLeft
      float NewPos3[4][3] = {
        {BX2, BY, FrontZ},    {DX, floorY, FrontZ},
        {DX, floorY, BackZ},  {BX2, BY, BackZ}
      };
      interpolation(NewPos2, NewPos3, ST, SD);
      delay(t);

      float NewPos4[4][3] = {
        {AX, floorY, FrontZ}, {AX, floorY, FrontZ},
        {AX, floorY, BackZ},  {AX, floorY, BackZ}
      };
      interpolation(NewPos3, NewPos4, ST, SD);
      delay(t * HOLD);
    }
    ReturnToStartPosition(NewPos);
  }
}

void TurnLeft(int t, int cycles) {
  float FrontZ = -1;
  float BackZ = -3;
  float floorY = -25;
  int ST = 3;
  int SD = 3;
  int HOLD = 2;
  float AX = HX(4, 5);
  float BY = -22.5;
  float BX1 = HX(5, 5);
  float BX2 = HX(1, 5);
  float CX = HX(2, 5);
  float DX = HX(3, 5);

  float OldPos[4][3] = {
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ},
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ}
  };
  float NewPos[4][3] = {
    {AX, floorY, FrontZ}, {AX, floorY, FrontZ},
    {AX, floorY, BackZ},  {AX, floorY, BackZ}
  };

  if (StartPos == true) {
    interpolation(OldPos, NewPos, ST, SD);
    delay(t * 20);
    StartPos = false;
  }
  if (StartPos == false) {
    for (int i = 0; i < cycles; i++) {
      pollSerialCommand();
      if (activeCmd != "TURN_LEFT") break;

      float NewPos1[4][3] = {
        {DX, floorY, FrontZ}, {BX2, BY, FrontZ},
        {BX2, BY, BackZ},     {DX, floorY, BackZ}
      };
      interpolation(NewPos, NewPos1, ST, SD);
      delay(t);

      float NewPos2[4][3] = {
        {CX, floorY, FrontZ}, {CX, floorY, FrontZ},
        {CX, floorY, BackZ},  {CX, floorY, BackZ}
      };
      interpolation(NewPos1, NewPos2, ST, SD);
      delay(t * HOLD);

      pollSerialCommand();
      if (activeCmd != "TURN_LEFT") break;

      float NewPos3[4][3] = {
        {BX1, BY, FrontZ},    {DX, floorY, FrontZ},
        {DX, floorY, BackZ},  {BX1, BY, BackZ}
      };
      interpolation(NewPos2, NewPos3, ST, SD);
      delay(t);

      float NewPos4[4][3] = {
        {AX, floorY, FrontZ}, {AX, floorY, FrontZ},
        {AX, floorY, BackZ},  {AX, floorY, BackZ}
      };
      interpolation(NewPos3, NewPos4, ST, SD);
      delay(t * HOLD);
    }
    ReturnToStartPosition(NewPos);
  }
}

//----------------------------------------------------
// Kinematics and motion helpers (100% UNCHANGED)
//----------------------------------------------------

int mapServo(float x, float inMin, float inMax, int outMin, int outMax) {
  float v = (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
  int lo = min(outMin, outMax);
  int hi = max(outMin, outMax);
  return constrain((int)round(v), lo, hi);
}

const float TIBIA_MIN_ANGLE = 60;
const int PULSE_MIN = 80;
const int PULSE_MAX = 650;

int mapTibia(float theta, int out90, int out180) {
  theta = constrain(theta, TIBIA_MIN_ANGLE, 180);
  float v = out90 + (theta - 90.0) * (out180 - out90) / 90.0;
  return constrain((int)round(v), PULSE_MIN, PULSE_MAX);
}

void computeIK(float footX, float footY, float footZ, int &servo1, int &servo2, int &servo3, int leg) {
  float theta1, theta2, theta3;
  footZ += ZOFF;

  float r2 = footX * footX + footY * footY;
  float r = sqrt(r2);
  if (r < L4) {
    r = L4;
    r2 = L4 * L4;
  }

  theta1 = atan2(footY, footX) + acos(L4 / r);
  if (fabs(footX - L4) < 0.001) theta1 = 0;

  float A = sqrt(r2 - L4 * L4);

  float k = (L2 * L2 + L3 * L3 - pow(L1 - A, 2) - footZ * footZ) / (2 * L2 * L3);
  k = constrain(k, -1, 1);
  theta3 = acos(k);

  float d = sqrt(pow(L1 - A, 2) + footZ * footZ);
  if (d < 0.001) d = 0.001;
  float tt = (L2 * L2 + d * d - L3 * L3) / (2 * L2 * d);
  tt = constrain(tt, -1, 1);
  theta2 = atan2(L1 - A, footZ) - acos(tt);

  theta1 *= 180.0 / PI;
  theta2 *= 180.0 / PI;
  theta3 *= 180.0 / PI;

  switch (leg) {
    case 1:
      servo1 = mapServo(theta1, 0, -90, SERVO_0_0, SERVO_M90_0);
      servo2 = mapServo(theta2, -180, -90, SERVO_M180_1, SERVO_M90_1);
      servo3 = mapTibia(theta3, SERVO_90_2, SERVO_180_2);
      break;
    case 2:
      servo1 = mapServo(theta1, 0, -90, SERVO_0_3, SERVO_M90_3);
      servo2 = mapServo(theta2, -180, -90, SERVO_M180_4, SERVO_M90_4);
      servo3 = mapTibia(theta3, SERVO_90_5, SERVO_180_5);
      break;
    case 3:
      servo1 = mapServo(theta1, 0, -90, SERVO_0_6, SERVO_M90_6);
      servo2 = mapServo(theta2, -180, -90, SERVO_M180_7, SERVO_M90_7);
      servo3 = mapTibia(theta3, SERVO_90_8, SERVO_180_8);
      break;
    case 4:
      servo1 = mapServo(theta1, 0, -90, SERVO_0_9, SERVO_M90_9);
      servo2 = mapServo(theta2, -180, -90, SERVO_M180_10, SERVO_M90_10);
      servo3 = mapTibia(theta3, SERVO_90_11, SERVO_180_11);
      break;
    default:
      break;
  }
}

void interpolation(float OldPos[4][3], float NewPos[4][3], int steps, int stepDelay) {
  int s1, s2, s3;
  for (int i = 1; i <= steps; i++) {
    float f = (float)i / steps;
    for (int m = 0; m < 4; m++) {
      float x = OldPos[m][0] + (NewPos[m][0] - OldPos[m][0]) * f;
      float y = OldPos[m][1] + (NewPos[m][1] - OldPos[m][1]) * f;
      float z = OldPos[m][2] + (NewPos[m][2] - OldPos[m][2]) * f;

      computeIK(x, y, z, s1, s2, s3, m + 1);
      pwm.setPWM(3 * m,     0, s1);
      pwm.setPWM(3 * m + 1, 0, s2);
      pwm.setPWM(3 * m + 2, 0, s3);
    }
    delay(stepDelay);
  }
}

void ReturnToStartPosition(float OldPos[4][3]) {
  float TargetPos[4][3] = {
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ},
    {StartX, StartY, StartZ}, {StartX, StartY, StartZ}
  };
  interpolation(OldPos, TargetPos, 10);
  StartPos = true;
}
