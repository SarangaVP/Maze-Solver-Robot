#include <Arduino.h>

// ================= Ultrasonic Pins =================
#define US_FRONT_TRIG_PIN   46
#define US_FRONT_ECHO_PIN   47
#define US_LEFT_TRIG_PIN    42
#define US_LEFT_ECHO_PIN    43
#define US_RIGHT_TRIG_PIN   44
#define US_RIGHT_ECHO_PIN   45

// ================= Encoder Pins =================
#define LEFT_ENC_A_PIN       2    // INT4
#define LEFT_ENC_B_PIN      18    // INT3
#define RIGHT_ENC_A_PIN      3    // INT5
#define RIGHT_ENC_B_PIN     19    // INT2

// ================= Motor Pins =================
const uint8_t L_RPWM = 5;   // left forward
const uint8_t L_LPWM = 6;   // left reverse
const uint8_t R_RPWM = 9;   // right forward
const uint8_t R_LPWM = 10;  // right reverse
const uint8_t L_EN = 7;     // left enable
const uint8_t R_EN = 8;     // right enable

// ================= Constants =================
const int   BASE_PWM         = 70;
const int   BASE_PWM_MIN     = 55;
const float KP_SIDE          = 7.0f;
const float KP_CENTER        = 6.0f;
const int   MAX_STEER_PWM    = 50;
const float TARGET_LEFT_CM   = 6.3f;
const float TARGET_RIGHT_CM  = 6.3f;
const float FRONT_STOP_CM    = 10.0f;
const float FRONT_SLOW_CM    = 25.0f;
const float WALL_PRESENT_CM  = 12.0f;
const uint16_t LOOP_DT_MS    = 30;

// ================= Debug Mode =================
#define DEBUG 1   // set 0 for silent operation, 1 to print encoder + distances

// ================= Encoder Variables =================
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;

// ================= Motor Helpers =================
void motorInit() {
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);
  digitalWrite(R_EN, HIGH);
}

inline void driveLeftMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(L_RPWM, pwm); analogWrite(L_LPWM, 0); }
  else          { analogWrite(L_RPWM, 0);   analogWrite(L_LPWM, -pwm); }
}

inline void driveRightMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(R_RPWM, pwm); analogWrite(R_LPWM, 0); }
  else          { analogWrite(R_RPWM, 0);   analogWrite(R_LPWM, -pwm); }
}

inline void motorDrive(int leftPWM, int rightPWM) {
  driveLeftMotor(leftPWM);
  driveRightMotor(rightPWM);
}

inline void motorStop() { motorDrive(0, 0); }

// ================= Ultrasonic Helpers =================
float usPulseCM(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (dur == 0) return 400.0f;
  return dur / 58.2f;
}

float usReadCM(uint8_t trig, uint8_t echo) {
  return usPulseCM(trig, echo);
}

// ================= Encoder ISRs =================
void leftEncoderISR_A() {
  bool A = digitalRead(LEFT_ENC_A_PIN);
  bool B = digitalRead(LEFT_ENC_B_PIN);
  leftEncoderCount += (A == B) ? 1 : -1;
}

void rightEncoderISR_A() {
  bool A = digitalRead(RIGHT_ENC_A_PIN);
  bool B = digitalRead(RIGHT_ENC_B_PIN);
  rightEncoderCount += (A == B) ? 1 : -1;
}

// ================= Behavior =================
enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };

FollowMode decideMode(float dL, float dR) {
  bool leftPresent  = dL < WALL_PRESENT_CM;
  bool rightPresent = dR < WALL_PRESENT_CM;
  if (leftPresent && rightPresent) return MODE_CENTER;
  if (leftPresent)  return MODE_LEFT;
  if (rightPresent) return MODE_RIGHT;
  return MODE_CENTER;
}

void wallFollowStep() {
  float dF = usReadCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dL = usReadCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usReadCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

#if DEBUG
  Serial.print("dL="); Serial.print(dL, 1);
  Serial.print(" dF="); Serial.print(dF, 1);
  Serial.print(" dR="); Serial.println(dR, 1);
#endif

  // Avoid front wall
  if (dF < FRONT_STOP_CM) {
    bool turnLeft = (dL > dR);
    if (turnLeft) motorDrive(-70, 90); else motorDrive(90, -70);
    delay(450);
    motorDrive(80, 80);
    delay(150);
    return;
  }

  int base = BASE_PWM;
  if (dF < FRONT_SLOW_CM) {
    int reduce = (int)((FRONT_SLOW_CM - dF) * 3.0f);
    base = max(BASE_PWM_MIN, BASE_PWM - reduce);
  }

  static FollowMode lastMode = MODE_CENTER;
  FollowMode mode = decideMode(dL, dR);
  bool leftPresent  = dL < WALL_PRESENT_CM;
  bool rightPresent = dR < WALL_PRESENT_CM;
  if (!leftPresent && !rightPresent) mode = lastMode;
  lastMode = mode;

  int steer = 0;
  if (mode == MODE_CENTER && leftPresent && rightPresent) {
    float err = (dL - dR);
    steer = (int)(KP_CENTER * err);
  } else if (mode == MODE_LEFT && leftPresent) {
    float err = (dL - TARGET_LEFT_CM);
    steer = (int)(KP_SIDE * err);
  } else if (mode == MODE_RIGHT && rightPresent) {
    float err = (TARGET_RIGHT_CM - dR);
    steer = (int)(KP_SIDE * err);
  } else {
    steer = 0;
  }

  steer = constrain(steer, -MAX_STEER_PWM, MAX_STEER_PWM);
  int leftPWM  = base - steer;
  int rightPWM = base + steer;

  motorDrive(leftPWM, rightPWM);
}

// ================= Setup =================
void setup() {
  motorInit();

  // Ultrasonic setup
  pinMode(US_FRONT_TRIG_PIN, OUTPUT); pinMode(US_FRONT_ECHO_PIN, INPUT);
  pinMode(US_LEFT_TRIG_PIN,  OUTPUT); pinMode(US_LEFT_ECHO_PIN,  INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT); pinMode(US_RIGHT_ECHO_PIN, INPUT);

  // Encoder setup
  pinMode(LEFT_ENC_A_PIN, INPUT_PULLUP);
  pinMode(LEFT_ENC_B_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B_PIN, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN),  leftEncoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), rightEncoderISR_A, CHANGE);

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 2; i++) {
    digitalWrite(LED_BUILTIN, HIGH); delay(120);
    digitalWrite(LED_BUILTIN, LOW);  delay(120);
  }

#if DEBUG
  Serial.begin(9600);
  Serial.println("Debug mode enabled");
#endif
}

// ================= Loop =================
void loop() {
  wallFollowStep();

#if DEBUG
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.print("Left Enc: ");  Serial.print(leftEncoderCount);
    Serial.print(" | Right Enc: "); Serial.println(rightEncoderCount);
  }
#endif

  delay(LOOP_DT_MS);
}
