// include/maze_common.h
#ifndef MAZE_COMMON_H
#define MAZE_COMMON_H

#include <Arduino.h>
#include "config.h"

// ==================== PIN DEFINITIONS ====================
extern const uint8_t L_RPWM, L_LPWM, R_RPWM, R_LPWM;
extern const uint8_t L_EN, R_EN;

// ==================== TUNING CONSTANTS ====================
extern const int   BASE_PWM;
extern const int   BASE_PWM_MIN;
extern const float KP_SIDE;
extern const float KP_CENTER;
extern const int   MAX_STEER_PWM;
extern const float TARGET_LEFT_CM;
extern const float TARGET_RIGHT_CM;
extern const float FRONT_STOP_CM;
extern const float FRONT_SLOW_CM;
extern const float WALL_PRESENT_CM;
extern const int   BACKUP_PWM;
extern const uint16_t BACKUP_MS;
extern const int   PIVOT_PWM;
extern const uint16_t NUDGE_MS;
extern const long ENCODER_COUNTS_PER_90_DEG_LEFT;
extern const long ENCODER_COUNTS_PER_90_DEG_RIGHT;
extern const float WALL_FOLLOW_CM;

// ==================== ENCODER FUNCTIONS ====================
void EncoderInit();
long getLeftEncoderCount();
long getRightEncoderCount();
void resetEncoders();

// ==================== MOTOR CONTROL ====================
void MotorInit();
void DriveLeftMotor(int pwm);
void DriveRightMotor(int pwm);
void MotorDrive(int leftPWM, int rightPWM);
void MotorStop();

// ==================== ULTRASONIC SENSORS ====================
struct SensorReadings {
  float dF, dL, dR;
};

void UltrasonicInit();
float usReadCM(uint8_t trig, uint8_t echo);
SensorReadings getAveragedSensorReadings();

// ==================== IR SENSORS ====================
void irInitOnce();
uint8_t readIRSensors();
bool isWhiteTile();
bool isBridgeLine();

// ==================== MOVEMENT PRIMITIVES ====================
void Pivot90(bool pivotLeft);
void moveForwardOneCell(long encoderCountsPerCell);

// ==================== WALL FOLLOWING MODE ====================
// enum FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };
// FollowMode decideMode(float dL, float dR);
// ==================== WALL FOLLOWING MODE ====================
enum class FollowMode { MODE_CENTER, MODE_LEFT, MODE_RIGHT };
FollowMode decideMode(float dL, float dR);

#endif // MAZE_COMMON_H