/*
  4x4 Maze Solver — Encoder-precise cell moves & turns
  - DFS exploration (Left, Forward, Right priority)
  - Ultrasonic walls (front/left/right) at cell centers
  - 8-IR array goal detection (white)
  - One-cell forward by encoder distance
  - 90° turns by encoder ticks (in-place)
  - Runs while any mode switch is pressed (active-low)

  Files required:
    - config.h (provided)
    - ../include/modes.h (your project’s mode wiring; not strictly required here)

  Board: Arduino Mega 2560
*/

#include <Arduino.h>
#include "config.h"
#include "../include/modes.h"   // if this controls modes, great; else we fall back to SW_* macros

// ===================== MOTOR PINS (H-bridge) =====================
const uint8_t L_RPWM = 5;   // left forward
const uint8_t L_LPWM = 6;   // left reverse
const uint8_t R_RPWM = 9;   // right forward
const uint8_t R_LPWM = 10;  // right reverse
const uint8_t L_EN  = 7;    // enable lines
const uint8_t R_EN  = 8;

// =============================== TUNING ===============================
static const float CELL_CM          = 25.0f;
static const float WALL_THRESH_CM   = 13.0f;   // wall present if < this at center (TUNE)
static const float FRONT_BRAKE_CM   = 8.0f;    // emergency stop
static const int   BASE_PWM         = 75;      // forward speed while traversing cells (TUNE)
static const int   MAX_STEER        = 45;
static const float KP_CENTER        = 5.5f;    // both walls present
static const float KP_SIDE          = 6.5f;    // single wall following
static const int   IR_WHITE_MIN_LOW = 6;       // >= LOW count => white (TUNE)

static const float TICKS_PER_CM     = 19.5f;   // *** MEASURE & SET ***
static const long  CELL_TICKS       = (long)(CELL_CM * TICKS_PER_CM);
static const long  STOP_MARGIN_TK   = (long)(2.0f * TICKS_PER_CM);  // begin stopping slightly early
static const long  TURN_90_TICKS    = 350;     // *** MEASURE & SET *** per wheel for clean 90°

// ============================ ENCODERS ============================
// Quadrature A/B; count on A transitions, infer direction from B
volatile long g_leftTicks  = 0;
volatile long g_rightTicks = 0;

void ISR_LEFT_A(){
  int a = digitalRead(LEFT_ENC_A_PIN);
  int b = digitalRead(LEFT_ENC_B_PIN);
  // Adjust sign if needed depending on wiring
  if (a == b) g_leftTicks++; else g_leftTicks--;
}
void ISR_RIGHT_A(){
  int a = digitalRead(RIGHT_ENC_A_PIN);
  int b = digitalRead(RIGHT_ENC_B_PIN);
  if (a == b) g_rightTicks++; else g_rightTicks--;
}
static inline void resetEncoders(){ noInterrupts(); g_leftTicks = g_rightTicks = 0; interrupts(); }
static inline void get_encoder_counts(long &l, long &r){ noInterrupts(); l=g_leftTicks; r=g_rightTicks; interrupts(); }

// =============================== MOTORS ===============================
static inline void MotorInit(){
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH); digitalWrite(R_EN, HIGH);
}
static inline void DriveLeftMotor(int pwm){
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0){ analogWrite(L_RPWM, pwm); analogWrite(L_LPWM, 0); }
  else         { analogWrite(L_RPWM, 0);   analogWrite(L_LPWM, -pwm); }
}
static inline void DriveRightMotor(int pwm){
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0){ analogWrite(R_RPWM, pwm); analogWrite(R_LPWM, 0); }
  else         { analogWrite(R_RPWM, 0);   analogWrite(R_LPWM, -pwm); }
}
static inline void MotorDrive(int L,int R){ DriveLeftMotor(L); DriveRightMotor(R); }
static inline void MotorStop(){ MotorDrive(0,0); }

// ============================= SENSORS =============================
static float usCM(uint8_t trig, uint8_t echo){
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (!dur) return 400.0f;
  return dur / 58.2f;
}
static bool isGoalWhite(){
  int lowCount=0;
  for (uint8_t i=0;i<IR_SENSOR_COUNT;i++){
    if (digitalRead(IR_SENSOR_PINS[i]) == LOW) lowCount++;
  }
  return (lowCount >= IR_WHITE_MIN_LOW);
}

// ============================= MAP / DFS =============================
/*
  Cell walls bitmask (absolute):
    bit0 = N, bit1 = E, bit2 = S, bit3 = W
*/
struct Cell {
  uint8_t walls_present = 0;
  uint8_t walls_known   = 0;
  bool visited = false;
  bool goal    = false;
};
static Cell grid[4][4];   // [y][x], y=0 (North/top), x=0 (West/left)

// pose: 0=N,1=E,2=S,3=W
static int cx=0, cy=3;    // start bottom-left
static int heading=1;     // facing East

static inline int rightOf(int d){ return (d+1)&3; }
static inline int leftOf (int d){ return (d+3)&3; }
static inline int backOf (int d){ return (d+2)&3; }
static inline bool inBounds(int x,int y){ return (x>=0 && x<4 && y>=0 && y<4); }

static void setVisited(int x,int y){ grid[y][x].visited = true; }
static void setWallKnown(int x,int y,int dir,bool present){
  if (!inBounds(x,y)) return;
  uint8_t b = (1<<dir);
  grid[y][x].walls_known |= b;
  if (present) grid[y][x].walls_present |= b;
  else         grid[y][x].walls_present &= ~b;
}
static bool wallAt(int x,int y,int dir){
  if (!inBounds(x,y)) return true;
  uint8_t b = (1<<dir);
  if (!(grid[y][x].walls_known & b)) return false; // unknown -> assume open
  return (grid[y][x].walls_present & b);
}

struct Node { int x,y,came_dir; };
static Node stk[16]; static int sp=0;
static inline void push(int x,int y,int came){ if (sp<16) stk[sp++]={x,y,came}; }
static inline bool pop(Node &out){ if (!sp) return false; out=stk[--sp]; return true; }

static void sampleWallsAtCell(){
  float dF = usCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  float dL = usCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  bool wF = (dF < WALL_THRESH_CM);
  bool wL = (dL < WALL_THRESH_CM);
  bool wR = (dR < WALL_THRESH_CM);

  int dirF = heading;
  int dirL = leftOf(heading);
  int dirR = rightOf(heading);

  setWallKnown(cx,cy,dirF,wF);
  setWallKnown(cx,cy,dirL,wL);
  setWallKnown(cx,cy,dirR,wR);

  // Mirror to neighbors (reciprocal)
  auto mirror = [&](int dir,bool present){
    int nx = cx + (dir==1) - (dir==3);
    int ny = cy + (dir==2) - (dir==0);
    if (inBounds(nx,ny)) setWallKnown(nx,ny, backOf(dir), present);
  };
  mirror(dirF,wF); mirror(dirL,wL); mirror(dirR,wR);
}

// L–F–R priority to an unvisited, open neighbor
static bool chooseNext(int &nx,int &ny,int &dirOut){
  sampleWallsAtCell();
  setVisited(cx,cy);

  int cand[3] = { leftOf(heading), heading, rightOf(heading) };
  for (int i=0;i<3;i++){
    int d = cand[i];
    if (wallAt(cx,cy,d)) continue;
    int tx = cx + (d==1) - (d==3);
    int ty = cy + (d==2) - (d==0);
    if (!inBounds(tx,ty)) continue;
    if (!grid[ty][tx].visited){
      dirOut = d; nx=tx; ny=ty;
      push(cx,cy, backOf(d));   // push current so we can backtrack
      return true;
    }
  }
  return false;
}

// ============================== TURNS (ENCODER) ==============================
static void turnLeft90(){
  resetEncoders();
  while (true){
    long L,R; get_encoder_counts(L,R);
    if (labs(L) >= TURN_90_TICKS && labs(R) >= TURN_90_TICKS) break;
    int pwm = 85; // TUNE if needed
    DriveLeftMotor(-pwm);
    DriveRightMotor( pwm);
  }
  MotorStop(); delay(60);
}
static void turnRight90(){
  resetEncoders();
  while (true){
    long L,R; get_encoder_counts(L,R);
    if (labs(L) >= TURN_90_TICKS && labs(R) >= TURN_90_TICKS) break;
    int pwm = 85; // TUNE
    DriveLeftMotor( pwm);
    DriveRightMotor(-pwm);
  }
  MotorStop(); delay(60);
}
static void turnAround180(){ turnRight90(); turnRight90(); }

static void faceDir(int newDir){
  int diff = (newDir - heading + 4) % 4;
  if      (diff == 1) turnRight90();
  else if (diff == 2) turnAround180();
  else if (diff == 3) turnLeft90();
  heading = newDir;
}

// =================== ONE-CELL FORWARD (ENCODER + CENTERING) ===================
static bool moving_cell=false;
static long startL=0, startR=0;

static void start_one_cell_move(){
  get_encoder_counts(startL,startR);
  moving_cell = true;
}

static void update_one_cell_move(){
  if (!moving_cell) return;

  // Safety: don’t ram a wall
  float dF = usCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  if (dF < FRONT_BRAKE_CM){
    MotorStop();
    moving_cell = false;
    setWallKnown(cx,cy,heading,true);
    return;
  }

  // Simple centering while advancing
  float dL = usCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  bool leftPresent  = (dL < WALL_THRESH_CM);
  bool rightPresent = (dR < WALL_THRESH_CM);

  int steer=0;
  if (leftPresent && rightPresent){
    float err = (dL - dR);
    steer = (int)(KP_CENTER * err);
  } else if (leftPresent){
    float err = (dL - 6.3f);      // your earlier target gap
    steer = (int)(KP_SIDE * err);
  } else if (rightPresent){
    float err = (6.3f - dR);
    steer = (int)(KP_SIDE * err);
  }
  steer = constrain(steer, -MAX_STEER, MAX_STEER);
  MotorDrive(BASE_PWM - steer, BASE_PWM + steer);

  // Distance gating
  long L,R; get_encoder_counts(L,R);
  long dLtk = labs(L - startL);
  long dRtk = labs(R - startR);
  long dAvg = (dLtk + dRtk)/2;

  if (dAvg >= (CELL_TICKS - STOP_MARGIN_TK)){
    MotorStop();
    moving_cell = false;

    // Commit cell step to pose
    cx += (heading==1) - (heading==3);
    cy += (heading==2) - (heading==0);
    cx = constrain(cx,0,3); cy = constrain(cy,0,3);
    delay(50);
  }
}

// ============================= SOLVER LOOP =============================
static bool goal_found=false;

static void solver_step(){
  if (goal_found){ MotorStop(); return; }

  if (moving_cell){
    update_one_cell_move();
    return;
  }

  // At cell center: goal check
  if (isGoalWhite()){
    grid[cy][cx].goal = true;
    goal_found = true;
    MotorStop();
    return;
  }

  // Choose where to go next
  int nx,ny,dir;
  if (chooseNext(nx,ny,dir)){
    faceDir(dir);
    resetEncoders();
    start_one_cell_move();
    return;
  }

  // Backtrack if needed
  Node prev;
  if (pop(prev)){
    // Determine direction to previous (adjacent) cell
    int dx = prev.x - cx, dy = prev.y - cy;
    int need = heading;
    if (dx== 1 && dy== 0) need = 1;
    if (dx==-1 && dy== 0) need = 3;
    if (dx== 0 && dy== 1) need = 2;
    if (dx== 0 && dy==-1) need = 0;

    faceDir(need);
    resetEncoders();
    start_one_cell_move();
  } else {
    MotorStop(); // fully explored (goal not found)
  }
}

// ============================= SETUP / LOOP =============================
static inline bool anyModeActive(){
  // If your ../include/modes.h provides something custom, replace here.
  return (SW_MAP_PRESSED() || SW_MEDIUM_PRESSED() || SW_FAST_PRESSED());
}

void setup(){
  configurePins();               // from config.h (US, IR, encoders, switches)
  MotorInit();

  // Encoder ISRs on A channels
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN),  ISR_LEFT_A,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), ISR_RIGHT_A, CHANGE);

  // Init map
  for (int y=0;y<4;y++) for (int x=0;x<4;x++) grid[y][x] = Cell();

  // DFS seed
  sp=0; push(cx,cy,-1);
  sampleWallsAtCell();
  setVisited(cx,cy);

  pinMode(LED_BUILTIN, OUTPUT);
  for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
                         digitalWrite(LED_BUILTIN, LOW);  delay(120); }

  // Serial.begin(115200);
}

void loop(){
  if (anyModeActive()){
    solver_step();
  } else {
    MotorStop();
  }
}
