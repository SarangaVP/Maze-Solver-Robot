/*
  4x4 Maze Solver using Encoders for Precise 25 cm Moves
  - DFS exploration (Left, Forward, Right priority)
  - Ultrasonics to mark walls (front/left/right)
  - IR 8-sensor array to detect white goal cell
  - Encoder-gated one-cell motion (no dead-reckoning by time)
  - In-place 90° turns using encoder ticks

  Requires: config.h (pins), Arduino Mega 2560
*/

#include <Arduino.h>
#include "config.h"

// ===================== MOTOR PINS (from your wall-follower) =====================
const uint8_t L_RPWM = 5;   // left forward
const uint8_t L_LPWM = 6;   // left reverse
const uint8_t R_RPWM = 9;   // right forward
const uint8_t R_LPWM = 10;  // right reverse

const uint8_t L_EN = 7;     // both boards' L_EN lines
const uint8_t R_EN = 8;     // both boards' R_EN lines

// =============================== TUNING =========================================
// Geometry
static const float CELL_CM        = 25.0f;

// Encoders — ***MEASURE & TUNE***
//   TICKS_PER_CM: average ticks per wheel per cm (use straight run test)
//   TURN_90_TICKS: wheel ticks per wheel for an in-place 90° turn
static const float TICKS_PER_CM   = 19.5f;     // <<< TUNE
static const long  CELL_TICKS     = (long)(CELL_CM * TICKS_PER_CM);
static const long  STOP_MARGIN_TK = (long)(2.0f * TICKS_PER_CM);  // begin braking slightly early
static const long  TURN_90_TICKS  = 350;       // <<< TUNE for crisp 90° in-place turn

// Ultrasonic thresholds
static const float WALL_THRESH_CM = 13.0f;     // wall if < this at cell center (TUNE)
static const float FRONT_BRAKE_CM = 8.0f;      // hard stop safety

// Speed/steer
static const int   BASE_PWM       = 75;        // forward for cell moves (TUNE)
static const float KP_CENTER      = 5.5f;      // centering gain (when both side walls present)
static const float KP_SIDE        = 6.5f;      // single wall following gain
static const int   MAX_STEER      = 45;

// Goal detect via 8-digital IR
static const int   IR_WHITE_MIN_LOW = 6;       // >= this many LOW => white (TUNE for your board)

// ============================ GLOBAL ENCODERS ===================================
// Quadrature on A channel interrupts (x2); dir from B
volatile long g_leftTicks  = 0;
volatile long g_rightTicks = 0;

// Left encoder ISR (A channel)
static void ISR_LEFT_A(){
  int a = digitalRead(LEFT_ENC_A_PIN);
  int b = digitalRead(LEFT_ENC_B_PIN);
  if (a == b) g_leftTicks++; else g_leftTicks--;
}
// Right encoder ISR (A channel)
static void ISR_RIGHT_A(){
  int a = digitalRead(RIGHT_ENC_A_PIN);
  int b = digitalRead(RIGHT_ENC_B_PIN);
  if (a == b) g_rightTicks++; else g_rightTicks--;
}
static inline void resetEncoders(){ noInterrupts(); g_leftTicks = g_rightTicks = 0; interrupts(); }
static inline void getEncoders(long &L, long &R){ noInterrupts(); L = g_leftTicks; R = g_rightTicks; interrupts(); }

// =============================== MOTORS =========================================
static inline void MotorInit(){
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  pinMode(L_EN, OUTPUT);   pinMode(R_EN, OUTPUT);
  digitalWrite(L_EN, HIGH);
  digitalWrite(R_EN, HIGH);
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

// ============================= ULTRASONIC =======================================
static float usCM(uint8_t trig, uint8_t echo){
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long dur = pulseIn(echo, HIGH, 30000UL);
  if (!dur) return 400.0f;
  return dur / 58.2f;
}

// ============================= IR GOAL CHECK ====================================
static bool isGoalWhite(){
  int lowCount = 0;
  for (uint8_t i=0;i<IR_SENSOR_COUNT;i++){
    if (digitalRead(IR_SENSOR_PINS[i]) == LOW) lowCount++;
  }
  return (lowCount >= IR_WHITE_MIN_LOW);
}

// ============================== MAP / DFS =======================================
/*
  Cell walls bitmask:
    bit0 = N, bit1 = E, bit2 = S, bit3 = W
*/
struct Cell {
  uint8_t walls_present = 0;
  uint8_t walls_known   = 0;
  bool visited = false;
  bool goal    = false;
};
static Cell grid[4][4];   // [y][x], y=0 top (North), x=0 left (West)

// Pose (cells) and heading 0=N,1=E,2=S,3=W
static int cx=0, cy=3;    // <<< TUNE start cell if different (default bottom-left)
static int heading=1;     // <<< TUNE start facing East

static inline int rightOf(int d){ return (d+1)&3; }
static inline int leftOf (int d){ return (d+3)&3; }
static inline int backOf (int d){ return (d+2)&3; }
static inline bool inBounds(int x,int y){ return (x>=0 && x<4 && y>=0 && y<4); }

static void setVisited(int x,int y){ grid[y][x].visited = true; }
static void setWallKnown(int x,int y,int dir,bool present){
  if (!inBounds(x,y)) return;
  uint8_t b = 1<<dir;
  grid[y][x].walls_known |= b;
  if (present) grid[y][x].walls_present |= b;
  else         grid[y][x].walls_present &= ~b;
}
static bool wallAt(int x,int y,int dir){
  if (!inBounds(x,y)) return true;
  uint8_t b=1<<dir;
  if (!(grid[y][x].walls_known & b)) return false; // unknown -> assume open
  return (grid[y][x].walls_present & b);
}

// DFS stack for at most 16 cells
struct Node{ int x,y,came_dir; };
static Node stk[16]; static int sp=0;
static inline void push(int x,int y,int came){ if (sp<16) stk[sp++]={x,y,came}; }
static inline bool pop(Node &out){ if (!sp) return false; out=stk[--sp]; return true; }

// Sample walls at current cell using robot-relative US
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

  setWallKnown(cx, cy, dirF, wF);
  setWallKnown(cx, cy, dirL, wL);
  setWallKnown(cx, cy, dirR, wR);

  // Mirror into neighbor if in-bounds
  auto mirror = [&](int dir,bool present){
    int nx = cx + (dir==1) - (dir==3);
    int ny = cy + (dir==2) - (dir==0);
    if (inBounds(nx,ny)) setWallKnown(nx,ny, backOf(dir), present);
  };
  mirror(dirF, wF); mirror(dirL, wL); mirror(dirR, wR);
}

// Choose next unvisited neighbor (Left, Forward, Right priority)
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
      dirOut = d; nx = tx; ny = ty;
      push(cx,cy, backOf(d));
      return true;
    }
  }
  return false;
}

// ============================== TURNS (ENCODER) =================================
// In-place 90° using encoder ticks per wheel (open-loop on speed, closed on ticks)
static void turnLeft90(){
  resetEncoders();
  while (true){
    long L,R; getEncoders(L,R);
    long aL = labs(L), aR = labs(R);
    if (aL >= TURN_90_TICKS && aR >= TURN_90_TICKS) break;
    // opposite directions
    int pwm = 85; // TUNE if needed
    DriveLeftMotor(-pwm);
    DriveRightMotor(pwm);
  }
  MotorStop();
  delay(80);
}
static void turnRight90(){
  resetEncoders();
  while (true){
    long L,R; getEncoders(L,R);
    long aL = labs(L), aR = labs(R);
    if (aL >= TURN_90_TICKS && aR >= TURN_90_TICKS) break;
    int pwm = 85; // TUNE
    DriveLeftMotor(pwm);
    DriveRightMotor(-pwm);
  }
  MotorStop();
  delay(80);
}
static void turnAround180(){
  // two 90° right turns for consistency
  turnRight90(); turnRight90();
}

// ======================= ONE-CELL FORWARD (ENCODER-GATED) =======================
// A lite centering controller using side US while advancing. No blocking delays.
static bool moving_cell = false;
static long startL=0, startR=0;

static void start_one_cell_move(){
  long L,R; getEncoders(L,R);
  startL = L; startR = R;
  moving_cell = true;
}
static void update_one_cell_move(){
  if (!moving_cell) return;

  // safety front stop
  float dF = usCM(US_FRONT_TRIG_PIN, US_FRONT_ECHO_PIN);
  if (dF < FRONT_BRAKE_CM){
    MotorStop();
    moving_cell = false;
    setWallKnown(cx,cy,heading,true); // mark front as wall if we had to stop
    return;
  }

  // side centering
  float dL = usCM(US_LEFT_TRIG_PIN,  US_LEFT_ECHO_PIN);
  float dR = usCM(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  bool leftPresent  = (dL < WALL_THRESH_CM);
  bool rightPresent = (dR < WALL_THRESH_CM);

  int steer=0;
  if (leftPresent && rightPresent){
    float err = (dL - dR);
    steer = (int)(KP_CENTER * err);
  } else if (leftPresent){
    float err = (dL - 6.3f);                 // desired 6.3 cm gap (your earlier target)
    steer = (int)(KP_SIDE * err);
  } else if (rightPresent){
    float err = (6.3f - dR);
    steer = (int)(KP_SIDE * err);
  }
  steer = constrain(steer, -MAX_STEER, MAX_STEER);
  int leftPWM  = BASE_PWM - steer;
  int rightPWM = BASE_PWM + steer;
  MotorDrive(leftPWM, rightPWM);

  // distance check
  long L,R; getEncoders(L,R);
  long dLtk = labs(L - startL);
  long dRtk = labs(R - startR);
  long dAvg = (dLtk + dRtk)/2;

  if (dAvg >= (CELL_TICKS - STOP_MARGIN_TK)){
    MotorStop();
    moving_cell = false;

    // finalize pose to the next cell
    cx += (heading==1) - (heading==3);
    cy += (heading==2) - (heading==0);
    if (!inBounds(cx,cy)){
      cx = constrain(cx,0,3); cy = constrain(cy,0,3);
    }
    // small settle
    delay(60);
  }
}

// =============================== SOLVER LOOP ====================================
static bool goal_found = false;

static void faceDir(int newDir){
  int diff = (newDir - heading + 4) % 4;
  if (diff == 1)      { turnRight90(); }
  else if (diff == 3) { turnLeft90(); }
  else if (diff == 2) { turnAround180(); }
  heading = newDir;
}

static void solver_step(){
  if (goal_found){ MotorStop(); return; }

  // If we’re in motion, just keep ticking the one-cell controller
  if (moving_cell){
    update_one_cell_move();
    return;
  }

  // At a cell center: check goal
  if (isGoalWhite()){
    grid[cy][cx].goal = true;
    goal_found = true;
    MotorStop();
    return;
  }

  // Decide next action
  int nx, ny, dir;
  if (chooseNext(nx,ny,dir)){
    // turn to face target dir and begin one-cell move
    faceDir(dir);
    // tiny bump to seat against wall alignment (optional)
    MotorDrive(90,90); delay(120); MotorStop();
    resetEncoders();
    start_one_cell_move();
    return;
  }

  // No unvisited neighbor -> backtrack
  Node prev;
  if (pop(prev)){
    // Move to prev (adjacent) cell
    int dx = prev.x - cx, dy = prev.y - cy;
    int neededDir = heading;
    if (dx==1 && dy==0) neededDir = 1;
    else if (dx==-1 && dy==0) neededDir = 3;
    else if (dx==0 && dy==1) neededDir = 2;
    else if (dx==0 && dy==-1) neededDir = 0;

    faceDir(neededDir);
    resetEncoders();
    start_one_cell_move();
  } else {
    // Stack empty: exploration finished (goal not found) — stop
    MotorStop();
  }
}

// ================================ SETUP/LOOP ====================================
void setup(){
  // Configure all I/O (from your config.h)
  configurePins();

  // Encoders: attach to A channels
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A_PIN),  ISR_LEFT_A,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A_PIN), ISR_RIGHT_A, CHANGE);

  // Motors
  MotorInit();

  // Initialize map
  for (int y=0;y<4;y++) for (int x=0;x<4;x++) grid[y][x] = Cell();

  // DFS init at start pose
  sp = 0;
  push(cx,cy,-1);
  sampleWallsAtCell();
  setVisited(cx,cy);

  // Status LED blink
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i=0;i<2;i++){ digitalWrite(LED_BUILTIN, HIGH); delay(120);
                         digitalWrite(LED_BUILTIN, LOW);  delay(120); }

  // Optional: Serial for debug
  // Serial.begin(115200);
}

void loop(){
  // Run solver while MAP switch is pressed (active-low)
  if (SW_MAP_PRESSED()){
    solver_step();
  } else if (SW_MEDIUM_PRESSED()){
    // Could run a faster “replay” later; for now, keep solver
    solver_step();
  } else if (SW_FAST_PRESSED()){
    solver_step();
  } else {
    MotorStop();
  }
}
