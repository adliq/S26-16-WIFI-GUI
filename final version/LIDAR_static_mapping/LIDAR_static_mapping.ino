#include <RPLidar.h>

// =============================
//by Adli Qanadilo
//this code was used to test static mapping of lidar sensor locally
//logic from this code was used in final version inside GUI backend and nav files
// code taken from lidar_data.ino and motor commands code
// Combined: Motors + LiDAR + Static Mapping (Level 0-ready)
// - Single setup() / loop()
// - Adds robot pose globals: robot_x, robot_y, robot_theta
// - Inserts LiDAR points using robot pose (so you can move later)
// - Does NOT clear the map every LiDAR revolution (map can accumulate)
// - Fixes "very close obstacle" display at center cell (shows 'X' if occupied)
// - Keeps your motor switch-case logic exactly the same (just wrapped in a function)
// =============================

#include <Arduino.h>
#include <RPLidar.h>
#include <math.h>
#include <string.h>

RPLidar lidar;

#define RPLIDAR_MOTOR 6 // PWM pin controlling RPLIDAR motor speed (MOTOCTRL)

#define DEG_TO_RAD(deg) ((deg) * PI / 180.0f)

#define MIN_QUALITY     10
#define LIDAR_MIN_RANGE 0.00f
#define LIDAR_MAX_RANGE 100.0f   // 0.5 m

#define CELL_SIZE  0.15f        // meters per cell (coarse). For close obstacles, 0.05 is better.
#define MAP_WIDTH  40
#define MAP_HEIGHT 40

static uint32_t lastPrintMs = 0;


bool fwd_bool = false;
uint32_t fwd_start_ms = 0;
const uint32_t fwd_duration_ms = 20000;
uint32_t last_check_ms = 0;
const uint32_t check_duration_ms = 500;
bool obstacle = false;
const float stop_if_mm = 300.0f;

const float FWD_SPEED_MPS = 0.10f;   // example: 0.10 m/s, tune this
uint32_t last_pose_update_ms = 0;

// -----------------------------
// Motor code (KEEP LOGIC)
// -----------------------------
#define highspeed 55
#define stopspeed 0
#define lowspeed 1

enum movementState {
  FORWARD,
  BACKWARD,
  STOPPED,
  TURNLEFT,
  TURNRIGHT
};

movementState state = FORWARD;

void applyMotorState() {
  switch (state) {
    case BACKWARD:
      analogWrite(2, highspeed);
      analogWrite(3, lowspeed);
      analogWrite(4, highspeed);
      analogWrite(5, lowspeed);

      break;
    case FORWARD:
      analogWrite(2, lowspeed);
      analogWrite(3, highspeed);
      analogWrite(4, lowspeed);
      analogWrite(5, highspeed);
      break;
    case STOPPED:
      analogWrite(2, stopspeed);
      analogWrite(3, stopspeed);
      analogWrite(4, stopspeed);
      analogWrite(5, stopspeed);
      break;
    case TURNLEFT:
      analogWrite(2, lowspeed);
      analogWrite(3, highspeed);
      analogWrite(4, highspeed);
      analogWrite(5, lowspeed);
      break;
    case TURNRIGHT:
      analogWrite(2, highspeed);
      analogWrite(3, lowspeed);
      analogWrite(4, lowspeed);
      analogWrite(5, highspeed);
      break;
    default:
      state = STOPPED;
      break;
}
}

// -----------------------------
// LiDAR + Mapping
// -----------------------------


static uint8_t Map[MAP_HEIGHT][MAP_WIDTH];
static const int MAP_CX = MAP_WIDTH / 2;
static const int MAP_CY = MAP_HEIGHT / 2;

// Robot pose (Level 0 uses commanded motion to update these later)
float robot_x = 0.0f;       // meters
float robot_y = 0.0f;       // meters
float robot_theta = 0.0f;   // radians

static inline bool inMap(int gx, int gy) {
  return gx >= 0 && gx < MAP_WIDTH && gy >= 0 && gy < MAP_HEIGHT;
}

void clearMap() {
  memset(Map, 0, sizeof(Map));
}

// Mark one LiDAR return into the occupancy grid using robot pose
void markObstacleFromLidar(float angle_deg, float dist_mm, uint8_t quality) {
  // Quality gate (you defined MIN_QUALITY but weren’t using it)
  if (quality < MIN_QUALITY) return;

  // Convert mm -> meters
  float r = dist_mm * 0.001f;

  // Range gate
  if (r < LIDAR_MIN_RANGE || r > LIDAR_MAX_RANGE) return;

  // LiDAR bearing in radians (relative to robot)
  float th_lidar = DEG_TO_RAD(angle_deg);

  // Polar -> Cartesian in robot/LiDAR frame (x forward, y left)
  float xr = r * cosf(th_lidar);
  float yr = r * sinf(th_lidar);

  // Transform into world/map frame using robot pose (x,y,theta)
  float c = cosf(robot_theta);
  float s = sinf(robot_theta);

  float xw = robot_x + (xr * c - yr * s);
  float yw = robot_y + (xr * s + yr * c);

  // Convert world meters -> grid coords (origin at center of map)
  int gx = MAP_CX + (int)lroundf(xw / CELL_SIZE);
  int gy = MAP_CY + (int)lroundf(yw / CELL_SIZE);

  if (!inMap(gx, gy)) return;

  Map[gy][gx] = 255;
}

// Print a square window around the robot (robot is at center cell in display)
// NOTE: This is display only. Your robot pose can move, but this print is still “centered”
// unless you later shift the window based on robot_x/robot_y.
void printMapWindow(int radiusCells) {
  int robot_gx = MAP_CX + (int)lroundf(robot_x / CELL_SIZE);
  int robot_gy = MAP_CY + (int)lroundf(robot_y / CELL_SIZE);

  int minX = robot_gx - radiusCells;
  int maxX = robot_gx + radiusCells;
  int minY = robot_gy - radiusCells;
  int maxY = robot_gy + radiusCells;

  Serial.println("\n--- Map (robot-centered window) ---");
  Serial.print("Cell size (m): "); Serial.println(CELL_SIZE, 3);
  Serial.print("Robot pose: x="); Serial.print(robot_x, 2);
  Serial.print(" y="); Serial.print(robot_y, 2);
  Serial.print(" theta="); Serial.println(robot_theta, 2);

  for (int y = maxY; y >= minY; y--) {
    for (int x = minX; x <= maxX; x++) {
      if (!inMap(x, y)) {
        Serial.print(' ');
        continue;
      }

      if (x == robot_gx && y == robot_gy) { //print robot location on map 
        Serial.print('R');
      } else if (Map[y][x] > 200) {
        Serial.print('#');
      } else {
        Serial.print('.');
      }
    }
    Serial.println();
  }
  Serial.println("-----------------------------");
}

void updateRobotPose() {
  uint32_t now = millis();
  float dt = (now - last_pose_update_ms) / 1000.0f;
  last_pose_update_ms = now;

  if (state == FORWARD) {
    robot_x += FWD_SPEED_MPS * dt * cosf(robot_theta);
    robot_y += FWD_SPEED_MPS * dt * sinf(robot_theta);
  }
}
// -----------------------------
// RPLidar setup
// -----------------------------


void setup() {
  // --- Serial / debug ---
  Serial.begin(115200);
  while (!Serial) { delay(10); }

  // --- Motor setup (KEEP EXACT LOGIC YOU HAD) ---
  pinMode(2, OUTPUT); // connected to left motor IN1
  pinMode(3, OUTPUT); // connected to left motor IN2
  pinMode(4, OUTPUT); // connected to right motor IN1
  pinMode(5, OUTPUT); // connected to right motor IN2
  pinMode(7, OUTPUT); // connected to left motor enable
  pinMode(8, OUTPUT); // connected to right motor enable

  // Digital outputs
  digitalWrite(7, 255);
  digitalWrite(8, 255);

  // PWM outputs (your existing code)
  analogWrite(10, 1);
  analogWrite(9, 1);

  analogWrite(8, 255);
  analogWrite(7, 255);

  // --- LiDAR setup ---
  Serial3.begin(115200);     // LiDAR UART
  lidar.begin(Serial3);

  pinMode(RPLIDAR_MOTOR, OUTPUT);
  analogWrite(RPLIDAR_MOTOR, 0);

  clearMap();

  Serial.println("Booted. Starting Motors + RPLIDAR + mapping...");
  Serial.print("Grid: "); Serial.print(MAP_WIDTH); Serial.print("x"); Serial.println(MAP_HEIGHT);
  Serial.print("Grid cell size: "); Serial.print(CELL_SIZE, 3); Serial.println(" m");
  Serial.print("LiDAR range gate: "); Serial.print(LIDAR_MIN_RANGE, 2); Serial.print(".."); Serial.print(LIDAR_MAX_RANGE, 2); Serial.println(" m");
  Serial.println("Waiting for scan data...");

  // Start LiDAR
  rplidar_response_device_info_t info;
  if (IS_OK(lidar.getDeviceInfo(info, 1000))) {
    lidar.startScan();
    analogWrite(RPLIDAR_MOTOR, 255);
    delay(1000);
  } else {
    Serial.println("RPLIDAR not responding at boot. Will retry in loop.");
  }

  fwd_bool = true;
  fwd_start_ms = millis();
  state = FORWARD;

  last_pose_update_ms = millis();

}

void loop() {
  // 1) Apply your motor outputs continuously based on current state
  

  // 2) Read LiDAR points and update map
  if (IS_OK(lidar.waitPoint())) {
    auto p = lidar.getCurrentPoint();

    float distance = p.distance; // mm
    float angle    = p.angle;    // degrees
    uint8_t quality = p.quality;

    if (distance > 0 && quality > MIN_QUALITY) {
      markObstacleFromLidar(angle, distance, quality);
    }

  } else {
    Serial.println("waitPoint failed -> trying reconnect/startScan");
    analogWrite(RPLIDAR_MOTOR, 0);

    rplidar_response_device_info_t info;
    if (IS_OK(lidar.getDeviceInfo(info, 100))) {
      Serial.println("RPLIDAR detected. startScan + motor on");
      lidar.startScan();
      analogWrite(RPLIDAR_MOTOR, 255);
      delay(1000);
    } else {
      Serial.println("No device info yet...");
      delay(200);
    }
  }

  // NOTE: For Level 0 mapping with motion, next step is:
  // - update robot_x, robot_y, robot_theta based on your commanded motion durations
  // - do MOVE -> STOP -> SCAN cycles to avoid scan distortion

  // go forward
  //delay(100 m secs)
  //go forward
  //

updateRobotPose(); // update robot position so that it can be updated on map

if (millis() - last_check_ms >= check_duration_ms){

  last_check_ms = millis();

  
    if (millis() - fwd_start_ms < fwd_duration_ms){
      state = FORWARD;
    }else{
      state = STOPPED;
      Serial.println("10 secs forward complete");
    }
  
  applyMotorState();

  

}

if (millis() - lastPrintMs >= 1000) {
  lastPrintMs = millis();
  printMapWindow(10);
}


}