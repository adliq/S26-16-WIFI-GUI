/*
 * Simple Robot Navigation — Follow the Gap
 * By Jackson Childers
 * Modified by Adli Qanadilo to add WiFi connectivity and wirless comms
 * - Reference gps_imu_kalman_integrated.ino, imu_accel_compass_calibrated.ino,
 *    and Lidar_zone_detection.ino by Jackson Childers
*     and all References in those files
 * ==========================================
 * Mission: Face target bearing, scan LIDAR for obstacles,
 *          follow the widest gap if blocked, move forward.
 *          send telemetry (robot x,y , lidar distance and angle data, IMU heading)
 *
 * Hardware:
 * - IMU (ICM-20948): Wire1
 * - GPS (NEO-F9P): Serial4
 * - Motors (L298N): Pins 2-5, 7-8
 * - RPLIDAR A1M8: Serial3, motor on pin 6
 * - Battery: voltage divider on A0, shutdown relay on pin 12
 *
 * Coordinate system:
 *   X = East (+) / West (-)
 *   Y = North (+) / South (-)
 *
 * Cycle: HEADING -> TURN -> HEADING -> SCAN -> MOVE -> HEADING -> ...
 *
 * LIDAR runs in complete isolation — when scanning, nothing else runs.
 *
 * Error handling (inline):
 *   E01–E08 → triggerShutdown()  → ERROR_SHUTDOWN state
 *   E09–E10 → triggerPause()     → JOURNEY_PAUSED state
 *   E11–E13 → beginReturnHome()  → overrides TARGET to (0,0), resumes nav
 *   E14     → Serial ping only, navigation continues
 */

#include <SimpleKalmanFilter.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include "ICM_20948.h"
#include <RPLidar.h>

#include "robot_wifi_comm.h"

LidarBuffer lidarBuffer;

unsigned long lastCommandPoll = 0;
unsigned long lastTelemetrySend = 0;
bool missionEnabled = true;

// ============ TARGET ============
float TARGET_X =  0.0;   // East (+) / West (-)  in meters — mission target
float TARGET_Y =  2.0;   // North (+) / South (-) in meters — mission target

// ============ WAYPOINT (what we're currently navigating to) ============
float waypointX = 0, waypointY = 0;
bool  avoidanceActive = false;
#define AVOIDANCE_DIST  0.5   // meters to offset avoidance waypoint

// ============ START / TARGET GPS (filled at startup) ============
double startLat = 0, startLon = 0;
double targetLat = 0, targetLon = 0;

// ============ TUNING ============
#define MOVE_DURATION_MS  2000
#define TURN_K            0.9
#define TURN_MIN_MS       100
#define TURN_MAX_MS       1000
#define HEADING_TOLERANCE 20.0
#define ARRIVED_RADIUS    0.2

// ============ LIDAR TUNING ============
#define LIDAR_PWM           6
#define NUM_ZONES           7
#define ZONE_WIDTH_DEG      25
#define ZONE_MIN_READINGS   3
#define SCAN_DURATION_MS    2000
#define OBSTACLE_DIST_MM    2000.0

const int   ZONE_OFFSETS[NUM_ZONES] = { -75, -50, -25, 0, 25, 50, 75 };
const char* ZONE_NAMES[NUM_ZONES]   = { "FarL", "Left", "CtrL", "Ctr", "CtrR", "Right", "FarR" };

float zoneTotalDist[NUM_ZONES];
int   zoneReadings[NUM_ZONES];

// ============ PINS ============
#define RIGHT_IN1  2
#define RIGHT_IN2  3
#define LEFT_IN1   4
#define LEFT_IN2   5
#define LEFT_EN    7
#define RIGHT_EN   8

// ============ BATTERY PINS & CONFIG ============
const int   BATT_PIN        = A0;
const int   SHUTDOWN_PIN    = 12;

const float BATT_R1         = 180000.0;
const float BATT_R2         =  27000.0;
const float BATT_DIVIDER    = (BATT_R1 + BATT_R2) / BATT_R2;
const float BATT_ADC_MAX    = 4095.0;
const float BATT_V_REF      = 3.3;

const float BATT_V_MAX      = 24.0;
const float BATT_V_LOW      = 19.0;
const float BATT_V_CRITICAL = 18.0;

#define BATT_HIGH_PCT  67.0
#define BATT_MED_PCT   33.0
#define BATT_READ_INTERVAL_MS 1000

bool  batteryShutdown = false;
float batteryVoltage  = 0.0;
float batteryPct      = 100.0;
unsigned long lastBatt = 0;

// ============ MOTOR SPEEDS ============
int motorSpeed = 30; //start with 30 change based on ui input, speed adjusted in moveForward()
#define TURN_SPEED   30
#define MOTOR_LOW    1
#define MOTOR_HALT   0

// ============ IMU AXIS REMAP ============
#define ACC_SIGN_FORWARD  -1.0
#define ACC_SIGN_RIGHT    -1.0
#define ACC_SIGN_UP        1.0
#define ACC_MAP_FORWARD    0
#define ACC_MAP_RIGHT      1
#define ACC_MAP_UP         2

#define MAG_SIGN_X   1.0
#define MAG_SIGN_Y   1.0
#define MAG_SIGN_Z   1.0
#define MAG_MAP_X    0
#define MAG_MAP_Y    1
#define MAG_MAP_Z    2

// ============ ACCELEROMETER BIAS ============
#define ACC_BIAS_FORWARD  -37.0
#define ACC_BIAS_RIGHT     83.0

// ============ MAGNETOMETER CALIBRATION ============
const float MAG_OFFSET_X      = -69.0;
const float MAG_OFFSET_Y      =  51.15;
const float MAG_OFFSET_Z      =  23.05;
const float HEADING_CORRECTION = 180.0;

// ============ GPS / DEAD RECKONING ============
const unsigned long GPS_TIMEOUT = 2000;
const float GPS_MAX_JUMP_M     = 1.0;

// ============ ERROR THRESHOLDS ============
#define ERR_COLLISION_G         3.0
#define ERR_FLIP_DEG           45.0
#define ERR_HEADING_DRIFT_DEG  45.0
#define ERR_STUCK_MS         5000UL
#define ERR_STUCK_SPEED_MS     0.02
#define ERR_CONN_PAUSE_MS    5000UL
#define ERR_CONN_SHUTDOWN_MS 30000UL
#define ERR_LIDAR_TIMEOUT_MS 8000UL
#define SENSOR_TIMEOUT_MS    3000UL

// ============ STATES ============
enum NavState {
  INIT,
  HEADING,
  TURN,
  SCAN,
  MOVE,
  ARRIVED,
  ERROR_SHUTDOWN,
  JOURNEY_PAUSED
};

NavState navState = INIT;

// ============ SENSORS ============
SFE_UBLOX_GNSS_SERIAL gps;
ICM_20948_I2C imu;
RPLidar lidar;

SimpleKalmanFilter kfX(1, 0.01, 25.0);
SimpleKalmanFilter kfY(1, 0.01, 25.0);
SimpleKalmanFilter kfVx(1, 0.05, 0.3);
SimpleKalmanFilter kfVy(1, 0.05, 0.3);

// ============ SENSOR FLAGS ============
bool imuOK   = false;
bool gpsOK   = false;
bool lidarOK = false;

// ============ POSITION & HEADING ============
float heading      = 0;
float headingRaw   = 0;
bool  headingValid = false;
float posX = 0, posY = 0;
float velX = 0, velY = 0;

float originLat = 0, originLon = 0;
long  originLatRaw = 0, originLonRaw = 0;
bool  originSet = false;

unsigned long lastGPSfix = 0;
bool usingDeadReckoning  = false;

// ============ NAVIGATION ============
float bearingToTarget = 0;
float headingError    = 0;
unsigned long moveStartMs = 0;

// ============ TURN STATE ============
unsigned long turnStartMs  = 0;
unsigned long turnDuration = 0;

// ============ SCAN STATE ============
unsigned long scanStartMs  = 0;
bool allArcsBlocked = false;

// ============ TIMING ============
unsigned long lastIMU   = 0;
unsigned long lastGPS   = 0;
unsigned long lastPrint = 0;

// ============ HEADING SAMPLING ============
#define HEADING_SAMPLES   12
int   headingSampleCount = 0;
float headingSampleSum   = 0;

// ============ ERROR HANDLING GLOBALS ============
float lastAccelMagnitude = 0;
float lastImuSpeed       = 0;
float lastGpsSpeed       = 0;
float lastRollDeg        = 0;
float lastPitchDeg       = 0;
unsigned long lastHubPingMs    = 0;
unsigned long stuckStartMs     = 0;
unsigned long lidarFailStartMs = 0;
unsigned long lastImuDataMs    = 0;

bool  returningHome  = false;
float savedTargetX   = 0;
float savedTargetY   = 0;
float savedWaypointX = 0;
float savedWaypointY = 0;

bool  poiInObstacle = false;
const char* activeError = nullptr;

// ============ FORWARD DECLARATIONS ============
void initMotors();
void initIMU();
void initGPS();
void initLidar();
void calculateTarget();
void readBattery();
void sampleHeading();
void updateGPS();
void updateDeadReckoning(float dt);
void runStateMachine(unsigned long now);
void calcBearingToTarget();
float calcHeadingError();
float distanceToTarget();
float distanceToMission();
void resetHeadingSampler();
void stopMotors();
void moveForward();
void turnLeft();
void turnRight();
void printStatus(unsigned long now);
void startScan();
void powerDownForScan();
void powerUpAfterScan();
void processLidarPoint(float dist, float angle);
float pickGapBearing();
void checkErrors();
void updateSensorHealth();
void triggerShutdown(const char* reason);
void triggerPause(const char* reason);
void beginReturnHome(const char* reason);

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  delay(2000);

  connectWiFi(); 

  lastHubPingMs = millis();
  savedTargetX  = TARGET_X;
  savedTargetY  = TARGET_Y;

  pinMode(SHUTDOWN_PIN, OUTPUT);
  digitalWrite(SHUTDOWN_PIN, HIGH);

  Serial.println("================================");
  Serial.println("=== Robot Navigation + LIDAR ===");
  Serial.println("================================\n");

  initGPS();
  calculateTarget();

  Serial.println();
  initMotors();
  initIMU();
  initLidar();

  Serial.println("--- Sensor Status ---");
  Serial.print("  IMU:   "); Serial.println(imuOK   ? "OK" : "FAILED");
  Serial.print("  GPS:   "); Serial.println(gpsOK   ? "OK" : "FAILED");
  Serial.print("  LIDAR: "); Serial.println(lidarOK ? "OK" : "FAILED");
  Serial.println("---------------------\n");
  Serial.println("Warming up heading...\n");
}

// ============================================================
// INIT FUNCTIONS
// ============================================================
void initMotors() {
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  pinMode(LEFT_IN1,  OUTPUT);
  pinMode(LEFT_IN2,  OUTPUT);
  pinMode(LEFT_EN,   OUTPUT);
  pinMode(RIGHT_EN,  OUTPUT);

  digitalWrite(LEFT_EN,  HIGH);
  digitalWrite(RIGHT_EN, HIGH);

  analogWrite(10, 1);
  analogWrite(9, motorSpeed);

  stopMotors();
  Serial.println("[MOTORS] OK");
}

void initIMU() {
  Serial.println("[IMU] Initializing...");
  Wire1.begin();
  Wire1.setClock(400000);
  for (int i = 0; i < 10; i++) {
    if (imu.begin(Wire1, 0) == ICM_20948_Stat_Ok) {
      imuOK = true;
      Serial.println("[IMU] OK");
      return;
    }
    Serial.print("[IMU] Retry "); Serial.println(i + 1);
    delay(500);
  }
  Serial.println("[IMU] FAILED");
}

void initGPS() {
  Serial.println("[GPS] Initializing...");
  Serial4.begin(38400);
  if (gps.begin(Serial4)) {
    gps.setUART1Output(COM_TYPE_UBX);
    gpsOK = true;
    Serial.println("[GPS] OK");
  } else {
    Serial.println("[GPS] FAILED");
  }
}

void initLidar() {
  Serial.println("[LIDAR] Initializing...");
  Serial3.begin(115200);
  lidar.begin(Serial3);
  pinMode(LIDAR_PWM, OUTPUT);
  analogWrite(LIDAR_PWM, 0);
  delay(100);
  analogWrite(LIDAR_PWM, 255);
  delay(2000);
  rplidar_response_device_info_t info;
  if (IS_OK(lidar.getDeviceInfo(info, 2000))) {
    lidar.startScan();
    delay(500);
    lidarOK = true;
    Serial.println("[LIDAR] OK");
  } else {
    Serial.println("[LIDAR] FAILED");
    analogWrite(LIDAR_PWM, 0);
  }
}

void calculateTarget() {
  waypointX = TARGET_X;
  waypointY = TARGET_Y;
  if (!gpsOK) {
    Serial.println("[NAV] No GPS — cannot set origin");
    return;
  }
  Serial.println("[NAV] Waiting for GPS fix...");
  unsigned long waitStart = millis();
  while (millis() - waitStart < 30000) {
    long lat = gps.getLatitude();
    long lon = gps.getLongitude();
    byte siv = gps.getSIV();
    if (siv > 0 && lat != 0) {
      startLat = lat / 10000000.0;
      startLon = lon / 10000000.0;
      originLat    = startLat;
      originLon    = startLon;
      originLatRaw = lat;
      originLonRaw = lon;
      originSet    = true;
      lastGPSfix   = millis();
      targetLat = startLat + TARGET_Y / 111000.0;
      targetLon = startLon + TARGET_X / (111000.0 * cos(startLat * PI / 180.0));
      Serial.println("[NAV] GPS fix acquired!");
      Serial.print("  Start GPS:  "); Serial.print(startLat, 7);  Serial.print(", "); Serial.println(startLon, 7);
      Serial.print("  Target GPS: "); Serial.print(targetLat, 7); Serial.print(", "); Serial.println(targetLon, 7);
      Serial.print("  Offset: X="); Serial.print(TARGET_X, 2); Serial.print("m  Y="); Serial.print(TARGET_Y, 2); Serial.println("m");
      Serial.print("  SIV: "); Serial.println(siv);
      return;
    }
    Serial.print(".");
    delay(1000);
  }
  Serial.println("\n[NAV] GPS fix timeout — starting without origin");
}

// ============================================================
// BATTERY MONITOR
// ============================================================
void readBattery() {
  if (batteryShutdown) return;
  float raw      = (float)analogRead(BATT_PIN);
  batteryVoltage = (raw / BATT_ADC_MAX) * BATT_V_REF * BATT_DIVIDER;
  batteryPct = ((batteryVoltage - BATT_V_CRITICAL) / (BATT_V_MAX - BATT_V_CRITICAL)) * 100.0;
  batteryPct = constrain(batteryPct, 0.0, 100.0);

  const char* level;
  if      (batteryPct >= BATT_HIGH_PCT) level = "HIGH";
  else if (batteryPct >= BATT_MED_PCT)  level = "MEDIUM";
  else                                  level = "LOW";

  if (batteryVoltage < BATT_V_CRITICAL) {
    digitalWrite(SHUTDOWN_PIN, LOW);
    batteryShutdown = true;
    Serial.print("[BATT] !! CRITICAL !! ");
    Serial.print(batteryVoltage, 2);
    Serial.println("V — SHUTDOWN LATCHED");
    triggerShutdown("E01 Battery Critical");
    return;
  }

  if (batteryVoltage < BATT_V_LOW) {
    Serial.print("[BATT] WARNING  ");
  } else {
    Serial.print("[BATT] OK       ");
  }
  Serial.print(batteryVoltage, 2); Serial.print("V  ");
  Serial.print(batteryPct, 0); Serial.print("%  [");
  Serial.print(level); Serial.println("]");
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  unsigned long now = millis();

  if (now - lastCommandPoll >= 300) {
  lastCommandPoll = now;

  if (getCommandsJSON() && latestCmd.valid) {
    missionEnabled = latestCmd.start;

    TARGET_X = latestCmd.target_x;
    TARGET_Y = latestCmd.target_y;
    motorSpeed = constrain(latestCmd.speed, 0, 255);

    if (!avoidanceActive) {
      waypointX = TARGET_X;
      waypointY = TARGET_Y;
    }

    lastHubPingMs = millis();
  }
}

if (!missionEnabled) {
  stopMotors();
  return;
}

  if (navState == SCAN) {
    runScanLoop(now);
    return;
  }

  if (navState == ERROR_SHUTDOWN) {
    stopMotors();
    return;
  }

  if (now - lastIMU >= 10) {
    float dt = (now - lastIMU) / 1000.0;
    lastIMU = now;
    updateDeadReckoning(dt);
  }
  if (now - lastGPS >= 1000) {
    lastGPS = now;
    updateGPS();
  }
  if (now - lastBatt >= BATT_READ_INTERVAL_MS) {
    lastBatt = now;
    readBattery();
  }

  updateSensorHealth();
  checkErrors();

  if (navState == JOURNEY_PAUSED) {
    stopMotors();
    if (!poiInObstacle && (millis() - lastHubPingMs) < ERR_CONN_PAUSE_MS) {
      Serial.println("[PAUSED] Condition cleared — resuming Journey");
      activeError = nullptr;
      resetHeadingSampler();
      navState = HEADING;
    }
  } else {
    runStateMachine(now);
  }

  if (now - lastPrint >= 500) {
    lastPrint = now;
    printStatus(now);
  }

  if (now - lastTelemetrySend >= 500) {
  lastTelemetrySend = now;

  const char* stateNames[] = {
    "INIT", "HEADING", "TURN", "SCAN", "MOVE", "ARRIVED",
    "ERROR_SHUTDOWN", "JOURNEY_PAUSED"
  };

  String stateName = stateNames[navState];
  String err = activeError ? String(activeError) : "";
  activeError = nullptr;   // CLEAR after sending

  sendTelemetryJSON(posX, posY, heading, lidarBuffer, err, stateName);
}
}

// ============================================================
// SENSOR HEALTH
// ============================================================
void updateSensorHealth() {
  if (imu.dataReady()) {
    lastImuDataMs = millis();
    imuOK = true;
  } else if (lastImuDataMs != 0 && (millis() - lastImuDataMs) > SENSOR_TIMEOUT_MS) {
    if (imuOK) Serial.println("[IMU] Signal lost");
    imuOK = false;
  }

  if (lastGPSfix != 0 && (millis() - lastGPSfix) > SENSOR_TIMEOUT_MS) {
    if (gpsOK) Serial.println("[GPS] Signal lost");
    gpsOK = false;
  }
}

// ============================================================
// ERROR HANDLING — 14 conditions, priority order
// ============================================================
void checkErrors() {
  // E01 — Battery critical (handled in readBattery)

  // E02 — Collision
  if ((lastAccelMagnitude / 9.81f) >= ERR_COLLISION_G)
    return triggerShutdown("E02 Collision Detected");

  // E03 — Multiple sensor failures
  if ((!imuOK + !gpsOK + !lidarOK) >= 2)
    return triggerShutdown("E03 Multiple Sensor Failures");

  // E04 — Unexpected movement while driving
  if (navState == MOVE && fabsf(headingError) > ERR_HEADING_DRIFT_DEG)
    return triggerShutdown("E04 Unexpected Movement");

  // E05 — Connection lost 30s (commented — no Hub yet)
  // unsigned long silentMs = millis() - lastHubPingMs;
  // if (silentMs > ERR_CONN_SHUTDOWN_MS)
  //   return triggerShutdown("E05 Connection Lost");

  // E06 — Robot stuck
  bool motorsOn  = (navState == MOVE || navState == TURN);
  bool notMoving = (lastImuSpeed < ERR_STUCK_SPEED_MS && lastGpsSpeed < ERR_STUCK_SPEED_MS);
  if (motorsOn && notMoving) {
    if (stuckStartMs == 0) stuckStartMs = millis();
    else if ((millis() - stuckStartMs) > ERR_STUCK_MS)
      return triggerShutdown("E06 Robot Stuck");
  } else {
    stuckStartMs = 0;
  }

  // E07 — Robot flipped
  if (fabsf(lastRollDeg) > ERR_FLIP_DEG || fabsf(lastPitchDeg) > ERR_FLIP_DEG)
    return triggerShutdown("E07 Robot Flipped");

  // E08 — All arcs blocked
  if (allArcsBlocked)
    return triggerShutdown("E08 Invalid Pathing");

  // E09 — POI inside obstacle
  if (poiInObstacle)
    return triggerPause("E09 POI in Obstacle");

  // E10 — Connection brief 5s (commented — no Hub yet)
  // if (silentMs > ERR_CONN_PAUSE_MS)
  //   return triggerPause("E10 Connection Brief");

  // E11 — LIDAR failure (debounced)
  if (!lidarOK) {
    if (lidarFailStartMs == 0) {
      lidarFailStartMs = millis();
      Serial.println("[LIDAR] Signal lost — waiting before raising error...");
    } else if ((millis() - lidarFailStartMs) > ERR_LIDAR_TIMEOUT_MS) {
      return triggerPause("E11 LIDAR Failure");
    }
  } else {
    if (lidarFailStartMs != 0) {
      Serial.println("[LIDAR] Signal restored");
      lidarFailStartMs = 0;
    }
  }

  // E12 — GPS failure
  if (!gpsOK) return triggerPause("E12 GPS Failure");

  // E13 — IMU failure
  if (!imuOK) return triggerPause("E13 IMU Failure");

  // E14 — Uncontrolled movement
 // bool motorsCommanded = (navState == MOVE || navState == TURN);
  //if (!motorsCommanded && (lastImuSpeed > ERR_STUCK_SPEED_MS || lastGpsSpeed > ERR_STUCK_SPEED_MS))
   // Serial.println("[ERROR] E14 Uncontrolled Movement — pinging Hub");
}

void triggerShutdown(const char* reason) {
  if (navState == ERROR_SHUTDOWN) return;
  stopMotors();
  activeError = reason;
  Serial.print("[ERROR] SHUTDOWN — "); Serial.println(reason);
  navState = ERROR_SHUTDOWN;
}

void triggerPause(const char* reason) {
  if (navState == ERROR_SHUTDOWN || navState == JOURNEY_PAUSED) return;
  stopMotors();
  activeError = reason;
  Serial.print("[ERROR] PAUSED — "); Serial.println(reason);
  navState = JOURNEY_PAUSED;
}

void beginReturnHome(const char* reason) {
  if (navState == ERROR_SHUTDOWN || navState == JOURNEY_PAUSED || returningHome) return;
  activeError    = reason;
  savedTargetX   = TARGET_X;
  savedTargetY   = TARGET_Y;
  savedWaypointX = waypointX;
  savedWaypointY = waypointY;
  TARGET_X       = 0.0;
  TARGET_Y       = 0.0;
  waypointX      = 0.0;
  waypointY      = 0.0;
  avoidanceActive = false;
  returningHome  = true;
  Serial.print("[ERROR] RETURN HOME — "); Serial.println(reason);
  resetHeadingSampler();
  navState = HEADING;
}

// ============================================================
// LIDAR SCAN — runs in complete isolation
// ============================================================
void powerDownForScan() {
  stopMotors();
  Serial.println("[POWER] Motors halted for scan");
}

void powerUpAfterScan() {
  delay(100);
  stopMotors();
  lastIMU = millis();
  Serial.println("[POWER] Outputs restored");
}

void startScan() {
  powerDownForScan();
  for (int i = 0; i < NUM_ZONES; i++) {
    zoneTotalDist[i] = 0;
    zoneReadings[i]  = 0;
  }
  allArcsBlocked = false;
  lidarBuffer.count = 0;
  scanStartMs = millis();
  Serial.println("[SCAN] Starting LIDAR scan...");
}

void runScanLoop(unsigned long now) {
  if (IS_OK(lidar.waitPoint(0))) {
    float dist  = lidar.getCurrentPoint().distance;
    float angle = lidar.getCurrentPoint().angle;
    if (dist > 0) {
      processLidarPoint(dist, angle);

      if (lidarBuffer.count < MAX_LIDAR_POINTS) {
        lidarBuffer.angles[lidarBuffer.count] = angle;
        lidarBuffer.distances[lidarBuffer.count] = dist;
        lidarBuffer.count++;
      }
    }
  }
  if (now - scanStartMs >= SCAN_DURATION_MS) {
    printScanResults();
    decideScanAction();
  }
}

void processLidarPoint(float dist, float angle) {
  float relAngle = angle;
  if (relAngle > 180.0f) relAngle -= 360.0f;
  if (relAngle < -90.0f || relAngle > 90.0f) return;
  for (int i = 0; i < NUM_ZONES; i++) {
    float half = ZONE_WIDTH_DEG / 2.0f;
    if (relAngle >= ZONE_OFFSETS[i] - half && relAngle <= ZONE_OFFSETS[i] + half) {
      zoneTotalDist[i] += dist;
      zoneReadings[i]++;
      break;
    }
  }
}

void printScanResults() {
  Serial.println("[SCAN] Results:");
  for (int i = 0; i < NUM_ZONES; i++) {
    Serial.print("  "); Serial.print(ZONE_NAMES[i]); Serial.print(": ");
    if (zoneReadings[i] >= ZONE_MIN_READINGS) {
      float avg = zoneTotalDist[i] / zoneReadings[i];
      Serial.print(avg, 0); Serial.print("mm");
      if (avg < OBSTACLE_DIST_MM) Serial.print(" BLOCKED");
    } else {
      Serial.print("sparse");
    }
    Serial.println();
  }
}

void decideScanAction() {
  powerUpAfterScan();

  int totalReadings = 0;
  for (int i = 0; i < NUM_ZONES; i++) totalReadings += zoneReadings[i];
  if (totalReadings == 0) {
    Serial.println("[LIDAR] Zero readings in scan — marking failed");
    lidarOK = false;
    navState = HEADING;
    return;
  }

  int blockedCount = 0, validCount = 0;
  for (int i = 0; i < NUM_ZONES; i++) {
    if (zoneReadings[i] >= ZONE_MIN_READINGS) {
      validCount++;
      if (zoneTotalDist[i] / zoneReadings[i] < OBSTACLE_DIST_MM) blockedCount++;
    }
  }
  allArcsBlocked = (validCount > 0 && blockedCount == validCount);

  bool blocked = false;
  for (int i = 0; i < NUM_ZONES; i++) {
    if (zoneReadings[i] >= ZONE_MIN_READINGS) {
      float avg = zoneTotalDist[i] / zoneReadings[i];
      if (avg < OBSTACLE_DIST_MM) {
        Serial.print("[SCAN] "); Serial.print(ZONE_NAMES[i]);
        Serial.print(" blocked at "); Serial.print(avg, 0); Serial.println("mm");
        blocked = true;
      }
    }
  }

  if (!blocked) {
    Serial.println("[SCAN] All clear — moving forward");
    moveStartMs = millis();
    velX = 0; velY = 0;
    navState = MOVE;
    return;
  }

  float gapBearing = pickGapBearing();
  float absBearing = heading + gapBearing;
  if (absBearing >= 360.0) absBearing -= 360.0;
  if (absBearing <    0.0) absBearing += 360.0;

  float bearingRad = absBearing * PI / 180.0;
  waypointX = posX + AVOIDANCE_DIST * sin(bearingRad);
  waypointY = posY + AVOIDANCE_DIST * cos(bearingRad);
  avoidanceActive = true;

  Serial.print("[SCAN] Blocked — avoidance waypoint set at (");
  Serial.print(waypointX, 2); Serial.print(", "); Serial.print(waypointY, 2);
  Serial.print(") gap offset: "); Serial.print(gapBearing, 1); Serial.println("°");

  resetHeadingSampler();
  navState = HEADING;
}

float pickGapBearing() {
  float bestDist = 0;
  int   bestZone = 3;
  for (int i = 0; i < NUM_ZONES; i++) {
    if (zoneReadings[i] < ZONE_MIN_READINGS) continue;
    float avg = zoneTotalDist[i] / zoneReadings[i];
    if (avg > bestDist) { bestDist = avg; bestZone = i; }
  }
  return (float)ZONE_OFFSETS[bestZone];
}

// ============================================================
// HEADING SAMPLE — motors stopped only
// ============================================================
void sampleHeading() {
  if (!imuOK || !imu.dataReady()) return;
  imu.getAGMT();
  lastImuDataMs = millis();

  float rawAcc[3] = { imu.accX(), imu.accY(), imu.accZ() };
  float ax = ACC_SIGN_FORWARD * (rawAcc[ACC_MAP_FORWARD] - ACC_BIAS_FORWARD) * 9.81 / 1000.0;
  float ay = ACC_SIGN_RIGHT   * (rawAcc[ACC_MAP_RIGHT]   - ACC_BIAS_RIGHT)   * 9.81 / 1000.0;
  float az = ACC_SIGN_UP      *  rawAcc[ACC_MAP_UP]                          * 9.81 / 1000.0;

  float rawMag[3] = { imu.magX(), imu.magY(), imu.magZ() };
  float mx = MAG_SIGN_X * rawMag[MAG_MAP_X] - MAG_OFFSET_X;
  float my = MAG_SIGN_Y * rawMag[MAG_MAP_Y] - MAG_OFFSET_Y;
  float mz = MAG_SIGN_Z * rawMag[MAG_MAP_Z] - MAG_OFFSET_Z;

  float pitch = atan2(-ax, sqrt(ay*ay + az*az));
  float roll  = atan2(ay, az);
  lastPitchDeg = pitch * 180.0 / PI;
  lastRollDeg  = roll  * 180.0 / PI;

  float mxComp = mx * cos(pitch) + mz * sin(pitch);
  float myComp = mx * sin(roll) * sin(pitch) + my * cos(roll) - mz * sin(roll) * cos(pitch);

  headingRaw = atan2(-myComp, mxComp) * 180.0 / PI;
  if (headingRaw < 0)      headingRaw += 360.0;
  headingRaw += HEADING_CORRECTION;
  if (headingRaw >= 360.0) headingRaw -= 360.0;

  headingSampleSum += headingRaw;
  headingSampleCount++;

  if (headingSampleCount >= HEADING_SAMPLES) {
    heading = headingSampleSum / headingSampleCount;
    if (heading >= 360.0) heading -= 360.0;
    if (heading <    0.0) heading += 360.0;
    headingSampleCount = 0;
    headingSampleSum   = 0;
    headingValid = true;
  }
}

void resetHeadingSampler() {
  headingSampleCount = 0;
  headingSampleSum   = 0;
  headingValid       = false;
}

// ============================================================
// DEAD RECKONING — MOVE state only
// ============================================================
void updateDeadReckoning(float dt) {
  if (!imuOK || !imu.dataReady()) return;
  if (navState != MOVE) return;
  lastImuDataMs = millis();
  imu.getAGMT();

  float rawAcc[3] = { imu.accX(), imu.accY(), imu.accZ() };
  float ax = ACC_SIGN_FORWARD * (rawAcc[ACC_MAP_FORWARD] - ACC_BIAS_FORWARD) * 9.81 / 1000.0;
  float ay = ACC_SIGN_RIGHT   * (rawAcc[ACC_MAP_RIGHT]   - ACC_BIAS_RIGHT)   * 9.81 / 1000.0;
  float az = ACC_SIGN_UP      *  rawAcc[ACC_MAP_UP]                          * 9.81 / 1000.0;

  lastAccelMagnitude = sqrt(ax*ax + ay*ay + az*az);
  velX = kfVx.updateEstimate(velX + ax * dt);
  velY = kfVy.updateEstimate(velY + ay * dt);
  lastImuSpeed = sqrt(velX*velX + velY*velY);

  usingDeadReckoning = (millis() - lastGPSfix > GPS_TIMEOUT);
  if (usingDeadReckoning) {
    float headingRad = heading * PI / 180.0;
    posX += (velX * cos(headingRad) - velY * sin(headingRad)) * dt;
    posY += (velX * sin(headingRad) + velY * cos(headingRad)) * dt;
  }
}

// ============================================================
// GPS UPDATE
// ============================================================
void updateGPS() {
  if (!gpsOK) return;
  long lat = gps.getLatitude();
  long lon = gps.getLongitude();
  byte siv = gps.getSIV();
  if (siv == 0 || lat == 0) return;

  lastGPSfix   = millis();
  lastGpsSpeed = gps.getGroundSpeed() / 1000.0;
  float latDeg = lat / 10000000.0;

  if (!originSet) {
    originLat    = latDeg;
    originLatRaw = lat;
    originLonRaw = lon;
    originSet    = true;
    Serial.println("[GPS] Origin set");
  }

  float gpsY = (lat - originLatRaw) * (111000.0 / 10000000.0);
  float gpsX = (lon - originLonRaw) * (111000.0 / 10000000.0) * cos(originLat * PI / 180.0);

  float dx = gpsX - posX, dy = gpsY - posY;
  if (sqrt(dx*dx + dy*dy) > GPS_MAX_JUMP_M) {
    Serial.print("[GPS] Jump rejected: "); Serial.print(sqrt(dx*dx + dy*dy), 2); Serial.println("m");
    return;
  }

  posX = kfX.updateEstimate(gpsX);
  posY = kfY.updateEstimate(gpsY);
  velX *= 0.9;
  velY *= 0.9;
}

// ============================================================
// NAVIGATION HELPERS
// ============================================================
void calcBearingToTarget() {
  float dx = waypointX - posX, dy = waypointY - posY;
  bearingToTarget = atan2(dx, dy) * 180.0 / PI;
  if (bearingToTarget < 0) bearingToTarget += 360.0;
}

float calcHeadingError() {
  float err = bearingToTarget - heading;
  while (err >  180) err -= 360;
  while (err < -180) err += 360;
  return err;
}

float distanceToTarget() {
  float dx = waypointX - posX, dy = waypointY - posY;
  return sqrt(dx*dx + dy*dy);
}

float distanceToMission() {
  float dx = TARGET_X - posX, dy = TARGET_Y - posY;
  return sqrt(dx*dx + dy*dy);
}

// ============================================================
// STATE MACHINE
// ============================================================
void runStateMachine(unsigned long now) {
  switch (navState) {

    case INIT:
      if (imuOK) {
        sampleHeading();
        if (!headingValid) break;
        Serial.println("\n>>> STARTING MISSION <<<\n");
        Serial.print("Initial heading: "); Serial.print(heading, 1); Serial.println("°");
        resetHeadingSampler();
        navState = HEADING;
      }
      break;

    case HEADING:
      stopMotors();
      sampleHeading();
      if (!headingValid) break;
      headingValid = false;

      calcBearingToTarget();
      headingError = calcHeadingError();

      if (distanceToTarget() <= ARRIVED_RADIUS) {
        if (avoidanceActive) {
          Serial.println("[NAV] Avoidance waypoint reached — re-aiming at mission target");
          waypointX = TARGET_X;
          waypointY = TARGET_Y;
          avoidanceActive = false;
          resetHeadingSampler();
          break;
        }
        stopMotors();
        if (returningHome) {
          Serial.println("\n>>> ARRIVED AT HOMEBASE — shutting down <<<\n");
          navState = ERROR_SHUTDOWN;
        } else {
          Serial.print("\n>>> ARRIVED <<< Pos: ");
          Serial.print(posX, 2); Serial.print(","); Serial.print(posY, 2);
          Serial.print(" | Dist: "); Serial.print(distanceToMission(), 2); Serial.println("m\n");
          navState = ARRIVED;
        }
        break;
      }

      if (abs(headingError) <= HEADING_TOLERANCE) {
        if (lidarOK) {
          Serial.println("[HEADING] Aligned — scanning for obstacles...");
          startScan();
          navState = SCAN;
        } else {
          Serial.println("[HEADING] Aligned — moving (no LIDAR)...");
          moveStartMs = millis();
          velX = 0; velY = 0;
          navState = MOVE;
        }
        break;
      }

      turnDuration = (unsigned long)(TURN_K * headingError * headingError);
      turnDuration = constrain(turnDuration, TURN_MIN_MS, TURN_MAX_MS);
      Serial.print("[HEADING] Error: "); Serial.print(headingError, 1);
      Serial.print("° — turning "); Serial.print(headingError > 0 ? "RIGHT" : "LEFT");
      Serial.print(" for "); Serial.print(turnDuration); Serial.println("ms");
      turnStartMs = now;
      navState    = TURN;
      break;

    case TURN:
      headingError > 0 ? turnRight() : turnLeft();
      if (now - turnStartMs >= turnDuration) {
        stopMotors();
        Serial.println("[TURN] Done — re-checking heading...");
        resetHeadingSampler();
        navState = HEADING;
      }
      break;

    case SCAN:
      break;

    case MOVE:
      if (distanceToTarget() <= ARRIVED_RADIUS) {
        stopMotors();
        if (avoidanceActive) {
          Serial.println("[NAV] Avoidance waypoint reached mid-move — re-aiming at mission target");
          waypointX = TARGET_X;
          waypointY = TARGET_Y;
          avoidanceActive = false;
          resetHeadingSampler();
          navState = HEADING;
          break;
        }
        if (returningHome) {
          Serial.println("\n>>> ARRIVED AT HOMEBASE — shutting down <<<\n");
          navState = ERROR_SHUTDOWN;
        } else {
          Serial.print("\n>>> ARRIVED <<< Pos: ");
          Serial.print(posX, 2); Serial.print(","); Serial.print(posY, 2);
          Serial.print(" | Dist: "); Serial.print(distanceToMission(), 2); Serial.println("m\n");
          navState = ARRIVED;
        }
        break;
      }
      if (now - moveStartMs >= MOVE_DURATION_MS) {
        stopMotors();
        Serial.print("[MOVE] Burst done. Dist to target: ");
        Serial.print(distanceToTarget(), 2); Serial.println("m");
        resetHeadingSampler();
        navState = HEADING;
        break;
      }
      moveForward();
      break;

    case ARRIVED:
      stopMotors();
      delay(1000);
      TARGET_X       = 1.0;
      TARGET_Y       = 2.0;
      navState = HEADING;

      break;

    case ERROR_SHUTDOWN:
    case JOURNEY_PAUSED:
      break;
  }
}

// ============================================================
// MOTOR CONTROL
// ============================================================
void stopMotors() {
  analogWrite(RIGHT_IN1, MOTOR_HALT);
  analogWrite(RIGHT_IN2, MOTOR_HALT);
  analogWrite(LEFT_IN1,  MOTOR_HALT);
  analogWrite(LEFT_IN2,  MOTOR_HALT);
}

void moveForward() {
  analogWrite(RIGHT_IN1, MOTOR_LOW);
  analogWrite(RIGHT_IN2, motorSpeed );
  analogWrite(LEFT_IN1,  MOTOR_LOW);
  analogWrite(LEFT_IN2,  motorSpeed);
}

void turnLeft() {
  analogWrite(RIGHT_IN1, MOTOR_LOW);
  analogWrite(RIGHT_IN2, TURN_SPEED);
  analogWrite(LEFT_IN1,  TURN_SPEED);
  analogWrite(LEFT_IN2,  MOTOR_LOW);
}

void turnRight() {
  analogWrite(RIGHT_IN1, TURN_SPEED);
  analogWrite(RIGHT_IN2, MOTOR_LOW);
  analogWrite(LEFT_IN1,  MOTOR_LOW);
  analogWrite(LEFT_IN2,  TURN_SPEED);
}

// ============================================================
// STATUS
// ============================================================
void printStatus(unsigned long now) {
  const char* stateNames[] = {
    "INIT", "HEADING", "TURN", "SCAN", "MOVE", "ARRIVED",
    "ERROR_SHUTDOWN", "JOURNEY_PAUSED"
  };
  Serial.print("State: "); Serial.print(stateNames[navState]);
  if (avoidanceActive) Serial.print(" [AVOID]");
  if (returningHome) Serial.print(" [RTH]");
  if (activeError) { Serial.print(" ["); Serial.print(activeError); Serial.print("]"); }
  Serial.print(" | Hdg: ");   Serial.print(heading, 1);
  Serial.print("(");          Serial.print(headingRaw, 1);
  Serial.print(") | Bear: "); Serial.print(bearingToTarget, 1);
  Serial.print("° | Err: ");  Serial.print(headingError, 1);
  Serial.print("° | Pos: ");  Serial.print(posX, 2);
  Serial.print(",");          Serial.print(posY, 2);
  Serial.print(" | WP: ");    Serial.print(distanceToTarget(), 2);
  Serial.print("m | Mission: "); Serial.print(distanceToMission(), 2);
  Serial.print("m | Batt: "); Serial.print(batteryPct, 0); Serial.print("%");
  Serial.print(" | Fix: ");   Serial.println(usingDeadReckoning ? "DR" : "GPS");
}