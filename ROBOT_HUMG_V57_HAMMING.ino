// ROBOT HUMG V5.7 HAMMING - Original V5.1 + LiDAR V4.4 parser.
// ROS odometry and opt-in ROS velocity bridge added.
// ESP32 Dev Module; Wi-Fi AP ROBOT_HUMG; no rosserial on ESP.
// LiDAR TX -> GPIO23 (3.3V UART), common GND. Serial Monitor 115200.
// ROS Noetic receives UDP using lidar_udp_v52.py.
// Manual drive: hold direction; release to stop. No automatic obstacle avoidance.
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include <Preferences.h>
#include <WiFiUdp.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <esp_system.h>
#include <string.h>
Preferences prefs;
float trimL=0, trimR=0;
bool prefsOK=false;

// ========== WIFI ==========

const char* ssid = "ROBOT_HUMG";
const char* password = "12345678";

WebServer server(80);

// ========== DONG CO ==========

// Banh phai
#define ENA 25
#define IN1 26
#define IN2 27

// Banh trai
#define ENB 33
#define IN3 14
#define IN4 32

// ========== ENCODER ==========

#define ENC_L_A 34
#define ENC_L_B 35
#define ENC_R_A 18
#define ENC_R_B 19

const float PPR_L = 499.0;
const float PPR_R = 494.0;

const float D = 0.065;
const float L = 0.165;
const float C = PI * D;

volatile long pulseL = 0;
volatile long pulseR = 0;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ========== DIEU KHIEN ==========

float Kp = 2.0;
float Ki = 1.2;
float Kccc = 0.8;

float K_heading = 65.0;
float K_path = 100.0;

float alpha = 0.5;
float acceleration = 60.0;

float I_L = 0;
float I_R = 0;

float rpmL = 0;
float rpmR = 0;

float rawL = 0;
float rawR = 0;

float targetL = 0;
float targetR = 0;

float desiredL = 0;
float desiredR = 0;

int pwmL = 0;
int pwmR = 0;

int dirL = 0;
int dirR = 0;

// ========== ODOMETRY ==========

float x = 0;
float y = 0;
float theta = 0;

// Continuous encoder odometry for ROS; separate from web waypoint/reset.
float odomX=0, odomY=0, odomYaw=0, odomV=0, odomW=0;
uint32_t odomStampMs=0;

float goalX = 0;
float goalY = 0;

float startX = 0;
float startY = 0;

float thetaRef = 0;
float errorAngle = 0;
float errorPath = 0;

float distanceGoal = 0;
float pathLength = 0;
float alongTrack = 0;

const float POS_TOL = 0.05;
const float ANGLE_TOL = 3.0 * PI / 180.0;

// ========== WAYPOINT ==========

const int MAX_POINTS = 10;

struct Waypoint {
  float x;
  float y;
};

Waypoint points[MAX_POINTS];

int pointCount = 0;
int currentPoint = 0;
int completedPoints = 0;

bool RUN = false;
// Exclusive ROS mode. OFF at boot or after STOP/timeout.
bool rosMode=false, rosMoving=false;
uint32_t rosToken=0, rosCmdSeq=0, lastRosCmd=0;
bool rosHasCmd=false;
constexpr uint32_t ROS_CMD_TIMEOUT=350;
constexpr uint32_t ROS_PEER_TIMEOUT=1800;
constexpr float ROS_MAX_V=0.12f, ROS_MAX_W=0.75f, ROS_MAX_RPM=40.0f;
bool manualMode = false;
int manualDir = 0;
String manualToken;
unsigned long lastManual = 0;
constexpr uint32_t MANUAL_TIMEOUT = 600;

// Independent motor direction cutoff, even if HTTP requests block.
portMUX_TYPE guardMux = portMUX_INITIALIZER_UNLOCKED;
bool motorArmed = false;
bool motorTrip = false;
uint32_t guardDeadline = 0;

void armMotor(uint32_t timeout) {
  portENTER_CRITICAL(&guardMux);
  if (!motorTrip) {
    guardDeadline = millis() + timeout;
    motorArmed = true;
  }
  portEXIT_CRITICAL(&guardMux);
}
void refreshMotor(uint32_t timeout) {
  portENTER_CRITICAL(&guardMux);
  if (motorArmed && !motorTrip) guardDeadline = millis() + timeout;
  portEXIT_CRITICAL(&guardMux);
}
void disarmMotor() {
  portENTER_CRITICAL(&guardMux);
  motorArmed = false;
  portEXIT_CRITICAL(&guardMux);
}
bool motorTripped() {
  portENTER_CRITICAL(&guardMux);
  bool v = motorTrip;
  portEXIT_CRITICAL(&guardMux);
  return v;
}
void clearMotorTrip() {
  portENTER_CRITICAL(&guardMux);
  motorTrip = false;
  portEXIT_CRITICAL(&guardMux);
}
void motorGuardTask(void*) {
  for (;;) {
    portENTER_CRITICAL(&guardMux);
    if (motorArmed && (int32_t)(millis()-guardDeadline) >= 0) {
      motorArmed = false;
      motorTrip = true;
      digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
      digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
    }
    portEXIT_CRITICAL(&guardMux);
    vTaskDelay(pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1);
  }
}
bool missionMode = false;
bool turning = true;
bool finalAlign = false;
bool waitingNext = false;

String status = "SAN SANG";

// ========== THOI GIAN ==========

unsigned long lastControl = 0;
unsigned long lastContact = 0;
unsigned long startTime = 0;
unsigned long waitTime = 0;

const unsigned long CONTROL_INTERVAL = 50;
const unsigned long MAX_RUN_TIME = 60000;
const unsigned long WAYPOINT_DELAY = 500;

// ========== ENCODER ==========

void IRAM_ATTR encoderL() {

  portENTER_CRITICAL_ISR(&mux);

  if (digitalRead(ENC_L_B))
    pulseL--;
  else
    pulseL++;

  portEXIT_CRITICAL_ISR(&mux);
}

void IRAM_ATTR encoderR() {

  portENTER_CRITICAL_ISR(&mux);

  if (digitalRead(ENC_R_B))
    pulseR++;
  else
    pulseR--;

  portEXIT_CRITICAL_ISR(&mux);
}

float normalizeAngle(float a) {

  return atan2(sin(a), cos(a));
}

// ========== DUNG DONG CO ==========

void stopMotors() {

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  pwmL = pwmR = 0;

  targetL = targetR = 0;
  desiredL = desiredR = 0;

  I_L = I_R = 0;

  dirL = dirR = 0;

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void stopRobot() {

  disarmMotor();
  rosMode=false; rosMoving=false; rosToken=0; rosHasCmd=false;
  manualMode = false;
  manualDir = 0;
  manualToken = "";
  RUN = false;
  missionMode = false;
  waitingNext = false;

  stopMotors();

  status = "STOP";
}

// ========== CHIEU DONG CO ==========

void directionL(int dir) {
  portENTER_CRITICAL(&guardMux);
  if (!motorArmed || motorTrip) dir=0;
  digitalWrite(IN3, dir > 0 ? HIGH : LOW);
  digitalWrite(IN4, dir < 0 ? HIGH : LOW);
  portEXIT_CRITICAL(&guardMux);
}

void directionR(int dir) {
  portENTER_CRITICAL(&guardMux);
  if (!motorArmed || motorTrip) dir=0;
  digitalWrite(IN1, dir < 0 ? HIGH : LOW);
  digitalWrite(IN2, dir > 0 ? HIGH : LOW);
  portEXIT_CRITICAL(&guardMux);
}

// ========== ODOMETRY ==========

void updateOdometry(float dt) {

  long nL, nR;

  portENTER_CRITICAL(&mux);

  nL = pulseL;
  nR = pulseR;

  pulseL = pulseR = 0;

  portEXIT_CRITICAL(&mux);

  rawL = nL * 60.0 / (PPR_L * dt);
  rawR = nR * 60.0 / (PPR_R * dt);

  rpmL = alpha * rawL + (1-alpha) * rpmL;
  rpmR = alpha * rawR + (1-alpha) * rpmR;

  float dSL = nL * C / PPR_L;
  float dSR = nR * C / PPR_R;

  float dS = (dSL + dSR) / 2.0;
  float dTheta = (dSR - dSL) / L;

  x += dS * cos(theta + dTheta / 2.0);
  y += dS * sin(theta + dTheta / 2.0);

  theta = normalizeAngle(theta + dTheta);

  odomX += dS * cos(odomYaw + dTheta * 0.5f);
  odomY += dS * sin(odomYaw + dTheta * 0.5f);
  odomYaw = normalizeAngle(odomYaw + dTheta);
  odomV = dS/dt;
  odomW = dTheta/dt;
  odomStampMs = millis();

  distanceGoal = hypot(goalX-x, goalY-y);

  errorAngle = normalizeAngle(thetaRef-theta);

  errorPath =
    -(x-startX)*sin(thetaRef)
    +(y-startY)*cos(thetaRef);

  alongTrack =
    (x-startX)*cos(thetaRef)
    +(y-startY)*sin(thetaRef);
}

// ========== SOFT START ==========

float rampSpeed(float current,
                float desired,
                float dt) {

  float step = acceleration * dt;

  return current +
    constrain(desired-current, -step, step);
}

// ========== FEEDFORWARD ==========

float feedforward(float target) {

  if (fabs(target) < 0.5)
    return 0;

  return constrain(
    65.0f + 1.3f * fabs(target),
    0.0f,
    220.0f
  );
}

// ========== PI + CCC ==========

int controlPI(float target,
              float rpm,
              float &integral,
              float sync,
              float dt) {

  if (fabs(target) < 0.5) {

    integral = 0;
    return 0;
  }

  float direction = target > 0 ? 1 : -1;

  float measured = rpm * direction;

  float error = fabs(target) - measured;

  float newI = constrain(
    integral + error * dt,
    -120.0f,
    120.0f
  );

  float ff = feedforward(target);
  // Trial friction compensation; zero commands still return above.
  if (rosMode) ff = fmaxf(ff, 105.0f);

  float u =
    ff +
    Kp * error +
    Ki * newI +
    sync * direction;

  if ((u >= 0 && u <= 255) ||
      (u > 255 && error < 0) ||
      (u < 0 && error > 0)) {

    integral = newI;
  }

  u =
    ff +
    Kp * error +
    Ki * integral +
    sync * direction;

  return constrain((int)u, 0, 255);
}

// ========== DIEU KHIEN DONG CO ==========

void motorControl(float dt) {
  if (motorTripped()) { stopMotors(); return; }

  targetL = rampSpeed(targetL, desiredL, dt);
  targetR = rampSpeed(targetR, desiredR, dt);

  int newDirL =
    targetL > 0.5 ? 1 :
    targetL < -0.5 ? -1 : 0;

  int newDirR =
    targetR > 0.5 ? 1 :
    targetR < -0.5 ? -1 : 0;

  if (newDirL != dirL ||
      newDirR != dirR) {

    analogWrite(ENA, 0);
    analogWrite(ENB, 0);

    pwmL = pwmR = 0;
    I_L = I_R = 0;

    if (fabs(rawL) > 5 ||
        fabs(rawR) > 5)
      return;

    dirL = newDirL;
    dirR = newDirR;

    directionL(dirL);
    directionR(dirR);

    return;
  }

  float syncError =
    (targetL-targetR) -
    (rpmL-rpmR);

  float sync = constrain(
    Kccc * syncError,
    -35.0f,
    35.0f
  );

  if (dirL == 0 || dirR == 0)
    sync = 0;

  pwmL = controlPI(
    targetL, rpmL, I_L, sync, dt
  );

  pwmR = controlPI(
    targetR, rpmR, I_R, -sync, dt
  );

  analogWrite(ENB, pwmL);
  analogWrite(ENA, pwmR);
}

// ========== QUAY ROBOT ==========

void rotateRobot(float error) {

  float speedTurn = constrain(
    35.0f * fabs(error),
    10.0f,
    25.0f
  );

  if (error > 0) {

    desiredL = -speedTurn;
    desiredR = speedTurn;

  } else {

    desiredL = speedTurn;
    desiredR = -speedTurn;
  }
}

// ========== THIET LAP DIEM DEN ==========

void setGoal(float gx, float gy) {

  stopMotors();

  goalX = gx;
  goalY = gy;

  startX = x;
  startY = y;

  pathLength = hypot(goalX-x, goalY-y);

  distanceGoal = pathLength;

  alongTrack = 0;
  errorPath = 0;

  if (pathLength <= POS_TOL)
    thetaRef = theta;
  else
    thetaRef = atan2(goalY-y, goalX-x);

  errorAngle = normalizeAngle(thetaRef-theta);

  turning = true;
  finalAlign = false;
  waitingNext = false;

  startTime = millis();

  status = "BAT DAU DI CHUYEN";
}

// ========== HOAN THANH WAYPOINT ==========

void finishWaypoint() {

  stopMotors();

  if (!missionMode) {

    stopRobot();

    status = "DA DEN MUC TIEU";

    return;
  }

  completedPoints++;

  if (completedPoints >= pointCount) {

    stopRobot();

    status = "HOAN THANH HANH TRINH";

    return;
  }

  waitingNext = true;
  waitTime = millis();

  status = "DA DEN DIEM - CHO DIEM TIEP";
}

// ========== CHUYEN DIEM TIEP THEO ==========

void nextWaypoint() {

  currentPoint++;

  if (currentPoint >= pointCount) {

    stopRobot();

    status = "HOAN THANH HANH TRINH";

    return;
  }

  float gx = points[currentPoint].x;
  float gy = points[currentPoint].y;

  if (hypot(gx-x, gy-y) > 3.0) {

    stopRobot();

    status = "DIEM TIEP THEO QUA XA";

    return;
  }

  setGoal(gx, gy);
}

// ========== PATH TRACKING ==========

void autonomous() {

  if (waitingNext) {

    stopMotors();

    if (millis()-waitTime >= WAYPOINT_DELAY &&
        fabs(rawL) <= 5 &&
        fabs(rawR) <= 5) {

      nextWaypoint();
    }

    return;
  }

  distanceGoal = hypot(goalX-x, goalY-y);

  errorAngle = normalizeAngle(
    thetaRef-theta
  );

  float remaining = pathLength-alongTrack;

  if (distanceGoal <= POS_TOL)
    finalAlign = true;

  // Can chinh goc cuoi

  if (finalAlign) {

    status = "CAN CHINH GOC";

    if (fabs(errorAngle) <= ANGLE_TOL) {

      stopMotors();

      if (fabs(rawL) <= 5 &&
          fabs(rawR) <= 5) {

        if (distanceGoal <= POS_TOL) {

          finishWaypoint();

        } else {

          stopRobot();

          status = "DUNG - SAI SO VI TRI";
        }
      }

      return;
    }

    rotateRobot(errorAngle);

    return;
  }

  // Bao ve vuot dich

  if (remaining <= 0) {

    stopRobot();

    status = "DUNG - QUA DICH";

    return;
  }

  // Quay ve huong muc tieu

  if (turning &&
      fabs(errorAngle) <= ANGLE_TOL) {

    turning = false;
  }

  if (!turning &&
      fabs(errorAngle) > 25.0 * PI / 180.0) {

    turning = true;
  }

  if (turning) {

    status = "DANG QUAY";

    rotateRobot(errorAngle);

    return;
  }

  // Bam quy dao

  status = "BAM QUY DAO";

  float base = constrain(
    remaining * 70.0f,
    12.0f,
    35.0f
  );

  float correction =
    K_heading * errorAngle -
    K_path * errorPath;

  correction = constrain(
    correction,
    -12.0f,
    12.0f
  );

  base = min(
    base,
    40.0f - fabs(correction)
  );

  desiredL = constrain(
    base-correction+trimL,
    0.0f,
    40.0f
  );

  desiredR = constrain(
    base+correction+trimR,
    0.0f,
    40.0f
  );
}

// ========== RESET ==========

void resetRobot() {

  stopRobot();
  // Integrate pending encoder pulses before resetting WEB coordinates only.
  uint32_t elapsed=millis()-lastControl;
  if(elapsed>0){
    updateOdometry(elapsed*0.001f);
    lastControl=millis();
  }

  x = y = theta = 0;

  goalX = goalY = 0;
  startX = startY = 0;

  thetaRef = 0;

  errorAngle = errorPath = 0;

  rpmL = rpmR = 0;
  rawL = rawR = 0;

  alongTrack = 0;
  pathLength = 0;
  distanceGoal = 0;

  currentPoint = 0;
  completedPoints = 0;

  turning = true;
  finalAlign = false;

  status = "SAN SANG";
}

// ========== WEB APP ==========

const char webpage[] PROGMEM = R"rawliteral(

<!DOCTYPE html>
<html lang="vi">
<head>

<meta charset="UTF-8">

<meta name="viewport"
content="width=device-width,initial-scale=1">

<title>ROBOT HUMG V5.7 HAMMING</title>

<style>

*{box-sizing:border-box}

body{
  background:#0f172a;
  color:white;
  font-family:Arial,sans-serif;
  margin:0;
  padding:12px;
  text-align:center;
}

.container{
  max-width:650px;
  margin:auto;
}

h1{
  color:#38bdf8;
  margin-bottom:5px;
}

.subtitle{
  color:#94a3b8;
  font-size:13px;
  margin-bottom:20px;
}

.panel{
  background:#1e293b;
  border-radius:15px;
  padding:15px;
  margin-bottom:15px;
}

.grid{
  display:grid;
  grid-template-columns:1fr 1fr;
  gap:10px;
}

.card{
  background:#334155;
  padding:15px 5px;
  border-radius:10px;
  font-size:12px;
}

.value{
  font-size:24px;
  color:#38bdf8;
  font-weight:bold;
  margin-top:8px;
}

input{
  width:100%;
  background:#334155;
  border:1px solid #64748b;
  color:white;
  padding:12px;
  border-radius:8px;
  font-size:20px;
  text-align:center;
}

button{
  width:100%;
  padding:14px;
  border:none;
  border-radius:10px;
  color:white;
  font-weight:bold;
  font-size:15px;
  margin-top:10px;
  cursor:pointer;
}

button:disabled{opacity:0.4}

.green{background:#16a34a}
.red{background:#dc2626}
.blue{background:#2563eb}
.gray{background:#475569}
.purple{background:#7c3aed}

#status{
  color:#4ade80;
  font-size:20px;
  font-weight:bold;
}

#message{
  color:#fbbf24;
  margin-top:12px;
}

table{
  width:100%;
  border-collapse:collapse;
  margin-top:15px;
}

th,td{
  border-bottom:1px solid #475569;
  padding:12px 5px;
}

th{color:#38bdf8}

.active{
  background:#1d4ed8;
}

.done{
  background:#14532d;
}

.progress{
  height:15px;
  background:#334155;
  border-radius:10px;
  overflow:hidden;
  margin-top:15px;
}

#bar{
  height:100%;
  width:0%;
  background:#22c55e;
  transition:width 0.2s;
}

canvas{
  width:100%;
  background:#020617;
  border-radius:10px;
}

</style>

</head>

<body>

<div class="container">

<h1>ROBOT HUMG V5.7 HAMMING</h1>

<div class="subtitle">
AUTONOMOUS WAYPOINT NAVIGATION
</div>

<div class="panel">

TRẠNG THÁI ROBOT

<p id="status">ĐANG KẾT NỐI</p>

<button class="red" onclick="releaseDrive(true)">
STOP ROBOT
</button>

</div>

<div class="panel">

<h3>ĐIỀU KHIỂN TỪ ROS</h3>
<p id="rosState">Đang chờ kết nối</p>
<button class="green lock" id="rosEnable" onclick="enableROS()">CHO PHÉP ROS LÁI</button>
<p>Chỉ bật sau khi định vị đúng trên RViz. STOP sẽ tắt chế độ ROS.</p>
</div>
<div class="panel">
<h3>LÁI XE QUÉT MAP</h3>
<p>Giữ nút để chạy, thả nút để dừng.</p>
<label>Tốc độ: <span id="manualValue">25</span> RPM</label>
<input id="manualRPM" type="range" min="15" max="40" value="25"
 oninput="text('manualValue',this.value)">
<div style="display:grid;grid-template-columns:repeat(3,1fr);gap:8px;touch-action:none;user-select:none">
 <div></div><button class="green drive" data-dir="1">TIẾN</button><div></div>
 <button class="blue drive" data-dir="3">TRÁI</button>
 <button class="red" onclick="releaseDrive(true)">STOP</button>
 <button class="blue drive" data-dir="4">PHẢI</button>
 <div></div><button class="green drive" data-dir="2">LÙI</button><div></div>
</div>
<p id="driveMessage">Sẵn sàng</p>
</div>
<div class="panel">
<h3>NHẬP TỌA ĐỘ</h3>

<div class="grid">

<div>
<p>X (m)</p>
<input id="gx" type="number"
step="0.1" value="1">
</div>

<div>
<p>Y (m)</p>
<input id="gy" type="number"
step="0.1" value="0">
</div>

</div>

<div class="grid">

<button class="green lock"
onclick="singlePoint()">
SINGLE POINT
</button>

<button class="blue lock"
onclick="addPoint()">
ADD POINT
</button>

</div>

<button class="gray lock"
onclick="cmd('/home')">
RETURN HOME
</button>

<button class="gray lock"
onclick="resetRobot()">
RESET TỌA ĐỘ
</button>

<div id="message"></div>

</div>

<div class="panel">

<h3>WAYPOINT MISSION</h3>

<table>

<thead>
<tr>
<th>Điểm</th>
<th>X (m)</th>
<th>Y (m)</th>
<th>Trạng thái</th>
</tr>
</thead>

<tbody id="pointList"></tbody>

</table>

<div class="grid">

<button class="purple lock"
onclick="cmd('/square')">
HÌNH VUÔNG
</button>

<button class="gray lock"
onclick="cmd('/clear')">
CLEAR POINTS
</button>

</div>

<button class="green lock"
onclick="cmd('/mission')">
START MISSION
</button>

<p id="missionProgress">0 / 0 điểm</p>

<div class="progress">
<div id="bar"></div>
</div>

</div>

<div class="panel">

<h3>ODOMETRY</h3>

<div class="grid">

<div class="card">
X HIỆN TẠI
<div class="value" id="x">0</div>
</div>

<div class="card">
Y HIỆN TẠI
<div class="value" id="y">0</div>
</div>

<div class="card">
GÓC HIỆN TẠI
<div class="value" id="theta">0</div>
</div>

<div class="card">
CÁCH ĐÍCH
<div class="value" id="distance">0</div>
</div>

<div class="card">
X MỤC TIÊU
<div class="value" id="goalX">0</div>
</div>

<div class="card">
Y MỤC TIÊU
<div class="value" id="goalY">0</div>
</div>

</div>

</div>

<div class="panel">

<h3>PATH TRACKING</h3>

<div class="grid">

<div class="card">
GÓC THAM CHIẾU
<div class="value" id="ref">0</div>
</div>

<div class="card">
SAI SỐ GÓC
<div class="value" id="errorAngle">0</div>
</div>

<div class="card">
SAI LỆCH NGANG
<div class="value" id="errorPath">0</div>
</div>

<div class="card">
SAI SỐ ĐỒNG BỘ
<div class="value" id="sync">0</div>
</div>

</div>

</div>

<div class="panel">

<h3>THÔNG SỐ ĐỘNG CƠ</h3>
<div class="panel">
<h3>HIỆU CHỈNH HAI BÁNH</h3>
<p>Bù trái: <span id="showL">0</span> RPM</p>
<input id="trimL" type="range" min="-5" max="5" step="0.5" value="0" disabled oninput="text('showL',this.value)">
<p>Bù phải: <span id="showR">0</span> RPM</p>
<input id="trimR" type="range" min="-5" max="5" step="0.5" value="0" disabled oninput="text('showR',this.value)">
<div class="grid">
<button class="blue" id="applyTrim" disabled onclick="applyTrim()">ÁP DỤNG</button>
<button class="gray" id="zeroTrim" disabled onclick="zeroTrim()">RESET BÙ</button>
</div>
<button class="green" id="saveTrim" disabled onclick="saveTrim()">LƯU VÀO ESP32</button>
<p id="trimState">Đang đọc hệ số...</p><p id="trimResult"></p>
</div>

<div class="grid">

<div class="card">
RPM TRÁI
<div class="value" id="rpmL">0</div>
</div>

<div class="card">
RPM PHẢI
<div class="value" id="rpmR">0</div>
</div>

<div class="card">
RPM ĐẶT TRÁI
<div class="value" id="targetL">0</div>
</div>

<div class="card">
RPM ĐẶT PHẢI
<div class="value" id="targetR">0</div>
</div>

<div class="card">
PWM TRÁI
<div class="value" id="pwmL">0</div>
</div>

<div class="card">
PWM PHẢI
<div class="value" id="pwmR">0</div>
</div>

</div>

</div>

<div class="panel">

<h3>BẢN ĐỒ HÀNH TRÌNH</h3>

<canvas id="map"
width="500" height="500"></canvas>

<p style="color:#94a3b8">
--- Hành trình đặt
</p>

<p style="color:#22c55e">
━ Quỹ đạo Encoder
</p>

<p style="color:#f59e0b">
● Waypoint
</p>

<p style="color:#38bdf8">
▲ Robot
</p>

</div>

</div>

<script>

let drive=null,driveBusy=false,driveStop=false,manualTimer=null;
async function enableROS(){
  if(drive||driveBusy||busy)return;
  if(!confirm("Cho phep ROS dieu khien? Chi bat khi khu vuc an toan va da kiem tra dinh vi."))return;
  busy=true;
  try{
    const r=await fetch('/ros_enable',{method:'POST',cache:'no-store'});
    text('rosState',await r.text());
  }catch(e){text('rosState','Mất kết nối');}
  finally{busy=false;}
}
let pressCounter=0;
async function pumpDrive(){
  if(driveBusy) return;
  driveBusy=true;
  try {
    if(driveStop){
      driveStop=false;
      await fetch('/stop',{method:'POST',cache:'no-store'});
      return;
    }
    const p=drive;
    if(!p)return;
    const r=await fetch('/manual?d='+p.dir+'&rpm='+el('manualRPM').value+
      '&token='+p.token+'&start='+(p.started?0:1),{method:'POST',cache:'no-store'});
    const msg=await r.text();
    text('driveMessage',msg);
    if(drive===p){
      if(r.ok)p.started=true;
      else releaseDrive(true);
    }
  }catch(e){
    text('driveMessage','Mất kết nối');
    if(drive)releaseDrive(true);
  }finally{
    driveBusy=false;
    if(driveStop)pumpDrive();
  }
}
function releaseDrive(force=false){
  if(!drive&&!force)return;
  drive=null;
  clearInterval(manualTimer);
  manualTimer=null;
  driveStop=true;
  pumpDrive();
}
document.querySelectorAll('.drive').forEach(b=>{
  b.addEventListener('pointerdown',e=>{
    if(drive || driveStop || driveBusy || busy)return;
    e.preventDefault();
    b.setPointerCapture(e.pointerId);
    drive={dir:b.dataset.dir,token:Date.now()+'-'+(++pressCounter),started:false};
    pumpDrive();
    manualTimer=setInterval(pumpDrive,150);
  });
  for(const evt of ['pointerup','pointercancel','lostpointercapture']){
    b.addEventListener(evt,()=>releaseDrive());
  }
  b.addEventListener('contextmenu',e=>e.preventDefault());
});
window.addEventListener('blur',()=>releaseDrive());
window.addEventListener('pagehide',()=>releaseDrive());
document.addEventListener('visibilitychange',()=>{
  if(document.hidden)releaseDrive();
});

let path=[];
let trimLoaded=false;
const el=id=>document.getElementById(id);
function trimControls(ok,run){
  for(const id of ['trimL','trimR','applyTrim','zeroTrim']) el(id).disabled=!ok;
  el('saveTrim').disabled=!ok||run;
}
async function trimRequest(url){
  try{
    const r=await fetch(url,{method:'POST',cache:'no-store'});
    text('trimResult',await r.text());
    return r.ok;
  }catch(e){text('trimResult','Mất kết nối');return false;}
}
async function applyTrim(){
  await trimRequest('/trim?l='+el('trimL').value+'&r='+el('trimR').value);
}
async function zeroTrim(){
  el('trimL').value=el('trimR').value=0;
  text('showL',0);text('showR',0);
  await applyTrim();
}
async function saveTrim(){await trimRequest('/saveTrim');}

let updating=false;
let busy=false;
let generation=0;

const canvas=document.getElementById("map");
const ctx=canvas.getContext("2d");

function text(id,v){

  document.getElementById(id).innerText=v;
}

function lockButtons(value){

  document.querySelectorAll(".lock")
  .forEach(b=>b.disabled=value);
}

lockButtons(true);

async function cmd(url){

  if((busy || drive || driveBusy) && url!=="/stop")
    return false;

  busy=true;

  try{

    const r=await fetch(url,{
      method:"POST",
      cache:"no-store"
    });

    text("message",await r.text());

    return r.ok;

  }catch(e){

    text("message","Mất kết nối");

    return false;

  }finally{

    busy=false;
  }
}

function getPoint(){

  const x=document.getElementById("gx").valueAsNumber;
  const y=document.getElementById("gy").valueAsNumber;

  if(!Number.isFinite(x) ||
     !Number.isFinite(y)){

    text("message","Tọa độ không hợp lệ");

    return null;
  }

  return {x,y};
}

async function singlePoint(){

  const p=getPoint();

  if(!p) return;

  await cmd("/start?x="+p.x+"&y="+p.y);
}

async function addPoint(){

  const p=getPoint();

  if(!p) return;

  await cmd("/add?x="+p.x+"&y="+p.y);
}

async function resetRobot(){

  generation++;

  if(await cmd("/reset"))
    path=[];
}

function renderPoints(d){

  let html="";

  d.points.forEach((p,i)=>{

    let state="Chờ";
    let cls="";

    if(i<d.completed){

      state="Hoàn thành";
      cls="done";

    }else if(d.mission &&
             i===d.current){

      state="Đang đến";
      cls="active";
    }

    html+=`
    <tr class="${cls}">
      <td>${i+1}</td>
      <td>${p.x.toFixed(2)}</td>
      <td>${p.y.toFixed(2)}</td>
      <td>${state}</td>
    </tr>`;
  });

  document.getElementById("pointList")
  .innerHTML=html;

  text(
    "missionProgress",
    d.completed+" / "+d.points.length+" điểm"
  );

  let progress=d.points.length?
    100*d.completed/d.points.length:0;

  document.getElementById("bar")
  .style.width=progress+"%";
}

function drawMap(d){

  let last=path[path.length-1];

  if(!last ||
     Math.hypot(d.x-last.x,d.y-last.y)>0.003){

    path.push({x:d.x,y:d.y});

    if(path.length>3000)
      path.shift();
  }

  let extent=Math.max(
    1,
    Math.abs(d.x),
    Math.abs(d.y),
    Math.abs(d.gx),
    Math.abs(d.gy)
  );

  for(const p of d.points){

    extent=Math.max(
      extent,
      Math.abs(p.x),
      Math.abs(p.y)
    );
  }

  for(const p of path){

    extent=Math.max(
      extent,
      Math.abs(p.x),
      Math.abs(p.y)
    );
  }

  const scale=210/extent;

  const px=x=>250+x*scale;
  const py=y=>250-y*scale;

  ctx.clearRect(0,0,500,500);

  // Luoi

  ctx.strokeStyle="#1e293b";
  ctx.lineWidth=1;

  for(let i=0;i<=500;i+=25){

    ctx.beginPath();
    ctx.moveTo(i,0);
    ctx.lineTo(i,500);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(0,i);
    ctx.lineTo(500,i);
    ctx.stroke();
  }

  // Truc toa do

  ctx.strokeStyle="#64748b";

  ctx.beginPath();
  ctx.moveTo(0,250);
  ctx.lineTo(500,250);
  ctx.moveTo(250,0);
  ctx.lineTo(250,500);
  ctx.stroke();

  ctx.fillStyle="white";
  ctx.font="15px Arial";

  ctx.fillText("X",480,240);
  ctx.fillText("Y",260,20);
  ctx.fillText("O",260,270);

  // Hanh trinh waypoint

  ctx.strokeStyle="#94a3b8";
  ctx.lineWidth=2;
  ctx.setLineDash([7,6]);

  ctx.beginPath();

  if(d.points.length>0){

    ctx.moveTo(
      px(d.mx),
      py(d.my)
    );

    d.points.forEach(p=>{

      ctx.lineTo(px(p.x),py(p.y));
    });

  }else{

    ctx.moveTo(px(d.sx),py(d.sy));
    ctx.lineTo(px(d.gx),py(d.gy));
  }

  ctx.stroke();
  ctx.setLineDash([]);

  // Ve waypoint

  d.points.forEach((p,i)=>{

    ctx.fillStyle=
      i<d.completed?"#22c55e":"#f59e0b";

    ctx.beginPath();

    ctx.arc(
      px(p.x),py(p.y),
      7,0,Math.PI*2
    );

    ctx.fill();

    ctx.fillText(
      "P"+(i+1),
      px(p.x)+10,
      py(p.y)-10
    );
  });

  // Quy dao robot

  ctx.strokeStyle="#22c55e";
  ctx.lineWidth=3;

  ctx.beginPath();

  path.forEach((p,i)=>{

    if(i===0)
      ctx.moveTo(px(p.x),py(p.y));
    else
      ctx.lineTo(px(p.x),py(p.y));
  });

  ctx.stroke();

  // Muc tieu hien tai

  ctx.strokeStyle="#f59e0b";
  ctx.lineWidth=2;

  ctx.beginPath();

  ctx.arc(
    px(d.gx),py(d.gy),
    12,0,Math.PI*2
  );

  ctx.stroke();

  // Robot

  ctx.save();

  ctx.translate(px(d.x),py(d.y));

  ctx.rotate(-d.theta*Math.PI/180);

  ctx.fillStyle="#38bdf8";

  ctx.beginPath();

  ctx.moveTo(14,0);
  ctx.lineTo(-10,-9);
  ctx.lineTo(-10,9);

  ctx.closePath();
  ctx.fill();

  ctx.restore();
}

async function update(){

  if(updating || busy || driveBusy)
    return;

  updating=true;

  const g=generation;

  try{

    const r=await fetch("/data",{
      cache:"no-store"
    });

    if(!r.ok) throw new Error();

    const d=await r.json();

    if(g!==generation)
      return;

    text("status",d.status);

    text("x",d.x.toFixed(3)+" m");
    text("y",d.y.toFixed(3)+" m");

    text("theta",d.theta.toFixed(1)+"°");

    text("distance",d.distance.toFixed(3)+" m");

    text("goalX",d.gx.toFixed(2)+" m");
    text("goalY",d.gy.toFixed(2)+" m");

    text("ref",d.ref.toFixed(1)+"°");

    text("errorAngle",d.errorAngle.toFixed(1)+"°");

    text("errorPath",
      (d.errorPath*100).toFixed(2)+" cm");

    text("sync",d.sync.toFixed(1)+" RPM");

    text("rpmL",d.rpmL.toFixed(1));
    text("rpmR",d.rpmR.toFixed(1));

    text("targetL",d.targetL.toFixed(1));
    text("targetR",d.targetR.toFixed(1));

    text("pwmL",d.pwmL);
    text("pwmR",d.pwmR);

    lockButtons(d.run);
    document.querySelectorAll('.drive').forEach(b=>b.disabled=d.rosMode);
    text('rosState',d.rosMode?'ROS đang được phép điều khiển':'ROS bị khóa - có thể lái tay');
    trimControls(true,d.run);
    if(!trimLoaded){
      el('trimL').value=d.trimL;el('trimR').value=d.trimR;
      text('showL',d.trimL);text('showR',d.trimR);
      trimLoaded=true;
    }
    text('trimState','Đang áp dụng: trái '+d.trimL+' / phải '+d.trimR+' RPM');

    renderPoints(d);
    drawMap(d);

  }catch(e){

    text("status","MẤT KẾT NỐI");
    trimControls(false,true);
    trimLoaded=false;

    document.querySelectorAll('.drive').forEach(b=>b.disabled=true);
    lockButtons(true);

  }finally{

    updating=false;
  }
}

setInterval(update,200);

update();

</script>

</body>
</html>

)rawliteral";

// ========== MISSION START POSITION ==========

float missionStartX = 0;
float missionStartY = 0;

// ========== GUI JSON ==========

void sendData() {

  lastContact = millis();
  if (RUN && !manualMode && !rosMode) refreshMotor(2000);

  String json = "{";

  json.reserve(1300);
  json += "\"trimL\":"+String(trimL,1)+",";
  json += "\"trimR\":"+String(trimR,1)+",";

  json += "\"status\":\""+status+"\",";

  json += "\"x\":"+String(x,4)+",";
  json += "\"y\":"+String(y,4)+",";

  json += "\"gx\":"+String(goalX,4)+",";
  json += "\"gy\":"+String(goalY,4)+",";

  json += "\"sx\":"+String(startX,4)+",";
  json += "\"sy\":"+String(startY,4)+",";

  json += "\"mx\":"+String(missionStartX,4)+",";
  json += "\"my\":"+String(missionStartY,4)+",";

  json += "\"theta\":"+String(theta*180/PI,2)+",";

  json += "\"ref\":"+String(thetaRef*180/PI,2)+",";

  json += "\"distance\":"+String(distanceGoal,4)+",";

  json += "\"errorAngle\":"+String(errorAngle*180/PI,2)+",";

  json += "\"errorPath\":"+String(errorPath,4)+",";

  json += "\"rpmL\":"+String(rpmL,2)+",";
  json += "\"rpmR\":"+String(rpmR,2)+",";

  json += "\"targetL\":"+String(targetL,2)+",";
  json += "\"targetR\":"+String(targetR,2)+",";

  json += "\"pwmL\":"+String(pwmL)+",";
  json += "\"pwmR\":"+String(pwmR)+",";

  float syncError =
    (targetL-targetR)-(rpmL-rpmR);

  json += "\"sync\":"+String(syncError,2)+",";

  json += "\"current\":"+String(currentPoint)+",";
  json += "\"completed\":"+String(completedPoints)+",";

  json += "\"run\":";
  json += RUN ? "true" : "false";

  json += ",\"rosMode\":";
  json += rosMode ? "true" : "false";

  json += ",\"mission\":";
  json += missionMode ? "true" : "false";

  json += ",\"points\":[";

  for(int i=0;i<pointCount;i++) {

    if(i>0)
      json += ",";

    json += "{\"x\":";
    json += String(points[i].x,3);

    json += ",\"y\":";
    json += String(points[i].y,3);

    json += "}";
  }

  json += "]}";

  server.sendHeader(
    "Cache-Control","no-store"
  );

  server.send(
    200,"application/json",json
  );
}

// ========== KIEM TRA TOA DO ==========

bool parseNumber(String s,float &v) {

  s.trim();

  if(s.length()==0)
    return false;

  char* end;

  v=strtof(s.c_str(),&end);

  return *end=='\0' && isfinite(v);
}

bool readPoint(float &gx,float &gy) {

  return
    server.hasArg("x") &&
    server.hasArg("y") &&
    parseNumber(server.arg("x"),gx) &&
    parseNumber(server.arg("y"),gy);
}

bool robotReady() {

  return !RUN && !motorTripped() &&
         fabs(rawL)<=5 &&
         fabs(rawR)<=5;
}

// ========== CHAY MOT DIEM ==========

void startSingle(float gx,float gy) {

  if(!robotReady()) {

    server.send(
      409,"text/plain",
      "Cho robot dung han"
    );

    return;
  }

  if(hypot(gx-x,gy-y)>3.0) {

    server.send(
      400,"text/plain",
      "Muc tieu cach qua 3 met"
    );

    return;
  }

  missionMode=false;

  completedPoints=0;
  currentPoint=0;

  setGoal(gx,gy);

  lastContact=millis();

  RUN=true;
  armMotor(2000);

  server.send(
    200,"text/plain",
    "Bat dau chay mot diem"
  );
}

void handleStart() {

  float gx,gy;

  if(!readPoint(gx,gy)) {

    server.send(
      400,"text/plain",
      "Toa do khong hop le"
    );

    return;
  }

  startSingle(gx,gy);
}

// ========== THEM WAYPOINT ==========

void handleAdd() {

  if(RUN) {

    server.send(
      409,"text/plain",
      "Robot dang chay"
    );

    return;
  }

  if(pointCount>=MAX_POINTS) {

    server.send(
      400,"text/plain",
      "Toi da 10 diem"
    );

    return;
  }

  float gx,gy;

  if(!readPoint(gx,gy) ||
     fabs(gx)>10 ||
     fabs(gy)>10) {

    server.send(
      400,"text/plain",
      "Toa do khong hop le"
    );

    return;
  }

  points[pointCount].x=gx;
  points[pointCount].y=gy;

  pointCount++;

  completedPoints=0;

  missionStartX=x;
  missionStartY=y;

  server.send(
    200,"text/plain",
    "Da them waypoint"
  );
}

// ========== BAT DAU HANH TRINH ==========

void handleMission() {

  if(!robotReady()) {

    server.send(
      409,"text/plain",
      "Cho robot dung han"
    );

    return;
  }

  if(pointCount==0) {

    server.send(
      400,"text/plain",
      "Chua co waypoint"
    );

    return;
  }

  // Kiem tra khoang cach cac doan

  float px=x;
  float py=y;

  for(int i=0;i<pointCount;i++) {

    if(hypot(
      points[i].x-px,
      points[i].y-py
    )>3.0) {

      server.send(
        400,"text/plain",
        "Co doan duong dai qua 3 met"
      );

      return;
    }

    px=points[i].x;
    py=points[i].y;
  }

  missionStartX=x;
  missionStartY=y;

  currentPoint=0;
  completedPoints=0;

  missionMode=true;

  setGoal(
    points[0].x,
    points[0].y
  );

  lastContact=millis();

  RUN=true;
  armMotor(2000);

  server.send(
    200,"text/plain",
    "Bat dau hanh trinh"
  );
}

// ========== HANH TRINH HINH VUONG ==========

void handleSquare() {

  if(RUN) {

    server.send(
      409,"text/plain",
      "Robot dang chay"
    );

    return;
  }

  pointCount=4;

  points[0]={1.0,0.0};
  points[1]={1.0,1.0};
  points[2]={0.0,1.0};
  points[3]={0.0,0.0};

  currentPoint=0;
  completedPoints=0;

  missionStartX=x;
  missionStartY=y;

  server.send(
    200,"text/plain",
    "Da tao hanh trinh hinh vuong 1m"
  );
}

// ========== LAI XE QUET MAP ==========
void handleManual() {
  float d, speed;
  if (!server.hasArg("d") || !server.hasArg("rpm") ||
      !server.hasArg("token") || !server.hasArg("start") ||
      !parseNumber(server.arg("d"),d) ||
      !parseNumber(server.arg("rpm"),speed) ||
      d < 1 || d > 4 || d != (int)d || speed < 15 || speed > 40 ||
      server.arg("token").length() == 0 || server.arg("token").length()>40) {
    server.send(400,"text/plain","Lenh khong hop le"); return;
  }
  String token=server.arg("token");
  bool begin=server.arg("start")=="1";
  if (motorTripped()) {
    server.send(409,"text/plain","Da ngat dong co; tha nut va thu lai");return;
  }
  if (begin) {
    if (!robotReady()) {
      server.send(409,"text/plain","Dung xe truoc");return;
    }
    stopMotors();
    manualMode=true; missionMode=false; waitingNext=false;
    manualDir=(int)d; manualToken=token;
    startTime=millis(); lastManual=startTime; lastContact=startTime;
    RUN=true; armMotor(MANUAL_TIMEOUT);
  } else {
    if (!RUN || !manualMode || manualToken!=token ||
        manualDir!=(int)d || millis()-lastManual>=MANUAL_TIMEOUT) {
      server.send(409,"text/plain","Lenh het han; tha nut va thu lai");return;
    }
    lastManual=millis(); refreshMotor(MANUAL_TIMEOUT);
  }
  float left=constrain(speed+trimL,0.0f,40.0f);
  float right=constrain(speed+trimR,0.0f,40.0f);
  switch(manualDir) {
    case 1: desiredL=left; desiredR=right; break;
    case 2: desiredL=-left; desiredR=-right; break;
    case 3: desiredL=-speed; desiredR=speed; break;
    case 4: desiredL=speed; desiredR=-speed; break;
  }
  status="MANUAL - QUET MAP";
  server.send(200,"text/plain","Dang lai xe");
}

// ========== LIDAR V4.4 ==========
constexpr int N=720, RX_PIN=23;
constexpr uint16_t LIDAR_PORT=11413;
WiFiUDP lidarUDP;
QueueHandle_t frames;
struct LidarFrame {
  uint32_t boot, seq, dt;
  uint16_t count, bad, extra, mm[N];
};
LidarFrame frame={}, tx={};

// 720 ranges, each 13 bits (0 or 100..8000 mm), all in ONE 1200-byte datagram.
// Offset 0: magic, boot, seq, dt; offset 16: count, bad, extra, reserved.
// Offset 24: packed distances 1170 bytes; zero padding 2 bytes; CRC32 last 4.
uint8_t wire[1200];
uint32_t checksum32(const uint8_t* p,size_t n) {
  uint32_t v=0xffffffffu;
  while(n--){
    v^=*p++;
    for(int k=0;k<8;k++)v=(v>>1)^((v&1)?0xedb88320u:0u);
  }
  return ~v;
}
void put16(uint8_t* p,uint16_t v){p[0]=v; p[1]=v>>8;}
void put32(uint8_t* p,uint32_t v){
  for(int i=0;i<4;i++)p[i]=v>>(8*i);
}
void packScan(const LidarFrame& f,uint8_t* p);
void packScan(const LidarFrame& f,uint8_t* p){
  memset(p,0,1200);
  put32(p,0x3235444c); put32(p+4,f.boot);
  put32(p+8,f.seq); put32(p+12,f.dt);
  put16(p+16,f.count); put16(p+18,f.bad); put16(p+20,f.extra);
  uint32_t acc=0; int bits=0, pos=24;
  for(int k=0;k<N;k++){
    acc|=(uint32_t)(f.mm[k]&8191u)<<bits;
    bits+=13;
    while(bits>=8){p[pos++]=acc&255;acc>>=8;bits-=8;}
  }
  put32(p+1196,checksum32(p,1196));
}
float distances[N];

uint8_t buf[800];
int used = 0;

int extra1=0;
int hdr=0, csBad3=0, gapOK=0, angleBad=0, overflowCount=0;
int samples=0, valid=0, bins=0;

float previous=-1;
bool started=false;
uint32_t firstTime=0;

uint16_t le(int i) {
  return buf[i] | (uint16_t(buf[i+1]) << 8);
}

void discardBytes(int n) {
  used -= n;
  memmove(buf, buf+n, used);
}

bool checksumOK() {
  uint16_t cs = 0x55AA ^ le(2) ^ le(4) ^ le(6);
  for (int i=0, p=10; i<buf[3]; i++, p+=3) {
    cs ^= buf[p];
    cs ^= le(p+1);
  }
  return cs == le(8);
}


void newTurn(uint32_t t) {
  uint32_t dt=t-firstTime;
  if(started && dt>=40000 && dt<=1000000 && bins>0){
    frame.seq++;
    frame.dt=dt;
    frame.count=samples;
    frame.bad=hdr+csBad3+gapOK+angleBad+overflowCount;
    frame.extra=extra1;
    for(int k=0;k<N;k++) frame.mm[k]=isfinite(distances[k])?lroundf(distances[k]*1000):0;
    xQueueOverwrite(frames,&frame);

  }
  firstTime=t;
  started=true;
  samples=valid=bins=0;
  hdr=csBad3=gapOK=angleBad=overflowCount=extra1=0;
  for(int k=0;k<N;k++) distances[k]=INFINITY;
}
void decodeFrame() {
  float a=(le(4)>>1)/64.0f;
  float b=(le(6)>>1)/64.0f;
  if (previous>270 && a<90) newTurn(micros());
  previous=a;
  if (!started) return;

  float span=b-a;
  if (span<0) span+=360;
  int count=buf[3];
  for (int i=0; i<count; i++) {
    samples++;
    float m=(le(11+3*i) & 0xFFFC)/4000.0f;
    if (m<0.10f || m>8.0f) continue;
    valid++;
    float angle=a;
    if (count>1) angle+=span*i/(count-1);
    int k=(N-(int)lroundf(angle*N/360.0f)%N)%N;
    if (isinf(distances[k])) bins++;
    if (m<distances[k]) distances[k]=m;
  }
}

void feedByte(uint8_t c) {
  if (used >= (int)sizeof(buf)) {
    overflowCount++;
    used=0;
  }
  buf[used++]=c;
  while (used>=2) {
    if (le(0)!=0x55AA) {
      discardBytes(1);
      continue;
    }
    if (used<10) return;
    if (!buf[3] || !(buf[4]&1) || !(buf[6]&1)) {
      hdr++;
      discardBytes(1);
      continue;
    }

    int len=10+3*buf[3];
    if (used<len+2) return;
    if (!checksumOK()) {
      csBad3++;
      discardBytes(1);
      continue;
    }
    if ((le(4)>>1)>=360*64 || (le(6)>>1)>=360*64) {
      angleBad++;
      discardBytes(len);
      continue;
    }

    // Cho phep 1 byte xen giua khi xac nhan du AA 55.
    int skip=0;
    if (le(len)!=0x55AA) {
      if (used<len+3) return;
      if (le(len+1)!=0x55AA) {
        gapOK++;
        discardBytes(len);
        continue;
      }
      skip=1;
      extra1++;
    }


    decodeFrame();
    discardBytes(len+skip);
  }
}


void lidarReader(void*) {
  for(;;){
    for(int i=0;i<512 && Serial2.available();i++){
      int b=Serial2.read();
      if(b>=0) feedByte((uint8_t)b);
    }
    vTaskDelay(1);
  }
}

// Ubuntu sends LIDAR_SUBSCRIBE once per second. ESP learns its actual IP.
void lidarSender(void*) {
  bool active=false, subscribed=false;
  IPAddress peer;
  uint16_t peerPort=0;
  uint32_t lastSubscribe=0, lastLog=0, lastRetry=0;
  unsigned sent=0,errors=0;
  for(;;){
    uint32_t now=millis();
    if(!active && (now-lastRetry>=1000 || lastRetry==0)){
      lastRetry=now;
      active=lidarUDP.begin(LIDAR_PORT)!=0;
    }
    if(active){
      int len=lidarUDP.parsePacket();
      if(len>0){
        char cmd[32];
        int got=lidarUDP.read((uint8_t*)cmd,sizeof(cmd)-1);
        if(got==15 && len==15 && memcmp(cmd,"LIDAR_SUBSCRIBE",15)==0){
          peer=lidarUDP.remoteIP();
          peerPort=lidarUDP.remotePort();
          lastSubscribe=now;
          subscribed=true;
        }
        while(lidarUDP.available())lidarUDP.read();
      }
      if(subscribed && now-lastSubscribe>3500)subscribed=false;
      if(xQueueReceive(frames,&tx,0)==pdTRUE && subscribed){
        packScan(tx,wire);
        bool ok=lidarUDP.beginPacket(peer,peerPort);
        if(ok){
          size_t written=lidarUDP.write(wire,sizeof(wire));
          int ended=lidarUDP.endPacket();
          ok=written==sizeof(wire) && ended;
        }
        if(ok)sent++;
        else errors++;
      }
    }
    if(now-lastLog>=1000){
      Serial.printf("LiDAR subscribed=%d sent=%u errors=%u seq=%lu\n",
          subscribed,sent,errors,(unsigned long)tx.seq);
      sent=errors=0;lastLog=now;
    }
    vTaskDelay(pdMS_TO_TICKS(5) ? pdMS_TO_TICKS(5) : 1);
  }
}
bool startLidar(){
  Serial2.setRxBufferSize(16384);
  Serial2.begin(115200,SERIAL_8N1,RX_PIN,-1);
  frames=xQueueCreate(1,sizeof(LidarFrame));
  frame.boot=esp_random();
  if(!frames)return false;
  if(xTaskCreate(lidarReader,"lidar_rx",4096,nullptr,2,nullptr)!=pdPASS)return false;
  return xTaskCreate(lidarSender,"lidar_udp",4096,nullptr,1,nullptr)==pdPASS;
}


// ========== ROS 1 ODOM + CMD_VEL (independent from LiDAR UDP) ==========
// All vehicle state and nav UDP operations run on the Arduino loop.
// The independent motorGuardTask still cuts motor direction pins if loop stalls.
// Subscriber: 16 bytes [magic SUB5, client id, allow_drive, crc32].
// Odom: 56 bytes [magic ODM5, boot, client, seq, sample_ms, token, flags,
//                 x,y,yaw,v,w (IEEE float32 LE), reserved, crc32].
// Cmd: 36 bytes [magic CMD5, boot, client, token, cmd_seq, echoed sample_ms,
//                v,w (float32 LE), crc32]. Only current owner/arm token accepted.
constexpr uint16_t NAV_PORT=11415;
constexpr uint32_t MAGIC_SUB=0x37425553, MAGIC_ODOM=0x374d444f, MAGIC_CMD=0x37444d43;
WiFiUDP navUDP;
IPAddress navPeer;
uint16_t navPeerPort=0;
uint32_t navClient=0, navLastSub=0, navSeq=0, navBoot=0, navRetryAt=0;
bool navActive=false, navSubscribed=false, navDriveAllowed=false;
bool navPeerReady(uint32_t now){
  return navActive && navSubscribed && now-navLastSub<ROS_PEER_TIMEOUT;
}
uint32_t get32(const uint8_t* p){
  return (uint32_t)p[0] | ((uint32_t)p[1]<<8) |
         ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}
float getFloat32(const uint8_t* p){
  uint32_t u=get32(p); float v; memcpy(&v,&u,4); return v;
}
void putFloat32(uint8_t* p,float v){
  uint32_t u; memcpy(&u,&v,4); put32(p,u);
}
bool newerSeq(uint32_t seq,uint32_t previous){
  uint32_t delta=seq-previous;
  return delta>0 && delta<0x80000000u;
}
void handleRosEnable(){
  if(!robotReady() || !navPeerReady(millis()) || !navDriveAllowed){
    server.send(409,"text/plain","Dung xe va chay ROS bridge voi allow_drive truoc");
    return;
  }
  stopRobot();
  rosMode=true;
  RUN=true; // Lock out manual and waypoints while ROS is enabled.
  rosToken=esp_random(); if(!rosToken)rosToken=1;
  rosHasCmd=false;
  startTime=millis();
  status="ROS - CHO LENH MOI";
  server.send(200,"text/plain","ROS enabled; waiting for fresh cmd_vel");
}
void applyNavCommand(const uint8_t* p,uint32_t now){
  if(!rosMode || !RUN || !navPeerReady(now) || !navDriveAllowed ||
     motorTripped() || get32(p+4)!=navBoot || get32(p+8)!=navClient ||
     get32(p+12)!=rosToken || !rosToken)return;
  uint32_t seq=get32(p+16);
  // ESP clock is echoed by bridge: reject delayed commands even after HTTP stalls.
  if(now-get32(p+20)>250 || (rosHasCmd && !newerSeq(seq,rosCmdSeq)))return;
  if(rosMoving && now-lastRosCmd>=ROS_CMD_TIMEOUT){
    stopRobot();status="ROS TIMEOUT - STOP";return;
  }
  float v=getFloat32(p+24),w=getFloat32(p+28);
  if(!isfinite(v)||!isfinite(w)){
    stopRobot();status="ROS LENH LOI";return;
  }
  rosHasCmd=true;rosCmdSeq=seq;lastRosCmd=now;
  v=constrain(v,-ROS_MAX_V,ROS_MAX_V);
  w=constrain(w,-ROS_MAX_W,ROS_MAX_W);
  if(fabs(v)<0.001f && fabs(w)<0.005f){
    disarmMotor();stopMotors();rosMoving=false;status="ROS - DUNG";
    return;
  }
  // Differential drive, m/s and rad/s -> wheel RPM.
  float left=(v-w*L*0.5f)*60.0f/C;
  float right=(v+w*L*0.5f)*60.0f/C;
  float peak=fmaxf(fabsf(left),fabsf(right));
  if(peak>ROS_MAX_RPM){left*=ROS_MAX_RPM/peak;right*=ROS_MAX_RPM/peak;}
  desiredL=left;desiredR=right;
  if(!rosMoving)armMotor(ROS_CMD_TIMEOUT);
  else refreshMotor(ROS_CMD_TIMEOUT);
  rosMoving=true;status="ROS - CMD_VEL";
}
// SECDED: positions 1..8 stored MSB first; high nibble first.
uint8_t hamEncode(uint8_t n){
  uint8_t a=(n>>3)&1,b=(n>>2)&1,c=(n>>1)&1,d=n&1;
  uint8_t q=((a^b^d)<<7)|((a^c^d)<<6)|(a<<5)|((b^c^d)<<4)|(b<<3)|(c<<2)|(d<<1);
  return q|(__builtin_popcount((unsigned)q)&1);
}
bool hamDecode(uint8_t q,uint8_t &n){
  unsigned syn=0; for(unsigned i=1;i<=7;i++) if(q&(1u<<(8-i))) syn^=i;
  bool odd=__builtin_popcount((unsigned)q)&1;
  if(syn && !odd)return false;
  if(odd)q^=1u<<(8-(syn?syn:8));
  n=((q>>2)&8)|((q>>1)&7); return true;
}
void hamPack(const uint8_t* p,uint8_t* wire,size_t n){
  for(size_t i=0;i<n;i++){wire[2*i]=hamEncode(p[i]>>4);wire[2*i+1]=hamEncode(p[i]&15);}
}
bool hamUnpack(const uint8_t* wire,uint8_t* p,size_t n){
  for(size_t i=0;i<n;i++){uint8_t a,b;if(!hamDecode(wire[2*i],a)||!hamDecode(wire[2*i+1],b))return false;p[i]=(a<<4)|b;}return true;
}

void serviceNav(uint32_t now){
  if(!navActive){
    if(now-navRetryAt<1000)return;
    navRetryAt=now;navActive=navUDP.begin(NAV_PORT)!=0;
    if(!navActive)return;
  }
  if(navSubscribed && !navPeerReady(now)){
    navSubscribed=false;navDriveAllowed=false;
    if(rosMode){stopRobot();status="ROS MAT BRIDGE";}
  }
  // Bound work per iteration so UDP can't starve the motor control loop.
  for(int i=0;i<8;i++){
    int len=navUDP.parsePacket();if(len<=0)break;
    IPAddress ip=navUDP.remoteIP();uint16_t port=navUDP.remotePort();
    uint8_t p[36], encoded[72];int got=navUDP.read(encoded,sizeof(encoded));
    while(navUDP.available())navUDP.read();
    if(got!=len || (len!=32 && len!=72))continue;
    len/=2;
    if(!hamUnpack(encoded,p,len) || checksum32(p,len-4)!=get32(p+len-4))continue;
    if(len==16 && get32(p)==MAGIC_SUB && get32(p+4)!=0 && get32(p+8)<=1){
      uint32_t client=get32(p+4);bool allow=get32(p+8)==1;
      bool same=navSubscribed && ip==navPeer && port==navPeerPort && client==navClient;
      // Never transfer active control to another client without stopping.
      if(rosMode && (!same || !allow)){
        stopRobot();status="ROS BRIDGE THAY DOI - STOP";
      }
      // One subscriber at a time; a new one may take over after lease expiry.
      if(navPeerReady(now) && !same)continue;
      navPeer=ip;navPeerPort=port;navClient=client;
      navSubscribed=true;navLastSub=now;navDriveAllowed=allow;
    }else if(len==36 && get32(p)==MAGIC_CMD && ip==navPeer && port==navPeerPort){
      applyNavCommand(p,now);
    }
  }
}
void packOdom(uint8_t* p){
  memset(p,0,64);
  put32(p,MAGIC_ODOM);put32(p+4,navBoot);put32(p+8,navClient);
  put32(p+12,++navSeq);put32(p+16,odomStampMs);
  put32(p+20,rosMode?rosToken:0);
  put32(p+24,(rosMode?1u:0u)|(rosMoving?2u:0u));
  putFloat32(p+28,odomX);putFloat32(p+32,odomY);putFloat32(p+36,odomYaw);
  putFloat32(p+40,odomV);putFloat32(p+44,odomW);
  putFloat32(p+52,rpmL);putFloat32(p+56,rpmR);
  put32(p+60,checksum32(p,60));
}
void publishNav(uint32_t now){
  if(!navPeerReady(now))return;
  uint8_t p[64], encoded[128];packOdom(p);hamPack(p,encoded,64);
  if(navUDP.beginPacket(navPeer,navPeerPort)){
    navUDP.write(encoded,sizeof(encoded)); navUDP.endPacket();
  }
}

// ========== SETUP ==========


void setup() {

  Serial.begin(115200);

  pinMode(ENA,OUTPUT);
  pinMode(IN1,OUTPUT);
  pinMode(IN2,OUTPUT);

  pinMode(ENB,OUTPUT);
  pinMode(IN3,OUTPUT);
  pinMode(IN4,OUTPUT);

  pinMode(ENC_L_A,INPUT);
  pinMode(ENC_L_B,INPUT);

  pinMode(ENC_R_A,INPUT);
  pinMode(ENC_R_B,INPUT);

  stopRobot();
  if(xTaskCreate(motorGuardTask,"motor_guard",2048,nullptr,3,nullptr)!=pdPASS){
    Serial.println("Motor guard task failed");
    while(true)delay(1000);
  }

  attachInterrupt(
    digitalPinToInterrupt(ENC_L_A),
    encoderL,RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(ENC_R_A),
    encoderR,RISING
  );

  prefsOK=prefs.begin("wheeltrim",false);
  if(prefsOK){
    float a=prefs.getFloat("left",0), b=prefs.getFloat("right",0);
    trimL=isfinite(a)?constrain(a,-5.0f,5.0f):0;
    trimR=isfinite(b)?constrain(b,-5.0f,5.0f):0;
  }
  server.on("/trim",HTTP_POST,[](){
    float a,b;
    if(!server.hasArg("l") || !server.hasArg("r") ||
       !parseNumber(server.arg("l"),a) || !parseNumber(server.arg("r"),b) ||
       fabs(a)>5 || fabs(b)>5){
      server.send(400,"text/plain","Gia tri khong hop le");return;
    }
    trimL=a;trimR=b;
    server.send(200,"text/plain","Da ap dung");
  });
  server.on("/saveTrim",HTTP_POST,[](){
    if(!robotReady()){server.send(409,"text/plain","Dung xe truoc khi luu");return;}
    if(!prefsOK){server.send(500,"text/plain","Loi bo nho");return;}
    size_t a=prefs.putFloat("left",trimL), b=prefs.putFloat("right",trimR);
    server.send(a==4 && b==4?200:500,"text/plain",a==4 && b==4?"Da luu":"Loi luu");
  });
  WiFi.mode(WIFI_AP);

  IPAddress apIP(192,168,4,1);
  if(!WiFi.softAPConfig(apIP,apIP,IPAddress(255,255,255,0)) ||
     !WiFi.softAP(ssid,password)){
    Serial.println("WiFi AP failed"); while(true)delay(1000);
  }
  WiFi.setSleep(false);
  if(!startLidar())Serial.println("LiDAR task failed");
  navBoot=esp_random();
  navActive=navUDP.begin(NAV_PORT)!=0;
  navRetryAt=millis();

  Serial.println("ROBOT HUMG V5.7 HAMMING");

  Serial.print("IP: ");

  Serial.println(WiFi.softAPIP());

  server.on("/",HTTP_GET,[](){

    server.send_P(
      200,
      "text/html; charset=UTF-8",
      webpage
    );
  });

  server.on("/manual",HTTP_POST,handleManual);
  server.on("/ros_enable",HTTP_POST,handleRosEnable);

  server.on(
    "/start",HTTP_POST,handleStart
  );

  server.on(
    "/add",HTTP_POST,handleAdd
  );

  server.on(
    "/mission",HTTP_POST,handleMission
  );

  server.on(
    "/square",HTTP_POST,handleSquare
  );

  server.on("/home",HTTP_POST,[](){

    startSingle(0,0);
  });

  server.on("/clear",HTTP_POST,[](){

    if(RUN) {

      server.send(
        409,"text/plain",
        "Robot dang chay"
      );

      return;
    }

    pointCount=0;
    currentPoint=0;
    completedPoints=0;

    server.send(
      200,"text/plain",
      "Da xoa waypoint"
    );
  });

  server.on("/stop",HTTP_POST,[](){

    stopRobot();

    server.send(
      200,"text/plain",
      "Da dung robot"
    );
  });

  server.on("/reset",HTTP_POST,[](){

    if(!robotReady()) {

      server.send(
        409,"text/plain",
        "Dung robot truoc khi reset"
      );

      return;
    }

    resetRobot();

    missionStartX=0;
    missionStartY=0;

    server.send(
      200,"text/plain",
      "Da reset toa do"
    );
  });

  server.on(
    "/data",HTTP_GET,sendData
  );

  server.begin();

  lastControl=millis();

  status="SAN SANG";
}

// ========== LOOP ==========

void loop() {

  server.handleClient();

  unsigned long now=millis();

  // Bao ve mat ket noi
  if(motorTripped()){
    stopRobot();
    clearMotorTrip();
    status="MAT KET NOI - MOTOR STOP";
  }
  if(RUN && manualMode && now-lastManual>=MANUAL_TIMEOUT){
    stopRobot(); status="THA NUT / MAT KET NOI";
  }

  if(rosMode && (!navPeerReady(now) ||
                 (rosMoving && now-lastRosCmd>=ROS_CMD_TIMEOUT))){
    stopRobot();status="ROS TIMEOUT - STOP";
  }
  if(RUN) {

    if((!manualMode && !rosMode && now-lastContact>2000) ||
       WiFi.softAPgetStationNum()==0) {

      stopRobot();

      status="MAT KET NOI";

    }else if(!rosMode && now-startTime>MAX_RUN_TIME){

      stopRobot();

      status="TIMEOUT";
    }
  }

  serviceNav(now);
  now=millis();

  // Chu ky dieu khien

  if(now-lastControl>=CONTROL_INTERVAL) {

    float dt=(now-lastControl)/1000.0;

    lastControl=now;

    updateOdometry(dt);

    if(RUN) {

      if(!manualMode && !rosMode) autonomous();

      if(RUN && !waitingNext && (!rosMode || rosMoving)) {

        motorControl(dt);
      }
    }
    publishNav(millis());
  }

  delay(1);
}