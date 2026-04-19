#include <Wire.h>
#include <TinyGPS++.h>
#include <SoftwareSerial.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <Adafruit_PWMServoDriver.h>

/*
  Strictly accurate ESP8266 wiring plan for this sketch:

  1. Four-servo robotic arm:
     Use a PCA9685 servo driver because direct 4-servo drive is not the best-compatible choice on ESP8266.
     ESP8266 D1(GPIO5)  -> PCA9685 SCL
     ESP8266 D2(GPIO4)  -> PCA9685 SDA
     PCA9685 VCC        -> 3.3V
     PCA9685 GND        -> GND
     PCA9685 V+         -> External 5V servo supply
     Servo channels:
       CH0 = Base
       CH1 = Shoulder
       CH2 = Elbow
       CH3 = Gripper

  2. Motor control:
     Driver assumed: L298N or compatible dual H-bridge.
     Keep ENA and ENB jumpers installed for fixed full-speed drive.
     ESP8266 D5(GPIO14) -> IN1
     ESP8266 D6(GPIO12) -> IN2
     ESP8266 D7(GPIO13) -> IN3
     ESP8266 D0(GPIO16) -> IN4

  3. Ultrasonic safe distance sensor:
     Best-compatible on this ESP8266 sketch uses single-pin mode on D4(GPIO2).
     Use HC-SR04P (3.3V version) or level-shift/divide the echo safely for ESP8266.
     Tie TRIG and ECHO together through a 2.2k resistor, then connect that node to D4.

  4. IR nearest-object sensor:
     This sketch expects an analog IR sensor on A0.
     If your module only has digital OUT, use an external GPIO expander or change the hardware plan.

  5. GPS module NEO-6M:
     GPS TX -> ESP8266 D3(GPIO0) RX-only software serial input
     GPS RX is not required for this sketch
     ESP8266 D8(GPIO15) is reserved only as the unused software-serial TX pin in code, so leave it unconnected
     GPS VCC -> 3.3V or board-supported regulated supply
     GPS GND -> GND
*/

const char* WIFI_SSID = "dharshan";
const char* WIFI_PASSWORD = "12345678";

const uint8_t PIN_MOTOR_IN1 = D5;
const uint8_t PIN_MOTOR_IN2 = D6;
const uint8_t PIN_MOTOR_IN3 = D7;
const uint8_t PIN_MOTOR_IN4 = D0;
const uint8_t PIN_GPS_RX = D3;
const uint8_t PIN_ULTRASONIC_IO = D4;
const uint8_t PIN_IR_ANALOG = A0;
const uint8_t PIN_I2C_SDA = D2;
const uint8_t PIN_I2C_SCL = D1;

const uint8_t SERVO_BASE_CH = 0;
const uint8_t SERVO_SHOULDER_CH = 1;
const uint8_t SERVO_ELBOW_CH = 2;
const uint8_t SERVO_GRIPPER_CH = 3;

const int SERVO_MIN_DEG = 0;
const int SERVO_MAX_DEG = 180;
const int SERVO_PULSE_MIN = 120;
const int SERVO_PULSE_MAX = 530;

const float SAFE_DISTANCE_CM = 20.0f;
const int IR_BLOCK_THRESHOLD = 450;

TinyGPSPlus gps;
SoftwareSerial gpsSerial(PIN_GPS_RX, D8);  // D8 is unused as TX here; do not wire it to the GPS
ESP8266WebServer server(80);
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

double latitude = 0.0;
double longitude = 0.0;
String latStr = "0.000000";
String lngStr = "0.000000";
String dateStr = "";
String timeStr = "";
bool manualGpsOverride = false;
double manualLatitude = 0.0;
double manualLongitude = 0.0;

int servoAngles[4] = {90, 90, 90, 45};
int moveX = 0;
int moveY = 0;

float ultrasonicDistanceCm = -1.0f;
int irAnalogValue = 0;
bool safetyBlocked = false;

unsigned long lastSensorSampleMs = 0;

const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>ROVER MASTER DASHBOARD</title>
  <link
    rel="stylesheet"
    href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"
    integrity="sha256-p4NxAoJBhIIN+hmNHrzRCf9tD/miZyoHS5obTRR9BMY="
    crossorigin=""
  >
  <style>
    :root {
      --bg: #0b1220;
      --topbar: #121b30;
      --card: #1a2b52;
      --text: #ffffff;
      --muted: #92a6d8;
      --line: rgba(159, 194, 255, 0.16);
      --cyan: #3de3ff;
      --teal: #6dffcf;
      --red: #ff667d;
      --shadow: 0 22px 55px rgba(0, 0, 0, 0.28);
      --radius: 12px;
      --topbar-height: 84px;
    }

    * { box-sizing: border-box; }
    html { scroll-behavior: smooth; }

    body {
      margin: 0;
      min-height: 100vh;
      color: var(--text);
      font-family: "Trebuchet MS", "Segoe UI", sans-serif;
      background:
        radial-gradient(circle at 10% 10%, rgba(61, 227, 255, 0.12), transparent 24%),
        radial-gradient(circle at 88% 18%, rgba(109, 255, 207, 0.1), transparent 22%),
        linear-gradient(180deg, #10182a 0%, #0b1220 45%, #08101b 100%);
      padding: calc(var(--topbar-height) + 18px) 12px 28px;
      overflow-x: hidden;
    }

    body::before {
      content: "";
      position: fixed;
      inset: 0;
      pointer-events: none;
      background:
        linear-gradient(rgba(255, 255, 255, 0.025) 1px, transparent 1px),
        linear-gradient(90deg, rgba(255, 255, 255, 0.025) 1px, transparent 1px);
      background-size: 26px 26px;
      opacity: 0.28;
    }

    .topbar {
      position: fixed;
      top: 0;
      left: 0;
      right: 0;
      z-index: 999;
      min-height: var(--topbar-height);
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 12px;
      padding: 16px 18px;
      background: rgba(18, 27, 48, 0.95);
      border-bottom: 1px solid rgba(255, 255, 255, 0.08);
      backdrop-filter: blur(12px);
      box-shadow: 0 16px 32px rgba(0, 0, 0, 0.28);
    }

    .brand h1 {
      margin: 0;
      font-size: clamp(1rem, 4vw, 1.55rem);
      letter-spacing: 0.08em;
      text-transform: uppercase;
    }

    .brand p {
      margin: 6px 0 0;
      font-size: 0.84rem;
      color: var(--muted);
    }

    .status-badge {
      display: inline-flex;
      align-items: center;
      gap: 8px;
      border: 1px solid rgba(109, 255, 207, 0.22);
      background: rgba(109, 255, 207, 0.08);
      color: var(--text);
      padding: 10px 14px;
      border-radius: 999px;
      font-size: 0.82rem;
      white-space: nowrap;
    }

    .status-dot {
      width: 10px;
      height: 10px;
      border-radius: 50%;
      background: var(--teal);
      box-shadow: 0 0 12px rgba(109, 255, 207, 0.9);
    }

    .dashboard {
      width: min(1220px, 100%);
      margin: 0 auto;
      display: grid;
      gap: 16px;
    }

    .card {
      position: relative;
      overflow: hidden;
      background: linear-gradient(180deg, rgba(34, 58, 111, 0.95), rgba(26, 43, 82, 0.98));
      border: 1px solid var(--line);
      border-radius: var(--radius);
      box-shadow: var(--shadow);
      padding: 16px;
      transition: transform 0.25s ease, border-color 0.25s ease, box-shadow 0.25s ease;
    }

    .card::before {
      content: "";
      position: absolute;
      inset: 0;
      background: linear-gradient(135deg, rgba(61, 227, 255, 0.07), transparent 38%);
      pointer-events: none;
    }

    .card:hover {
      transform: translateY(-2px);
      border-color: rgba(61, 227, 255, 0.3);
      box-shadow: 0 26px 56px rgba(0, 0, 0, 0.34);
    }

    .card-head {
      display: flex;
      justify-content: space-between;
      align-items: flex-start;
      gap: 12px;
      margin-bottom: 16px;
    }

    .card-head h2 {
      margin: 0;
      font-size: 1.08rem;
    }

    .card-head p {
      margin: 6px 0 0;
      color: var(--muted);
      font-size: 0.85rem;
    }

    .mini-chip {
      border-radius: 999px;
      padding: 8px 12px;
      font-size: 0.78rem;
      color: var(--cyan);
      background: rgba(61, 227, 255, 0.08);
      border: 1px solid rgba(61, 227, 255, 0.18);
      white-space: nowrap;
    }

    .gps-grid,
    .control-grid,
    .arm-grid,
    .sensor-grid {
      display: grid;
      gap: 16px;
    }

    #map {
      width: 100%;
      min-height: 300px;
      border-radius: 12px;
      border: 1px solid rgba(255, 255, 255, 0.08);
      overflow: hidden;
      background: #08101b;
    }

    .stat-grid,
    .xy-grid,
    .sensor-stats {
      display: grid;
      gap: 12px;
      grid-template-columns: repeat(2, minmax(0, 1fr));
    }

    .panel {
      background: rgba(9, 16, 31, 0.34);
      border: 1px solid rgba(255, 255, 255, 0.08);
      border-radius: 12px;
      padding: 12px;
    }

    .panel .label {
      display: block;
      margin-bottom: 6px;
      font-size: 0.75rem;
      color: var(--muted);
      text-transform: uppercase;
      letter-spacing: 0.06em;
    }

    .panel strong {
      font-size: 1rem;
      letter-spacing: 0.03em;
    }

    .btn-row {
      display: flex;
      flex-wrap: wrap;
      gap: 10px;
    }

    button {
      border: none;
      border-radius: 12px;
      padding: 12px 16px;
      color: var(--text);
      background: linear-gradient(135deg, rgba(61, 227, 255, 0.28), rgba(109, 255, 207, 0.22));
      font-weight: 700;
      letter-spacing: 0.03em;
      cursor: pointer;
      min-height: 48px;
      touch-action: manipulation;
      box-shadow: 0 10px 18px rgba(0, 0, 0, 0.2);
      transition: transform 0.18s ease, box-shadow 0.18s ease, filter 0.18s ease;
    }

    button:hover,
    button:focus-visible {
      transform: translateY(-1px);
      box-shadow: 0 14px 24px rgba(0, 0, 0, 0.28);
      filter: brightness(1.06);
      outline: none;
    }

    button:active { transform: scale(0.98); }
    .btn-stop { background: linear-gradient(135deg, rgba(255, 102, 125, 0.24), rgba(255, 209, 102, 0.18)); }
    .btn-open { background: linear-gradient(135deg, rgba(109, 255, 207, 0.28), rgba(61, 227, 255, 0.18)); }

    .dpad {
      display: grid;
      grid-template-columns: repeat(3, minmax(76px, 1fr));
      justify-items: center;
      gap: 12px;
      max-width: 340px;
      margin: 0 auto;
    }

    .dir-btn {
      width: 100%;
      aspect-ratio: 1 / 1;
      font-size: 1.6rem;
      border-radius: 20px;
      background: linear-gradient(145deg, rgba(61, 227, 255, 0.24), rgba(38, 66, 128, 0.8));
    }

    .dir-up { grid-column: 2; }
    .dir-left { grid-column: 1; grid-row: 2; }
    .dir-stop { grid-column: 2; grid-row: 2; font-size: 0.95rem; background: linear-gradient(145deg, rgba(255, 102, 125, 0.22), rgba(38, 66, 128, 0.8)); }
    .dir-right { grid-column: 3; grid-row: 2; }
    .dir-down { grid-column: 2; grid-row: 3; }

    .log-box {
      min-height: 58px;
      display: flex;
      align-items: center;
      color: var(--muted);
      background: rgba(5, 12, 25, 0.5);
      border: 1px solid rgba(255, 255, 255, 0.08);
      border-radius: 12px;
      padding: 12px 14px;
      font-size: 0.9rem;
    }

    .servo-stack { display: grid; gap: 12px; }

    .servo-card {
      background: rgba(9, 16, 31, 0.34);
      border: 1px solid rgba(255, 255, 255, 0.08);
      border-radius: 12px;
      padding: 12px;
    }

    .servo-line {
      display: flex;
      justify-content: space-between;
      align-items: center;
      gap: 12px;
      margin-bottom: 10px;
    }

    .servo-line span:last-child {
      color: var(--cyan);
      font-weight: 700;
    }

    input[type="range"] {
      width: 100%;
      -webkit-appearance: none;
      appearance: none;
      height: 8px;
      border-radius: 999px;
      background: linear-gradient(90deg, var(--cyan), var(--teal));
      outline: none;
    }

    input[type="range"]::-webkit-slider-thumb {
      -webkit-appearance: none;
      appearance: none;
      width: 20px;
      height: 20px;
      border-radius: 50%;
      background: #08101b;
      border: 2px solid #e7fbff;
      box-shadow: 0 0 0 4px rgba(61, 227, 255, 0.14);
      cursor: pointer;
    }

    .safety-good { color: var(--teal); }
    .safety-bad { color: var(--red); }

    @media (min-width: 760px) {
      .dashboard { grid-template-columns: 1.15fr 0.85fr; }
      .gps-card { grid-column: 1 / -1; }
      .gps-grid { grid-template-columns: 1.25fr 0.75fr; align-items: start; }
      .sensor-card { grid-column: 1 / -1; }
      .sensor-grid { grid-template-columns: repeat(4, minmax(0, 1fr)); }
    }

    @media (max-width: 620px) {
      body { padding-top: 112px; }
      .topbar { align-items: flex-start; flex-direction: column; }
      .stat-grid, .xy-grid, .sensor-stats { grid-template-columns: 1fr; }
      .btn-row button { flex: 1 1 100%; }
    }
  </style>
</head>
<body>
  <header class="topbar">
    <div class="brand">
      <h1>ROVER MASTER DASHBOARD</h1>
      <p>ESP8266 live control panel for GPS, motors, robotic arm, and obstacle safety</p>
    </div>
    <div class="status-badge">
      <span class="status-dot"></span>
      <span id="systemStatus">Connected</span>
    </div>
  </header>

  <main class="dashboard">
    <section class="card gps-card">
      <div class="card-head">
        <div>
          <h2>Live GPS</h2>
          <p>Real module location from NEO-6M, refreshed every 2 seconds from the ESP8266.</p>
        </div>
        <div class="mini-chip" id="gpsModeLabel">GPS LIVE</div>
      </div>

      <div class="gps-grid">
        <div id="map" aria-label="Interactive GPS map"></div>

        <div>
          <div class="stat-grid">
            <div class="panel">
              <span class="label">Latitude</span>
              <strong id="latValue">0.000000</strong>
            </div>
            <div class="panel">
              <span class="label">Longitude</span>
              <strong id="lngValue">0.000000</strong>
            </div>
            <div class="panel">
              <span class="label">Date</span>
              <strong id="gpsDate">-</strong>
            </div>
            <div class="panel">
              <span class="label">Time (IST)</span>
              <strong id="gpsTime">-</strong>
            </div>
            <div class="panel">
              <span class="label">Satellites</span>
              <strong id="satCount">0</strong>
            </div>
            <div class="panel">
              <span class="label">Speed km/h</span>
              <strong id="gpsSpeed">0.0</strong>
            </div>
          </div>
          <div class="stat-grid" style="margin-top: 14px;">
            <div class="panel">
              <span class="label">Manual Latitude</span>
              <input type="number" id="manualLat" step="0.000001" value="0.000000" style="width:100%;margin-top:8px;padding:10px 12px;border-radius:10px;border:1px solid rgba(255,255,255,0.08);background:#08101b;color:#fff;">
            </div>
            <div class="panel">
              <span class="label">Manual Longitude</span>
              <input type="number" id="manualLng" step="0.000001" value="0.000000" style="width:100%;margin-top:8px;padding:10px 12px;border-radius:10px;border:1px solid rgba(255,255,255,0.08);background:#08101b;color:#fff;">
            </div>
          </div>
          <div class="btn-row" style="margin-top: 14px;">
            <button id="applyManualGps">Apply Manual GPS</button>
            <button id="useLiveGps">Use Live GPS</button>
          </div>
          <div class="log-box" id="gpsLog" style="margin-top: 14px;">Waiting for GPS fix...</div>
        </div>
      </div>
    </section>

    <section class="card sensor-card">
      <div class="card-head">
        <div>
          <h2>Sensor Safety</h2>
          <p>The ESP8266 samples ultrasonic distance and IR proximity, then blocks the rover if the obstacle is too near.</p>
        </div>
        <div class="mini-chip" id="safetyChip">SAFE</div>
      </div>
      <div class="sensor-stats">
        <div class="panel">
          <span class="label">Ultrasonic cm</span>
          <strong id="distanceValue">0.0</strong>
        </div>
        <div class="panel">
          <span class="label">IR analog</span>
          <strong id="irValue">0</strong>
        </div>
        <div class="panel">
          <span class="label">Safe threshold</span>
          <strong id="safeThreshold">20 cm</strong>
        </div>
        <div class="panel">
          <span class="label">Safety status</span>
          <strong id="safetyText" class="safety-good">CLEAR</strong>
        </div>
      </div>
    </section>

    <section class="card">
      <div class="card-head">
        <div>
          <h2>Motor Control</h2>
          <p>Website sends X and Y commands. ESP8266 converts them into motor-driver signals.</p>
        </div>
        <div class="mini-chip">/move</div>
      </div>

      <div class="control-grid">
        <div class="dpad">
          <button class="dir-btn dir-up" data-x="0" data-y="1" aria-label="Forward">▲</button>
          <button class="dir-btn dir-left" data-x="-1" data-y="0" aria-label="Left">◀</button>
          <button class="dir-btn dir-stop" id="stopMove" aria-label="Stop">STOP</button>
          <button class="dir-btn dir-right" data-x="1" data-y="0" aria-label="Right">▶</button>
          <button class="dir-btn dir-down" data-x="0" data-y="-1" aria-label="Backward">▼</button>
        </div>

        <div class="xy-grid" style="margin-top: 16px;">
          <div class="panel">
            <span class="label">X Value</span>
            <strong id="xValue">0</strong>
          </div>
          <div class="panel">
            <span class="label">Y Value</span>
            <strong id="yValue">0</strong>
          </div>
        </div>

        <div class="log-box" id="moveLog" style="margin-top: 14px;">Movement control standing by.</div>
      </div>
    </section>

    <section class="card">
      <div class="card-head">
        <div>
          <h2>Robotic Arm</h2>
          <p>Each website change updates the PCA9685 servo driver, which moves the physical robotic arm.</p>
        </div>
        <div class="mini-chip">/arm</div>
      </div>

      <div class="arm-grid">
        <div class="servo-stack">
          <div class="servo-card">
            <div class="servo-line">
              <span>Base</span>
              <span id="baseOutput">90 deg</span>
            </div>
            <input type="range" id="baseSlider" min="0" max="180" value="90" data-servo="base">
          </div>

          <div class="servo-card">
            <div class="servo-line">
              <span>Shoulder</span>
              <span id="shoulderOutput">90 deg</span>
            </div>
            <input type="range" id="shoulderSlider" min="0" max="180" value="90" data-servo="shoulder">
          </div>

          <div class="servo-card">
            <div class="servo-line">
              <span>Elbow</span>
              <span id="elbowOutput">90 deg</span>
            </div>
            <input type="range" id="elbowSlider" min="0" max="180" value="90" data-servo="elbow">
          </div>

          <div class="servo-card">
            <div class="servo-line">
              <span>Gripper</span>
              <span id="gripperOutput">45 deg</span>
            </div>
            <input type="range" id="gripperSlider" min="0" max="180" value="45" data-servo="gripper">
          </div>
        </div>

        <div class="btn-row" style="margin-top: 16px;">
          <button id="openGrip" class="btn-open">Open Grip</button>
          <button id="closeGrip" class="btn-stop">Close Grip</button>
        </div>

        <div class="log-box" id="armLog" style="margin-top: 14px;">Arm controls ready.</div>
      </div>
    </section>
  </main>

  <script
    src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"
    integrity="sha256-20nQCchB9co0qIjJZRGuk2/Z9VM+kNiyxNV1lvTlZBo="
    crossorigin=""
  ></script>
  <script>
    const latValue = document.getElementById("latValue");
    const lngValue = document.getElementById("lngValue");
    const gpsDate = document.getElementById("gpsDate");
    const gpsTime = document.getElementById("gpsTime");
    const satCount = document.getElementById("satCount");
    const gpsSpeed = document.getElementById("gpsSpeed");
    const gpsLog = document.getElementById("gpsLog");
    const gpsModeLabel = document.getElementById("gpsModeLabel");
    const systemStatus = document.getElementById("systemStatus");
    const moveLog = document.getElementById("moveLog");
    const armLog = document.getElementById("armLog");
    const xValue = document.getElementById("xValue");
    const yValue = document.getElementById("yValue");
    const distanceValue = document.getElementById("distanceValue");
    const irValue = document.getElementById("irValue");
    const safetyText = document.getElementById("safetyText");
    const safetyChip = document.getElementById("safetyChip");
    const manualLat = document.getElementById("manualLat");
    const manualLng = document.getElementById("manualLng");

    const map = L.map("map").setView([12.9716, 77.5946], 16);
    L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
      maxZoom: 19,
      attribution: "&copy; OpenStreetMap contributors"
    }).addTo(map);

    const roverMarker = L.marker([12.9716, 77.5946]).addTo(map);
    const trail = L.polyline([[12.9716, 77.5946]], {
      color: "#3de3ff",
      weight: 3,
      opacity: 0.8
    }).addTo(map);

    let firstFix = true;

    async function request(url, successMessage, outputNode) {
      try {
        const response = await fetch(url, { method: "GET" });
        const text = await response.text();
        outputNode.textContent = successMessage + " | " + text;
      } catch (error) {
        outputNode.textContent = successMessage + " | request failed";
      }
    }

    async function pull() {
      try {
        const response = await fetch("/data", { cache: "no-store" });
        const data = await response.json();

        latValue.textContent = data.lat_str;
        lngValue.textContent = data.lng_str;
        gpsDate.textContent = data.date || "-";
        gpsTime.textContent = data.time || "-";
        satCount.textContent = String(data.satellites);
        gpsSpeed.textContent = Number(data.speed_kmph).toFixed(1);
        gpsModeLabel.textContent = data.gps_source;
        xValue.textContent = String(data.move_x);
        yValue.textContent = String(data.move_y);
        distanceValue.textContent = Number(data.distance_cm).toFixed(1);
        irValue.textContent = String(data.ir_value);

        if (document.activeElement !== manualLat) {
          manualLat.value = data.manual_lat_str;
        }
        if (document.activeElement !== manualLng) {
          manualLng.value = data.manual_lng_str;
        }

        document.getElementById("baseOutput").textContent = data.base + " deg";
        document.getElementById("shoulderOutput").textContent = data.shoulder + " deg";
        document.getElementById("elbowOutput").textContent = data.elbow + " deg";
        document.getElementById("gripperOutput").textContent = data.gripper + " deg";

        document.getElementById("baseSlider").value = data.base;
        document.getElementById("shoulderSlider").value = data.shoulder;
        document.getElementById("elbowSlider").value = data.elbow;
        document.getElementById("gripperSlider").value = data.gripper;

        if (data.fix) {
          gpsLog.textContent = data.gps_source === "MANUAL" ? "Manual GPS override active" : "GPS fix active from NEO-6M";
          roverMarker.setLatLng([data.lat, data.lng]);
          trail.addLatLng([data.lat, data.lng]);
          const points = trail.getLatLngs();
          if (points.length > 20) {
            trail.setLatLngs(points.slice(-20));
          }
          if (firstFix) {
            map.setView([data.lat, data.lng], 17);
            firstFix = false;
          }
        } else {
          gpsLog.textContent = "Waiting for NEO-6M fix...";
        }

        if (data.safety_blocked) {
          safetyText.textContent = "BLOCKED";
          safetyText.className = "safety-bad";
          safetyChip.textContent = "BLOCKED";
          systemStatus.textContent = "Safety stop active";
        } else {
          safetyText.textContent = "CLEAR";
          safetyText.className = "safety-good";
          safetyChip.textContent = "SAFE";
          systemStatus.textContent = "Connected";
        }
      } catch (error) {
        systemStatus.textContent = "Disconnected";
        gpsLog.textContent = "Cannot reach ESP8266 web server";
      }
    }

    function sendMove(x, y) {
      request("/move?x=" + encodeURIComponent(x) + "&y=" + encodeURIComponent(y), "Move command sent", moveLog);
    }

    function sendArm(servo, angle) {
      request("/arm?s=" + encodeURIComponent(servo) + "&p=" + encodeURIComponent(angle), "Arm command sent", armLog);
    }

    function applyManualGps() {
      request("/gps/manual?lat=" + encodeURIComponent(manualLat.value) + "&lng=" + encodeURIComponent(manualLng.value), "Manual GPS updated", gpsLog);
    }

    function useLiveGps() {
      request("/gps/live", "Switched to live GPS", gpsLog);
    }

    document.querySelectorAll("[data-x][data-y]").forEach((button) => {
      button.addEventListener("click", () => {
        sendMove(button.dataset.x, button.dataset.y);
      });
    });

    document.getElementById("stopMove").addEventListener("click", () => {
      sendMove(0, 0);
    });

    ["base", "shoulder", "elbow", "gripper"].forEach((name) => {
      const slider = document.getElementById(name + "Slider");
      const output = document.getElementById(name + "Output");

      slider.addEventListener("input", () => {
        output.textContent = slider.value + " deg";
      });

      slider.addEventListener("change", () => {
        output.textContent = slider.value + " deg";
        sendArm(name, slider.value);
      });
    });

    document.getElementById("openGrip").addEventListener("click", () => {
      sendArm("gripper", 180);
    });

    document.getElementById("closeGrip").addEventListener("click", () => {
      sendArm("gripper", 0);
    });

    document.getElementById("applyManualGps").addEventListener("click", applyManualGps);
    document.getElementById("useLiveGps").addEventListener("click", useLiveGps);

    pull();
    setInterval(pull, 2000);
  </script>
</body>
</html>
)rawliteral";

String isoDate() {
  if (!gps.date.isValid()) return "";
  char buf[11];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d", gps.date.year(), gps.date.month(), gps.date.day());
  return String(buf);
}

String istTime() {
  if (!gps.time.isValid()) return "";

  int h = gps.time.hour();
  int m = gps.time.minute();
  int s = gps.time.second();

  m += 30;
  if (m >= 60) {
    m -= 60;
    h += 1;
  }

  h += 5;
  if (h >= 24) h -= 24;

  bool isPM = h >= 12;
  int h12 = h % 12;
  if (h12 == 0) h12 = 12;

  char buf[20];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d %s", h12, m, s, isPM ? "PM" : "AM");
  return String(buf);
}

uint16_t angleToPulse(int angle) {
  angle = constrain(angle, SERVO_MIN_DEG, SERVO_MAX_DEG);
  return map(angle, SERVO_MIN_DEG, SERVO_MAX_DEG, SERVO_PULSE_MIN, SERVO_PULSE_MAX);
}

void writeServoChannel(uint8_t channel, int angle) {
  pwm.setPWM(channel, 0, angleToPulse(angle));
}

void applyServoAngles() {
  writeServoChannel(SERVO_BASE_CH, servoAngles[0]);
  writeServoChannel(SERVO_SHOULDER_CH, servoAngles[1]);
  writeServoChannel(SERVO_ELBOW_CH, servoAngles[2]);
  writeServoChannel(SERVO_GRIPPER_CH, servoAngles[3]);
}

void stopMotors() {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  digitalWrite(PIN_MOTOR_IN3, LOW);
  digitalWrite(PIN_MOTOR_IN4, LOW);
  moveX = 0;
  moveY = 0;
}

void driveForward() {
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  digitalWrite(PIN_MOTOR_IN3, HIGH);
  digitalWrite(PIN_MOTOR_IN4, LOW);
}

void driveBackward() {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  digitalWrite(PIN_MOTOR_IN3, LOW);
  digitalWrite(PIN_MOTOR_IN4, HIGH);
}

void turnLeft() {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  digitalWrite(PIN_MOTOR_IN3, HIGH);
  digitalWrite(PIN_MOTOR_IN4, LOW);
}

void turnRight() {
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  digitalWrite(PIN_MOTOR_IN3, LOW);
  digitalWrite(PIN_MOTOR_IN4, HIGH);
}

float readUltrasonicDistanceCm() {
  pinMode(PIN_ULTRASONIC_IO, OUTPUT);
  digitalWrite(PIN_ULTRASONIC_IO, LOW);
  delayMicroseconds(4);
  digitalWrite(PIN_ULTRASONIC_IO, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_ULTRASONIC_IO, LOW);

  pinMode(PIN_ULTRASONIC_IO, INPUT);
  unsigned long duration = pulseIn(PIN_ULTRASONIC_IO, HIGH, 30000UL);
  pinMode(PIN_ULTRASONIC_IO, OUTPUT);
  digitalWrite(PIN_ULTRASONIC_IO, LOW);

  if (duration == 0) return -1.0f;
  return duration * 0.0343f / 2.0f;
}

void updateSafetySensors() {
  ultrasonicDistanceCm = readUltrasonicDistanceCm();
  irAnalogValue = analogRead(PIN_IR_ANALOG);

  bool ultrasonicBlocked = (ultrasonicDistanceCm > 0.0f && ultrasonicDistanceCm <= SAFE_DISTANCE_CM);
  bool irBlocked = (irAnalogValue >= IR_BLOCK_THRESHOLD);
  safetyBlocked = ultrasonicBlocked || irBlocked;

  if (safetyBlocked && (moveX != 0 || moveY != 0)) {
    stopMotors();
  }
}

void applyMoveCommand(int x, int y) {
  if (safetyBlocked && (x != 0 || y != 0)) {
    stopMotors();
    return;
  }

  moveX = constrain(x, -1, 1);
  moveY = constrain(y, -1, 1);

  if (moveX == 0 && moveY == 1) {
    driveForward();
  } else if (moveX == 0 && moveY == -1) {
    driveBackward();
  } else if (moveX == -1 && moveY == 0) {
    turnLeft();
  } else if (moveX == 1 && moveY == 0) {
    turnRight();
  } else {
    stopMotors();
  }
}

String buildJson() {
  double outputLat = manualGpsOverride ? manualLatitude : latitude;
  double outputLng = manualGpsOverride ? manualLongitude : longitude;
  String outputLatStr = String(outputLat, 6);
  String outputLngStr = String(outputLng, 6);
  String json = "{";
  json += "\"fix\":";
  json += (manualGpsOverride || gps.location.isValid()) ? "true" : "false";
  json += ",\"lat\":";
  json += String(outputLat, 6);
  json += ",\"lng\":";
  json += String(outputLng, 6);
  json += ",\"lat_str\":\"";
  json += outputLatStr;
  json += "\",\"lng_str\":\"";
  json += outputLngStr;
  json += "\",\"gps_source\":\"";
  json += manualGpsOverride ? "MANUAL" : "GPS LIVE";
  json += "\",\"date\":\"";
  json += dateStr;
  json += "\",\"time\":\"";
  json += timeStr;
  json += "\",\"manual_lat_str\":\"";
  json += String(manualLatitude, 6);
  json += "\",\"manual_lng_str\":\"";
  json += String(manualLongitude, 6);
  json += "\",\"satellites\":";
  json += String(gps.satellites.isValid() ? gps.satellites.value() : 0);
  json += ",\"speed_kmph\":";
  json += String(gps.speed.isValid() ? gps.speed.kmph() : 0.0, 1);
  json += ",\"distance_cm\":";
  json += String(ultrasonicDistanceCm, 1);
  json += ",\"ir_value\":";
  json += String(irAnalogValue);
  json += ",\"safety_blocked\":";
  json += safetyBlocked ? "true" : "false";
  json += ",\"move_x\":";
  json += String(moveX);
  json += ",\"move_y\":";
  json += String(moveY);
  json += ",\"base\":";
  json += String(servoAngles[0]);
  json += ",\"shoulder\":";
  json += String(servoAngles[1]);
  json += ",\"elbow\":";
  json += String(servoAngles[2]);
  json += ",\"gripper\":";
  json += String(servoAngles[3]);
  json += "}";
  return json;
}

void handleRoot() {
  server.send_P(200, "text/html", DASHBOARD_HTML);
}

void handleData() {
  server.send(200, "application/json", buildJson());
}

void handleManualGps() {
  if (!server.hasArg("lat") || !server.hasArg("lng")) {
    server.send(400, "text/plain", "Missing lat or lng");
    return;
  }

  manualLatitude = server.arg("lat").toDouble();
  manualLongitude = server.arg("lng").toDouble();
  manualGpsOverride = true;
  server.send(200, "text/plain", "Manual GPS enabled");
}

void handleLiveGps() {
  manualGpsOverride = false;
  server.send(200, "text/plain", "Live GPS enabled");
}

void handleMove() {
  if (!server.hasArg("x") || !server.hasArg("y")) {
    server.send(400, "text/plain", "Missing x or y");
    return;
  }

  int x = server.arg("x").toInt();
  int y = server.arg("y").toInt();
  updateSafetySensors();
  applyMoveCommand(x, y);

  if (safetyBlocked && (x != 0 || y != 0)) {
    server.send(200, "text/plain", "Blocked by safety sensor");
  } else {
    server.send(200, "text/plain", "Move accepted");
  }
}

int servoIndexFromName(const String& name) {
  if (name == "base") return 0;
  if (name == "shoulder") return 1;
  if (name == "elbow") return 2;
  if (name == "gripper") return 3;
  return -1;
}

void handleArm() {
  if (!server.hasArg("s") || !server.hasArg("p")) {
    server.send(400, "text/plain", "Missing servo or position");
    return;
  }

  String servoName = server.arg("s");
  servoName.toLowerCase();
  int index = servoIndexFromName(servoName);
  if (index < 0) {
    server.send(400, "text/plain", "Invalid servo");
    return;
  }

  int angle = constrain(server.arg("p").toInt(), SERVO_MIN_DEG, SERVO_MAX_DEG);
  servoAngles[index] = angle;
  applyServoAngles();
  server.send(200, "text/plain", "Arm accepted");
}

void setupPins() {
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_MOTOR_IN3, OUTPUT);
  pinMode(PIN_MOTOR_IN4, OUTPUT);
  pinMode(PIN_ULTRASONIC_IO, OUTPUT);
  digitalWrite(PIN_ULTRASONIC_IO, LOW);
  stopMotors();
}

void setupWebServer() {
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/gps/manual", handleManualGps);
  server.on("/gps/live", handleLiveGps);
  server.on("/move", handleMove);
  server.on("/arm", handleArm);
  server.onNotFound(handleRoot);
  server.begin();
}

void setupGps() {
  gpsSerial.begin(9600);
}

void setupServoDriver() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  pwm.begin();
  pwm.setPWMFreq(50);
  applyServoAngles();
}

void setupWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print(F("Connecting to "));
  Serial.println(WIFI_SSID);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print('.');
  }

  Serial.println();
  Serial.println(F("WiFi connected"));
  Serial.print(F("Open this in browser: http://"));
  Serial.println(WiFi.localIP());
}

void setup() {
  Serial.begin(115200);
  Serial.println();

  setupPins();
  setupServoDriver();
  setupGps();
  setupWifi();
  setupWebServer();

  Serial.println(F("ESP8266 rover dashboard ready"));
}

void loop() {
  while (gpsSerial.available() > 0) {
    if (gps.encode(gpsSerial.read())) {
      if (gps.location.isValid()) {
        latitude = gps.location.lat();
        longitude = gps.location.lng();
        latStr = String(latitude, 6);
        lngStr = String(longitude, 6);
      }

      if (gps.date.isValid()) dateStr = isoDate();
      if (gps.time.isValid()) timeStr = istTime();
    }
  }

  if (millis() - lastSensorSampleMs >= 250) {
    lastSensorSampleMs = millis();
    updateSafetySensors();
  }

  server.handleClient();
}
