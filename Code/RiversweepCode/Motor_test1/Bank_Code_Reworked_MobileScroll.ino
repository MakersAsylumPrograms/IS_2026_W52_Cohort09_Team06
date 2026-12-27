
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>
#include <math.h>

// =====================================================
// WIFI SETTINGS
// =====================================================

const char* ssid = "RiverSweep";
const char* password = "river123";

WebServer server(80);
const int WIFI_CHANNEL = 1;

uint8_t riverMAC[] = {
  0x00, 0x70, 0x07, 0xA2, 0x2F, 0xD4
};

// =====================================================
// ESP-NOW MOTOR PACKET
// =====================================================

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint32_t seq;
  int16_t left;
  int16_t right;
} Packet;

Packet outgoingPacket;
Packet incomingPacket;
uint32_t sequenceNumber = 0;

// =====================================================
// MOTOR CONTROL
// =====================================================

volatile int16_t desiredLeft = 0;
volatile int16_t desiredRight = 0;

int throttle = 0;
int steering = 0;

// =====================================================
// CONNECTION STATUS
// =====================================================

volatile uint32_t lastAckTime = 0;

uint32_t lastDashboardCommand = 0;
uint32_t lastSendTime = 0;

bool dashboardActive = false;

const uint32_t SEND_INTERVAL = 100;
const uint32_t DASHBOARD_TIMEOUT = 1000;
const uint32_t ACK_TIMEOUT = 1500;

// =====================================================
// IMU AND BATTERY TELEMETRY PACKET
// =====================================================

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint32_t seq;
  float rollRate;
  float pitchRate;
  float yawRate;
  float accelX;
  float accelY;
  float accelZ;
  float batteryVoltage;
} TelemetryPacket;

volatile float imuRollRate = 0.0f;
volatile float imuPitchRate = 0.0f;
volatile float imuYawRate = 0.0f;

volatile float imuAccelX = 0.0f;
volatile float imuAccelY = 0.0f;
volatile float imuAccelZ = 0.0f;

volatile uint32_t lastImuTime = 0;
volatile float batteryVoltage = 0.0f;
volatile uint32_t lastBatteryTime = 0;

// =====================================================
// RSSI DISTANCE ESTIMATION
// =====================================================

volatile int8_t riverRSSI = 0;
volatile uint32_t lastRSSITime = 0;

float filteredRSSI = 0.0f;
bool rssiFilterReady = false;

float filteredDistance = 0.0f;
bool distanceFilterReady = false;

const float RSSI_AT_1M_DBM = -50.0f;
const float PATH_LOSS_EXPONENT = 2.2f;

// Empirical correction based on your measured distance.
const float DISTANCE_CALIBRATION_FACTOR = 0.045f;

// =====================================================
// ROLL ESTIMATION
// =====================================================

float filteredAccelX = 0.0f;
float filteredAccelY = 0.0f;
float filteredAccelZ = 0.0f;

bool accelFilterReady = false;
bool rollReferenceReady = false;

float rollReferenceDeg = 0.0f;
float relativeRollDeg = 0.0f;

// =====================================================
// ESP-NOW RECEIVE CALLBACK
// =====================================================

void onDataReceived(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int len
) {

  if (memcmp(info->src_addr, riverMAC, 6) != 0) return;
  if (len < 1) return;

  if (info->rx_ctrl != nullptr) {

    const float sampleRSSI = (float)info->rx_ctrl->rssi;

    if (!rssiFilterReady) {
      filteredRSSI = sampleRSSI;
      rssiFilterReady = true;
    } else {
      filteredRSSI += 0.15f * (sampleRSSI - filteredRSSI);
    }

    riverRSSI = (int8_t)lroundf(filteredRSSI);
    lastRSSITime = millis();
  }

  uint8_t packetType = data[0];

  if (packetType == 2 && len == sizeof(Packet)) {

    memcpy(&incomingPacket, data, sizeof(Packet));
    lastAckTime = millis();
    return;
  }

  if (packetType == 3 && len == sizeof(TelemetryPacket)) {

    TelemetryPacket telemetry;
    memcpy(&telemetry, data, sizeof(telemetry));

    imuRollRate = telemetry.rollRate;
    imuPitchRate = telemetry.pitchRate;
    imuYawRate = telemetry.yawRate;

    imuAccelX = telemetry.accelX;
    imuAccelY = telemetry.accelY;
    imuAccelZ = telemetry.accelZ;

    batteryVoltage = telemetry.batteryVoltage;
    lastBatteryTime = millis();

    if (!accelFilterReady) {

      filteredAccelX = telemetry.accelX;
      filteredAccelY = telemetry.accelY;
      filteredAccelZ = telemetry.accelZ;

      accelFilterReady = true;

    } else {

      const float a = 0.12f;

      filteredAccelX += a * (telemetry.accelX - filteredAccelX);
      filteredAccelY += a * (telemetry.accelY - filteredAccelY);
      filteredAccelZ += a * (telemetry.accelZ - filteredAccelZ);
    }

    float measuredRoll =
      atan2f(filteredAccelY, filteredAccelZ) * 180.0f / PI;

    if (!rollReferenceReady) {
      rollReferenceDeg = measuredRoll;
      rollReferenceReady = true;
    }

    float delta = measuredRoll - rollReferenceDeg;

    while (delta > 180.0f) delta -= 360.0f;
    while (delta < -180.0f) delta += 360.0f;

    relativeRollDeg = delta;

    lastImuTime = millis();
  }
}

// =====================================================
// MOTOR MIXING
// =====================================================

void updateMotorValues() {

  int left = throttle + steering;
  int right = throttle - steering;

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  desiredLeft = left;
  desiredRight = right;
}

// =====================================================
// DASHBOARD HTML
// =====================================================

const char webpage[] PROGMEM = R"rawliteral(

<!DOCTYPE html>
<html>

<head>

<meta name="viewport" content="width=device-width, initial-scale=1">

<title>RiverSweep Control</title>

<style>

* {
  box-sizing: border-box;
}

html, body {
  touch-action: pan-y;
}

.track,
.arrow {
  touch-action: none;
}

body {
  margin: 0;
  padding: 20px;
  background: #101820;
  color: white;
  font-family: Arial, sans-serif;
  text-align: center;
}

h1 {
  margin-bottom: 5px;
  font-size: 30px;
  letter-spacing: 1.8px;
  font-weight: 800;
}

.subtitle {
  color: #9baab5;
  margin-bottom: 18px;
}

.status {
  display: inline-block;
  padding: 9px 18px;
  border-radius: 20px;
  background: #633333;
  margin-bottom: 25px;
  font-weight: bold;
  min-width: 150px;
  letter-spacing: .7px;
}

.status.connected {
  background: #176b42;
}

.controls {
  display: flex;
  justify-content: center;
  align-items: stretch;
  gap: 35px;
  flex-wrap: wrap;
}

.panel {
  background: #1d2a35;
  border-radius: 18px;
  padding: 20px;
  width: 220px;
  box-shadow: 0 10px 28px rgba(0,0,0,.18);
  border: 1px solid #304452;
}

.panel h2 {
  margin-top: 0;
  font-size: 20px;
  letter-spacing: .8px;
}

.throttleArea {
  height: 330px;
  display: flex;
  justify-content: center;
  align-items: center;
  position: relative;
}

.track {
  height: 290px;
  width: 76px;
  border-radius: 40px;

  background: linear-gradient(
    to bottom,
    #20c77b 0%,
    #15945a 38%,
    #263746 50%,
    #a8323c 62%,
    #ed424b 100%
  );

  box-shadow:
    inset 0 3px 12px rgba(0,0,0,.28),
    0 8px 22px rgba(0,0,0,.22);

  position: relative;
  border: 3px solid #647582;
  cursor: pointer;
}

.zeroLine {
  position: absolute;
  top: 50%;
  left: -12px;
  right: -12px;
  height: 3px;
  background: white;
}

.thumb {
  position: absolute;
  width: 58px;
  height: 24px;
  left: 6px;
  top: 50%;
  transform: translateY(-50%);
  background: white;
  border-radius: 8px;
  border: 3px solid #14212b;
  box-shadow: 0 2px 8px #0008;
  transition: border-color .12s ease, background .12s ease;
}

.throttleValue {
  font-size: 30px;
  font-weight: bold;
  margin-top: 5px;
  font-variant-numeric: tabular-nums;
}

.throttleLabel {
  color: #aebbc5;
  font-size: 14px;
  margin-top: 5px;
}

.steeringArea {
  display: flex;
  flex-direction: column;
  justify-content: center;
  gap: 25px;
  height: 330px;
}

.arrow {
  width: 125px;
  height: 100px;
  font-size: 48px;
  color: white;
  background: #344b5c;
  border: none;
  border-radius: 18px;
  cursor: pointer;
  user-select: none;
  -webkit-user-select: none;
}

.arrow:active,
.arrow.active {
  background: #1687c9;
  transform: scale(0.96);
}

.straight {
  color: #9baab5;
  font-size: 14px;
}

.emergency {
  margin-top: 30px;
  width: 100%;
  max-width: 475px;
  padding: 20px;
  border: none;
  border-radius: 14px;
  background: #c62828;
  color: white;
  font-size: 20px;
  font-weight: bold;
  cursor: pointer;
}

.emergency:active {
  background: #8e1717;
}

/* TELEMETRY */

.telemetry {
  width: 100%;
  max-width: 475px;
  margin: 28px auto 0;
  padding: 20px;
  background: #1d2a35;
  border-radius: 18px;
  text-align: left;
  box-shadow: 0 10px 28px rgba(0,0,0,.18);
  border: 1px solid #304452;
}

.telemetry h2 {
  margin: 0 0 8px;
  text-align: center;
  font-size: 20px;
  letter-spacing: 1px;
}

.telemetrySubheading {
  margin: 16px 0 9px;
  color: #9fb2c0;
  font-size: 12px;
  font-weight: bold;
  letter-spacing: 1px;
  border-bottom: 1px solid #344957;
  padding-bottom: 7px;
}

.telemetryGrid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 10px;
}

.telemetryCard {
  padding: 13px 9px;
  background: #263744;
  border-radius: 12px;
  min-width: 0;
  text-align: center;
  border: 1px solid #354b5b;
  transition: background .15s ease, border-color .15s ease;
}

.telemetryLabel {
  color: #aebbc5;
  font-size: 11px;
  font-weight: bold;
  letter-spacing: .4px;
}

.telemetryValue {
  margin-top: 8px;
  font-size: 23px;
  font-weight: bold;
  overflow-wrap: anywhere;
  font-variant-numeric: tabular-nums;
}

.telemetryValue small {
  display: block;
  margin-top: 3px;
  color: #aebbc5;
  font-size: 11px;
  font-weight: normal;
}

.telemetryFoot {
  margin-top: 14px;
  text-align: center;
  color: #aebbc5;
  font-size: 12px;
}

.telemetryNote {
  margin-top: 8px;
  color: #8799a6;
  font-size: 11px;
  line-height: 1.4;
  text-align: center;
}

.telemetryCard.warning {
  border: 2px solid #ffad33;
  background: #4b3b25;
  box-shadow: 0 0 10px rgba(255, 173, 51, 0.25);
}

.telemetryCard.critical {
  border: 2px solid #ff4545;
  background: #542b32;
  box-shadow: 0 0 12px rgba(255, 55, 55, 0.4);
}

/* BATTERY VOLTAGE */

.batteryPanel {
  width: 100%;
  max-width: 475px;
  margin: 22px auto 0;
  padding: 18px 20px;
  background: #1d2a35;
  border-radius: 18px;
  border: 1px solid #304452;
  box-shadow: 0 10px 28px rgba(0,0,0,.18);
  text-align: left;
}

.batteryPanel h2 {
  margin: 0 0 12px;
  text-align: center;
  font-size: 18px;
}

.batteryReading {
  padding: 15px;
  border-radius: 12px;
  background: #263744;
  text-align: center;
  border: 2px solid transparent;
}

.batteryReading.low {
  border-color: #ffad33;
  background: #4b3b25;
}

.batteryReading.critical {
  border-color: #ff4545;
  background: #542b32;
}

.batteryPercent {
  font-size: 34px;
  font-weight: bold;
  font-variant-numeric: tabular-nums;
}

.batteryStatus {
  margin-top: 11px;
  color: #aebbc5;
  font-size: 12px;
  font-weight: bold;
}

/* DISTANCE */

.distancePanel {
  width: 100%;
  max-width: 475px;
  margin: 22px auto 0;
  padding: 18px 20px;
  background: #1d2a35;
  border-radius: 18px;
  text-align: left;
  border: 1px solid #304452;
  box-shadow: 0 10px 28px rgba(0,0,0,.18);
}

.distancePanel h2 {
  margin: 0 0 12px;
  text-align: center;
  font-size: 18px;
  letter-spacing: 1px;
}

.distanceReading {
  padding: 14px;
  border-radius: 12px;
  background: #263744;
  text-align: center;
  border: 2px solid transparent;
}

.distanceReading.alert {
  border-color: #ff4545;
  background: #542b32;
  box-shadow: 0 0 12px rgba(255, 55, 55, 0.35);
}

.distanceValue {
  font-size: 30px;
  font-weight: bold;
  font-variant-numeric: tabular-nums;
}

.distanceMeta {
  margin-top: 7px;
  color: #aebbc5;
  font-size: 12px;
}

.distanceStatus {
  margin-top: 10px;
  text-align: center;
  color: #aebbc5;
  font-size: 12px;
}

@media(max-width: 500px) {

  body {
    padding: 14px 12px 34px;
  }

  .controls {
    gap: 14px;
  }

  .panel {
    width: 155px;
    padding: 12px;
  }

  .track {
    height: 260px;
  }

  .throttleArea,
  .steeringArea {
    height: 290px;
  }

  .arrow {
    width: 100px;
    height: 85px;
  }

  .telemetry,
  .distancePanel {
    padding: 15px 12px;
  }

  .batteryPanel {
    padding: 15px 12px;
  }

  .telemetryGrid {
    gap: 7px;
  }

  .telemetryCard {
    padding: 11px 6px;
  }

  .telemetryValue {
    font-size: 20px;
  }
}

</style>
</head>

<body>

<h1>RIVERSWEEP</h1>

<div class="subtitle">Wireless Motor Control</div>

<div id="status" class="status">
  DISCONNECTED
</div>

<div class="controls">

  <div class="panel">

    <h2>THROTTLE</h2>

    <div class="throttleArea">

      <div class="track" id="track">

        <div class="zeroLine"></div>
        <div class="thumb" id="thumb"></div>

      </div>

    </div>

    <div class="throttleValue" id="throttleValue">0</div>

    <div class="throttleLabel" id="throttleLabel">
      STOPPED
    </div>

  </div>

  <div class="panel">

    <h2>STEERING</h2>

    <div class="steeringArea">

      <button class="arrow" id="left">
        &#8592;
      </button>

      <div class="straight">
        RELEASE TO GO STRAIGHT
      </div>

      <button class="arrow" id="right">
        &#8594;
      </button>

    </div>

  </div>

</div>

<button class="emergency" id="emergency">
  EMERGENCY STOP
</button>

<!-- BATTERY VOLTAGE MONITOR -->

<div class="batteryPanel">

  <h2>BATTERY VOLTAGE</h2>

  <div class="batteryReading" id="batteryReading">

    <div class="batteryPercent">
      <span id="batteryVoltage">--</span> V
    </div>

    <div class="batteryStatus" id="batteryStatus">
      WAITING FOR BATTERY DATA
    </div>

  </div>

  <div class="telemetryNote">
    Live voltage reading from the RIVER ESP32 battery sensor.
  </div>

</div>

<!-- RSSI DISTANCE -->

<div class="distancePanel">

  <h2>BANK DISTANCE ESTIMATE</h2>

  <div class="distanceReading" id="distanceReading">

    <div class="distanceValue">
      <span id="distanceValue">--</span> m
    </div>

    <div class="distanceMeta">
      Approximate RSSI-based distance
    </div>

  </div>

  <div class="distanceStatus">
    Signal strength: <strong id="rssiValue">-- dBm</strong>
  </div>

  <div class="distanceStatus" id="distanceStatus">
    WAITING FOR RIVER SIGNAL
  </div>

  <div class="telemetryNote">
    Radio signal estimates can fluctuate with orientation,
    obstacles and reflections from the water.
    Not a safety-rated distance measurement.
  </div>

</div>

<!-- IMU TELEMETRY -->

<div class="telemetry">

  <h2>MOTION TELEMETRY</h2>

  <div class="telemetrySubheading">
    ANGULAR VELOCITY — GYROSCOPE
  </div>

  <div class="telemetryGrid">

    <div class="telemetryCard" id="rollRateCard">

      <div class="telemetryLabel">ROLL RATE · X</div>

      <div class="telemetryValue">
        <span id="rollRate">--</span>
        <small>°/s</small>
      </div>

      <div class="telemetryLabel" style="margin-top:10px">
        TILT FROM START
      </div>

      <div class="telemetryValue" style="font-size:18px">
        <span id="rollTilt">--</span>
        <small>degrees</small>
      </div>

    </div>

    <div class="telemetryCard" id="pitchRateCard">

      <div class="telemetryLabel">PITCH RATE · Y</div>

      <div class="telemetryValue">
        <span id="pitchRate">--</span>
        <small>°/s</small>
      </div>

    </div>

    <div class="telemetryCard" id="yawRateCard">

      <div class="telemetryLabel">YAW RATE · Z</div>

      <div class="telemetryValue">
        <span id="yawRate">--</span>
        <small>°/s</small>
      </div>

    </div>

  </div>

  <div class="telemetrySubheading">
    LINEAR ACCELERATION — ACCELEROMETER
  </div>

  <div class="telemetryGrid">

    <div class="telemetryCard">
      <div class="telemetryLabel">X AXIS</div>
      <div class="telemetryValue">
        <span id="accelX">--</span>
        <small>m/s²</small>
      </div>
    </div>

    <div class="telemetryCard">
      <div class="telemetryLabel">Y AXIS</div>
      <div class="telemetryValue">
        <span id="accelY">--</span>
        <small>m/s²</small>
      </div>
    </div>

    <div class="telemetryCard">
      <div class="telemetryLabel">Z AXIS</div>
      <div class="telemetryValue">
        <span id="accelZ">--</span>
        <small>m/s²</small>
      </div>
    </div>

  </div>

  <div class="telemetryFoot" id="telemetryStatus">
    WAITING FOR IMU
  </div>

  <div class="telemetryNote">
    Acceleration readings include gravity.
    Axis labels refer to the MPU-6500's physical sensor axes.
  </div>

</div>

<script>

// =====================================================
// CONTROL VARIABLES
// =====================================================

let throttle = 0;
let steering = 0;

let busy = false;

// =====================================================
// THROTTLE CONTROL
// =====================================================

const track = document.getElementById("track");
const thumb = document.getElementById("thumb");

const throttleValue =
  document.getElementById("throttleValue");

const throttleLabel =
  document.getElementById("throttleLabel");

let dragging = false;

function setThrottleFromPointer(event) {

  const rect = track.getBoundingClientRect();

  const center = rect.top + rect.height / 2;
  const halfHeight = rect.height / 2;

  let value = Math.round(
    ((center - event.clientY) / halfHeight) * 255
  );

  value = Math.max(-255, Math.min(255, value));

  throttle = value;

  updateThrottleDisplay();
}

function updateThrottleDisplay() {

  const position = (255 - throttle) / 510;

  thumb.style.top = (position * 100) + "%";

  throttleValue.textContent = throttle;

  if (throttle > 0) {

    throttleLabel.textContent = "FORWARD";
    throttleLabel.style.color = "#37d88c";
    throttleValue.style.color = "#37d88c";
    thumb.style.borderColor = "#37d88c";

  } else if (throttle < 0) {

    throttleLabel.textContent = "REVERSE";
    throttleLabel.style.color = "#ff6868";
    throttleValue.style.color = "#ff6868";
    thumb.style.borderColor = "#ff6868";

  } else {

    throttleLabel.textContent = "STOPPED";
    throttleLabel.style.color = "#aebbc5";
    throttleValue.style.color = "#ffffff";
    thumb.style.borderColor = "#14212b";
  }
}

track.addEventListener("pointerdown", function(event) {

  dragging = true;

  track.setPointerCapture(event.pointerId);

  setThrottleFromPointer(event);

});

track.addEventListener("pointermove", function(event) {

  if (dragging) {
    setThrottleFromPointer(event);
  }

});

track.addEventListener("pointerup", function() {
  dragging = false;
});

track.addEventListener("pointercancel", function() {
  dragging = false;
});

// =====================================================
// STEERING CONTROL
// =====================================================

const leftButton = document.getElementById("left");
const rightButton = document.getElementById("right");

function setSteering(value) {

  steering = value;

  leftButton.classList.toggle("active", value < 0);
  rightButton.classList.toggle("active", value > 0);
}

function releaseSteering() {
  setSteering(0);
}

leftButton.addEventListener("pointerdown", function(event) {

  event.preventDefault();

  leftButton.setPointerCapture(event.pointerId);

  setSteering(-150);
});

rightButton.addEventListener("pointerdown", function(event) {

  event.preventDefault();

  rightButton.setPointerCapture(event.pointerId);

  setSteering(150);
});

leftButton.addEventListener("pointerup", releaseSteering);
rightButton.addEventListener("pointerup", releaseSteering);

leftButton.addEventListener("pointercancel", releaseSteering);
rightButton.addEventListener("pointercancel", releaseSteering);

leftButton.addEventListener("lostpointercapture", releaseSteering);
rightButton.addEventListener("lostpointercapture", releaseSteering);

// =====================================================
// EMERGENCY STOP
// =====================================================

document.getElementById("emergency").addEventListener(
  "click",
  function() {

    throttle = 0;
    steering = 0;

    updateThrottleDisplay();
    releaseSteering();

    sendCommand();
  }
);

// =====================================================
// SEND COMMANDS
// =====================================================

async function sendCommand() {

  if (busy) return;

  busy = true;

  try {

    const response = await fetch(
      "/cmd?throttle=" + throttle +
      "&steer=" + steering,
      { cache: "no-store" }
    );

    if (!response.ok) {
      throw new Error("Command failed");
    }

  } catch(error) {

    console.log("Dashboard communication error");

  } finally {

    busy = false;

  }
}

setInterval(sendCommand, 150);

// =====================================================
// CONNECTION STATUS
// =====================================================

async function checkStatus() {

  try {

    const response = await fetch(
      "/status",
      { cache: "no-store" }
    );

    const data = await response.json();

    const status = document.getElementById("status");

    if (data.connected) {

      status.textContent = "CONNECTED";
      status.classList.add("connected");

    } else {

      status.textContent = "DISCONNECTED";
      status.classList.remove("connected");
    }

  } catch(error) {

    const status = document.getElementById("status");

    status.textContent = "DISCONNECTED";
    status.classList.remove("connected");
  }
}

setInterval(checkStatus, 500);

// =====================================================
// TELEMETRY
// =====================================================

const ROLL_RATE_LIMIT = 20.0;
const PITCH_RATE_LIMIT = 20.0;
const YAW_RATE_LIMIT = 30.0;

const DISTANCE_LIMIT_METRES = 30.0;

const RATE_SMOOTHING_ALPHA = 0.22;

let displayedRollRate = null;
let displayedPitchRate = null;
let displayedYawRate = null;

function smoothRate(previous, current) {

  return previous === null
    ? current
    : previous + RATE_SMOOTHING_ALPHA * (current - previous);
}

function setRateState(cardId, rateExceeded, rollover) {

  const card = document.getElementById(cardId);

  card.classList.remove("warning", "critical");

  if (rollover) {
    card.classList.add("critical");
  } else if (rateExceeded) {
    card.classList.add("warning");
  }
}

// =====================================================
// BATTERY VOLTAGE DISPLAY ONLY
// =====================================================

function updateBatteryDisplay(data) {

  const box = document.getElementById("batteryReading");

  if (data.batteryValid) {

    const voltage = Number(data.batteryVoltage);

    document.getElementById("batteryVoltage").textContent =
      voltage.toFixed(2);

    box.classList.remove("low", "critical");

    if (voltage <= 6.6) {

      box.classList.add("critical");

      document.getElementById("batteryStatus").textContent =
        "CRITICAL: BATTERY VOLTAGE LOW";

    } else if (voltage <= 7.0) {

      box.classList.add("low");

      document.getElementById("batteryStatus").textContent =
        "LOW BATTERY VOLTAGE";

    } else {

      document.getElementById("batteryStatus").textContent =
        "BATTERY VOLTAGE NORMAL";
    }

  } else {

    document.getElementById("batteryVoltage").textContent = "--";

    document.getElementById("batteryStatus").textContent =
      "WAITING FOR BATTERY DATA";

    box.classList.remove("low", "critical");
  }
}

// =====================================================
// UPDATE TELEMETRY
// =====================================================

async function updateTelemetry() {

  try {

    const response = await fetch(
      "/telemetry",
      { cache: "no-store" }
    );

    if (!response.ok) {
      throw new Error("Telemetry unavailable");
    }

    const data = await response.json();

    updateBatteryDisplay(data);

    // RSSI distance
    const distanceBox = document.getElementById("distanceReading");

    if (data.rssiValid) {

      document.getElementById("rssiValue").textContent =
        data.rssi + " dBm";

      document.getElementById("distanceValue").textContent =
        data.distance.toFixed(1);

      const tooFar = data.distance > DISTANCE_LIMIT_METRES;

      distanceBox.classList.toggle("alert", tooFar);

      document.getElementById("distanceStatus").textContent =
        tooFar
          ? "WARNING: ESTIMATED DISTANCE EXCEEDS 30 m"
          : "SIGNAL RECEIVED";

    } else {

      document.getElementById("rssiValue").textContent = "-- dBm";
      document.getElementById("distanceValue").textContent = "--";

      distanceBox.classList.remove("alert");

      document.getElementById("distanceStatus").textContent =
        "WAITING FOR RIVER SIGNAL";
    }

    if (!data.valid) {

      document.getElementById("telemetryStatus").textContent =
        "WAITING FOR IMU DATA";

      setRateState("rollRateCard", false, false);
      setRateState("pitchRateCard", false, false);
      setRateState("yawRateCard", false, false);

      document.getElementById("rollTilt").textContent = "--";

      displayedRollRate = null;
      displayedPitchRate = null;
      displayedYawRate = null;

      return;
    }

    displayedRollRate =
      smoothRate(displayedRollRate, data.rollRate);

    displayedPitchRate =
      smoothRate(displayedPitchRate, data.pitchRate);

    displayedYawRate =
      smoothRate(displayedYawRate, data.yawRate);

    document.getElementById("rollRate").textContent =
      displayedRollRate.toFixed(1);

    document.getElementById("pitchRate").textContent =
      displayedPitchRate.toFixed(1);

    document.getElementById("yawRate").textContent =
      displayedYawRate.toFixed(1);

    document.getElementById("accelX").textContent =
      data.accelX.toFixed(2);

    document.getElementById("accelY").textContent =
      data.accelY.toFixed(2);

    document.getElementById("accelZ").textContent =
      data.accelZ.toFixed(2);

    document.getElementById("rollTilt").textContent =
      data.rollTilt.toFixed(1);

    const rollover = Math.abs(data.rollTilt) >= 80.0;

    setRateState(
      "rollRateCard",
      Math.abs(data.rollRate) > ROLL_RATE_LIMIT,
      rollover
    );

    setRateState(
      "pitchRateCard",
      Math.abs(data.pitchRate) > PITCH_RATE_LIMIT,
      false
    );

    setRateState(
      "yawRateCard",
      Math.abs(data.yawRate) > YAW_RATE_LIMIT,
      false
    );

    document.getElementById("telemetryStatus").textContent =
      rollover
        ? "CRITICAL: ROLL TILT EXCEEDS 80° FROM START"
        : "LIVE IMU DATA";

  } catch(error) {

    document.getElementById("telemetryStatus").textContent =
      "IMU DATA UNAVAILABLE";

    document.getElementById("distanceStatus").textContent =
      "RIVER SIGNAL UNAVAILABLE";
  }
}

setInterval(updateTelemetry, 200);

// =====================================================
// INITIAL STATE
// =====================================================

updateThrottleDisplay();
setSteering(0);
sendCommand();
checkStatus();

</script>

</body>
</html>

)rawliteral";

// =====================================================
// HTTP HANDLERS
// =====================================================

void handleRoot() {

  server.send_P(
    200,
    "text/html",
    webpage
  );
}

void handleCommand() {

  if (server.hasArg("throttle")) {

    throttle = constrain(
      server.arg("throttle").toInt(),
      -255,
      255
    );
  }

  if (server.hasArg("steer")) {

    steering = constrain(
      server.arg("steer").toInt(),
      -255,
      255
    );
  }

  updateMotorValues();

  lastDashboardCommand = millis();
  dashboardActive = true;

  server.send(200, "text/plain", "OK");
}

void handleStatus() {

  uint32_t now = millis();

  bool connected =
    lastAckTime != 0 &&
    (now - lastAckTime) < ACK_TIMEOUT;

  String response = "{";

  response += "\"connected\":";
  response += connected ? "true" : "false";

  response += "}";

  server.send(
    200,
    "application/json",
    response
  );
}

// =====================================================
// TELEMETRY HTTP HANDLER
// =====================================================

void handleTelemetry() {

  uint32_t age = millis() - lastImuTime;

  bool valid = lastImuTime != 0 && age < 1500;

  String response = "{";

  response += "\"valid\":";
  response += valid ? "true" : "false";

  response += ",\"rollRate\":" + String(imuRollRate, 2);
  response += ",\"pitchRate\":" + String(imuPitchRate, 2);
  response += ",\"yawRate\":" + String(imuYawRate, 2);

  response += ",\"accelX\":" + String(imuAccelX, 3);
  response += ",\"accelY\":" + String(imuAccelY, 3);
  response += ",\"accelZ\":" + String(imuAccelZ, 3);

  uint32_t rssiAge = millis() - lastRSSITime;

  bool rssiValid = lastRSSITime != 0 && rssiAge < 2000;

  int currentRSSI = riverRSSI;

  float estimatedDistance = 0.0f;

  if (rssiValid) {

    float rawDistance = powf(
      10.0f,
      (RSSI_AT_1M_DBM - filteredRSSI) /
      (10.0f * PATH_LOSS_EXPONENT)
    );

    rawDistance *= DISTANCE_CALIBRATION_FACTOR;

    rawDistance = constrain(rawDistance, 0.0f, 999.0f);

    if (!distanceFilterReady) {

      filteredDistance = rawDistance;
      distanceFilterReady = true;

    } else {

      filteredDistance +=
        0.12f * (rawDistance - filteredDistance);
    }

    estimatedDistance = filteredDistance;

  } else {

    distanceFilterReady = false;
  }

  response += ",\"rssiValid\":";
  response += rssiValid ? "true" : "false";

  response += ",\"rssi\":" + String(currentRSSI);
  response += ",\"distance\":" + String(estimatedDistance, 2);
  response += ",\"rollTilt\":" + String(relativeRollDeg, 2);

  uint32_t batteryAge = millis() - lastBatteryTime;

  bool batteryValid =
    lastBatteryTime != 0 && batteryAge < 2000;

  response += ",\"batteryValid\":";
  response += batteryValid ? "true" : "false";

  response += ",\"batteryVoltage\":" +
              String(batteryVoltage, 2);

  response += "}";

  server.send(200, "application/json", response);
}

// =====================================================
// ESP-NOW SETUP
// =====================================================

void setupESPNow() {

  if (esp_now_init() != ESP_OK) {

    Serial.println("ESP-NOW INITIALIZATION FAILED");

    while (true) {
      delay(1000);
    }
  }

  esp_now_register_recv_cb(onDataReceived);

  esp_now_peer_info_t peer = {};

  memcpy(
    peer.peer_addr,
    riverMAC,
    6
  );

  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {

    Serial.println("FAILED TO ADD RIVER PEER");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("ESP-NOW READY");
}

// =====================================================
// SEND MOTOR COMMANDS
// =====================================================

void sendMotorCommand() {

  outgoingPacket.type = 1;
  outgoingPacket.seq = ++sequenceNumber;

  outgoingPacket.left = desiredLeft;
  outgoingPacket.right = desiredRight;

  esp_err_t result = esp_now_send(
    riverMAC,
    (uint8_t*)&outgoingPacket,
    sizeof(outgoingPacket)
  );

  if (result != ESP_OK) {

    Serial.print("ESP-NOW SEND ERROR: ");
    Serial.println(result);
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  Serial.println();
  Serial.println("================================");
  Serial.println("       RIVERSWEEP BANK");
  Serial.println("================================");

  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);

  bool apStarted = WiFi.softAP(
    ssid,
    password,
    WIFI_CHANNEL
  );

  if (!apStarted) {

    Serial.println("FAILED TO START WIFI AP");

    while (true) {
      delay(1000);
    }
  }

  Serial.print("Dashboard WiFi: ");
  Serial.println(ssid);

  Serial.print("Dashboard IP: ");
  Serial.println(WiFi.softAPIP());

  setupESPNow();

  server.on("/", handleRoot);
  server.on("/cmd", handleCommand);
  server.on("/status", handleStatus);
  server.on("/telemetry", handleTelemetry);

  server.begin();

  Serial.println("WEB SERVER READY");
  Serial.println("BANK READY");

  lastDashboardCommand = millis();
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  server.handleClient();

  uint32_t now = millis();

  if (
    dashboardActive &&
    (now - lastDashboardCommand > DASHBOARD_TIMEOUT)
  ) {

    throttle = 0;
    steering = 0;

    updateMotorValues();

    dashboardActive = false;

    Serial.println("DASHBOARD TIMEOUT - STOPPING");
  }

  if (now - lastSendTime >= SEND_INTERVAL) {

    lastSendTime = now;

    sendMotorCommand();
  }
}
