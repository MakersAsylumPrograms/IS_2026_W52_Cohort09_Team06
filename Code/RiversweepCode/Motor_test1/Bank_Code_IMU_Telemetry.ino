
#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

// =====================================================
// WIFI SETTINGS
// =====================================================

const char* ssid = "RiverSweep";
const char* password = "river123";

WebServer server(80);

const int WIFI_CHANNEL = 1;

// RIVER ESP32 MAC ADDRESS
uint8_t riverMAC[] = {
  0x00, 0x70, 0x07, 0xA2, 0x2F, 0xD4
};

// =====================================================
// ESP-NOW PACKET
// MUST MATCH THE RIVER ESP32 CODE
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
// MOTOR CONTROL VARIABLES
// =====================================================

volatile int16_t desiredLeft = 0;
volatile int16_t desiredRight = 0;

int throttle = 0;
int steering = 0;

const int STEERING_POWER = 150;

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

// Separate IMU telemetry packet. Motor/ACK Packet remains unchanged.
typedef struct __attribute__((packed)) {
  uint8_t type;              // 3 = IMU telemetry
  uint32_t seq;
  float rollRate;            // deg/s, gyro X
  float pitchRate;           // deg/s, gyro Y
  float yawRate;             // deg/s, gyro Z
  float accelX;              // m/s^2, includes gravity
  float accelY;              // m/s^2, includes gravity
  float accelZ;              // m/s^2, includes gravity
} TelemetryPacket;

volatile float imuRollRate = 0.0f;
volatile float imuPitchRate = 0.0f;
volatile float imuYawRate = 0.0f;
volatile float imuAccelX = 0.0f;
volatile float imuAccelY = 0.0f;
volatile float imuAccelZ = 0.0f;
volatile uint32_t lastImuTime = 0;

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
    lastImuTime = millis();
  }
}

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
}

.subtitle {
  color: #9baab5;
  margin-bottom: 20px;
}

.status {
  display: inline-block;
  padding: 9px 18px;
  border-radius: 20px;
  background: #633333;
  margin-bottom: 25px;
  font-weight: bold;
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
}

.panel h2 {
  margin-top: 0;
  font-size: 20px;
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
    #a83e3e 0%,
    #633333 45%,
    #344452 50%,
    #176b42 55%,
    #219b61 100%
  );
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
}

.throttleValue {
  font-size: 30px;
  font-weight: bold;
  margin-top: 5px;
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

/* MOTION TELEMETRY */
.telemetry {
  width: 100%; max-width: 475px; margin: 28px auto 0;
  padding: 20px; background: #1d2a35; border-radius: 18px; text-align: left;
}
.telemetry h2 { margin: 0 0 8px; text-align: center; font-size: 20px; }
.telemetrySubheading {
  margin: 16px 0 9px; color: #9fb2c0; font-size: 12px;
  font-weight: bold; letter-spacing: 1px;
}
.telemetryGrid { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 10px; }
.telemetryCard { padding: 13px 9px; background: #263744; border-radius: 12px; min-width: 0; text-align: center; }
.telemetryLabel { color: #aebbc5; font-size: 11px; font-weight: bold; letter-spacing: .4px; }
.telemetryValue { margin-top: 8px; font-size: 23px; font-weight: bold; overflow-wrap: anywhere; }
.telemetryValue small { display: block; margin-top: 3px; color: #aebbc5; font-size: 11px; font-weight: normal; }
.telemetryFoot { margin-top: 14px; text-align: center; color: #aebbc5; font-size: 12px; }
.telemetryNote { margin-top: 8px; color: #8799a6; font-size: 11px; line-height: 1.4; text-align: center; }

@media(max-width: 500px) {
  .controls {
    gap: 15px;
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

  <!-- THROTTLE -->

  <div class="panel">

    <h2>THROTTLE</h2>

    <div class="throttleArea">

      <div class="track" id="track">

        <div class="zeroLine"></div>

        <div class="thumb" id="thumb"></div>

      </div>

    </div>

    <div class="throttleValue" id="throttleValue">
      0
    </div>

    <div class="throttleLabel" id="throttleLabel">
      STOPPED
    </div>

  </div>


  <!-- STEERING -->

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

<div class="telemetry">
  <h2>MOTION TELEMETRY</h2>

  <div class="telemetrySubheading">ANGULAR VELOCITY — GYROSCOPE</div>
  <div class="telemetryGrid">
    <div class="telemetryCard">
      <div class="telemetryLabel">ROLL RATE · X</div>
      <div class="telemetryValue"><span id="rollRate">--</span><small>°/s</small></div>
    </div>
    <div class="telemetryCard">
      <div class="telemetryLabel">PITCH RATE · Y</div>
      <div class="telemetryValue"><span id="pitchRate">--</span><small>°/s</small></div>
    </div>
    <div class="telemetryCard">
      <div class="telemetryLabel">YAW RATE · Z</div>
      <div class="telemetryValue"><span id="yawRate">--</span><small>°/s</small></div>
    </div>
  </div>

  <div class="telemetrySubheading">LINEAR ACCELERATION — ACCELEROMETER</div>
  <div class="telemetryGrid">
    <div class="telemetryCard">
      <div class="telemetryLabel">X AXIS</div>
      <div class="telemetryValue"><span id="accelX">--</span><small>m/s²</small></div>
    </div>
    <div class="telemetryCard">
      <div class="telemetryLabel">Y AXIS</div>
      <div class="telemetryValue"><span id="accelY">--</span><small>m/s²</small></div>
    </div>
    <div class="telemetryCard">
      <div class="telemetryLabel">Z AXIS</div>
      <div class="telemetryValue"><span id="accelZ">--</span><small>m/s²</small></div>
    </div>
  </div>

  <div class="telemetryFoot" id="telemetryStatus">WAITING FOR IMU</div>
  <div class="telemetryNote">Acceleration readings include gravity. Axis labels refer to the MPU-6500's physical sensor axes.</div>
</div>

<script>

// ================================================
// CONTROL VARIABLES
// ================================================

let throttle = 0;
let steering = 0;

let busy = false;
let lastSentThrottle = 0;

// ================================================
// THROTTLE CONTROL
// ================================================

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
  }

  else if (throttle < 0) {
    throttleLabel.textContent = "REVERSE";
    throttleLabel.style.color = "#ff6868";
  }

  else {
    throttleLabel.textContent = "STOPPED";
    throttleLabel.style.color = "#aebbc5";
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


// ================================================
// STEERING CONTROL
// ================================================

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


// ================================================
// EMERGENCY STOP
// ================================================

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


// ================================================
// SEND COMMANDS TO BANK ESP32
// ================================================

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

  }

  catch(error) {

    console.log("Dashboard communication error");

  }

  finally {

    busy = false;

  }

}


// Send controls every 150ms

setInterval(sendCommand, 150);


// ================================================
// CONNECTION STATUS
// ================================================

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

    }

    else {

      status.textContent = "DISCONNECTED";
      status.classList.remove("connected");

    }

  }

  catch(error) {

    const status = document.getElementById("status");

    status.textContent = "DISCONNECTED";
    status.classList.remove("connected");

  }

}

setInterval(checkStatus, 500);


// ================================================
// MOTION TELEMETRY
// ================================================

async function updateTelemetry() {
  try {
    const response = await fetch("/telemetry", { cache: "no-store" });
    if (!response.ok) throw new Error("Telemetry unavailable");
    const data = await response.json();
    if (!data.valid) {
      document.getElementById("telemetryStatus").textContent = "WAITING FOR IMU DATA";
      return;
    }
    document.getElementById("rollRate").textContent = data.rollRate.toFixed(1);
    document.getElementById("pitchRate").textContent = data.pitchRate.toFixed(1);
    document.getElementById("yawRate").textContent = data.yawRate.toFixed(1);
    document.getElementById("accelX").textContent = data.accelX.toFixed(2);
    document.getElementById("accelY").textContent = data.accelY.toFixed(2);
    document.getElementById("accelZ").textContent = data.accelZ.toFixed(2);
    document.getElementById("telemetryStatus").textContent = "LIVE IMU DATA";
  } catch (error) {
    document.getElementById("telemetryStatus").textContent = "IMU DATA UNAVAILABLE";
  }
}
setInterval(updateTelemetry, 200);

// INITIAL STATE
// ================================================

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


// Receive throttle and steering from dashboard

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


// Dashboard connection status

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
// IMU TELEMETRY HTTP HANDLER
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

  // Start WiFi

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

  // Initialize ESP-NOW

  setupESPNow();

  // Start dashboard routes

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

  // -----------------------------------------------
  // DASHBOARD SAFETY TIMEOUT
  // -----------------------------------------------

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

  // -----------------------------------------------
  // SEND ESP-NOW COMMANDS EVERY 100ms
  // -----------------------------------------------

  if (now - lastSendTime >= SEND_INTERVAL) {

    lastSendTime = now;

    sendMotorCommand();

  }

}
