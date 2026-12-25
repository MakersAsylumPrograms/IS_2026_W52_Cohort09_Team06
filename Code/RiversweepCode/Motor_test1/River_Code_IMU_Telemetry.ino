
#include <WiFi.h>
#include <esp_now.h>c:\Users\shvar\Downloads\Bank_Code_IMU_Telemetry\Bank_Code_IMU_Telemetry.ino
#include <esp_wifi.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// ==========================================
// RIVERSWEEP RIVER MOTOR CONTROLLER
// ==========================================

// MOTOR A left
#define ENA 14
#define IN1 27
#define IN2 26

// MOTOR B right 
#define ENB 32
#define IN3 25
#define IN4 33

// BANK ESP32 MAC ADDRESS
uint8_t bankMAC[] = {
  0x68, 0x09, 0x47, 0x87, 0xAA, 0x08
};

#define WIFI_CHANNEL 1

const unsigned long SAFETY_TIMEOUT = 1200;

// ==========================================
// DATA PACKET
// Must match BANK ESP32
// ==========================================

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint32_t seq;
  int16_t left;
  int16_t right;
} Packet;

// Separate IMU telemetry packet; must match BANK code exactly.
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

#define IMU_SDA 21
#define IMU_SCL 22
#define MPU6500_ADDR 0x68
#define MPU6500_ALT_ADDR 0x69
const uint32_t IMU_SEND_INTERVAL = 100;
uint32_t lastImuSend = 0;
uint32_t imuSequence = 0;
uint8_t imuAddress = MPU6500_ADDR;
bool imuAvailable = false;
float gyroXBias = 0.0f, gyroYBias = 0.0f, gyroZBias = 0.0f;
float rollRate = 0.0f, pitchRate = 0.0f, yawRate = 0.0f;
float accelX = 0.0f, accelY = 0.0f, accelZ = 0.0f;
uint32_t lastImuRead = 0;

// ==========================================
// SHARED COMMUNICATION VARIABLES
// ==========================================

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

int16_t receivedLeft = 0;
int16_t receivedRight = 0;

uint32_t receivedSequence = 0;
uint32_t lastPacketTime = 0;

bool newCommand = false;
bool ackPending = false;
bool safetyStopped = false;

// ==========================================
// MOTOR A - LEFT
// ==========================================

void setMotorA(int speed) {

  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  }
  else if (speed < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }

  analogWrite(ENA, abs(speed));
}

// ==========================================
// MOTOR B - RIGHT
// ==========================================

void setMotorB(int speed) {

  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
  else if (speed < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }
  else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }

  analogWrite(ENB, abs(speed));
}

// ==========================================
// STOP BOTH MOTORS
// ==========================================

void stopMotors() {

  setMotorA(0);
  setMotorB(0);

}

// ==========================================
// MPU-6500 I2C AND SENSOR PROCESSING
// Sensor X axis must point toward the FRONT of RiverSweep.
// ==========================================

bool imuWriteRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool imuReadRegisters(uint8_t reg, uint8_t *buffer, size_t length) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t received = Wire.requestFrom((int)imuAddress, (int)length, (int)true);
  if (received != length) return false;
  for (size_t i = 0; i < length; i++) buffer[i] = Wire.read();
  return true;
}

int16_t readInt16(const uint8_t *data) {
  return (int16_t)((data[0] << 8) | data[1]);
}

bool initialiseMPU6500() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);

  uint8_t whoAmI = 0;
  imuAddress = MPU6500_ADDR;
  if (!imuReadRegisters(0x75, &whoAmI, 1)) {
    imuAddress = MPU6500_ALT_ADDR;
    if (!imuReadRegisters(0x75, &whoAmI, 1)) return false;
  }
  if (whoAmI != 0x70 && whoAmI != 0x68) {
    Serial.print("Unexpected MPU WHO_AM_I: 0x");
    Serial.println(whoAmI, HEX);
    return false;
  }

  if (!imuWriteRegister(0x6B, 0x01)) return false; // Wake, gyro X clock
  delay(100);
  imuWriteRegister(0x1A, 0x03); // DLPF
  imuWriteRegister(0x1B, 0x00); // Gyro +/-250 dps
  imuWriteRegister(0x1C, 0x00); // Accel +/-2 g
  imuWriteRegister(0x19, 0x07); // Sample divider
  delay(100);

  // Keep RiverSweep stationary during this short three-axis gyro-bias calibration.
  const int samples = 300;
  int64_t gyroXSum = 0, gyroYSum = 0, gyroZSum = 0;
  uint8_t raw[14];
  int validSamples = 0;
  for (int i = 0; i < samples; i++) {
    if (imuReadRegisters(0x3B, raw, 14)) {
      gyroXSum += readInt16(&raw[8]);
      gyroYSum += readInt16(&raw[10]);
      gyroZSum += readInt16(&raw[12]);
      validSamples++;
    }
    delay(3);
  }
  if (validSamples < 200) return false;
  gyroXBias = (float)gyroXSum / validSamples / 131.0f;
  gyroYBias = (float)gyroYSum / validSamples / 131.0f;
  gyroZBias = (float)gyroZSum / validSamples / 131.0f;
  lastImuRead = micros();
  Serial.print("MPU-6500 ready, address 0x"); Serial.println(imuAddress, HEX);
  Serial.print("Gyro Z bias: "); Serial.println(gyroZBias, 4);
  return true;
}

void updateIMU() {
  uint8_t raw[14];
  if (!imuReadRegisters(0x3B, raw, 14)) return;

  // Accelerometer: +/-2 g range, converted to m/s^2.
  // Sensor-axis readings include gravity.
  accelX = ((float)readInt16(&raw[0]) / 16384.0f) * 9.80665f;
  accelY = ((float)readInt16(&raw[2]) / 16384.0f) * 9.80665f;
  accelZ = ((float)readInt16(&raw[4]) / 16384.0f) * 9.80665f;

  // Gyroscope: +/-250 degrees/second, with stationary bias removed.
  rollRate  = (float)readInt16(&raw[8])  / 131.0f - gyroXBias;
  pitchRate = (float)readInt16(&raw[10]) / 131.0f - gyroYBias;
  yawRate   = (float)readInt16(&raw[12]) / 131.0f - gyroZBias;
}

void sendIMUTelemetry() {
  if (!imuAvailable) return;
  TelemetryPacket telemetry;
  telemetry.type = 3;
  telemetry.seq = ++imuSequence;
  telemetry.rollRate = rollRate;
  telemetry.pitchRate = pitchRate;
  telemetry.yawRate = yawRate;
  telemetry.accelX = accelX;
  telemetry.accelY = accelY;
  telemetry.accelZ = accelZ;
  esp_err_t result = esp_now_send(bankMAC, (uint8_t*)&telemetry, sizeof(telemetry));
  if (result != ESP_OK) {
    Serial.print("IMU telemetry send error: "); Serial.println(result);
  }
}

// ==========================================
// RECEIVE COMMANDS FROM BANK
// ==========================================

void onDataReceived(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int len
) {

  if (len != sizeof(Packet)) return;

  // Only accept our bank ESP32
  if (memcmp(info->src_addr, bankMAC, 6) != 0) {
    return;
  }

  Packet packet;

  memcpy(&packet, data, sizeof(packet));

  if (packet.type != 1) return;

  int16_t left = constrain(packet.left, -255, 255);
  int16_t right = constrain(packet.right, -255, 255);

  // Safely transfer callback data to main loop
  portENTER_CRITICAL(&dataMux);

  receivedLeft = left;
  receivedRight = right;

  receivedSequence = packet.seq;

  lastPacketTime = millis();

  newCommand = true;
  ackPending = true;

  portEXIT_CRITICAL(&dataMux);
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("RIVERSWEEP RIVER MOTOR CONTROLLER");

  // Configure motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  // Configure wireless
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);

  esp_wifi_set_channel(
    WIFI_CHANNEL,
    WIFI_SECOND_CHAN_NONE
  );

  Serial.print("River MAC: ");
  Serial.println(WiFi.macAddress());

  // Initialise MPU-6500. Motor control remains available if the IMU is absent.
  Serial.println("Initialising MPU-6500; keep RiverSweep still...");
  imuAvailable = initialiseMPU6500();
  if (!imuAvailable) Serial.println("WARNING: MPU-6500 not detected; telemetry disabled.");

  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {

    Serial.println("ESP-NOW INITIALIZATION FAILED!");

    return;
  }

  // Register bank as peer
  esp_now_peer_info_t peer = {};

  memcpy(peer.peer_addr, bankMAC, 6);

  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {

    Serial.println("FAILED TO ADD BANK PEER");

    return;
  }

  // Register receive callback
  esp_now_register_recv_cb(onDataReceived);

  lastPacketTime = millis();

  Serial.println("ESP-NOW READY");
  Serial.println("MOTOR CONTROLLER READY");
  Serial.println("WAITING FOR BANK COMMANDS");
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  bool commandAvailable;
  bool acknowledgementAvailable;

  int16_t left;
  int16_t right;

  uint32_t seq;

  // Safely read incoming data
  portENTER_CRITICAL(&dataMux);

  commandAvailable = newCommand;
  acknowledgementAvailable = ackPending;

  left = receivedLeft;
  right = receivedRight;

  seq = receivedSequence;

  newCommand = false;
  ackPending = false;

  uint32_t packetAge = millis() - lastPacketTime;

  portEXIT_CRITICAL(&dataMux);

  // Apply new motor command
  if (commandAvailable) {

    safetyStopped = false;

    setMotorA(left);
    setMotorB(right);

    Serial.print("LEFT: ");
    Serial.print(left);

    Serial.print(" | RIGHT: ");
    Serial.print(right);

    Serial.print(" | SEQUENCE: ");
    Serial.println(seq);
  }

  // Send acknowledgement
  if (acknowledgementAvailable) {

    Packet reply = {};

    reply.type = 2;
    reply.seq = seq;

    reply.left = left;
    reply.right = right;

    esp_now_send(
      bankMAC,
      (uint8_t*)&reply,
      sizeof(reply)
    );
  }

  // Safety timeout
  if (packetAge > SAFETY_TIMEOUT) {

    if (!safetyStopped) {

      stopMotors();

      safetyStopped = true;

      Serial.println(
        "SAFETY STOP - BANK CONNECTION LOST"
      );
    }
  }

  if (imuAvailable) {
    updateIMU();
    uint32_t now = millis();
    if (now - lastImuSend >= IMU_SEND_INTERVAL) {
      lastImuSend = now;
      sendIMUTelemetry();
    }
  }

  delay(2);
}