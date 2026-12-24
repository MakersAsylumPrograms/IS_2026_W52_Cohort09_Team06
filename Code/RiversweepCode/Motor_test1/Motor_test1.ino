
/*
  RIVERSWEEP - TWO MOTOR TEST
  ESP32 + L298N
*/

// MOTOR 1 (LEFT)
#define ENA 25
#define IN1 26
#define IN2 27

// MOTOR 2 (RIGHT)
#define ENB 33
#define IN3 32
#define IN4 14

// Motor 1 control
void setMotor1(int speed) {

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

// Motor 2 control
void setMotor2(int speed) {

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

// Stop both motors
void stopMotors() {
  setMotor1(0);
  setMotor2(0);
}

void setup() {

  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  Serial.println("RIVERSWEEP TWO MOTOR TEST");
}

void loop() {

  // Both motors forward
  Serial.println("Both motors forward");
  setMotor1(150);
  setMotor2(150);
  delay(3000);

  stopMotors();
  delay(1500);

  // Both motors faster
  Serial.println("Both motors at 75%");
  setMotor1(192);
  setMotor2(192);
  delay(3000);

  stopMotors();
  delay(1500);

  // Different speeds
  Serial.println("Different motor speeds");
  setMotor1(100);
  setMotor2(200);
  delay(3000);

  stopMotors();
  delay(1500);

  // Reverse
  Serial.println("Both motors reverse");
  setMotor1(-150);
  setMotor2(-150);
  delay(3000);

  stopMotors();
  delay(3000);
}
