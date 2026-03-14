# Self-Balancing-Robot-Arduino
#include <MPU6050_tockn.h>
#include <Wire.h>
#include <IRremote.h>

// ขามอเตอร์
#define IN1 13
#define IN2 12
#define ENA 6
#define ENB 5
#define IN3 9
#define IN4 8

#define IR_RECEIVE_PIN 4
IRrecv irrecv(IR_RECEIVE_PIN);

MPU6050 mpu6050(Wire);

// --- PID Parameters ---
float kp = 30;
float ki = 1;
float kd = 35;

float targetAngle = 2.0; // ค่า Setpoint พื้นฐาน
float currentSetpoint = 2.0; 
float error, lastError, integral, derivative, output;

// --- Control Variables ---
int remoteTurn = 0;
float moveStep = 0;
unsigned long lastIRTime = 0;
String inputString = "";

void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu6050.begin();
  
  Serial.println("Calculating Gyro Offsets... Keep Robot Steady");
  mpu6050.calcGyroOffsets(true);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  irrecv.enableIRIn();
  
  Serial.println("System Ready!");
}

void loop() {
  checkIR();
  handleSerial();

  mpu6050.update();
  float currentAngle = mpu6050.getAngleY();

  // Safety Switch: ถ้าล้มเกิน 40 องศาให้ตัดไฟมอเตอร์
  if (abs(currentAngle) > 40) {
    stopMotors();
    integral = 0; // ล้างค่าสะสม
  } else {
    pidControl(currentAngle);
  }

  delay(10); // Loop Frequency ~100Hz
}

// --- การควบคุม PID ---
void pidControl(float pitch) {
  // คำนวณ Setpoint ใหม่ตามการสั่งเดินหน้า/ถอยหลัง
  float finalSetpoint = currentSetpoint + moveStep;
  
  error = finalSetpoint - pitch;
  integral += error;
  integral = constrain(integral, -100, 100); // กัน Integral windup
  derivative = error - lastError;
  
  output = (kp * error) + (ki * integral) + (kd * derivative);
  output = constrain(output, -255, 255);

  lastError = error;
  motorDrive(output);
}

// --- การขับมอเตอร์ ---
void motorDrive(float speed) {
  // ผสมค่าการเลี้ยว (remoteTurn) เข้าไปในความเร็วซ้าย-ขวา
  int leftSpeed = speed - remoteTurn;
  int rightSpeed = speed + remoteTurn;

  // ควบคุมล้อซ้าย (IN1, IN2)
  if (leftSpeed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }

  // ควบคุมล้อขวา (IN3, IN4)
  if (rightSpeed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  analogWrite(ENA, constrain(abs(leftSpeed), 0, 255));
  analogWrite(ENB, constrain(abs(rightSpeed), 0, 255));
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// --- ระบบรับคำสั่งรีโมท ---
void checkIR() {
  if (irrecv.decode()) {
    uint32_t code = irrecv.decodedIRData.decodedRawData;
    lastIRTime = millis();

    switch (code) {
      case 0xFF629D: moveStep = -2.0; break;  // เดินหน้า (เอียงตัวไปข้างหน้า)
      case 0xFFA857: moveStep = 2.0;  break;  // ถอยหลัง
      case 0xFF22DD: remoteTurn = -40; break; // เลี้ยวซ้าย
      case 0xFFC23D: remoteTurn = 40;  break; // เลี้ยวขวา
      case 0xFF38C7:                          // ปุ่มหยุด
        moveStep = 0; 
        remoteTurn = 0; 
        break;
    }
    irrecv.resume();
  }

  // ถ้าไม่มีการกดปุ่มต่อเนื่อง ให้รีเซ็ตค่าการเลี้ยวและเดินหน้า
  if (millis() - lastIRTime > 200) {
    remoteTurn = 0;
    moveStep = 0;
  }
}

// --- ระบบจูนผ่าน Serial ---
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      inputString.trim();
      if (inputString.startsWith("kp=")) kp = inputString.substring(3).toFloat();
      if (inputString.startsWith("ki=")) ki = inputString.substring(3).toFloat();
      if (inputString.startsWith("kd=")) kd = inputString.substring(3).toFloat();
      Serial.print("PID updated: P="); Serial.print(kp);
      Serial.print(" I="); Serial.print(ki);
      Serial.print(" D="); Serial.println(kd);
      inputString = "";
    } else {
      inputString += c;
    }
  }
}


