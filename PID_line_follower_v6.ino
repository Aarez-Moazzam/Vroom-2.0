#include <QTRSensors.h>
#include "Arduino_LED_Matrix.h"

#define PWMA  5
#define AIN1  6
#define AIN2  7
#define STBY  8
#define BIN1  9
#define BIN2  10
#define PWMB  11
#define EMITTER_PIN 12

//Calibrate according to you robot
float Kp = 0.08;
float Ki = 0.0002; 
float Kd = 0.6;

int baseSpeed = 150;
int maxSpeed  = 255;
int minSpeed  = 50;

const int CORRECTION_LIMIT = 150;

int leftMotorBoost  = 0;
int rightMotorBoost = 50;

QTRSensors qtr;
const uint8_t SensorCount = 8;
uint16_t sensorValues[SensorCount];

ArduinoLEDMatrix matrix;

uint32_t frame[3] = {0, 0, 0};

void setPixel(int x, int y, bool on) {       
  if (x < 0 || x > 11 || y < 0 || y > 7) return;
  int bit = y * 12 + x;
  int idx = bit / 32;
  int off = 31 - (bit % 32);
  if (on) frame[idx] |=  (1UL << off);
  else    frame[idx] &= ~(1UL << off);
}

void clearMatrix() {
  frame[0] = frame[1] = frame[2] = 0;
  matrix.loadFrame(frame);
}

void showSensorStrip(uint8_t sensorIndex) {  
  clearMatrix();
  uint8_t row = sensorIndex;
  for (int x = 0; x < 12; x++) {
    setPixel(x, row, true);
  }
  matrix.loadFrame(frame);
}

void showStartup() {
  
  for (int t = 0; t < 10; t++) {              
    clearMatrix();
    int cols = map(t, 0, 9, 1, 12);
    for (int y = 0; y < 8; y++) {
      for (int x = 0; x < cols; x++) setPixel(x, y, true);
    }
    matrix.loadFrame(frame);
    delay(100);
  }
  clearMatrix();
}

void setMotors(int left, int right) {
  left  += leftMotorBoost;
  right += rightMotorBoost;

  left  = constrain(left,  0, maxSpeed);
  right = constrain(right, 0, maxSpeed);

  // ----- Left motor (Motor A) -----
  if (left > 30) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, left);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0);
  }

  // ----- Right motor (Motor B) -----
  if (right > 30) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, right);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0);
  }
}


void setup() {
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  matrix.begin();
  showStartup();

  qtr.setTypeRC();
  qtr.setSensorPins((const uint8_t[]){2, 3, 4, A0, A1, A2, A3, A4}, SensorCount);
  qtr.setEmitterPin(EMITTER_PIN);
  qtr.setTimeout(2500);

  delay(500);
  for (uint16_t i = 0; i < 250; i++) {
    qtr.calibrate();
    delay(20);
  }
}


int lastError = 0;
long integral = 0;

void loop() {
  uint16_t rawPosition = qtr.readLineBlack(sensorValues);

  uint16_t position = (SensorCount - 1) * 1000 - rawPosition;

  uint8_t activeRow = constrain(position / 1000, 0, SensorCount - 1);
  showSensorStrip(activeRow);


  int error = (int)position - 3500;

  if (abs(error) < 2000) {
    integral += error;
    integral = constrain(integral, -5000, 5000);
  } else {
    integral = 0;
  }

  int motorSpeed = (int)(Kp * error + Ki * integral + Kd * (error - lastError));
  lastError = error;

  motorSpeed = constrain(motorSpeed, -CORRECTION_LIMIT, CORRECTION_LIMIT);

  int leftSpeed  = baseSpeed + motorSpeed;
  int rightSpeed = baseSpeed - motorSpeed;

  setMotors(leftSpeed, rightSpeed);
}
