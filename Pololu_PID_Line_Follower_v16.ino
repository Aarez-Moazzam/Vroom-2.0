#include <QTRSensors.h>
#include <Adafruit_NeoPixel.h>

const bool MOTOR_OUTPUT_ENABLED = true;

QTRSensors qtr;
const uint8_t SENSOR_COUNT = 8;

const uint8_t sensorPins[SENSOR_COUNT] = {2, 8, 12, 11, 10, A1, A0, A2};
const char* const sensorPinNames[SENSOR_COUNT] = {
  "A", "B", "C", "D", "E", "F", "G", "H"
};
const uint16_t QTR_TIMEOUT_US = 2500;
const unsigned long CALIBRATION_TIME_MS = 5000;

uint16_t sensorValues[SENSOR_COUNT];
uint16_t filteredValues[SENSOR_COUNT];
bool sensorFilterInitialized = false;

// ---------------- NEOPIXELS ----------------
const uint8_t NEOPIXEL_PIN = A3;
const uint8_t NEOPIXEL_COUNT = 8;
const uint8_t NEOPIXEL_BRIGHTNESS = 30;
const uint16_t LED_ON_THRESHOLD = 450;
const uint16_t LED_OFF_THRESHOLD = 300;
const uint8_t LED_ON_CONFIRM_SAMPLES = 2;
const uint8_t LED_OFF_CONFIRM_SAMPLES = 3;

bool sensorLedIsOn[8] = {false, false, false, false, false, false, false, false};
uint8_t ledOnCounter[8] = {0, 0, 0, 0, 0, 0, 0, 0};
uint8_t ledOffCounter[8] = {0, 0, 0, 0, 0, 0, 0, 0};
Adafruit_NeoPixel sensorLeds(NEOPIXEL_COUNT, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

// ---------------- TB6612FNG ----------------
const uint8_t PWMA = 3;
const uint8_t AIN1 = 4;
const uint8_t AIN2 = 5;
const uint8_t BIN2 = 7;
const uint8_t BIN1 = 9;
const uint8_t PWMB = 6;

// PID values [adjust to needs]
float Kp = 3;
float Ki = 0;
float Kd = 0;

// Motor limits [adjust to needs]
const int BASE_SPEED = 100;
const int MAX_SPEED = 125;
const int MAX_CORRECTION = 100;
const int16_t LINE_CENTER = 3500;
const uint16_t LINE_DETECT_SUM_THRESHOLD = 250;
const float INTEGRAL_LIMIT = 20000.0;
const uint8_t MOTOR_RAMP_STEP = 2;

float integral = 0.0;
int16_t lastError = 0;
int currentLeftCommand = 0;
int currentRightCommand = 0;

unsigned long lastDebugPrint = 0;
const unsigned long DEBUG_INTERVAL_MS = 150;

int rampToward(int current, int target, int stepSize) {
  if (current < target) return min(current + stepSize, target);
  if (current > target) return max(current - stepSize, target);
  return current;
}

void setMotor(uint8_t pwmPin, uint8_t in1, uint8_t in2, int speedValue) {
  speedValue = constrain(speedValue, -255, 255);
  if (speedValue > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, speedValue);
  } else if (speedValue < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -speedValue);
  } else {
    analogWrite(pwmPin, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}

void disableMotorDriver() {
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  currentLeftCommand = 0;
  currentRightCommand = 0;
}

void driveMotors(int leftTarget, int rightTarget) {
  if (!MOTOR_OUTPUT_ENABLED) {
    disableMotorDriver();
    return;
  }

  leftTarget = constrain(leftTarget, 0, MAX_SPEED);
  rightTarget = constrain(rightTarget, 0, MAX_SPEED);

  currentLeftCommand = rampToward(currentLeftCommand, leftTarget, MOTOR_RAMP_STEP);
  currentRightCommand = rampToward(currentRightCommand, rightTarget, MOTOR_RAMP_STEP);

  setMotor(PWMA, AIN1, AIN2, currentLeftCommand);
  setMotor(PWMB, BIN1, BIN2, currentRightCommand);
}

void calibrateSensors() {
  Serial.println(F("QTRX-MD-08RC calibration for 5 seconds."));
  Serial.println(F("Move every sensor over BOTH the black line and white floor."));
  unsigned long startTime = millis();
  while (millis() - startTime < CALIBRATION_TIME_MS) {
    qtr.calibrate();
    delay(20);
  }
  Serial.println(F("Calibration complete."));
}

void readSensors() {
  qtr.readCalibrated(sensorValues); 
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    if (!sensorFilterInitialized) {
      filteredValues[i] = sensorValues[i];
    } else {
      filteredValues[i] = (uint16_t)(
        ((uint32_t)filteredValues[i] * 3UL + (uint32_t)sensorValues[i] * 2UL) / 5UL
      );
    }
  }
  sensorFilterInitialized = true;
}

void showRainbowPixel(uint8_t index) {
  static const uint8_t colors[8][3] = {
    {255,   0,   0}, 
    {255,  75,   0}, 
    {255, 190,   0}, 
    {  0, 255,   0},  
    {  0, 210, 150}, 
    {  0,  60, 255},  
    { 75,   0, 255},  
    {190,   0, 255}   
  };
  if (index >= NEOPIXEL_COUNT) return;
  sensorLeds.setPixelColor(index, sensorLeds.Color(
    colors[index][0], colors[index][1], colors[index][2]
  ));
}

void updateSensorLeds() {
  bool changed = false;
  for (uint8_t i = 0; i < NEOPIXEL_COUNT; i++) {
    if (!sensorLedIsOn[i]) {
      ledOffCounter[i] = 0;
      if (filteredValues[i] >= LED_ON_THRESHOLD) {
        if (ledOnCounter[i] < LED_ON_CONFIRM_SAMPLES) ledOnCounter[i]++;
        if (ledOnCounter[i] >= LED_ON_CONFIRM_SAMPLES) {
          sensorLedIsOn[i] = true;
          ledOnCounter[i] = 0;
          showRainbowPixel(i);
          changed = true;
        }
      } else {
        ledOnCounter[i] = 0;
      }
    } else {
      ledOnCounter[i] = 0;
      if (filteredValues[i] <= LED_OFF_THRESHOLD) {
        if (ledOffCounter[i] < LED_OFF_CONFIRM_SAMPLES) ledOffCounter[i]++;
        if (ledOffCounter[i] >= LED_OFF_CONFIRM_SAMPLES) {
          sensorLedIsOn[i] = false;
          ledOffCounter[i] = 0;
          sensorLeds.setPixelColor(i, 0);
          changed = true;
        }
      } else {
        ledOffCounter[i] = 0;
      }
    }
  }
  if (changed) sensorLeds.show();
}

void runNeoPixelHardwareTest() {
  Serial.println(F("NeoPixel self-test: pixels 1 to 8 should light one by one."));
  sensorLeds.clear();
  sensorLeds.show();
  for (uint8_t i = 0; i < NEOPIXEL_COUNT; i++) {
    sensorLeds.clear();
    showRainbowPixel(i);
    sensorLeds.show();
    delay(120);
  }
  sensorLeds.clear();
  sensorLeds.show();
}

void printDebug(uint16_t position, uint32_t signalSum) {
  if (millis() - lastDebugPrint < DEBUG_INTERVAL_MS) return;
  lastDebugPrint = millis();
  Serial.print(F("QTR A0..A7: "));
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    Serial.print(filteredValues[i]);
    if (i < SENSOR_COUNT - 1) Serial.print(' ');
  }
  Serial.print(F(" | sum=")); Serial.print(signalSum);
  Serial.print(F(" | pos=")); Serial.print(position);
  Serial.print(F(" | LEDs="));
  for (uint8_t i = 0; i < NEOPIXEL_COUNT; i++) Serial.print(sensorLedIsOn[i] ? '1' : '0');
  Serial.print(F(" | motors="));
  Serial.println(MOTOR_OUTPUT_ENABLED ? F("ARMED") : F("DISABLED - safe mode"));
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN2, OUTPUT);
  disableMotorDriver();

  sensorLeds.begin();
  sensorLeds.setBrightness(NEOPIXEL_BRIGHTNESS);
  sensorLeds.clear();
  sensorLeds.show();
  runNeoPixelHardwareTest();

  qtr.setTypeRC();
  qtr.setSensorPins(sensorPins, SENSOR_COUNT);
  qtr.setTimeout(QTR_TIMEOUT_US);

  Serial.println();
  Serial.println(F("Pololu PID Line Follower v16 - sensor order confirmed"));
  Serial.println(F("Sensor mode: QTR RC timing (not analogRead)."));
  Serial.println(F("Sensor order: A0 A1 A2 A3 A4 A5 A6 A7 (A5 and A7 not swapped)."));
  Serial.println(F("TB6612 pins: PWMA=D5, AIN1=D6, AIN2=D7, BIN1=D9, PWMB=D10, BIN2=D11."));
  Serial.println(F("TB6612 STBY must be tied HIGH to regulated 5V; no MCU pin is used."));
  Serial.println(F("QTR outputs: A0-A7; NeoPixel DIN: D4."));
  Serial.println(F("Motor output is enabled. Test with wheels lifted before floor testing."));

  calibrateSensors();
  qtr.readCalibrated(sensorValues);
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) filteredValues[i] = sensorValues[i];
  sensorFilterInitialized = true;

  Serial.println(F("Ready. Put the sensor over the line; PID motor control is active."));
}

// ---------------- MAIN LOOP ----------------
void loop() {
  
  readSensors();
  updateSensorLeds();

  uint32_t signalSum = 0;
  uint32_t weightedSum = 0;
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    signalSum += filteredValues[i];
    weightedSum += (uint32_t)filteredValues[i] * (uint32_t)i * 1000UL;
  }

  uint16_t linePosition = LINE_CENTER;
  if (signalSum > 0) linePosition = (uint16_t)(weightedSum / signalSum);
  printDebug(linePosition, signalSum);

  if (signalSum < LINE_DETECT_SUM_THRESHOLD) {
    integral = 0.0;
    lastError = 0;
    disableMotorDriver();
    return;
  }

  if (!MOTOR_OUTPUT_ENABLED) {
    disableMotorDriver();
    return;
  }

  int16_t error = (int16_t)linePosition - LINE_CENTER;
  integral += error;
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  int16_t derivative = error - lastError;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  correction = constrain(correction, (float)-MAX_CORRECTION, (float)MAX_CORRECTION);

  int leftSpeed = BASE_SPEED + (int)correction;
  int rightSpeed = BASE_SPEED - (int)correction;
  leftSpeed = constrain(leftSpeed, 0, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, 0, MAX_SPEED);

  driveMotors(leftSpeed, rightSpeed);
  lastError = error;
}
