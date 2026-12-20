#include <Wire.h>
#include <ESP32Servo.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>


// PIN / MPU SETTINGS

#define MPU_ADDR 0x68

const int SDA_PIN = D4;
const int SCL_PIN = D5;
const int SERVO_PIN = D2;


// SERVO POSITIONS

const int STRAIGHT_SERVO = 0;
const int CORNER_SERVO   = 45;
const int BRAKING_SERVO  = 90;

// Actual physical wing angles

const float STRAIGHT_ANGLE = -2.0;
const float CORNER_ANGLE   = 45.0;
const float BRAKING_ANGLE  = 90.0;


// ACCELERATION THRESHOLDS

const float BRAKING_THRESHOLD = -0.20;
const float BRAKING_EXIT_THRESHOLD = -0.05;

const float CORNERING_THRESHOLD = 0.15;
const float CORNERING_EXIT_THRESHOLD = 0.10;


// STATE TIMING / DEBOUNCE

const unsigned long MIN_BRAKE_TIME = 300;
const int BRAKE_TRIGGER_SAMPLES = 5;
const int CORNER_TRIGGER_SAMPLES = 5;

unsigned long brakeStartTime = 0;
int brakeCount = 0;
int cornerCount = 0;


// FILTER

const float FILTER_ALPHA = 0.35;

float filteredLongitudinal = 0.0;
float filteredLateral = 0.0;
float filteredVertical = 0.0;


// CALIBRATION OFFSETS

float xOffset = 0.0;
float yOffset = 0.0;
float zOffset = 0.0;


// ACCELERATION VALUES

float longitudinal = 0.0;
float lateral = 0.0;
float vertical = 0.0;


// MAXIMUM VALUES

float maxForward = 0.0;
float maxBraking = 0.0;

float maxRight = 0.0;
float maxLeft = 0.0;

float maxUp = 0.0;
float maxDown = 0.0;


// WING STATES

enum WingState {
  STRAIGHT,
  CORNERING,
  BRAKING
};

WingState currentState = STRAIGHT;


// SERVO

Servo wingServo;


// BLE SETTINGS

BLEServer* bleServer = nullptr;
BLECharacteristic* telemetryCharacteristic = nullptr;
BLECharacteristic* resetCharacteristic = nullptr;

bool deviceConnected = false;


// BLE UUIDs

#define SERVICE_UUID \
  "4fafc201-1fb5-459e-8fcc-c5c9c331914b"

#define TELEMETRY_UUID \
  "beb5483e-36e1-4688-b7f5-ea07361b26a8"

#define RESET_UUID \
  "beb5483e-36e1-4688-b7f5-ea07361b26a9"


// RUN TIMER

unsigned long runStartTime = 0;


// FORWARD DECLARATIONS

void resetMaximums();


// BLE CALLBACKS

class ServerCallbacks : public BLEServerCallbacks {

  void onConnect(BLEServer* server) {

    deviceConnected = true;

    Serial.println();
    Serial.println("==============================");
    Serial.println("BLE CONNECTED");
    Serial.println("==============================");
    Serial.println();
  }

  void onDisconnect(BLEServer* server) {

    deviceConnected = false;

    Serial.println();
    Serial.println("==============================");
    Serial.println("BLE DISCONNECTED");
    Serial.println("==============================");
    Serial.println();

    server->startAdvertising();
  }
};


// RESET CALLBACK

class ResetCallbacks : public BLECharacteristicCallbacks {

  void onWrite(BLECharacteristic* characteristic) {

    String value = characteristic->getValue();

    if (value.length() > 0) {

      if (value == "RESET") {

        resetMaximums();

        Serial.println();
        Serial.println("MAXIMUM VALUES RESET");
        Serial.println();
      }
    }
  }
};


// RESET MAXIMUM VALUES

void resetMaximums() {

  maxForward = 0.0;
  maxBraking = 0.0;

  maxRight = 0.0;
  maxLeft = 0.0;

  maxUp = 0.0;
  maxDown = 0.0;

  runStartTime = millis();
}


// READ MPU-6050

bool readAccelerometer(float &x, float &y, float &z) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU_ADDR, 6) != 6) {
    return false;
  }

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();

  x = ax / 16384.0;
  y = ay / 16384.0;
  z = az / 16384.0;

  return true;
}


// CALIBRATION

void calibrateSensor() {

  delay(3000);

  float totalX = 0.0;
  float totalY = 0.0;
  float totalZ = 0.0;

  int validSamples = 0;

  while (validSamples < 300) {

    float x;
    float y;
    float z;

    if (readAccelerometer(x, y, z)) {

      totalX += x;
      totalY += y;
      totalZ += z;

      validSamples++;
    }

    delay(5);
  }

  xOffset = totalX / validSamples;
  yOffset = totalY / validSamples;
  zOffset = totalZ / validSamples;
}


// SET WING STATE

void setWingState(WingState newState) {

  if (newState == currentState) {
    return;
  }

  currentState = newState;

  if (currentState == STRAIGHT) {

    wingServo.write(STRAIGHT_SERVO);
  }

  else if (currentState == CORNERING) {

    wingServo.write(CORNER_SERVO);
  }

  else if (currentState == BRAKING) {

    wingServo.write(BRAKING_SERVO);
  }
}


// GET STATE NAME

String getStateName() {

  if (currentState == STRAIGHT) {
    return "STRAIGHT";
  }

  if (currentState == CORNERING) {
    return "CORNERING";
  }

  if (currentState == BRAKING) {
    return "BRAKING";
  }

  return "UNKNOWN";
}


// GET WING ANGLE

float getWingAngle() {

  if (currentState == STRAIGHT) {
    return STRAIGHT_ANGLE;
  }

  if (currentState == CORNERING) {
    return CORNER_ANGLE;
  }

  if (currentState == BRAKING) {
    return BRAKING_ANGLE;
  }

  return 0.0;
}


// UPDATE WING STATE
// CORNERING HAS PRIORITY OVER BRAKING

void updateWingState() {

  unsigned long now = millis();

  // CORNERING (held)

  if (currentState == CORNERING) {

    if (fabsf(filteredLateral) < CORNERING_EXIT_THRESHOLD) {

      cornerCount = 0;

      setWingState(STRAIGHT);
    }
    else {
      return;
    }
  }

  // CORNERING (entry)

  if (fabsf(filteredLateral) > CORNERING_THRESHOLD) {

    cornerCount++;

    if (cornerCount >= CORNER_TRIGGER_SAMPLES) {

      cornerCount = 0;
      brakeCount = 0;

      setWingState(CORNERING);

      return;
    }
  }

  else {

    cornerCount = 0;
  }

  // BRAKING (held)

  if (currentState == BRAKING) {

    if (now - brakeStartTime >= MIN_BRAKE_TIME &&
        filteredLongitudinal > BRAKING_EXIT_THRESHOLD) {

      setWingState(STRAIGHT);
    }
    else {
      return;
    }
  }

  // BRAKING (entry)

  if (filteredLongitudinal < BRAKING_THRESHOLD) {

    brakeCount++;

    if (brakeCount >= BRAKE_TRIGGER_SAMPLES) {

      brakeCount = 0;

      brakeStartTime = now;

      setWingState(BRAKING);

      return;
    }
  }

  else {

    brakeCount = 0;
  }

  setWingState(STRAIGHT);
}


// UPDATE MAXIMUMS

void updateMaximums() {

  if (filteredLongitudinal > maxForward) {

    maxForward = filteredLongitudinal;
  }

  if (filteredLongitudinal < maxBraking) {

    maxBraking = filteredLongitudinal;
  }

  if (filteredLateral > maxRight) {

    maxRight = filteredLateral;
  }

  if (filteredLateral < maxLeft) {

    maxLeft = filteredLateral;
  }

  if (filteredVertical > maxUp) {

    maxUp = filteredVertical;
  }

  if (filteredVertical < maxDown) {

    maxDown = filteredVertical;
  }
}


// SEND BLE TELEMETRY

void sendTelemetry() {

  if (!deviceConnected) {
    return;
  }

  unsigned long elapsed = millis() - runStartTime;

  float timeSeconds = elapsed / 1000.0;

  String packet = "";

  packet += String(timeSeconds, 2);
  packet += ",";

  packet += String(filteredLongitudinal, 3);
  packet += ",";

  packet += String(filteredLateral, 3);
  packet += ",";

  packet += String(filteredVertical, 3);
  packet += ",";

  packet += String(maxForward, 3);
  packet += ",";

  packet += String(maxBraking, 3);
  packet += ",";

  packet += String(maxRight, 3);
  packet += ",";

  packet += String(maxLeft, 3);
  packet += ",";

  packet += String(maxUp, 3);
  packet += ",";

  packet += String(maxDown, 3);
  packet += ",";

  packet += getStateName();
  packet += ",";

  packet += String(getWingAngle(), 1);

  telemetryCharacteristic->setValue(packet.c_str());

  telemetryCharacteristic->notify();
}


// PRINT SERIAL TELEMETRY

void printTelemetry() {

  Serial.print("State: ");
  Serial.print(getStateName());

  Serial.print(" | Wing: ");
  Serial.print(getWingAngle(), 1);
  Serial.print("°");

  Serial.print(" | Long: ");
  Serial.print(filteredLongitudinal, 3);
  Serial.print(" g");

  Serial.print(" | Lat: ");
  Serial.print(filteredLateral, 3);
  Serial.print(" g");

  Serial.print(" | Vert: ");
  Serial.print(filteredVertical, 3);
  Serial.print(" g");

  Serial.println();
}


// SETUP BLE

void setupBLE() {

  BLEDevice::init("RC_CAR");

  BLEDevice::setMTU(247);

  bleServer = BLEDevice::createServer();

  bleServer->setCallbacks(new ServerCallbacks());

  BLEService* telemetryService =
      bleServer->createService(SERVICE_UUID);

  telemetryCharacteristic =
      telemetryService->createCharacteristic(
        TELEMETRY_UUID,
        BLECharacteristic::PROPERTY_READ |
        BLECharacteristic::PROPERTY_NOTIFY
      );

  telemetryCharacteristic->addDescriptor(
      new BLE2902()
  );

  resetCharacteristic =
      telemetryService->createCharacteristic(
        RESET_UUID,
        BLECharacteristic::PROPERTY_WRITE
      );

  resetCharacteristic->setCallbacks(
      new ResetCallbacks()
  );

  telemetryService->start();

  BLEAdvertising* advertising =
      BLEDevice::getAdvertising();

  advertising->addServiceUUID(SERVICE_UUID);

  advertising->setScanResponse(true);

  advertising->setMinPreferred(0x06);

  advertising->setMinPreferred(0x12);

  BLEDevice::startAdvertising();
}


// SETUP

void setup() {

  Serial.begin(115200);

  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);

  Wire.setClock(400000);

  // Wake MPU-6050

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  // Accelerometer range: +/- 2 g

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  // Digital low-pass filter: ~21 Hz bandwidth

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x04);
  Wire.endTransmission();

  wingServo.setPeriodHertz(50);

  wingServo.attach(
      SERVO_PIN,
      500,
      2500
  );

  wingServo.write(STRAIGHT_SERVO);

  calibrateSensor();

  resetMaximums();

  setupBLE();
}


// LOOP

void loop() {

  static unsigned long lastSensorUpdate = 0;

  static unsigned long lastBLEUpdate = 0;

  static unsigned long lastSerialUpdate = 0;

  unsigned long currentTime = millis();

  // SENSOR UPDATE

  if (currentTime - lastSensorUpdate >= 10) {

    lastSensorUpdate = currentTime;

    float rawX;
    float rawY;
    float rawZ;

    if (!readAccelerometer(rawX, rawY, rawZ)) {

      delay(10);

      return;
    }

    longitudinal = -(rawX - xOffset);

    lateral = rawY - yOffset;

    vertical = rawZ - zOffset;

    filteredLongitudinal =
        FILTER_ALPHA * longitudinal +
        (1.0 - FILTER_ALPHA) *
        filteredLongitudinal;

    filteredLateral =
        FILTER_ALPHA * lateral +
        (1.0 - FILTER_ALPHA) *
        filteredLateral;

    filteredVertical =
        FILTER_ALPHA * vertical +
        (1.0 - FILTER_ALPHA) *
        filteredVertical;

    updateMaximums();

    updateWingState();
  }

  // BLE UPDATE
  // Send telemetry at approximately 20 Hz

  if (currentTime - lastBLEUpdate >= 50) {

    lastBLEUpdate = currentTime;

    sendTelemetry();
  }

  // SERIAL UPDATE
  // Only print once a phone is connected

  if (deviceConnected &&
      currentTime - lastSerialUpdate >= 100) {

    lastSerialUpdate = currentTime;

    printTelemetry();
  }
}