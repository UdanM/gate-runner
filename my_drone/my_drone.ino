// Your code lives here. Ask Codex to build it up, one step at a time.
//
// Wiring: MPU6050 VCC -> 3V3, GND -> GND, SDA -> GPIO 21, SCL -> GPIO 22
// Built-in LED: GPIO 2. Serial Monitor: 115200 baud.
//
// Stuck? Pick a checkpoint in the PlatformIO env switcher (bottom bar) and upload it.
// Then ask Codex to copy that checkpoint into this file so you can carry on from there.

#include <Arduino.h>
#include <Wire.h>

const int ledPin = 2;
const uint8_t sensorAddress = 0x68;
const float countsPerG = 16384.0f;
const float countsPerDegreePerSecond = 131.0f;

struct Quaternion {
  float w, x, y, z;
};

Quaternion orientation{1.0f, 0.0f, 0.0f, 0.0f};
const float tiltCorrectionGain = 0.8f;
uint32_t lastReadingUs;

void writeSensorRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(sensorAddress);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

int16_t readAxis() {
  // Each axis is a signed 16-bit value, with the high byte first.
  uint16_t highByteValue = Wire.read();
  uint16_t lowByteValue = Wire.read();
  return static_cast<int16_t>((highByteValue << 8) | lowByteValue);
}

bool updateOrientation() {
  // Subtract before converting to seconds so micros() can wrap around.
  uint32_t nowUs = micros();
  float dt = (nowUs - lastReadingUs) / 1000000.0f;
  lastReadingUs = nowUs;

  Wire.beginTransmission(sensorAddress);
  Wire.write(0x3B);  // Read acceleration and gyro in one transfer.
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(sensorAddress, uint8_t(14)) != 14) {
    Serial.println("# MPU6050 read error. Check SDA on 21 and SCL on 22.");
    return false;
  }

  float x = readAxis() / countsPerG;
  float y = readAxis() / countsPerG;
  float z = readAxis() / countsPerG;

  Wire.read();  // Skip the two temperature bytes before the gyro data.
  Wire.read();
  float gyroX = readAxis() / countsPerDegreePerSecond * DEG_TO_RAD;
  float gyroY = readAxis() / countsPerDegreePerSecond * DEG_TO_RAD;
  float gyroZ = readAxis() / countsPerDegreePerSecond * DEG_TO_RAD;

  const Quaternion q = orientation;
  float accelLength = sqrtf(x * x + y * y + z * z);
  if (accelLength > 0.0f) {
    x /= accelLength;
    y /= accelLength;
    z /= accelLength;

    // Predict the direction the accelerometer should see from gravity alone.
    float upX = 2.0f * (q.x * q.z - q.w * q.y);
    float upY = 2.0f * (q.w * q.x + q.y * q.z);
    float upZ = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);

    // Mahony feedback uses the cross product to correct the gyro rates.
    gyroX += tiltCorrectionGain * (y * upZ - z * upY);
    gyroY += tiltCorrectionGain * (z * upX - x * upZ);
    gyroZ += tiltCorrectionGain * (x * upY - y * upX);
  }

  // Integrate all four components from the same previous quaternion.
  float halfDt = 0.5f * dt;
  Quaternion next{
    q.w + halfDt * (-q.x * gyroX - q.y * gyroY - q.z * gyroZ),
    q.x + halfDt * ( q.w * gyroX + q.y * gyroZ - q.z * gyroY),
    q.y + halfDt * ( q.w * gyroY + q.z * gyroX - q.x * gyroZ),
    q.z + halfDt * ( q.w * gyroZ + q.x * gyroY - q.y * gyroX)
  };
  float length = sqrtf(next.w * next.w + next.x * next.x +
                       next.y * next.y + next.z * next.z);
  orientation = {next.w / length, next.x / length, next.y / length, next.z / length};
  return true;
}

void printOrientation() {
  const Quaternion &q = orientation;
  float roll = atan2f(2.0f * (q.w * q.x + q.y * q.z),
                      1.0f - 2.0f * (q.x * q.x + q.y * q.y)) * RAD_TO_DEG;
  float pitchSine = 2.0f * (q.w * q.y - q.z * q.x);
  float pitch = asinf(constrain(pitchSine, -1.0f, 1.0f)) * RAD_TO_DEG;
  float yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y),
                     1.0f - 2.0f * (q.y * q.y + q.z * q.z)) * RAD_TO_DEG;
  Serial.printf("%.2f/%.2f/%.2f\n", roll, pitch, yaw);
}

void setup() {
  pinMode(ledPin, OUTPUT);
  Serial.begin(115200);

  Wire.begin(21, 22, 100000);
  writeSensorRegister(0x6B, 0x00);  // Wake the MPU6050.
  writeSensorRegister(0x1C, 0x00);  // Set the accelerometer to ±2 g.
  writeSensorRegister(0x1B, 0x00);  // Set the gyroscope to ±250 degrees per second.
  lastReadingUs = micros();
}

void loop() {
  // Blink without waiting half a second between gyro readings.
  digitalWrite(ledPin, millis() % 1000 < 500 ? HIGH : LOW);
  if (updateOrientation()) {
    printOrientation();
  }
  delay(25);
}
