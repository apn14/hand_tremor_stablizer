#include <Arduino.h>
#include <Adafruit_DRV2605.h>
#include <Adafruit_BNO055.h>
#include <Wire.h>
#include <math.h>

Adafruit_DRV2605 drv;
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);

const uint32_t GYRO_PRINT_INTERVAL_MS = 100;
const uint32_t ZERO_UPDATE_INTERVAL_MS = 5000;
const uint16_t ZERO_SAMPLES = 100;
const uint16_t ZERO_SAMPLE_DELAY_MS = 10;
const float GYRO_MOVE_THRESHOLD_RAD_S = 0.30f;

bool buzzOn = false;
uint32_t lastGyroPrintMs = 0;
uint32_t lastZeroUpdateMs = 0;
float zeroGx = 0.0f;
float zeroGy = 0.0f;
float zeroGz = 0.0f;

void calibrateGyroZero() {
  float sumX = 0.0f;
  float sumY = 0.0f;
  float sumZ = 0.0f;

  for (uint16_t i = 0; i < ZERO_SAMPLES; i++) {
    const imu::Vector<3> gyro = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    sumX += gyro.x();
    sumY += gyro.y();
    sumZ += gyro.z();
    delay(ZERO_SAMPLE_DELAY_MS);
  }

  zeroGx = sumX / ZERO_SAMPLES;
  zeroGy = sumY / ZERO_SAMPLES;
  zeroGz = sumZ / ZERO_SAMPLES;
}

void setup() {
  Serial.begin(115200);

  Wire.begin();
  if (!drv.begin()) {
    Serial.println("DRV2605 not found. Check wiring and power.");
    while (true) {
      delay(1000);
    }
  }

  // Realtime mode lets us generate a simple on/off buzz pattern.
  drv.selectLibrary(1);
  drv.setMode(DRV2605_MODE_REALTIME);

  if (!bno.begin()) {
    Serial.println("BNO055 not found. Check wiring and power.");
    while (true) {
      delay(1000);
    }
  }

  delay(1000);
  bno.setExtCrystalUse(true);

  Serial.println("Calibrating gyro zero point. Keep board still...");
  calibrateGyroZero();
  lastZeroUpdateMs = millis();
  drv.setRealtimeValue(0);

  Serial.println("ms,gx_rad_s,gy_rad_s,gz_rad_s,dx,dy,dz,buzz_on");
}

void loop() {
  const uint32_t now = millis();

  if (now - lastZeroUpdateMs >= ZERO_UPDATE_INTERVAL_MS) {
    // Periodically refresh gyro baseline to reduce drift.
    drv.setRealtimeValue(0);
    buzzOn = false;
    calibrateGyroZero();
    lastZeroUpdateMs = now;
  }

  if (now - lastGyroPrintMs >= GYRO_PRINT_INTERVAL_MS) {
    lastGyroPrintMs = now;
    const imu::Vector<3> gyro = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    const float dx = gyro.x() - zeroGx;
    const float dy = gyro.y() - zeroGy;
    const float dz = gyro.z() - zeroGz;

    buzzOn = fabsf(dx) > GYRO_MOVE_THRESHOLD_RAD_S ||
             fabsf(dy) > GYRO_MOVE_THRESHOLD_RAD_S ||
             fabsf(dz) > GYRO_MOVE_THRESHOLD_RAD_S;
    drv.setRealtimeValue(buzzOn ? 127 : 0);

    Serial.print(now);
    Serial.print(",");
    Serial.print(gyro.x(), 4);
    Serial.print(",");
    Serial.print(gyro.y(), 4);
    Serial.print(",");
    Serial.print(gyro.z(), 4);
    Serial.print(",");
    Serial.print(dx, 4);
    Serial.print(",");
    Serial.print(dy, 4);
    Serial.print(",");
    Serial.print(dz, 4);
    Serial.print(",");
    Serial.println(buzzOn ? 1 : 0);
  }
}
