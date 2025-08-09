//Venkat's Workspace

#include <Wire.h>
#include <Adafruit_LSM6DSOX.h>
#include "Kalman.h"   

Adafruit_LSM6DSOX lsm6ds;

#define SDA_PIN 15
#define SCL_PIN 16

// Kalman filter objects for roll and pitch
Kalman kalmanRoll;
Kalman kalmanPitch;

// Timing
unsigned long timer;

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000); // 400 kHz I2C (faster than 100k for better throughput)

  if (!lsm6ds.begin_I2C(0x6A, &Wire)) {
    Serial.println("Failed to find LSM6DSO at 0x6A. Check wiring!");
    while (1) delay(10);
  }

  Serial.println("LSM6DSO found!");

  lsm6ds.setAccelRange(LSM6DS_ACCEL_RANGE_2_G);
  lsm6ds.setGyroRange(LSM6DS_GYRO_RANGE_250_DPS);

  lsm6ds.setAccelDataRate(LSM6DS_RATE_104_HZ);
  lsm6ds.setGyroDataRate(LSM6DS_RATE_104_HZ);

  // Let sensor stabilize a bit
  delay(100);

  // Read one sample to init kalman filters with reasonable starting angle
  sensors_event_t accelEvent, gyroEvent, tempEvent;
  lsm6ds.getEvent(&accelEvent, &gyroEvent, &tempEvent);

  float accRoll  = atan2(accelEvent.acceleration.y, accelEvent.acceleration.z) * RAD_TO_DEG;
  float accPitch = atan(-accelEvent.acceleration.x /
                       sqrt(accelEvent.acceleration.y * accelEvent.acceleration.y +
                            accelEvent.acceleration.z * accelEvent.acceleration.z)) * RAD_TO_DEG;

  // Initialize Kalman filter angle states
  kalmanRoll.setAngle(accRoll);
  kalmanPitch.setAngle(accPitch);

  timer = micros(); // start timer
}

void loop() {
  // Read sensor data
  sensors_event_t accelEvent, gyroEvent, tempEvent;
  lsm6ds.getEvent(&accelEvent, &gyroEvent, &tempEvent);

  // Compute accel-based roll & pitch (degrees)
  float accRoll  = atan2(accelEvent.acceleration.y, accelEvent.acceleration.z) * RAD_TO_DEG;
  float accPitch = atan(-accelEvent.acceleration.x /
                       sqrt(accelEvent.acceleration.y * accelEvent.acceleration.y +
                            accelEvent.acceleration.z * accelEvent.acceleration.z)) * RAD_TO_DEG;

  // Gyro rates (deg/s) from Adafruit sensor event
  float gyroXrate = gyroEvent.gyro.x;
  float gyroYrate = gyroEvent.gyro.y;
  float gyroZrate = gyroEvent.gyro.z;

  // Calculate delta time
  unsigned long now = micros();
  float dt = (now - timer) / 1000000.0f; // seconds
  timer = now;

  // Kalman update: provide accel angle, gyro rate (deg/s), and dt (s)
  // kalman.getAngle(accAngle, gyroRate, dt) returns the filtered angle
  float kalmanRollAngle  = kalmanRoll.getAngle(accRoll,  gyroXrate, dt);
  float kalmanPitchAngle = kalmanPitch.getAngle(accPitch, gyroYrate, dt);

   Serial.println(kalmanRollAngle, 2);
}
