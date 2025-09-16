#include "Arduino.h"
#include <Wire.h>
#include <SimpleFOC.h>
#include <Math.h>
#include <SPI.h>
#include "SimpleFOCDrivers.h"
#include "drivers/drv8316/drv8316.h"
#include <encoders/MT6701/MagneticSensorMT6701SSI.h>

#define SD_MOSI 18
#define SD_MISO 6
#define SD_CLK 14
#define SD_CS 13

#define ENC_MOSI 17
#define ENC_MISO 10
#define ENC_CLK 11
#define ENC_CS 12

MagneticSensorMT6701SSI sensor1(12);

BLDCMotor motor = BLDCMotor(4);
SPIClass hspi = SPIClass(HSPI);
SPIClass hspi2 = SPIClass(HSPI);

DRV8316Driver6PWM driver = DRV8316Driver6PWM(38, 37, 36, 35, 34, 33, 13, false);

float target_angle = 100; // angle set point variable

// instantiate the commander
Commander command = Commander(Serial);
void doTarget(char *cmd)
{
  command.scalar(&target_angle, cmd);
}

void setup()
{
  Serial.begin(115200);
  delay(5000);

  // enable more verbose output for debugging
  // comment out if not needed
  SimpleFOCDebug::enable(&Serial);

  pinMode(SD_CS, OUTPUT);                      // SD SS.
  pinMode(ENC_CS, OUTPUT);                     // SD SS.
  hspi.begin(SD_CLK, SD_MISO, SD_MOSI, SD_CS); // Test hspi or vspi.

  hspi2.begin(ENC_CLK, ENC_MISO, ENC_MOSI, ENC_CS);
  sensor1.init(&hspi);
  motor.linkSensor(&sensor1);

  driver.voltage_power_supply = 12;
  driver.init(&hspi);
  driver.setSlew(Slew_200Vus);
  // driver.setPWMMode(PWM6_CurrentLimit_Mode);
  driver.setBuckVoltage(VB_5V);
  // link the motor and the driver
  motor.linkDriver(&driver);
  motor.voltage_limit = 2;

  motor.PID_velocity.P = 0;
  motor.PID_velocity.I = 0.001;
  motor.PID_velocity.D = 0;

  motor.controller = MotionControlType::velocity;
  // initialize motor
  if (!motor.init())
  {
    Serial.println("Motor init failed!");
    return;
  }
  // align sensor and start FOC
  if (!motor.initFOC())
  {
    Serial.println("FOC init failed!");
    return;
  }

  // add target command M
  command.add('M', doTarget, "Motor");

  Serial.println(F("Motor ready."));
  Serial.println(F("Set the target using serial terminal and command M:"));
  _delay(1000);
}

void loop()
{
  // main FOC algorithm function
  motor.loopFOC();

  // Motion control function
  motor.move(target_angle);

  // user communication
  command.run();
}