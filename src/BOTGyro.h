/*
 * ============================================================================
 *  BOTGyro  -  Adaptive, calibrated gyroscope library for the IMU
 * ============================================================================
 *  Wraps the 6-axis IMU and provides:
 *    - Zero-rate bias calibration with disturbance validation
 *    - Temperature-compensated bias + continuous bias tracking   (2.2)
 *    - 6-pose accelerometer calibration                          (2.2)
 *    - Mounting (level) calibration for tilted sensors           (2.2)
 *    - Save / restore calibration (EEPROM / flash)               (2.2)
 *    - Per-axis adaptive Kalman filtering (smooth at rest, snappy in motion)
 *    - A non-blocking state machine (IDLE / CALIBRATING / RUNNING / FAULT)
 *    - Sensor watchdog with automatic re-initialisation
 *    - Live sample-rate, bias/noise and temperature diagnostics
 *
 *  Angular rate is reported in degrees per second (dps).
 *
 *  Self-contained: communicates with the IMU directly over I2C using the
 *  built-in Wire library. No external sensor library required.
 *  For SPI, use BOTGyroSPI (BOTGyroSPI.h) - same API.
 *
 *  Typical use:
 *      BOTGyro gyro;
 *      gyro.begin();         // bring up the sensor
 *      gyro.calibrate();     // hold the board still
 *      ...
 *      if (gyro.update()) {  // call often; true on each fresh sample
 *        float z = gyro.getZ();
 *      }
 *
 *  License: MIT.
 * ============================================================================
 */

#ifndef BOTGYRO_H
#define BOTGYRO_H

#include <Arduino.h>
#include <Wire.h>
#include "BOTGyroCore.h"

// 7-bit I2C addresses (SA0/SDO pin: low -> 0x6A, high -> 0x6B)
#define BOTGYRO_ADDR_LOW  0x6A
#define BOTGYRO_ADDR_HIGH 0x6B

class BOTGyro : public BOTGyroCore {
public:
  explicit BOTGyro(TwoWire &wire = Wire, uint8_t i2cAddress = BOTGYRO_ADDR_LOW);

  bool begin();                                   // returns false if sensor missing
  void setI2CClock(uint32_t hz) { _i2cClock = hz; }

protected:
  bool writeReg(uint8_t reg, uint8_t value) override;
  bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len) override;

private:
  TwoWire* _wire;
  uint8_t  _address;
  uint32_t _i2cClock = 400000;
};

#endif  // BOTGYRO_H
