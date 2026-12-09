/*
 * ============================================================================
 *  BOTGyroSPI  -  SPI transport version of BOTGyro
 * ============================================================================
 *  Drop-in companion to BOTGyro. Same features, same public API, same
 *  behaviour - only the bus changes from I2C to 4-wire SPI. Both classes
 *  share one engine (BOTGyroCore), so every feature works on either bus:
 *    - Zero-rate bias calibration with disturbance validation
 *    - Temperature-compensated bias + continuous bias tracking   (2.2)
 *    - 6-pose accelerometer calibration, mounting calibration    (2.2)
 *    - Save / restore calibration                                (2.2)
 *    - Per-axis adaptive Kalman filtering
 *    - Non-blocking state machine (IDLE / CALIBRATING / RUNNING / FAULT)
 *    - Sensor watchdog with automatic re-initialisation
 *    - Fused pitch/roll, live sample-rate and bias/noise diagnostics
 *
 *  SPI settings used: MODE 3 (CPOL=1, CPHA=1), MSB first, 4-wire, up to
 *  10 MHz. Default clock here is 4 MHz.
 *
 *  Wiring (module pin -> MCU):
 *      SCL -> SCK        SDA -> MOSI        SDO -> MISO
 *      CS  -> any digital pin (passed to the constructor)
 *      INT1 / INT2 -> optional, not used by this library
 *      5V or 3.3V + GND (module accepts either supply)
 *
 *  Typical use:
 *      BOTGyroSPI gyro(10);          // CS on pin 10, default SPI bus
 *      gyro.begin();
 *      gyro.calibrate();
 *      if (gyro.update()) { float z = gyro.getZ(); }
 *
 *  License: MIT.
 * ============================================================================
 */

#ifndef BOTGYRO_SPI_H
#define BOTGYRO_SPI_H

#include <Arduino.h>
#include <SPI.h>
#include "BOTGyro.h"     // BOTGyroKalman, BOTGyro::State, BOTGYRO_VERSION

class BOTGyroSPI : public BOTGyroCore {
public:
  explicit BOTGyroSPI(uint8_t csPin, SPIClass &spi = SPI,
                      uint32_t spiClockHz = 4000000);

  bool begin();                                   // returns false if sensor missing
#if defined(ARDUINO_ARCH_ESP32)
  bool begin(int8_t sck, int8_t miso, int8_t mosi);   // ESP32: custom SPI pins
#endif
  void setSPIClock(uint32_t hz) { _spiClock = hz; }    // max 10 MHz

protected:
  bool writeReg(uint8_t reg, uint8_t value) override;
  bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len) override;
  void afterReset() override;                     // disable the I2C block

private:
  SPIClass* _spi;
  uint8_t   _cs;
  uint32_t  _spiClock;

#if defined(ARDUINO_ARCH_ESP32)
  bool   _customPins = false;
  int8_t _sck = -1, _miso = -1, _mosi = -1;
#endif
};

#endif  // BOTGYRO_SPI_H
