/*
 * ============================================================================
 *  BOTGyroSPI  -  SPI transport version of BOTGyro (ST ASM330LHH)
 * ============================================================================
 *  Drop-in companion to BOTGyro. Same features, same public API, same
 *  behaviour - only the bus changes from I2C to 4-wire SPI:
 *    - Zero-rate bias calibration with disturbance validation
 *    - Per-axis adaptive Kalman filtering
 *    - Non-blocking state machine (IDLE / CALIBRATING / RUNNING / FAULT)
 *    - Sensor watchdog with automatic re-initialisation
 *    - Fused pitch/roll, live sample-rate and bias/noise diagnostics
 *
 *  This file is ADDITIVE. It reuses BOTGyroKalman and BOTGyro::State from
 *  BOTGyro.h, so BOTGyro.h / BOTGyro.cpp stay exactly as they are.
 *
 *  SPI settings used (ASM330LHH): MODE 3 (CPOL=1, CPHA=1), MSB first,
 *  4-wire, up to 10 MHz. Default clock here is 4 MHz.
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

class BOTGyroSPI {
public:
  using State = BOTGyro::State;   // same enum as the I2C class

  explicit BOTGyroSPI(uint8_t csPin, SPIClass &spi = SPI,
                      uint32_t spiClockHz = 4000000);

  // ---- Setup (call configuration setters BEFORE begin/calibrate) ----
  bool begin();                                   // returns false if sensor missing
#if defined(ARDUINO_ARCH_ESP32)
  bool begin(int8_t sck, int8_t miso, int8_t mosi);   // ESP32: custom SPI pins
#endif
  void setODR(float hz)                  { _odr = hz; }
  void setFullScale(int32_t dps)         { _fs = dps; }          // 125/250/500/1000/2000
  void setSPIClock(uint32_t hz)          { _spiClock = hz; }     // max 10 MHz
  void setCalibrationSamples(uint16_t n) { _calSamples = n; }
  void setAccelFullScale(int32_t g)      { _accelFs = g; }            // 2/4/8/16
  void setFilterEnabled(bool en)         { _filterEnabled = en; }     // gyro Kalman on/off
  void enableAttitude(bool en = true)    { _attitudeEnabled = en; }   // compute pitch/roll
  void setAttitudeFilter(float alpha)    { _attAlpha = alpha; }       // 0.90-0.99
  void setKalman(float r, float qMin, float qMax, float rampDps, float deadzoneK) {
    _kfR = r; _kfQMin = qMin; _kfQMax = qMax; _kfRamp = rampDps; _kfDeadzoneK = deadzoneK;
  }

  // ---- Calibration ----
  void startCalibration();                        // non-blocking; progressed by update()
  bool calibrate(uint32_t timeoutMs = 30000);     // blocking convenience; true on success
  bool isCalibrated() const { return _calibrated; }

  // ---- Main loop ----
  bool update();                                  // call often; true on each fresh sample
  void resetFilters() { _kx.reset(); _ky.reset(); _kz.reset(); }

  // ---- Filtered angular rate (dps) ----
  float getX() const { return _filt.x; }
  float getY() const { return _filt.y; }
  float getZ() const { return _filt.z; }

  // ---- Raw angular rate, bias removed (dps) ----
  float getRawX() const { return _raw.x; }
  float getRawY() const { return _raw.y; }
  float getRawZ() const { return _raw.z; }

  // ---- Accelerometer (g) ----
  float getAccelX() const { return _accel.x; }
  float getAccelY() const { return _accel.y; }
  float getAccelZ() const { return _accel.z; }

  // ---- Fused attitude (deg) - enable with enableAttitude() ----
  float getPitch() const { return _pitch; }
  float getRoll()  const { return _roll; }

  // ---- Diagnostics ----
  State       getState() const      { return _state; }
  bool        isRunning() const     { return _state == State::Running; }
  bool        isCalibrating() const { return _state == State::Calibrating; }
  bool        isFaulted() const     { return _state == State::Fault; }
  uint16_t    getSampleRate() const { return _sampleRateHz; }     // Hz, measured
  float       getBiasX() const      { return _bias.x / 1000.0f; } // dps
  float       getBiasY() const      { return _bias.y / 1000.0f; }
  float       getBiasZ() const      { return _bias.z / 1000.0f; }
  float       getNoiseX() const     { return _noise.x; }          // dps (std)
  float       getNoiseY() const     { return _noise.y; }
  float       getNoiseZ() const     { return _noise.z; }
  const char* stateString() const;

private:
  struct Vec3 { float x, y, z; };

  bool startup();
  bool reinitSensor();
  bool configureSensor();
  bool writeReg(uint8_t reg, uint8_t value);
  uint8_t readReg(uint8_t reg);
  bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len);
  bool gyroDataReady();
  bool readAxes(int32_t out[3]);      // gyro, mdps
  bool readAccel(int32_t out[3]);     // accel, mg
  void enterState(State s);
  void serviceCalibrating();
  bool serviceRunning();
  void serviceFault();
  void updateAttitude();

  SPIClass* _spi;
  uint8_t   _cs;
  uint32_t  _spiClock;
  float     _gyroSens  = 70.0f;    // mdps/LSB  (set from full scale)
  float     _accelSens = 0.061f;   // mg/LSB    (set from full scale)

#if defined(ARDUINO_ARCH_ESP32)
  bool   _customPins = false;
  int8_t _sck = -1, _miso = -1, _mosi = -1;
#endif

  // configuration
  float    _odr        = 104.0f;
  int32_t  _fs         = 2000;
  uint16_t _calSamples = 600;
  int32_t  _accelFs    = 2;     // +/- g
  float    _kfR = 0.10f, _kfQMin = 0.001f, _kfQMax = 0.20f;
  float    _kfRamp = 8.0f, _kfDeadzoneK = 4.0f;
  float    _calMaxNoise = 1.5f, _calMaxRate = 5.0f;
  uint8_t  _calMaxAttempts = 5;
  uint16_t _drdyTimeoutMs  = 250;
  uint16_t _faultRetryMs   = 1000;

  // state
  State _state      = State::Idle;
  bool  _calibrated = false;

  bool     _filterEnabled   = true;
  bool     _attitudeEnabled = false;
  float    _attAlpha = 0.98f;
  float    _pitch = 0.0f, _roll = 0.0f;   // deg
  uint32_t _attLastUs = 0;
  bool     _attInit = false;

  BOTGyroKalman _kx, _ky, _kz;
  Vec3 _bias  = {0, 0, 0};   // mdps
  Vec3 _noise = {0, 0, 0};   // dps
  Vec3 _raw   = {0, 0, 0};   // dps
  Vec3 _filt  = {0, 0, 0};   // dps
  Vec3 _accel = {0, 0, 0};   // g

  // calibration accumulators
  uint16_t _calCount   = 0;
  uint8_t  _calAttempt = 0;
  int64_t  _calSum[3]   = {0, 0, 0};
  int64_t  _calSumSq[3] = {0, 0, 0};
  float    _calPeak[3]  = {0, 0, 0};

  // timing / diagnostics
  uint32_t _lastSampleMs = 0;
  uint32_t _lastFaultMs  = 0;
  uint16_t _sampleRateHz = 0;
  uint16_t _rateCounter  = 0;
  uint32_t _rateWindowMs = 0;
};

#endif  // BOTGYRO_SPI_H
