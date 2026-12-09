/*
 * ============================================================================
 *  BOTGyroCore  -  shared engine behind BOTGyro (I2C) and BOTGyroSPI (SPI)
 * ============================================================================
 *  Everything except the bus lives here, so both classes get every feature:
 *    - Zero-rate bias calibration with disturbance validation
 *    - Temperature-compensated gyro bias (learned while the sensor is still)
 *    - Continuous bias tracking whenever the sensor is still
 *    - 6-pose accelerometer calibration (offset + scale per axis)
 *    - Mounting (level) calibration: removes a tilted sensor mount
 *    - Calibration export/import (save it in EEPROM / flash, start instantly)
 *    - Per-axis adaptive Kalman filtering, fused pitch/roll
 *    - Non-blocking state machine, watchdog, live diagnostics, temperature
 *
 *  You never create a BOTGyroCore directly - use BOTGyro or BOTGyroSPI.
 *
 *  License: MIT.
 * ============================================================================
 */

#ifndef BOTGYRO_CORE_H
#define BOTGYRO_CORE_H

#include <Arduino.h>

#define BOTGYRO_VERSION "2.2.0"

// ---------------------------------------------------------------------------
//  BOTGyroKalman
//
//  Adaptive 1-D Kalman filter. Used internally per axis, but reusable on its
//  own for smoothing any noisy scalar. The process-noise term scales with the
//  measurement innovation: small (in-band) deviations are smoothed heavily,
//  while a large deviation relaxes the filter so it tracks quickly.
// ---------------------------------------------------------------------------
class BOTGyroKalman {
public:
  void  configure(float r, float qMin, float qMax, float deadzone, float ramp);
  void  reset(float value = 0.0f);
  float update(float z);
  float value() const { return _x; }

private:
  float _r = 0.10f, _qMin = 0.001f, _qMax = 0.20f, _deadzone = 0.20f, _ramp = 8.0f;
  float _x = 0.0f,  _p = 1.0f, _k = 0.0f;
};

// ---------------------------------------------------------------------------
//  BOTGyroCalibration
//
//  Everything the library has learned about one sensor. Read it with
//  getCalibration(), store it (EEPROM / Preferences / SD), and hand it back
//  with setCalibration() on the next start-up - no need to hold still again.
// ---------------------------------------------------------------------------
struct BOTGyroCalibration {
  uint16_t magic   = 0xB06C;       // marks a valid record
  uint8_t  version = 1;
  uint8_t  flags   = 0;            // bit0 gyro bias, bit1 accel, bit2 mount
  float gyroBias[3]      = {0, 0, 0};   // dps at refTemp
  float gyroNoise[3]     = {0.05f, 0.05f, 0.05f};   // dps (std), sets the Kalman deadzone
  float gyroTempCoeff[3] = {0, 0, 0};   // dps per degC
  float refTemp          = 25.0f;       // degC
  float accelOffset[3]   = {0, 0, 0};   // g
  float accelScale[3]    = {1, 1, 1};
  float mountPitch = 0.0f;              // deg, about X
  float mountRoll  = 0.0f;              // deg, about Y

  static const uint8_t HAS_GYRO  = 0x01;
  static const uint8_t HAS_ACCEL = 0x02;
  static const uint8_t HAS_MOUNT = 0x04;
  bool isValid() const { return magic == 0xB06C && version == 1; }
};

// ---------------------------------------------------------------------------
//  BOTGyroCore
// ---------------------------------------------------------------------------
class BOTGyroCore {
public:
  enum class State : uint8_t { Idle, Calibrating, Running, Fault };

  virtual ~BOTGyroCore() {}

  // ---- Setup (call configuration setters BEFORE begin/calibrate) ----
  void setODR(float hz)                  { _odr = hz; }
  void setFullScale(int32_t dps)         { _fs = dps; }          // 125/250/500/1000/2000 (default 500)
  void setCalibrationSamples(uint16_t n) { _calSamples = n; }
  void setAccelFullScale(int32_t g)      { _accelFs = g; }            // 2/4/8/16
  void setFilterEnabled(bool en)         { _filterEnabled = en; }     // gyro Kalman on/off
  void enableAttitude(bool en = true)    { _attitudeEnabled = en; }   // compute pitch/roll
  void setAttitudeFilter(float alpha)    { _attAlpha = alpha; }       // 0.90-0.99
  void setKalman(float r, float qMin, float qMax, float rampDps, float deadzoneK) {
    _kfR = r; _kfQMin = qMin; _kfQMax = qMax; _kfRamp = rampDps; _kfDeadzoneK = deadzoneK;
  }

  // ---- Gyro bias calibration ----
  void startCalibration();                        // non-blocking; progressed by update()
  bool calibrate(uint32_t timeoutMs = 30000);     // blocking convenience; true on success
  bool isCalibrated() const { return _calibrated; }

  // ---- Bias tracking + temperature compensation (NEW in 2.2) ----
  // While the sensor is still, keep re-learning the gyro bias and how it
  // changes with temperature. Off by default.
  void enableBiasTracking(bool en = true) { _trackEnabled = en; }
  //   timeConstantS : how fast the bias follows (default 20 s)
  //   stillDps      : max smoothed rate on every axis that counts as "still"
  //                   (default 0.2). Rotations slower than this can't be told
  //                   apart from bias, so keep it small.
  //   stillMs       : how long it must be still before learning starts (default 1000)
  void setBiasTracking(float timeConstantS, float stillDps = 0.2f, uint16_t stillMs = 1000) {
    _trackTau = timeConstantS; _stillDps = stillDps; _stillMs = stillMs;
  }
  // Set the bias temperature coefficients by hand (dps per degC), e.g. from a
  // bench test. Normally learned automatically with bias tracking.
  void setTempCoefficients(float kx, float ky, float kz);   // clamped to +/-0.05

  // ---- Accelerometer 6-pose calibration (NEW in 2.2) ----
  // Rest the sensor still on each of its 6 faces (+X up, -X up, +Y, -Y, +Z, -Z)
  // and call captureAccelPose() each time. Returns a 6-bit mask of the faces
  // captured so far (0x3F = all done), or -1 if the sensor moved / no face found.
  int8_t  captureAccelPose(uint16_t samples = 200);
  uint8_t getAccelPoseMask() const { return _poseMask; }
  bool    solveAccelCalibration();          // needs all 6 poses; applies the result
  void    resetAccelCalibration();

  // ---- Mounting (level) calibration (NEW in 2.2) ----
  // Hold the device in its "level" position and call this. Afterwards all
  // outputs (rates, accel, pitch/roll) are in the device frame, not the tilted
  // sensor frame. Choose which tilt to remove: e.g. a balancing robot held at
  // its balance point usually wants levelRoll only.
  bool  calibrateLevel(bool levelPitch = true, bool levelRoll = true, uint16_t samples = 200);
  void  setMount(float pitchDeg, float rollDeg);
  void  resetMount() { setMount(0, 0); }
  float getMountPitch() const { return _mountPitch; }
  float getMountRoll()  const { return _mountRoll; }

  // ---- Save / restore everything learned (NEW in 2.2) ----
  BOTGyroCalibration getCalibration() const;
  bool setCalibration(const BOTGyroCalibration &cal);   // false if record invalid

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

  // ---- Accelerometer (g, calibrated) ----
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
  float       getBiasX() const      { return currentBias(0); }    // dps, at current temperature
  float       getBiasY() const      { return currentBias(1); }
  float       getBiasZ() const      { return currentBias(2); }
  float       getNoiseX() const     { return _noise.x; }          // dps (std)
  float       getNoiseY() const     { return _noise.y; }
  float       getNoiseZ() const     { return _noise.z; }
  float       getTemperature() const { return _temp; }            // degC (NEW in 2.2)
  bool        isStill() const        { return _still; }           // NEW in 2.2
  float       getTempCoeffX() const  { return _tc[0]; }           // dps/degC (NEW in 2.2)
  float       getTempCoeffY() const  { return _tc[1]; }
  float       getTempCoeffZ() const  { return _tc[2]; }
  const char* stateString() const;

protected:
  BOTGyroCore() {}

  // ---- bus hooks, provided by BOTGyro (I2C) / BOTGyroSPI ----
  virtual bool writeReg(uint8_t reg, uint8_t value) = 0;
  virtual bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len) = 0;
  virtual void afterReset() {}                    // bus-specific register setup

  bool    startup();                              // probe + configure + start streaming
  uint8_t readReg(uint8_t reg);

private:
  struct Vec3 { float x, y, z; };

  bool  reinitSensor();
  bool  configureSensor();
  bool  gyroDataReady();
  bool  readSample(int16_t g[3], int16_t a[3], int16_t &t);   // one burst read
  bool  averageStill(uint16_t samples, float accOut[3], bool calibrated);
  void  enterState(State s);
  void  serviceCalibrating();
  bool  serviceRunning();
  void  serviceFault();
  void  updateAttitude();
  void  updateStill(const float w[3], const float a[3], uint32_t nowMs, float dt);
  void  trackBias(const float w[3], float dt);
  void  rebuildMount();
  float currentBias(uint8_t i) const { return _b0[i] + _tc[i] * (_temp - _refTemp); }

  float _gyroSens  = 17.5f;    // mdps/LSB  (set from full scale)
  float _accelSens = 0.061f;   // mg/LSB    (set from full scale)

  // configuration
  float    _odr        = 104.0f;
  int32_t  _fs         = 500;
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

  bool     _filterEnabled   = true;     // gyro Kalman filtering on by default
  bool     _attitudeEnabled = false;    // pitch/roll computed only when enabled
  float    _attAlpha = 0.98f;           // complementary filter constant
  float    _pitch = 0.0f, _roll = 0.0f; // deg
  uint32_t _attLastUs = 0;
  bool     _attInit = false;

  BOTGyroKalman _kx, _ky, _kz;
  Vec3 _noise = {0, 0, 0};   // dps
  Vec3 _raw   = {0, 0, 0};   // dps, device frame, bias removed
  Vec3 _filt  = {0, 0, 0};   // dps
  Vec3 _accel = {0, 0, 0};   // g, device frame, calibrated

  // gyro bias model: bias(T) = _b0 + _tc * (T - _refTemp)   [dps]
  float _b0[3] = {0, 0, 0};
  float _tc[3] = {0, 0, 0};
  float _refTemp = 25.0f;
  float _temp    = 25.0f;   // degC, smoothed
  bool  _tempInit = false;

  // bias tracking / stillness
  bool     _trackEnabled = false;
  float    _trackTau = 20.0f, _stillDps = 0.2f;
  float    _wLp[3] = {0, 0, 0};          // smoothed residual rate (dps)
  bool     _statInit = false;            // bias-vs-temperature regression
  float    _mT = 25.0f, _cTT = 0.0f, _mB[3] = {0, 0, 0}, _cTB[3] = {0, 0, 0};
  uint16_t _stillMs  = 1000;
  bool     _still    = false;
  uint32_t _stillSinceMs = 0;
  float    _accLp[3] = {0, 0, 1};
  uint32_t _lastUs = 0;

  // accelerometer calibration: a = (raw - offset) * scale
  float   _aOff[3]   = {0, 0, 0};
  float   _aScale[3] = {1, 1, 1};
  bool    _accelCal  = false;
  float   _posePos[3] = {1, 1, 1}, _poseNeg[3] = {-1, -1, -1};
  uint8_t _poseMask   = 0;

  // mounting rotation (device = R * sensor)
  float _mountPitch = 0.0f, _mountRoll = 0.0f;
  float _R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  bool  _mountOn = false;

  // calibration accumulators
  uint16_t _calCount   = 0;
  uint8_t  _calAttempt = 0;
  int64_t  _calSum[3]   = {0, 0, 0};
  int64_t  _calSumSq[3] = {0, 0, 0};
  float    _calPeak[3]  = {0, 0, 0};
  float    _calTempSum  = 0.0f;

  // timing / diagnostics
  uint32_t _lastSampleMs = 0;
  uint32_t _lastFaultMs  = 0;
  uint16_t _sampleRateHz = 0;
  uint16_t _rateCounter  = 0;
  uint32_t _rateWindowMs = 0;
};

#endif  // BOTGYRO_CORE_H
