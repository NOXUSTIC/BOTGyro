# BOTGyro

BOTGyro is a general-purpose driver library for the BOTGyro 6-axis motion sensor, a type of inertial measurement unit (IMU).

The sensor measures two physical quantities:

- **Angular rate** (gyroscope): the speed at which the sensor rotates, expressed in degrees per second (dps).
- **Acceleration** (accelerometer): the force acting on the sensor, including gravity, expressed in g.

From these measurements the library can additionally compute the sensor's **orientation** (pitch and roll), expressed in degrees.

The library is suitable for any application that requires motion sensing, including robotics, unmanned aerial vehicles, camera gimbals, self-balancing platforms, wearable devices, gesture-based controllers, tilt detection, and data logging.

All functionality beyond raw data acquisition is optional. Calling `begin()` provides live sensor data immediately; calibration, filtering, and orientation estimation may be enabled as required.

Two interchangeable classes are provided: **`BOTGyro`** for I2C and **`BOTGyroSPI`** for SPI. Both offer the same features and the same API; choose the one that matches how the sensor is connected.

## Features

- **Complete 6-axis access:** raw acceleration (g) and angular rate (dps), available immediately after `begin()` with no further configuration.
- **Optional bias calibration:** removes the sensor's resting offset. Calibration includes disturbance validation; if the sensor is moved during the procedure, the result is rejected and the procedure is repeated.
- **Temperature-compensated bias (2.2):** the library reads the sensor's built-in temperature and learns how the gyro bias changes with it, so a warm board stays as accurate as a cold one.
- **Continuous bias tracking (2.2):** whenever the sensor is still, the bias is quietly re-learned, keeping it accurate for hours instead of only right after start-up.
- **Accelerometer calibration (2.2):** a 6-pose procedure measures and removes the offset and scale error of each accelerometer axis.
- **Mounting (level) calibration (2.2):** removes the effect of a sensor that is mounted slightly tilted, so turning no longer leaks into the pitch or roll rate.
- **Save and restore calibration (2.2):** export everything the library has learned, store it in EEPROM or flash, and start fully calibrated without holding still.
- **Optional adaptive Kalman filter:** applies strong smoothing while the sensor is stationary and responds rapidly during motion. The filter may be enabled or disabled at runtime.
- **Optional orientation estimation:** computes pitch and roll using a complementary filter that fuses gyroscope and accelerometer data, producing angles that do not drift over time.
- **Non-blocking operation:** the library does not use `delay()` and does not stall the main program loop.
- **Watchdog and automatic recovery:** a loose connection or power interruption is detected, and the sensor is re-initialised automatically.
- **Diagnostics:** provides the measured sample rate together with per-axis bias and noise estimates.
- **I2C or SPI:** `BOTGyro` communicates over I2C and `BOTGyroSPI` over 4-wire SPI, with an identical API.

## Requirements

- A microcontroller board that provides an I2C interface (for `BOTGyro`) or an SPI interface (for `BOTGyroSPI`) and supports the Arduino `Wire` and `SPI` libraries. This includes Arduino boards (Nano, Uno, Mega), ESP32 and ESP8266, Raspberry Pi Pico (RP2040), STM32, Teensy, and comparable platforms.
- A BOTGyro 6-axis sensor, either as a bare chip or on a breakout board.
- No external libraries. BOTGyro communicates with the sensor directly through the built-in `Wire` (I2C) or `SPI` library.

The library was developed and tested on the **Arduino Nano**. Other platforms that implement `Wire` and `SPI` are expected to be compatible. Users who encounter issues on a particular platform are encouraged to submit an issue report.

> **Supply voltage:** The sensor chip operates at **3.3 V**. A bare chip must be powered from 3.3 V. Certain breakout boards include an onboard voltage regulator and level shifter and may accept 5 V; consult the documentation for the specific board before connecting power.

## Installation

**Arduino IDE**

1. Download `BOTGyro.zip`.
2. Select **Sketch → Include Library → Add .ZIP Library…** and choose the downloaded file.
3. Restart the IDE. The examples are then available under **File → Examples → BOTGyro**.

**Manual installation**

Copy the `BOTGyro` folder into the `Arduino/libraries` directory and restart the IDE.

**PlatformIO**

Place the library folder in the project's `lib/` directory, or add the repository URL to the `lib_deps` entry of `platformio.ini`.

## Wiring (I2C)

The sensor communicates over I2C using two signal lines (SDA and SCL) in addition to power and ground. The sensor-side pin names are identical on all platforms; only the board-side pins differ.

| Sensor Pin | Connection                                               |
| ---------- | -------------------------------------------------------- |
| VDD        | 3.3 V                                                    |
| GND        | Ground                                                   |
| SCL        | I2C clock pin (SCL) of the board                         |
| SDA        | I2C data pin (SDA) of the board                          |
| SA0 / SDO  | Ground: address `0x6A` (default). 3.3 V: address `0x6B`. |

Default I2C pins on common platforms:

| Board              | SDA     | SCL     |
| ------------------ | ------- | ------- |
| Arduino Nano / Uno | A4      | A5      |
| ESP32 DevKit       | GPIO 21 | GPIO 22 |
| Raspberry Pi Pico  | GP4     | GP5     |

Default pin assignments vary between board variants. Consult the pinout of the specific board in use.

To use the alternate address `0x6B`, construct the object as follows:

```
BOTGyro gyro(Wire, BOTGYRO_ADDR_HIGH);
```

## Wiring (SPI)

The sensor communicates over 4-wire SPI using SCK, MOSI, MISO, and a chip-select line (CS) in addition to power and ground. On the BOT Gyro module the same pins are labelled SCL, SDA, and SDO. The INT1 and INT2 pins are not used by this library.

| Module Pin | Connection                                                                  |
| ---------- | --------------------------------------------------------------------------- |
| 3.3V / 5V  | Power. The BOT Gyro module accepts either supply; use one of the two pins.  |
| GND        | Ground                                                                      |
| SCL        | SPI clock pin (SCK) of the board                                            |
| SDA        | SPI data-in pin (MOSI) of the board                                         |
| SDO        | SPI data-out pin (MISO) of the board                                        |
| CS         | Any digital output pin of the board, passed to the constructor              |
| INT1, INT2 | Not used                                                                    |

Default SPI pins on common platforms:

| Board              | SCK     | MOSI    | MISO    |
| ------------------ | ------- | ------- | ------- |
| Arduino Nano / Uno | D13     | D11     | D12     |
| ESP32 DevKit       | GPIO 18 | GPIO 23 | GPIO 19 |
| Raspberry Pi Pico  | GP18    | GP19    | GP16    |

Default pin assignments vary between board variants. Consult the pinout of the specific board in use.

SPI operates in mode 3 at 4 MHz by default (maximum 10 MHz). The chip-select pin is supplied when the object is constructed:

```
BOTGyroSPI gyro(10);    // chip select on pin 10
```

On ESP32, custom SPI pins may be selected with `gyro.begin(SCK, MISO, MOSI);`.

## Quick Start

```
#include <BOTGyro.h>

BOTGyro gyro;

void setup() {
  Serial.begin(115200);
  if (!gyro.begin()) {
    Serial.println("BOTGyro sensor not found. Check wiring.");
    while (1) {}
  }
  Serial.println("Calibrating - keep the sensor still...");
  gyro.calibrate();
}

void loop() {
  if (gyro.update()) {              // returns true when a new sample is available
    Serial.print(gyro.getX()); Serial.print('\t');
    Serial.print(gyro.getY()); Serial.print('\t');
    Serial.println(gyro.getZ());
  }
}
```

This example prints the angular rate about the X, Y, and Z axes in degrees per second.

### Quick Start (SPI)

The SPI version differs only in the header, the class name, and the chip-select pin:

```
#include <BOTGyroSPI.h>

BOTGyroSPI gyro(10);                // chip select on pin 10

void setup() {
  Serial.begin(115200);
  if (!gyro.begin()) {
    Serial.println("BOTGyro sensor not found. Check SPI wiring and CS pin.");
    while (1) {}
  }
  Serial.println("Calibrating - keep the sensor still...");
  gyro.calibrate();
}

void loop() {
  if (gyro.update()) {
    Serial.print(gyro.getX()); Serial.print('\t');
    Serial.print(gyro.getY()); Serial.print('\t');
    Serial.println(gyro.getZ());
  }
}
```

## Examples

| Example                | Description                                                                                                                       |
| ---------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| **BasicReading**       | Minimal example that reads the sensor and prints the values.                                                                      |
| **BasicReadingSPI**    | The same minimal example using `BOTGyroSPI` over SPI.                                                                             |
| **SerialPlotter**      | Output formatted for the Arduino Serial Plotter.                                                                                  |
| **SerialCommander**    | Runtime commands (recalibrate, reset, change output format, display status) with human-readable, plotter, and CSV output modes.   |
| **SelfBalancingRobot** | A two-wheel self-balancing robot. Tilt angle, obtained by fusing gyroscope and accelerometer data, drives a PID motor controller. |
| **Orientation**        | General-purpose usage: raw data and fused pitch and roll, with calibration and filtering presented as optional.                   |
| **CalibrateAndSave**   | Guided gyro, 6-pose accelerometer and level calibration, saved to EEPROM (AVR) or flash (ESP32) and restored on every start.      |
| **DriftLogger**        | CSV log of temperature, rates, bias and learned temperature coefficients, for warm-up, drift and Allan-variance tests.            |

## API Reference

### Setup

| Method                                              | Description                                                                                                                                                                      |
| --------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `bool begin()`                                      | Initialises I2C and the sensor. Returns `false` if the sensor is not detected.                                                                                                   |
| `void setODR(float hz)`                             | Sets the output data rate (default `104`).                                                                                                                                       |
| `void setFullScale(int32_t dps)`                    | Sets the angular-rate range: `125`, `250`, `500`, `1000`, or `2000` (default `500` since 2.2; was `2000`). A lower range provides finer resolution and reduced jitter but saturates at lower rotation rates. |
| `void setI2CClock(uint32_t hz)`                     | Sets the I2C clock frequency (default `400000`). Use `100000` where wiring is long or unreliable.                                                                                |
| `void setCalibrationSamples(uint16_t n)`            | Sets the number of samples averaged during calibration (default `600`).                                                                                                          |
| `void setKalman(r, qMin, qMax, rampDps, deadzoneK)` | Configures the smoothing filter (see *Filter Tuning*).                                                                                                                           |

### Setup (BOTGyroSPI)

`BOTGyroSPI` provides every method in this API reference with identical behaviour, except for the differences below. `setI2CClock()` is not available.

| Method                                                                     | Description                                                                              |
| -------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| `BOTGyroSPI(uint8_t csPin, SPIClass &spi = SPI, uint32_t hz = 4000000)`    | Constructor. Sets the chip-select pin, the SPI bus, and the SPI clock frequency.         |
| `bool begin()`                                                             | Initialises SPI and the sensor. Returns `false` if the sensor is not detected.           |
| `bool begin(int8_t sck, int8_t miso, int8_t mosi)`                         | ESP32 only. Initialises SPI on custom pins.                                              |
| `void setSPIClock(uint32_t hz)`                                            | Sets the SPI clock frequency (default `4000000`, maximum `10000000`).                    |

### Calibration

Calibration measures the sensor's resting offset so that it can be subtracted from all subsequent readings. The sensor must remain stationary for the duration of the procedure.

| Method                                       | Description                                                |
| -------------------------------------------- | ---------------------------------------------------------- |
| `bool calibrate(uint32_t timeoutMs = 30000)` | Blocking. Returns `true` on success.                       |
| `void startCalibration()`                    | Non-blocking. Progress is advanced by calls to `update()`. |
| `bool isCalibrated()`                        | Indicates whether a valid calibration is currently held.   |

### Temperature Compensation and Bias Tracking

The gyro bias is modelled as `bias(T) = bias at calibration + coefficient x (T - calibration temperature)`, using the sensor's own temperature reading.

| Method | Description |
| --- | --- |
| `void enableBiasTracking(bool en = true)` | Re-learns the bias, and its temperature coefficient, whenever the sensor is still. Off by default. Requires a prior `calibrate()` or `setCalibration()`. |
| `void setBiasTracking(float timeConstantS, float stillDps = 0.2, uint16_t stillMs = 1000)` | How fast the bias follows (default 20 s), the smoothed rate below which the sensor counts as still, and how long it must be still before learning starts. |
| `void setTempCoefficients(float kx, float ky, float kz)` | Sets the temperature coefficients (dps per degC) by hand, for example from a bench test. |

The temperature coefficient is learned once still periods have occurred across a few degrees of temperature (for example while the board warms up after power-on). Rotation slower than `stillDps` cannot be distinguished from bias, so keep that threshold small.

### Accelerometer Calibration

Rest the sensor still on each of its six faces and call `captureAccelPose()` once per face. When all six are captured, `solveAccelCalibration()` computes and applies an offset and scale for each axis.

| Method | Description |
| --- | --- |
| `int8_t captureAccelPose(uint16_t samples = 200)` | Captures the face currently pointing up. Returns a 6-bit mask of captured faces (`0x3F` = all), or `-1` if the sensor moved or no face is pointing up. Blocking. |
| `uint8_t getAccelPoseMask()` | Faces captured so far (bit order `+X, -X, +Y, -Y, +Z, -Z`). |
| `bool solveAccelCalibration()` | Applies the calibration. Requires all six poses. |
| `void resetAccelCalibration()` | Removes the accelerometer calibration and captured poses. |

### Mounting (Level) Calibration

If the sensor is mounted slightly tilted, part of every turn shows up on the other axes. Hold the device in its reference ("level") position and call `calibrateLevel()`; afterwards rates, acceleration, pitch and roll are reported in the device's frame instead of the tilted sensor's frame.

| Method | Description |
| --- | --- |
| `bool calibrateLevel(bool levelPitch = true, bool levelRoll = true, uint16_t samples = 200)` | Measures gravity and removes the selected tilt. For a balancing robot held at its balance point, `calibrateLevel(false, true)` removes only the sideways tilt. Blocking. |
| `void setMount(float pitchDeg, float rollDeg)` / `void resetMount()` | Sets or clears the mounting correction directly. |
| `float getMountPitch()`, `float getMountRoll()` | The current mounting correction, in degrees. |

### Saving Calibration

| Method | Description |
| --- | --- |
| `BOTGyroCalibration getCalibration()` | Everything learned: gyro bias, noise and temperature coefficients, accelerometer offset and scale, and mounting angles. |
| `bool setCalibration(const BOTGyroCalibration &cal)` | Restores a saved calibration. Returns `false` if the record is not valid. |

`BOTGyroCalibration` is a plain structure (76 bytes) that can be written with `EEPROM.put()` or `Preferences::putBytes()`. See the **CalibrateAndSave** example.

### Main Loop

| Method                | Description                                                                        |
| --------------------- | ---------------------------------------------------------------------------------- |
| `bool update()`       | Must be called frequently. Returns `true` when a new filtered sample is available. |
| `void resetFilters()` | Resets the internal state of the smoothing filter.                                 |

### Angular Rate Data (dps)

- `getX()`, `getY()`, `getZ()`: filtered values.
- `getRawX()`, `getRawY()`, `getRawZ()`: unfiltered values with bias removed.

### Acceleration Data (g)

- `getAccelX()`, `getAccelY()`, `getAccelZ()`: acceleration, suitable for tilt calculations. Includes the accelerometer and mounting calibration once those have been performed.
- `setAccelFullScale(g)`: sets the range to `2`, `4`, `8`, or `16` (default `2`).

### Orientation (degrees)

- `enableAttitude()`: enables fused pitch and roll estimation.
- `getPitch()`, `getRoll()`: return the estimated angles.
- `setAttitudeFilter(alpha)`: sets the complementary-filter constant, in the range `0.90` to `0.99` (default `0.98`). A higher value places greater weight on the gyroscope.

### Options

- `setFilterEnabled(bool)`: enables or disables the Kalman filter (default enabled). When disabled, `getX()`, `getY()`, and `getZ()` return the unfiltered, bias-corrected rate.

### Diagnostics

`getState()`, `isRunning()`, `isCalibrating()`, `isFaulted()`, `stateString()`, `getSampleRate()`, `getBiasX/Y/Z()` (at the current temperature), `getNoiseX/Y/Z()`, `getTemperature()` (degC), `isStill()`, `getTempCoeffX/Y/Z()` (dps per degC)

## Filter Tuning

The filter alternates between two strengths: strong smoothing while the sensor is stationary and rapid response while it is in motion. It is configured with:

```
setKalman(r, qMin, qMax, rampDps, deadzoneK);
```

| Parameter   | Description                                                                                    |
| ----------- | ---------------------------------------------------------------------------------------------- |
| `qMin`      | Process noise at rest. A lower value produces a steadier output while stationary.              |
| `qMax`      | Process noise during motion. A higher value produces a more responsive output during rotation. |
| `rampDps`   | Angular rate, in dps, over which the filter transitions from `qMin` to `qMax`.                 |
| `deadzoneK` | Width of the stationary deadzone, as a multiple of the measured noise standard deviation.      |
| `r`         | Measurement-noise term (smoothing scale). Typically left at `0.10`.                            |

Default configuration: `setKalman(0.10, 0.001, 0.20, 8.0, 4.0)`.

Only the ratio of the process-noise values (`q`) to `r` is significant. It is therefore recommended to adjust `qMin` and `qMax` first and to leave the remaining parameters unchanged.

## Changes in 2.2.0

- New: temperature reading, temperature-compensated gyro bias, continuous bias tracking.
- New: 6-pose accelerometer calibration, mounting (level) calibration, calibration save/restore.
- New examples: **CalibrateAndSave**, **DriftLogger**.
- Temperature, gyro and accelerometer are read in a single burst per sample.
- `BOTGyro` and `BOTGyroSPI` now share one engine (`BOTGyroCore`), so every feature is available on both buses. The public API is unchanged.
- The default gyro range is now +/-500 dps (was +/-2000), giving four times finer resolution. Call `setFullScale(2000)` for faster rotation.

## License

Released under the MIT License. See the `LICENSE` file for details.
