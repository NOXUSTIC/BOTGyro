/*
 * BOTGyro - BasicReadingSPI
 * -------------------------
 *
 * Wiring (module -> board):
 *   SCL  -> SCK    (Nano D13 | ESP32 default GPIO18)
 *   SDA  -> MOSI   (Nano D11 | ESP32 default GPIO23)
 *   SDO  -> MISO   (Nano D12 | ESP32 default GPIO19)
 *   CS   -> CS_PIN below
 *   5V or 3.3V -> supply (module accepts either), GND -> GND
 *   INT1 / INT2 -> not used
 */

#include <BOTGyroSPI.h>

const uint8_t CS_PIN = 10;    // change to match your wiring

BOTGyroSPI gyro(CS_PIN);      // default SPI bus, 4 MHz
                              // other bus / clock: BOTGyroSPI gyro(CS_PIN, SPI, 8000000);

uint32_t lastPrint = 0;
const uint16_t PRINT_INTERVAL_MS = 40;   // ~25 Hz output

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }

  // ESP32 with custom SPI pins: gyro.begin(SCK, MISO, MOSI);
  if (!gyro.begin()) {
    Serial.println(F("ASM330LHH not found - check SPI wiring / CS pin / power."));
    while (1) { delay(10); }
  }

  Serial.println(F("Calibrating - keep the sensor PERFECTLY STILL..."));
  if (gyro.calibrate()) {
    Serial.println(F("Calibration done. Streaming (dps):"));
  } else {
    Serial.println(F("Calibration failed (movement detected). Reset to retry."));
  }
}

void loop() {
  gyro.update();   // keep the filter fed at the full sensor rate

  if (millis() - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = millis();
    Serial.print(F("X: "));   Serial.print(gyro.getX(), 2);
    Serial.print(F("  Y: ")); Serial.print(gyro.getY(), 2);
    Serial.print(F("  Z: ")); Serial.println(gyro.getZ(), 2);
  }
}
