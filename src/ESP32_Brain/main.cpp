#include <Arduino.h>
#include "ESP32PinConfig.h"
#include "UltrasonicSensor.h"

void setup() {
    Serial.begin(DEBUG_SERIAL_BAUD); // USB-C Serial Monitor for debugging
    initUltrasonicSensors();         // Initialize 3 front HC-SR04 ultrasonic sensors
}

void loop() {
    // TODO: Rebuild car driving control and autonomous logic here.
    delay(100);
}
