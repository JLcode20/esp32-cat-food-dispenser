#include <Arduino.h>

#include "config.h"
#include "servo_controller.h"
#include "scheduler.h"
#include "ble_manager.h"

ServoController servoController;
Scheduler scheduler;
BleManager bleManager(servoController, scheduler);

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println("\n=== Smart Cat Dispenser Booting ===");

    servoController.begin();
    scheduler.begin(&servoController);
    bleManager.begin();

    Serial.println("=== Setup Complete ===");
}

void loop() {
    servoController.update();
    scheduler.update();
    bleManager.update();
}
