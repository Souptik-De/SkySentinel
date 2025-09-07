#include <Arduino.h>
#include <Servo.h>

Servo esc;      // ESC for constant rotation
Servo servo1;   // First flapping servo
Servo servo2;   // Second flapping servo

int escPin = D4;    // GPIO2 - ESC pin
int servo1Pin = D5; // GPIO14 - First servo pin
int servo2Pin = D6; // GPIO12 - Second servo pin

// Servo flapping variables
int servoSpeed = 1400;  // Starting position
int servoDirection = 1; // 1 for increasing, -1 for decreasing
unsigned long lastServoUpdate = 0;
int servoUpdateInterval = 20; // Update every 20ms

void setup() {
  Serial.begin(115200);
  
  // Attach all servos/ESCs
  esc.attach(escPin, 1000, 2000);
  servo1.attach(servo1Pin, 1000, 2000);
  servo2.attach(servo2Pin, 1000, 2000);
  
  Serial.println("Calibrating ESC...");
  
  // ESC Calibration sequence
  esc.writeMicroseconds(2000);  // full throttle
  delay(2000);
  esc.writeMicroseconds(1000);  // minimum throttle
  delay(2000);
  
  Serial.println("ESC calibrated.");
  
  // Set ESC to constant rotation at 1300
  esc.writeMicroseconds(1300);
  Serial.println("ESC set to constant 1300 microseconds");
  
  // Initialize servos to starting position
  servo1.writeMicroseconds(1400);
  servo2.writeMicroseconds(1400);
  Serial.println("Servos initialized. Starting flapping motion...");
}

void loop() {
  // Keep ESC at constant 1300 (this line is actually redundant since we set it once in setup)
  // esc.writeMicroseconds(1300);
  
  // Handle servo flapping
  unsigned long currentTime = millis();
  
  if (currentTime - lastServoUpdate >= servoUpdateInterval) {
    // Update servo position
    servoSpeed += (servoDirection * 10);
    
    // Check boundaries and reverse direction
    if (servoSpeed >= 1600) {
      servoSpeed = 1600;
      servoDirection = -1;
    } else if (servoSpeed <= 1400) {
      servoSpeed = 1400;
      servoDirection = 1;
    }
    
    // Apply the same position to both servos (synchronized flapping)
    servo1.writeMicroseconds(servoSpeed);
    servo2.writeMicroseconds(servoSpeed);
    
    // Optional: Print current servo position
    Serial.print("Servo position: ");
    Serial.println(servoSpeed);
    
    lastServoUpdate = currentTime;
  }
  
  // Small delay to prevent overwhelming the system
  delay(1);
}