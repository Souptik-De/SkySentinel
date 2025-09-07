#include <HardwareSerial.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <MPU6050.h>

HardwareSerial RadarSerial(2);
MPU6050 mpu;

// WiFi credentials
const char* ssid = "ALLIANCE-3";      
const char* password = "GNIT@2025"; 

// UDP settings for sending data to computer
WiFiUDP udp;
const char* computerIP = "192.168.0.110"; // Your computer's IP address
const int computerPort = 8888; // Port to send data to

#define FRAME_SIZE 128
#define DIFF_THRESHOLD 100
#define STABILITY 3
#define PIR_PIN 27
#define PIR_RESET_TIME 2000

uint8_t buffer[FRAME_SIZE];
uint16_t prevBins[FRAME_SIZE/2];
int idx = 0;
bool inFrame = false;
int detectCount = 0;
bool firstFrame = true;

// Detection variables
bool pirDetected = false;
bool lastPirState = false;
unsigned long lastPirDetectionTime = 0;
bool radarDetected = false;
bool lastRadarState = false;
bool lastCombinedState = false;

// MPU6050 vibration detection
bool vibrationDetected = false;

// Periodic report
unsigned long lastReportTime = 0;
const unsigned long REPORT_INTERVAL = 1000; // 1 second

void setup() {
  Serial.begin(115200);
  RadarSerial.begin(256000, SERIAL_8N1, 16, 17);
  pinMode(PIR_PIN, INPUT);

  // MPU6050 init
  Wire.begin();
  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
  } else {
    Serial.println("MPU6050 connected.");
  }

  Serial.println("RD-03D + PIR + MPU6050 with WiFi Transmission");

  // Connect to WiFi
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected! IP address: ");
  Serial.println(WiFi.localIP());

  // Start UDP
  udp.begin(8889); // Local port for UDP

  Serial.println("Waiting for PIR sensor to stabilize...");
  delay(2000);
  Serial.println("System Ready!");

  // Send startup message
  sendDataToComputer("SYSTEM", "STARTUP", "System initialized successfully");
}

void loop() {
  checkPIR();

  while (RadarSerial.available()) {
    uint8_t b = RadarSerial.read();

    if (!inFrame) {
      if (b == 0xAA) { idx = 0; buffer[idx++] = b; inFrame = true; }
    } else {
      buffer[idx++] = b;
      if (idx == 2 && buffer[1] != 0x55) { inFrame = false; }
      if (idx >= FRAME_SIZE) {
        processFrame(buffer, FRAME_SIZE);
        inFrame = false;
        idx = 0;
      }
    }
  }

  checkMPU6050();        
  checkCombinedDetection();
  periodicReport();   // ✅ New 1-second status report
  delay(20);
}

void checkPIR() {
  bool currentPirState = digitalRead(PIR_PIN);

  if (currentPirState && !lastPirState) {
    pirDetected = true;
    lastPirDetectionTime = millis();
    Serial.println("PIR: Motion Detected! 🚨");
    sendDataToComputer("PIR", "DETECTED", "Motion detected by PIR sensor");
  }

  if (pirDetected && (millis() - lastPirDetectionTime >= PIR_RESET_TIME)) {
    pirDetected = false;
    Serial.println("PIR: Reset (2s timeout)");
    sendDataToComputer("PIR", "RESET", "PIR sensor reset after 2 seconds");
  }

  lastPirState = currentPirState;
}

void processFrame(uint8_t *buf, int len) {
  int motionBins = 0;

  for (int i = 2, j = 0; i < len - 1; i += 2, j++) {
    uint16_t val = buf[i] | (buf[i+1] << 8);

    if (!firstFrame) {
      int diff = abs((int)val - (int)prevBins[j]);
      if (diff > DIFF_THRESHOLD) motionBins++;
    }
    prevBins[j] = val;
  }

  firstFrame = false;

  if (motionBins > 2) {
    detectCount++;
    if (detectCount >= STABILITY) {
      if (!radarDetected) {
        radarDetected = true;
        Serial.println("RADAR: Human Detected ✅");
        sendDataToComputer("RADAR", "DETECTED", String("Human detected with " + String(motionBins) + " motion bins"));
      }
      detectCount = STABILITY;
    }
  } else {
    detectCount--;
    if (detectCount <= 0) {
      if (radarDetected) {
        radarDetected = false;
        Serial.println("RADAR: Not Detected ❌");
        sendDataToComputer("RADAR", "CLEAR", "No radar detection");
      }
      detectCount = 0;
    }
  }
}

void checkMPU6050() {
  int16_t ax, ay, az;
  mpu.getAcceleration(&ax, &ay, &az);

  float ax_g = ax / 16384.0;
  float ay_g = ay / 16384.0;
  float az_g = az / 16384.0;

  float magnitude = sqrt(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
  float vibrationLevel = fabs(magnitude - 1.0);

  const float VIBRATION_THRESHOLD = 0.60; // higher threshold

  if (vibrationLevel > VIBRATION_THRESHOLD) {
    if (!vibrationDetected) {
      vibrationDetected = true;
      Serial.println("MPU6050: VIBRATION DETECTED ⚡");
      sendDataToComputer("MPU6050", "VIBRATION", "Vibration detected by MPU6050");
    }
  } else {
    if (vibrationDetected) {
      vibrationDetected = false;
      Serial.println("MPU6050: Stable ✅");
      sendDataToComputer("MPU6050", "STABLE", "No vibration detected");
    }
  }
}

void checkCombinedDetection() {
  bool bothDetected = (pirDetected && radarDetected);

  if (bothDetected != lastCombinedState) {
    if (bothDetected) {
      Serial.println("🎯 BOTH SENSORS: CONFIRMED DETECTION! 🎯");
      sendDataToComputer("COMBINED", "CONFIRMED", "Both PIR and Radar detected motion - HUMAN CONFIRMED!");
    } else {
      Serial.println("COMBINED: Detection Lost");
      sendDataToComputer("COMBINED", "LOST", "Combined detection lost");
    }
    lastCombinedState = bothDetected;
  }
}

void periodicReport() {
  unsigned long now = millis();
  if (now - lastReportTime >= REPORT_INTERVAL) {
    lastReportTime = now;

    // Always send radar status
    if (radarDetected) {
      sendDataToComputer("RADAR", "ACTIVE", "Radar currently detecting motion");
    } else {
      sendDataToComputer("RADAR", "IDLE", "Radar currently clear");
    }

    // Always send PIR status
    if (pirDetected) {
      sendDataToComputer("PIR", "ACTIVE", "PIR currently detecting motion");
    } else {
      sendDataToComputer("PIR", "IDLE", "PIR currently clear");
    }

    // Always send MPU6050 vibration status
    if (vibrationDetected) {
      sendDataToComputer("MPU6050", "ACTIVE", "Vibration currently detected");
    } else {
      sendDataToComputer("MPU6050", "IDLE", "No vibration detected");
    }
  }
}

void sendDataToComputer(String sensor, String status, String message) {
  // Create JSON data
  DynamicJsonDocument doc(256);
  doc["timestamp"] = millis();
  doc["sensor"] = sensor;
  doc["status"] = status;
  doc["message"] = message;
  doc["pir_active"] = pirDetected;
  doc["radar_active"] = radarDetected;
  doc["vibration_active"] = vibrationDetected;
  doc["both_detected"] = (pirDetected && radarDetected);

  // Convert to string
  String jsonString;
  serializeJson(doc, jsonString);

  // Send via UDP
  udp.beginPacket(computerIP, computerPort);
  udp.print(jsonString);
  udp.endPacket();

  // Also print to serial for debugging
  Serial.println("Sent: " + jsonString);
}
