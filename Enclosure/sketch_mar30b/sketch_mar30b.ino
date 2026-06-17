#include <Wire.h>
#include <MPU6050.h>
#include <SPI.h>
#include <SD.h>

MPU6050 mpu;

// SIM808 UART
#define sim808 Serial2
#define SIM808_PWRKEY 26

//SD card
#define SD_CS 5


// Pins
#define BUZZER 25
#define LED_STATUS 2
#define LED_NETWORK 4

// MPU variables
int16_t ax, ay, az;
float accelX;

// GPS variables
String gpsData = "";
float speed = 0;
String latitude = "";
String longitude = "";

// Event counters
int harshAccelCount = 0;
int harshBrakeCount = 0;

// Overspeed tracking
unsigned long overspeedStart = 0;

// ------------------- FUNCTION -------------------
void extractGPS(String data) {

  int commas[10];
  int index = 0;

  for (int i = 0; i < data.length(); i++) {
    if (data[i] == ',') {

      if (index < 10) {   // 🔥 PROTECTION ADDED
        commas[index++] = i;
      } else {
        break;            // stop if array full
      }

    }
  }

  // 🔥 VALIDATION (VERY IMPORTANT)
  if (index < 7) {
    Serial.println("GPS parse error");
    return;
  }

  latitude = data.substring(commas[2] + 1, commas[3]);
  longitude = data.substring(commas[3] + 1, commas[4]);

  String speedStr = data.substring(commas[5] + 1, commas[6]);
  speed = speedStr.toFloat();
}

String netStatus = "";

void checkNetwork() {

  sim808.println("AT+CREG?");
  delay(500);

  netStatus = "";

  while (sim808.available()) {
    char c = sim808.read();
    netStatus += c;
  }

  //Serial.println(netStatus);

  // ===== STATUS LOGIC =====

  if (netStatus.indexOf(",1") != -1 || netStatus.indexOf(",5") != -1) {
    // REGISTERED
    digitalWrite(LED_NETWORK, HIGH);
  }

  else if (netStatus.indexOf(",2") != -1) {
    // SEARCHING
    digitalWrite(LED_NETWORK, millis() % 1000 < 500); // blink
  }

  else {
    // NO NETWORK
    digitalWrite(LED_NETWORK, LOW);
  }
}

void connectGPRS() {

  Serial.println("Connecting to GPRS...");

  sim808.println("AT");
  delay(1000);

  sim808.println("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"");
  delay(1000);

  sim808.println("AT+SAPBR=3,1,\"APN\",\"dialogbb\""); // 🔥 CHANGE if needed
  delay(2000);

  sim808.println("AT+SAPBR=1,1");
  delay(3000);

  sim808.println("AT+SAPBR=2,1");
  delay(2000);

  // Print response for debugging
  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  Serial.println("GPRS Connected");
}

void saveToSD() {
  File file = SD.open("/data.txt", FILE_APPEND);

  if (file) {
    file.print(latitude);
    file.print(",");
    file.print(longitude);
    file.print(",");
    file.println(speed);
    file.close();

    Serial.println("Saved to SD");
  } else {
    Serial.println("SD Write Failed");
  }
}

void sendToFirebase() {

  String url = "https://script.google.com/macros/s/AKfycbxVyVCk54-maCbua9YbL6zHV6x8-r52ou1tzGsx_NcLeXGVET2NNm7b22rsRv0EFg4m/exec";

  // Calculate overspeed time safely
  unsigned long overspeedTime = 0;
  if (overspeedStart != 0) {
    overspeedTime = (millis() - overspeedStart) / 1000;
  }

  // Temporary values (since not implemented yet)
  int harshCorner = 0;
  float totalDistance = 0;
  float maxSpeed = speed;
  int driverScore = 100 - (harshAccelCount * 2) - (harshBrakeCount * 2) - (overspeedTime / 10);

  // Build URL
  url += "?lat=" + latitude;
  url += "&lon=" + longitude;
  url += "&overspeedTime=" + String(overspeedTime);
  url += "&harshAccel=" + String(harshAccelCount);
  url += "&harshBrake=" + String(harshBrakeCount);
  url += "&harshCorner=" + String(harshCorner);
  url += "&totalDistance=" + String(totalDistance);
  url += "&maxSpeed=" + String(maxSpeed);
  url += "&driverScore=" + String(driverScore);

  Serial.println("Sending to Firebase...");
  Serial.println(url);

  sim808.println("AT+HTTPINIT");
  sim808.println("AT+HTTPSSL=1");
  delay(1000);

  sim808.println("AT+HTTPPARA=\"CID\",1");
  delay(1000);

  sim808.print("AT+HTTPPARA=\"URL\",\"");
  sim808.print(url);
  sim808.println("\"");
  delay(2000);

  sim808.println("AT+HTTPACTION=0"); // GET
  delay(5000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sim808.println("AT+HTTPTERM");
}
// ------------------- SETUP -------------------
void setup() {
  Serial.begin(115200);

  // MPU6050
  Wire.begin(21, 22);
  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
  } else {
    Serial.println("MPU6050 connected!");
  }

  

  // Pins
  pinMode(BUZZER, OUTPUT);
  pinMode(LED_STATUS, OUTPUT);
  pinMode(LED_NETWORK, OUTPUT);
  pinMode(SIM808_PWRKEY, OUTPUT);

  digitalWrite(LED_STATUS, HIGH);

  // --------- HW-589 POWER ON SEQUENCE ---------
  digitalWrite(SIM808_PWRKEY, LOW);   // Ensure it starts low
  delay(100);

  Serial.println("HW-589: Triggering Power via D9...");
  digitalWrite(SIM808_PWRKEY, HIGH);  // Pulse HIGH to "press" the power key
  delay(2000);                        // Hold for 2 seconds
  digitalWrite(SIM808_PWRKEY, LOW);   // Release (Return to LOW)

  Serial.println("Waiting for SIM808 boot...");
  delay(5000); // Essential: Give the module time to stabilize/find network
  // SIM808
  sim808.begin(9600, SERIAL_8N1, 16, 17);
  delay(2000);

  // Turn ON GPS
  sim808.println("AT+CGNSPWR=1");
  delay(2000);
  
  connectGPRS();

  // SD Card
  if (!SD.begin(SD_CS)) {
    Serial.println("SD Card Failed!");
    return;
  }

  Serial.println("SD Card Ready");

  Serial.println("System Initialized");
}

// ------------------- LOOP -------------------
void loop() {

  // ===== MPU6050 =====
  mpu.getAcceleration(&ax, &ay, &az);
  accelX = ax / 16384.0;
  Serial.print("Accel X: ");
  Serial.println(accelX);

  // Harsh acceleration
  if (accelX > 1.0) {
    harshAccelCount++;
    Serial.println("Harsh Acceleration!");
    delay(300);
  }

  // Harsh braking
  if (accelX < -1) {
    harshBrakeCount++;
    Serial.println("Harsh Braking!");
    delay(300);
  }

  // ===== GPS =====
  sim808.println("AT+CGNSINF");
  delay(1000);

  gpsData = "";

  // 🔥 SAFE SERIAL READ (fixed)
  unsigned long start = millis();

  while (millis() - start < 1000) {
    while (sim808.available()) {
      char c = sim808.read();

      if (gpsData.length() < 200) {   // prevent overflow
        gpsData += c;
      }
    }
  }

  Serial.println(gpsData);

  // Extract values
  if (gpsData.indexOf("+CGNSINF: 1,1") != -1) {
    extractGPS(gpsData);

    // 🔥 safer printing (no heavy String concat)
    Serial.print("Lat: ");
    Serial.println(latitude);

    Serial.print("Lon: ");
    Serial.println(longitude);

    Serial.print("Speed: ");
    Serial.println(speed);

      // Ignore invalid speed
    if (speed < 0) speed = 0;

    // ===== Overspeed Logic =====
    if (speed > 70) {
      if (overspeedStart == 0) {
        overspeedStart = millis();
      }

      if (millis() - overspeedStart > 180000) { // 3 min
        Serial.println("⚠ Overspeed Warning!");
        digitalWrite(BUZZER, HIGH);
      }
    } else {
      overspeedStart = 0;
      digitalWrite(BUZZER, LOW);
    }


      // Save locally
      saveToSD();

      sendToFirebase();
  }
  else{
    Serial.println("Waiting for Sat Lock...");
  }

  checkNetwork();  

  // ===== STATUS PRINT =====
  Serial.print("Harsh Accel Count: ");
  Serial.println(harshAccelCount);

  Serial.print("Harsh Brake Count: ");
  Serial.println(harshBrakeCount);

  Serial.println("------------------------");

  delay(1000);
}