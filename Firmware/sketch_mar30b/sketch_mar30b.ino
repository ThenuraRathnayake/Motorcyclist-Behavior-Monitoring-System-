#include <Wire.h>
#include <MPU6050.h>
#include <SPI.h>
#include <SD.h>

#include <WiFi.h>
#include <TelnetStream.h>

const char *ssid = "Thenura";
const char *password = "thenura09876k";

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

#define EARTH_RADIUS 6371.0  // km

// MPU variables

bool calibrated = false;
float upX, upY, upZ;
float forwardX, forwardY, forwardZ;
float leftX, leftY, leftZ;

// GPS variables
String gpsData = "";
float speed = 0;
String latitude = "";
String longitude = "";
float totalDistance = 0.0;  // km
float lastLat = 0;
float lastLon = 0;
bool firstFix = true;
float maxSpeed = 0;

// Event counters
int harshAccelCount = 0;
int harshBrakeCount = 0;
int harshCornerCount = 0;

// Overspeed tracking
unsigned long overspeedStart = 0;

// ------------------- FUNCTION -------------------
void extractGPS(String data) {
  Serial.println(data);
  int commas[10];
  int index = 0;

  for (int i = 0; i < data.length(); i++) {
    if (data[i] == ',') {

      if (index < 10) {
        commas[index++] = i;
      } else {
        break;  // stop if array full
      }
    }
  }

  if (index < 7) {
    Serial.println("GPS parse error");
    TelnetStream.println("GPS parse error");
    return;
  }
  if (data.substring(commas[2] + 1, commas[3]) != "1") {
    latitude = data.substring(commas[2] + 1, commas[3]);
    longitude = data.substring(commas[3] + 1, commas[4]);

    String speedStr = data.substring(commas[5] + 1, commas[6]);
    speed = speedStr.toFloat();
  }
}

float toRadians(float deg) {
  return deg * PI / 180.0;
}

float distanceBetween(float lat1, float lon1, float lat2, float lon2) {
  float dLat = toRadians(lat2 - lat1);
  float dLon = toRadians(lon2 - lon1);

  lat1 = toRadians(lat1);
  lat2 = toRadians(lat2);

  float a = sin(dLat / 2) * sin(dLat / 2) + cos(lat1) * cos(lat2) * sin(dLon / 2) * sin(dLon / 2);

  float c = 2 * atan2(sqrt(a), sqrt(1 - a));

  return EARTH_RADIUS * c;
}

void normalize(float &x, float &y, float &z) {
  float mag = sqrt(x * x + y * y + z * z);

  if (mag == 0) return;

  x /= mag;
  y /= mag;
  z /= mag;
}

void crossProduct(float ax, float ay, float az,
                  float bx, float by, float bz,
                  float &cx, float &cy, float &cz) {
  cx = ay * bz - az * by;
  cy = az * bx - ax * bz;
  cz = ax * by - ay * bx;
}

void calibrateOrientation() {
  Serial.println("Calibrating...");
  TelnetStream.println("Calibrating...");

  //--------------------------
  // Step 1 : Gravity
  //--------------------------

  float sx = 0, sy = 0, sz = 0;

  for (int i = 0; i < 500; i++) {
    int16_t ax, ay, az;

    mpu.getAcceleration(&ax, &ay, &az);

    sx += ax / 16384.0;
    sy += ay / 16384.0;
    sz += az / 16384.0;

    delay(10);
  }

  upX = sx / 500.0;
  upY = sy / 500.0;
  upZ = sz / 500.0;

  normalize(upX, upY, upZ);

  Serial.println("Gravity calibrated");
  TelnetStream.println("Gravity calibrated");

  //--------------------------
  // Step 2 : Wait for movement
  //--------------------------

  while (speed < 5) {
    Serial.println(speed);
    TelnetStream.println(speed);
    sim808.println("AT+CGNSINF");
    delay(1000);

    gpsData = "";

    unsigned long start = millis();

    while (millis() - start < 1000) {
      while (sim808.available()) {
        char c = sim808.read();

        if (gpsData.length() < 200) {  // prevent overflow
          gpsData += c;
        }
      }
    }

    // Extract values
    if (gpsData.indexOf("+CGNSINF: 1,1") != -1) {
      extractGPS(gpsData);
    }
  }

  Serial.println("Vehicle moving");
  TelnetStream.println("Vehicle moving");

  //--------------------------
  // Step 3 : Collect 10 seconds
  //--------------------------

  unsigned long start = millis();

  float fx = 0, fy = 0, fz = 0;

  while (millis() - start < 10000) {
    int16_t ax, ay, az;

    mpu.getAcceleration(&ax, &ay, &az);

    float x = ax / 16384.0;
    float y = ay / 16384.0;
    float z = az / 16384.0;

    // Remove gravity
    float dot = x * upX + y * upY + z * upZ;

    x -= dot * upX;
    y -= dot * upY;
    z -= dot * upZ;

    float mag = sqrt(x * x + y * y + z * z);

    if (mag > 0.15)  // Ignore tiny vibrations
    {
      fx += x;
      fy += y;
      fz += z;
    }

    delay(20);
  }

  forwardX = fx;
  forwardY = fy;
  forwardZ = fz;

  normalize(forwardX, forwardY, forwardZ);

  crossProduct(upX, upY, upZ,
               forwardX, forwardY, forwardZ,
               leftX, leftY, leftZ);

  normalize(leftX, leftY, leftZ);

  calibrated = true;

  Serial.println("Orientation calibrated.");
  TelnetStream.println("Orientation calibrated");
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

  // ===== STATUS LOGIC =====

  if (netStatus.indexOf(",1") != -1 || netStatus.indexOf(",5") != -1) {
    // REGISTERED
    digitalWrite(LED_NETWORK, HIGH);
  }

  else if (netStatus.indexOf(",2") != -1) {
    // SEARCHING
    digitalWrite(LED_NETWORK, millis() % 1000 < 500);  // blink
  }

  else {
    // NO NETWORK
    digitalWrite(LED_NETWORK, LOW);
  }
}

bool sendAT(const String &command, unsigned long timeout = 5000) {
  while (sim808.available()) sim808.read();  // Clear old responses

  sim808.println(command);

  unsigned long start = millis();
  String response = "";

  while (millis() - start < timeout) {
    while (sim808.available()) {
      char c = sim808.read();
      response += c;

      if (response.indexOf("OK") != -1) {
        return true;
      }

      if (response.indexOf("ERROR") != -1) {
        return false;
      }
    }
  }

  return false;  // Timeout
}

void connectGPRS() {
  Serial.println("Connecting to GPRS...");
  TelnetStream.println("Connecting to GPRS...");

  if (!sendAT("AT")) {
    Serial.println("Modem not responding!");
    return;
  }

  if (!sendAT("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"")) {
    Serial.println("Failed to set connection type.");
    return;
  }

  if (!sendAT("AT+SAPBR=3,1,\"APN\",\"dialogbb\"")) {
    Serial.println("Failed to set APN.");
    return;
  }

  if (!sendAT("AT+SAPBR=1,1", 10000))  // Opening bearer can take longer
  {
    Serial.println("Failed to open GPRS bearer.");
    return;
  }

  Serial.println("GPRS Connected");
  TelnetStream.println("GPRS Connected");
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
    TelnetStream.println("Saved to SD");
  } else {
    Serial.println("SD Write Failed");
    TelnetStream.println("SD Write Failed");
  }
}

void sendToFirebase() {

  String url = "https://script.google.com/macros/s/AKfycbxVyVCk54-maCbua9YbL6zHV6x8-r52ou1tzGsx_NcLeXGVET2NNm7b22rsRv0EFg4m/exec";

  // Calculate overspeed time safely
  unsigned long overspeedTime = 0;
  if (overspeedStart != 0) {
    overspeedTime = (millis() - overspeedStart) / 1000;
  }

  int driverScore = 100 - (harshAccelCount * 2) - (harshBrakeCount * 2) - (harshCornerCount * 2) - (overspeedTime / 10);

  // Build URL
  url += "?lat=" + latitude;
  url += "&lon=" + longitude;
  url += "&overspeedTime=" + String(speed);
  url += "&harshAccel=" + String(harshAccelCount);
  url += "&harshBrake=" + String(harshBrakeCount);
  url += "&harshCorner=" + String(harshCornerCount);
  url += "&totalDistance=" + String(totalDistance);
  url += "&maxSpeed=" + String(maxSpeed);
  url += "&driverScore=" + String(driverScore);

  Serial.println("Sending to Firebase...");
  TelnetStream.println("Sending to Firebase...");

  sim808.println("AT+HTTPINIT");
  sim808.println("AT+HTTPSSL=1");
  delay(1000);

  sim808.println("AT+HTTPPARA=\"CID\",1");
  delay(1000);

  sim808.print("AT+HTTPPARA=\"URL\",\"");
  sim808.print(url);
  sim808.println("\"");
  delay(2000);

  sim808.println("AT+HTTPACTION=0");  // GET
  delay(5000);

  while (sim808.available()) {
    Serial.write(sim808.read());
  }

  sim808.println("AT+HTTPTERM");
}

// ------------------- SETUP -------------------
void setup() {
  // Connect to Wi-Fi
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
  }

  // Start Telnet server
  TelnetStream.begin(2323);
  TelnetStream.println("Telnet server started!");
  Serial.begin(115200);
  Serial.println("Telnet server started!");
  TelnetStream.println("Telnet server started!");
  // MPU6050
  Wire.begin(21, 22);
  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
    TelnetStream.println("MPU6050 connection failed!");
  } else {
    Serial.println("MPU6050 connected!");
    TelnetStream.println("MPU6050 connected!");
  }

  // Pins
  pinMode(BUZZER, OUTPUT);
  pinMode(LED_STATUS, OUTPUT);
  pinMode(LED_NETWORK, OUTPUT);
  pinMode(SIM808_PWRKEY, OUTPUT);

  digitalWrite(LED_STATUS, HIGH);

  // --------- HW-589 POWER ON SEQUENCE ---------
  digitalWrite(SIM808_PWRKEY, LOW);  // Ensure it starts low
  delay(100);

  Serial.println("HW-589: Triggering Power via D9...");
  TelnetStream.println("HW-589: Triggering Power via D9...");
  digitalWrite(SIM808_PWRKEY, HIGH);  // Pulse HIGH to "press" the power key
  delay(2000);                        // Hold for 2 seconds
  digitalWrite(SIM808_PWRKEY, LOW);   // Release (Return to LOW)

  Serial.println("Waiting for SIM808 boot...");
  TelnetStream.println("Waiting for SIM808 boot...");
  delay(5000);  // Essential: Give the module time to stabilize/find network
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
    TelnetStream.println("SD Card Failed!");
    return;
  }

  Serial.println("SD Card Ready");
  TelnetStream.println("SD Card Ready");
  calibrateOrientation();

  Serial.println("System Initialized");
  TelnetStream.println("System Initialized");
}

// ------------------- LOOP -------------------
void loop() {
  int16_t ax, ay, az;
  mpu.getAcceleration(&ax, &ay, &az);
  float forward =
    ax * forwardX + ay * forwardY + az * forwardZ;

  float lateral =
    ax * leftX + ay * leftY + az * leftZ;

  if (forward > 1.0)
    harshAccelCount++;

  if (forward < -1.0)
    harshBrakeCount++;

  if (fabs(lateral) > 0.45 && speed > 20)
    harshCornerCount++;

  // ===== GPS =====
  sim808.println("AT+CGNSINF");
  delay(1000);

  gpsData = "";

  unsigned long start = millis();

  while (millis() - start < 1000) {
    while (sim808.available()) {
      char c = sim808.read();

      if (gpsData.length() < 200) {  // prevent overflow
        gpsData += c;
      }
    }
  }

  // Extract values
  if (gpsData.indexOf("+CGNSINF: 1,1") != -1) {
    extractGPS(gpsData);

    //Serial.print("Lat: ");
    TelnetStream.print("Lat: ");
    Serial.println(latitude);
    TelnetStream.println(latitude);

    //Serial.print("Lon: ");
    TelnetStream.print("Lon: ");
    Serial.println(longitude);
    TelnetStream.println(longitude);

    //Serial.print("Speed: ");
    TelnetStream.print("Speed: ");
    Serial.println(speed);
    TelnetStream.println(speed);

    // Ignore invalid speed
    if (speed < 0) speed = 0;

    // ===== Overspeed Logic =====
    if (speed > 70) {
      if (overspeedStart == 0) {
        overspeedStart = millis();
      }

      if (millis() - overspeedStart > 180000) {  // 3 min
        Serial.println("⚠ Overspeed Warning!");
        TelnetStream.println("⚠ Overspeed Warning!");
        digitalWrite(BUZZER, HIGH);
      }
    } else {
      overspeedStart = 0;
      digitalWrite(BUZZER, LOW);
    }

    if (speed > maxSpeed) {
      maxSpeed = speed;
    }

    // distance calculation
    if (latitude.length() > 0 && longitude.length() > 0) {
      float lat = latitude.toFloat();
      float lon = longitude.toFloat();

      if (!firstFix) {
        if (speed > 5) {
          float d = distanceBetween(lastLat, lastLon, lat, lon);

          // Ignore impossible jumps (>1 km between consecutive fixes)
          if (d < 1)
            totalDistance += d;
        }
      } else {
        firstFix = false;
      }

      lastLat = lat;
      lastLon = lon;
    }

    // Save locally
    saveToSD();

    sendToFirebase();

  } else {
    Serial.println("Waiting for Sat Lock...");
    TelnetStream.println("Waiting for Sat Lock...");
  }

  checkNetwork();

  // ===== STATUS PRINT =====
  //Serial.print("Harsh Accel Count: ");
  TelnetStream.print("Harsh Accel Count: ");
  Serial.println(harshAccelCount);
  TelnetStream.println(harshAccelCount);

  //Serial.print("Harsh Brake Count: ");
  TelnetStream.print("Harsh Brake Count: ");
  Serial.println(harshBrakeCount);
  TelnetStream.println(harshBrakeCount);

  TelnetStream.print("Harsh connering Count: ");
  TelnetStream.println(harshCornerCount);

  Serial.println("------------------------");
  TelnetStream.println("------------------------");

  delay(1000);
}