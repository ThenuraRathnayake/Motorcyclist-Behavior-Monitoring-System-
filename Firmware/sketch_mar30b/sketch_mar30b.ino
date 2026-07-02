#include <Wire.h>
#include <MPU6050.h>
#include <SPI.h>
#include <SD.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <WiFi.h>
#include <TelnetStream.h>

const char *ssid = "Thenura";
const char *password = "thenura09876k";

MPU6050 mpu;
Preferences prefs;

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

const int MAX_CALIBRATION_ATTEMPTS = 5;
const float MIN_FORWARD_MAGNITUDE = 1.5;  // tune by watching logged signal-strength values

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

float lateralGs = 0;

// Event counters
int harshAccelCount = 0;
int harshBrakeCount = 0;
int harshCornerCount = 0;
int harshManeuverCount = 0;  // abrupt roll-rate spike (swerve/evasive maneuver)

// Overspeed tracking
unsigned long overspeedStart = 0;
unsigned long overspeedTime = 0;
unsigned long overSpeedDuration = 0;

// ===== Non-blocking task scheduling =====
unsigned long lastMpuSample = 0;
const unsigned long MPU_SAMPLE_INTERVAL = 20;  // ~50 Hz accel sampling

unsigned long lastGpsPoll = 0;
const unsigned long GPS_POLL_INTERVAL = 2000;  // poll GPS every 2s

unsigned long lastFirebaseSend = 0;
const unsigned long FIREBASE_SEND_INTERVAL = 30000;  // push to Firebase every 30s

unsigned long lastNetworkCheck = 0;
const unsigned long NETWORK_CHECK_INTERVAL = 5000;  // check network reg every 5s

unsigned long lastBearerCheck = 0;
const unsigned long BEARER_CHECK_INTERVAL = 15000;  // check/reconnect bearer every 15s

// Edge-detection state for harsh-event counting (avoid double-counting
// a single sustained event across many high-rate samples)
bool wasHarshAccel = false;
bool wasHarshBrake = false;
bool wasHarshCorner = false;
bool wasHarshManeuver = false;

// 15-second cooldown timers — prevents re-counting the same event type
// within 15s of the last count (filters MPU6050 noise/ringing artifacts)
unsigned long lastHarshAccelTime = 0;
unsigned long lastHarshBrakeTime = 0;
unsigned long lastHarshCornerTime = 0;
unsigned long lastHarshManeuverTime = 0;
unsigned long EVENT_COOLDOWN_MS = 15000;
unsigned long CORNER_EVENT_COOLDOWN_MS = 5000;


// ===== Cornering detection tuning (gyro-based, lean-invariant) =====
// Assumes default MPU6050 init ranges: accel +-2g (16384 LSB/g),
// gyro +-250 deg/s (131 LSB per deg/s). Change these if you ever call
// setFullScaleGyroRange()/setFullScaleAccelRange() with different values.
const float GYRO_SENSITIVITY_LSB_PER_DPS = 131.0;
const float EARTH_GRAVITY_MPS2 = 9.81;
float HARSH_CORNER_G_THRESHOLD = 0.25;       // tune from real ride logs
float HARSH_ROLL_RATE_DPS_THRESHOLD = 50.0;  // tune from real ride logs
float HARSH_ACCEL_THRESHOLD = 0.3;
float HARSH_BRAKE_THRESHOLD = 0.4;
float overspeedThreshold = 20;


bool sdWorking = true;

bool networkRegistered = false;
bool bearerConnected = false;

unsigned long lastTelnetCheck = 0;
const unsigned long TELNET_CHECK_INTERVAL = 100;

// ------------------- FUNCTION -------------------

template<typename T>
void print(const T &data) {
  TelnetStream.print(data);
}

template<typename T>
void println(const T &data) {
  TelnetStream.println(data);
}

// NOTE: assumes GPS speed (CGNSINF) is in km/h. Verify against your
// module's actual output before trusting the cornering numbers below.

void extractGPS(String data) {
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
    println("GPS parse error");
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
        println(response);
        return false;
      }
    }
  }
  println(response);

  return false;  // Timeout
}

void saveThresholds() {
  prefs.begin("thresh", false);
  prefs.putFloat("corner", HARSH_CORNER_G_THRESHOLD);
  prefs.putFloat("roll", HARSH_ROLL_RATE_DPS_THRESHOLD);
  prefs.putFloat("accel", HARSH_ACCEL_THRESHOLD);
  prefs.putFloat("brake", HARSH_BRAKE_THRESHOLD);
  prefs.putFloat("speed", overspeedThreshold);
  prefs.putULong("osDur", overSpeedDuration);
  prefs.putULong("cooldown", EVENT_COOLDOWN_MS);
  prefs.putULong("cCooldown", CORNER_EVENT_COOLDOWN_MS);
  prefs.end();
}

void loadThresholds() {
  prefs.begin("thresh", true);
  HARSH_CORNER_G_THRESHOLD = prefs.getFloat("corner", 0.25);
  HARSH_ROLL_RATE_DPS_THRESHOLD = prefs.getFloat("roll", 50.0);
  HARSH_ACCEL_THRESHOLD = prefs.getFloat("accel", 0.3);
  HARSH_BRAKE_THRESHOLD = prefs.getFloat("brake", 0.4);
  overspeedThreshold = prefs.getFloat("speed", 20.0);
  overSpeedDuration = prefs.getULong("osDur", 2000);
  EVENT_COOLDOWN_MS = prefs.getULong("cooldown", 15000);
  CORNER_EVENT_COOLDOWN_MS = prefs.getULong("cCooldown", 5000);
  prefs.end();
}

// ------------------- CALIBRATION PERSISTENCE -------------------
bool loadCalibration() {
  prefs.begin("calib", true);  // read-only
  bool valid = prefs.getBool("valid", false);

  if (valid) {
    upX = prefs.getFloat("upX", 0);
    upY = prefs.getFloat("upY", 0);
    upZ = prefs.getFloat("upZ", 0);

    forwardX = prefs.getFloat("fwX", 0);
    forwardY = prefs.getFloat("fwY", 0);
    forwardZ = prefs.getFloat("fwZ", 0);

    leftX = prefs.getFloat("leX", 0);
    leftY = prefs.getFloat("leY", 0);
    leftZ = prefs.getFloat("leZ", 0);
  }

  prefs.end();
  return valid;
}

void saveCalibration() {
  prefs.begin("calib", false);  // read-write

  prefs.putBool("valid", true);

  prefs.putFloat("upX", upX);
  prefs.putFloat("upY", upY);
  prefs.putFloat("upZ", upZ);

  prefs.putFloat("fwX", forwardX);
  prefs.putFloat("fwY", forwardY);
  prefs.putFloat("fwZ", forwardZ);

  prefs.putFloat("leX", leftX);
  prefs.putFloat("leY", leftY);
  prefs.putFloat("leZ", leftZ);

  prefs.end();
}

void calibrateOrientation() {
  println("Calibrating...");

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

  println("Gravity calibrated");

  //--------------------------
  // Step 2 : Wait for movement
  //--------------------------

  while (speed < 5) {
    println(speed);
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

  println("Vehicle moving");

  //--------------------------
  // Step 3 : Collect a confident forward vector (retry if signal too weak)
  //--------------------------

  float bestFx = 0, bestFy = 0, bestFz = 0, bestMag = 0;
  bool forwardFound = false;

  for (int attempt = 0; attempt < MAX_CALIBRATION_ATTEMPTS && !forwardFound; attempt++) {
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

    float sumMag = sqrt(fx * fx + fy * fy + fz * fz);

    print("Calibration signal strength: ");
    println(sumMag);

    if (sumMag > bestMag) {
      bestFx = fx;
      bestFy = fy;
      bestFz = fz;
      bestMag = sumMag;
    }

    if (sumMag > MIN_FORWARD_MAGNITUDE) {
      forwardFound = true;
    } else {
      println("Weak signal - accelerate firmly in a straight line, retrying...");
    }
  }

  if (!forwardFound) {
    println("Max attempts reached - using best available signal");
  }

  forwardX = bestFx;
  forwardY = bestFy;
  forwardZ = bestFz;

  normalize(forwardX, forwardY, forwardZ);

  crossProduct(upX, upY, upZ,
               forwardX, forwardY, forwardZ,
               leftX, leftY, leftZ);

  normalize(leftX, leftY, leftZ);

  calibrated = true;

  saveCalibration();

  println("Orientation calibrated.");
}

void checkNetwork() {
  sim808.println("AT+CREG?");
  delay(500);

  String netStatus = "";
  while (sim808.available()) {
    netStatus += (char)sim808.read();
  }

  if (netStatus.indexOf(",1") != -1 || netStatus.indexOf(",5") != -1) {
    networkRegistered = true;
    digitalWrite(LED_NETWORK, HIGH);
  } else if (netStatus.indexOf(",2") != -1) {
    networkRegistered = false;
    digitalWrite(LED_NETWORK, millis() % 1000 < 500);
  } else {
    networkRegistered = false;
    digitalWrite(LED_NETWORK, LOW);
  }
}

void checkBearer() {
  if (!networkRegistered) {
    bearerConnected = false;
    return;
  }

  sim808.println("AT+SAPBR=2,1");
  delay(500);

  String resp = "";
  while (sim808.available()) {
    resp += (char)sim808.read();
  }

  if (resp.indexOf("+SAPBR: 1,1") != -1) {
    bearerConnected = true;
    println("Bearer OK");
  } else {
    bearerConnected = false;
    println("Bearer down, reconnecting GPRS...");

    sendAT("AT+SAPBR=0,1", 3000);  // close cleanly first
    connectGPRS();

    // confirm reconnect
    sim808.println("AT+SAPBR=2,1");
    delay(500);
    resp = "";
    while (sim808.available()) resp += (char)sim808.read();
    bearerConnected = resp.indexOf("+SAPBR: 1,1") != -1;

    if (bearerConnected) {
      println("GPRS reconnected");
    } else {
      println("GPRS reconnect failed - will retry next cycle");
    }
  }
}

void connectGPRS() {
  println("Connecting to GPRS...");

  if (!sendAT("AT")) {
    println("Modem not responding!");
    return;
  }

  if (!sendAT("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"")) {
    println("Failed to set connection type.");
    return;
  }

  if (!sendAT("AT+SAPBR=3,1,\"APN\",\"dialogbb\"")) {
    println("Failed to set APN.");
    return;
  }

  if (!sendAT("AT+SAPBR=1,1", 10000))  // Opening bearer can take longer
  {
    println("Failed to open GPRS bearer.");
    return;
  }

  println("GPRS Connected");
}

void saveToSD() {
  // Write CSV header if file doesn't exist yet
  if (!SD.exists("/data.csv")) {
    File hdr = SD.open("/data.csv", FILE_WRITE);
    if (hdr) {
      hdr.println("lat,lon,speed,harshAccel,harshBrake,harshCorner,harshManeuver,overspeedTime,totalDistance,maxSpeed");
      hdr.close();
    }
  }

  File file = SD.open("/data.csv", FILE_APPEND);

  if (file) {
    file.print(latitude);
    file.print(",");
    file.print(longitude);
    file.print(",");
    file.print(speed);
    file.print(",");
    file.print(harshAccelCount);
    file.print(",");
    file.print(harshBrakeCount);
    file.print(",");
    file.print(harshCornerCount);
    file.print(",");
    file.print(harshManeuverCount);
    file.print(",");
    file.print(overspeedTime);
    file.print(",");
    file.print(totalDistance, 4);
    file.print(",");
    file.println(maxSpeed);
    file.close();

    println("Saved to SD");
  } else {
    println("SD Write Failed");
  }
}

void sendToFirebase() {

  String url = "https://script.google.com/macros/s/AKfycbwsLaPe3B8S3suEkjrbiZMxzs_Gru4jRU8oQTTu4-HE3fiW-RKC32ZA_RncKjwmwK8g/exec";

  // ===== Distance-normalised driver score =====
  // Uses events-per-km so short trips aren't unfairly penalised vs long ones.
  // Floor distance at 0.5 km to avoid division-by-zero and score inflation
  // on very short test runs.
  float dist = max(totalDistance, 0.5f);

  // Weighted event rate (events per km), higher weight = more dangerous
  float eventRate = ((harshAccelCount * 1.0f) + (harshBrakeCount * 1.5f) + (harshCornerCount * 1.5f) + (harshManeuverCount * 2.0f)) / dist;

  // Overspeed penalty: % of trip time spent overspeeding
  // Estimate trip time from distance and average speed (rough approximation)
  float avgSpeedKmh = max(speed, 1.0f);
  float estimatedTripTimeSec = (dist / avgSpeedKmh) * 3600.0f;
  float overspeedFraction = (float)overspeedTime / max(estimatedTripTimeSec, 1.0f);
  float overspeedPenalty = overspeedFraction * 30.0f;  // up to 30 points for sustained speeding

  // Event rate penalty: 10 points per event/km (tune after real ride data)
  float eventPenalty = eventRate * 10.0f;

  int driverScore = (int)(100.0f - eventPenalty - overspeedPenalty);
  driverScore = max(0, min(100, driverScore));

  // Build URL
  url += "?lat=" + latitude;
  url += "&lon=" + longitude;
  url += "&overspeedTime=" + String(overspeedTime);
  url += "&harshAccel=" + String(harshAccelCount);
  url += "&harshBrake=" + String(harshBrakeCount);
  url += "&harshCorner=" + String(harshCornerCount);
  url += "&harshManeuver=" + String(harshManeuverCount);
  url += "&speed=" + String(speed);
  url += "&totalDistance=" + String(totalDistance);
  url += "&maxSpeed=" + String(maxSpeed);
  url += "&driverScore=" + String(driverScore);

  println("Sending to Firebase...");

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

// ------------------- HIGH-RATE MOTION SAMPLING -------------------
void sampleMotion() {
  int16_t rax, ray, raz, rgx, rgy, rgz;
  mpu.getMotion6(&rax, &ray, &raz, &rgx, &rgy, &rgz);

  // ---- Forward acceleration / braking (accelerometer, body frame) ----
  // Pitch contamination from gravity is small for normal riding, so a
  // direct projection works fine here (unlike the lateral/roll axis).
  float ax = rax / 16384.0;
  float ay = ray / 16384.0;
  float az = raz / 16384.0;

  float forward = ax * forwardX + ay * forwardY + az * forwardZ;

  bool accelNow = forward > HARSH_ACCEL_THRESHOLD;
  bool brakeNow = forward < -HARSH_BRAKE_THRESHOLD;

  unsigned long now = millis();

  if (accelNow && !wasHarshAccel && (now - lastHarshAccelTime >= EVENT_COOLDOWN_MS)) {
    harshAccelCount++;
    lastHarshAccelTime = now;
  }
  if (brakeNow && !wasHarshBrake && (now - lastHarshBrakeTime >= EVENT_COOLDOWN_MS)) {
    harshBrakeCount++;
    lastHarshBrakeTime = now;
  }

  wasHarshAccel = accelNow;
  wasHarshBrake = brakeNow;

  // ---- Cornering (gyro yaw rate x speed) ----
  // Lateral accelerometer reading is NOT used here: on a leaning vehicle,
  // gravity leaks into the body-frame lateral axis as lean angle changes,
  // even during smooth, controlled cornering. Yaw rate is unaffected by
  // lean, so a_lateral = v * yawRate gives a clean cornering-force estimate.
  float gxDps = rgx / GYRO_SENSITIVITY_LSB_PER_DPS;
  float gyDps = rgy / GYRO_SENSITIVITY_LSB_PER_DPS;
  float gzDps = rgz / GYRO_SENSITIVITY_LSB_PER_DPS;

  float yawRateDps = gxDps * upX + gyDps * upY + gzDps * upZ;                  // rotation about vertical axis
  float rollRateDps = gxDps * forwardX + gyDps * forwardY + gzDps * forwardZ;  // rotation about forward axis (lean rate)

  float yawRateRps = yawRateDps * PI / 180.0;
  float speedMps = speed / 3.6;  // assumes GPS speed is km/h - verify!

  lateralGs = (speedMps * yawRateRps) / EARTH_GRAVITY_MPS2;

  bool cornerNow = fabs(lateralGs) > HARSH_CORNER_G_THRESHOLD;
  bool maneuverNow = fabs(rollRateDps) > HARSH_ROLL_RATE_DPS_THRESHOLD && speed > 5;

  if (cornerNow && !wasHarshCorner && (now - lastHarshCornerTime >= CORNER_EVENT_COOLDOWN_MS)) {
    harshCornerCount++;
    lastHarshCornerTime = now;
  }
  if (maneuverNow && !wasHarshManeuver && (now - lastHarshManeuverTime >= CORNER_EVENT_COOLDOWN_MS)) {
    harshManeuverCount++;
    lastHarshManeuverTime = now;
  }

  wasHarshCorner = cornerNow;
  wasHarshManeuver = maneuverNow;
}

// ------------------- GPS POLL -------------------
void pollGPS() {
  sim808.println("AT+CGNSINF");

  gpsData = "";
  unsigned long start = millis();

  while (millis() - start < 1000) {
    while (sim808.available()) {
      char c = sim808.read();
      if (gpsData.length() < 200) {  // prevent overflow
        gpsData += c;
      }
    }
    if (gpsData.indexOf("OK\r\n") != -1) break;  // exit early once reply is complete
  }

  if (gpsData.indexOf("+CGNSINF: 1,1") != -1) {
    extractGPS(gpsData);

    print("Lat: ");
    println(latitude);

    print("Lon: ");
    println(longitude);

    print("Speed: ");
    println(speed);

    if (speed < 0) speed = 0;

    // ===== Overspeed Logic =====
    if (speed > overspeedThreshold) {
      println("overspeeding!!!!!!!!!!!!!!!!");
      if (overspeedStart == 0) {
        overspeedStart = millis();
      }
      if (millis() - overspeedStart > overSpeedDuration) {
        println("Overspeed Warning!");
        digitalWrite(BUZZER, LOW);
      }
    } else {
      if (overspeedStart != 0) {
        overspeedTime += (millis() - overspeedStart) / 1000;
        overspeedStart = 0;
      }
      digitalWrite(BUZZER, HIGH);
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
          if (d < 1)  // ignore impossible jumps (>1 km between consecutive fixes)
            totalDistance += d;
        }
      } else {
        firstFix = false;
      }

      lastLat = lat;
      lastLon = lon;
    }

    // Save locally
    if (sdWorking) {
      saveToSD();
    }

  } else {
    println("Waiting for Sat Lock...");
  }

  // ===== STATUS PRINT =====
  print("Harsh Accel Count: ");
  println(harshAccelCount);

  print("Harsh Brake Count: ");
  println(harshBrakeCount);

  print("Harsh Cornering Count: ");
  println(harshCornerCount);

  print("Harsh Maneuver Count: ");
  println(harshManeuverCount);

  println("------------------------");
}

void handleTelnet() {
  if (TelnetStream.available()) {
    String cmd = TelnetStream.readStringUntil('\n');
    cmd.trim();  // strips \r and whitespace — important for Termius

    if (cmd == "recal") {
      println("Clearing saved calibration...");

      prefs.begin("calib", false);
      prefs.clear();
      prefs.end();

      calibrated = false;
      forwardX = 0;
      forwardY = 0;
      forwardZ = 0;
      leftX = 0;
      leftY = 0;
      leftZ = 0;
      upX = 0;
      upY = 0;
      upZ = 0;

      println("Starting recalibration...");

      calibrateOrientation();
    } else if (cmd == "vectors") {
      if (!calibrated) {
        println("Not calibrated yet");
      } else {
        float upMag = sqrt(upX * upX + upY * upY + upZ * upZ);
        float fwMag = sqrt(forwardX * forwardX + forwardY * forwardY + forwardZ * forwardZ);
        float leMag = sqrt(leftX * leftX + leftY * leftY + leftZ * leftZ);

        float upFwDot = upX * forwardX + upY * forwardY + upZ * forwardZ;
        float upLeDot = upX * leftX + upY * leftY + upZ * leftZ;
        float fwLeDot = forwardX * leftX + forwardY * leftY + forwardZ * leftZ;

        println("=== Calibration Vectors ===");
        print("up:      ");
        print(upX);
        print(", ");
        print(upY);
        print(", ");
        println(upZ);
        print("forward: ");
        print(forwardX);
        print(", ");
        print(forwardY);
        print(", ");
        println(forwardZ);
        print("left:    ");
        print(leftX);
        print(", ");
        print(leftY);
        print(", ");
        println(leftZ);

        println("=== Sanity Checks ===");
        print("up magnitude (should be ~1.0):      ");
        println(upMag);
        print("forward magnitude (should be ~1.0): ");
        println(fwMag);
        print("left magnitude (should be ~1.0):    ");
        println(leMag);
        print("up·forward (should be ~0.0):        ");
        println(upFwDot);
        print("up·left (should be ~0.0):           ");
        println(upLeDot);
        print("forward·left (should be ~0.0):      ");
        println(fwLeDot);
        println("===========================");
      }

    } else if (cmd == "directions") {
      if (!calibrated) {
        println("Not calibrated yet");
      } else {
        // Take a short average to reduce noise
        float sx = 0, sy = 0, sz = 0;
        for (int i = 0; i < 50; i++) {
          int16_t ax, ay, az;
          mpu.getAcceleration(&ax, &ay, &az);
          sx += ax / 16384.0;
          sy += ay / 16384.0;
          sz += az / 16384.0;
          delay(10);
        }
        sx /= 50;
        sy /= 50;
        sz /= 50;

        float gravUp = sx * upX + sy * upY + sz * upZ;
        float gravForward = sx * forwardX + sy * forwardY + sz * forwardZ;
        float gravLeft = sx * leftX + sy * leftY + sz * leftZ;

        println("=== Direction Check (hold bike still, upright) ===");
        print("Up axis gravity projection (should be ~+1.0): ");
        println(gravUp);
        print("Forward axis gravity (should be ~0.0):        ");
        println(gravForward);
        print("Left axis gravity (should be ~0.0):           ");
        println(gravLeft);
        println("==================================================");
        println("Now lean bike RIGHT and type 'lean'");
      }

    } else if (cmd == "lean") {
      if (!calibrated) {
        println("Not calibrated yet");
      } else {
        float sx = 0, sy = 0, sz = 0;
        for (int i = 0; i < 50; i++) {
          int16_t ax, ay, az;
          mpu.getAcceleration(&ax, &ay, &az);
          sx += ax / 16384.0;
          sy += ay / 16384.0;
          sz += az / 16384.0;
          delay(10);
        }
        sx /= 50;
        sy /= 50;
        sz /= 50;

        float gravLeft = sx * leftX + sy * leftY + sz * leftZ;

        println("=== Lean Check (bike leaned RIGHT) ===");
        print("Left axis gravity (should be NEGATIVE when leaning right): ");
        println(gravLeft);

        if (gravLeft < -0.1)
          println("LEFT axis direction: CORRECT");
        else if (gravLeft > 0.1)
          println("LEFT axis direction: FLIPPED - negate leftX/Y/Z after calibration");
        else
          println("Lean more to get a clear reading");

        println("======================================");
      }
    } else if (cmd.startsWith("set ")) {
      // format: "set <param> <value>"
      // params: corner / roll / accel / brake / speed / osdur / cooldown / ccooldown
      String args = cmd.substring(4);
      int spaceIdx = args.indexOf(' ');

      if (spaceIdx == -1) {
        println("Usage: set <corner|roll|accel|brake|speed|osdur|cooldown|ccooldown> <value>");
      } else {
        String param = args.substring(0, spaceIdx);
        float value = args.substring(spaceIdx + 1).toFloat();

        if (param == "corner") {
          HARSH_CORNER_G_THRESHOLD = value;
          print("corner threshold set to: ");
          println(value);
        } else if (param == "roll") {
          HARSH_ROLL_RATE_DPS_THRESHOLD = value;
          print("roll threshold set to: ");
          println(value);
        } else if (param == "accel") {
          HARSH_ACCEL_THRESHOLD = value;
          print("accel threshold set to: ");
          println(value);
        } else if (param == "brake") {
          HARSH_BRAKE_THRESHOLD = value;
          print("brake threshold set to: ");
          println(value);
        } else if (param == "speed") {
          overspeedThreshold = value;
          print("overspeed threshold set to: ");
          println(value);
        } else if (param == "osdur") {
          overSpeedDuration = (unsigned long)value;
          print("overspeed warning duration set to: ");
          print(overSpeedDuration);
          println(" ms");
        } else if (param == "cooldown") {
          EVENT_COOLDOWN_MS = (unsigned long)(value * 1000);
          print("event cooldown set to: ");
          print(EVENT_COOLDOWN_MS);
          println(" ms");
        } else if (param == "ccooldown") {
          CORNER_EVENT_COOLDOWN_MS = (unsigned long)(value * 1000);
          print("corner cooldown set to: ");
          print(CORNER_EVENT_COOLDOWN_MS);
          println(" ms");
        } else {
          println("Unknown param. Use: corner / roll / accel / brake / speed / osdur / cooldown / ccooldown");
        }

        saveThresholds();
        println("Saved to flash");
      }

    } else if (cmd == "thresholds") {
      println("=== Current Thresholds ===");
      print("corner:    ");
      println(HARSH_CORNER_G_THRESHOLD);
      print("roll:      ");
      println(HARSH_ROLL_RATE_DPS_THRESHOLD);
      print("accel:     ");
      println(HARSH_ACCEL_THRESHOLD);
      print("brake:     ");
      println(HARSH_BRAKE_THRESHOLD);
      print("speed:     ");
      println(overspeedThreshold);
      print("osdur:     ");
      print(overSpeedDuration);
      println(" ms");
      print("cooldown:  ");
      print(EVENT_COOLDOWN_MS / 1000);
      println(" s");
      print("ccooldown: ");
      print(CORNER_EVENT_COOLDOWN_MS / 1000);
      println(" s");
      println("==========================");

    } else if (cmd == "corner") {
      println("Streaming corner data - type any key to stop");
      while (!TelnetStream.available()) {
        int16_t rax, ray, raz, rgx, rgy, rgz;
        mpu.getMotion6(&rax, &ray, &raz, &rgx, &rgy, &rgz);

        float gxDps = rgx / GYRO_SENSITIVITY_LSB_PER_DPS;
        float gyDps = rgy / GYRO_SENSITIVITY_LSB_PER_DPS;
        float gzDps = rgz / GYRO_SENSITIVITY_LSB_PER_DPS;

        float yawRateDps = gxDps * upX + gyDps * upY + gzDps * upZ;
        float rollRateDps = gxDps * forwardX + gyDps * forwardY + gzDps * forwardZ;
        float yawRateRps = yawRateDps * PI / 180.0;
        float speedMps = speed / 3.6;
        float lateralGs = (speedMps * yawRateRps) / EARTH_GRAVITY_MPS2;

        print("spd:");
        print(speed);
        print(" yaw:");
        print(yawRateDps);
        print(" roll:");
        print(rollRateDps);
        print(" latG:");
        println(lateralGs);
        delay(200);
      }
      TelnetStream.read();
    } else if (cmd == "roll") {
      println("Streaming roll rate - type any key to stop");
      while (!TelnetStream.available()) {
        int16_t rax, ray, raz, rgx, rgy, rgz;
        mpu.getMotion6(&rax, &ray, &raz, &rgx, &rgy, &rgz);

        float gxDps = rgx / GYRO_SENSITIVITY_LSB_PER_DPS;
        float gyDps = rgy / GYRO_SENSITIVITY_LSB_PER_DPS;
        float gzDps = rgz / GYRO_SENSITIVITY_LSB_PER_DPS;

        float rollRateDps = gxDps * forwardX + gyDps * forwardY + gzDps * forwardZ;

        print("rollRate: ");
        println(fabs(rollRateDps));
        delay(100);
      }
      TelnetStream.read();
    } else if (cmd == "gyroraw") {
      println("Streaming raw gyro - type any key to stop");
      while (!TelnetStream.available()) {
        int16_t rax, ray, raz, rgx, rgy, rgz;
        mpu.getMotion6(&rax, &ray, &raz, &rgx, &rgy, &rgz);

        float gxDps = rgx / GYRO_SENSITIVITY_LSB_PER_DPS;
        float gyDps = rgy / GYRO_SENSITIVITY_LSB_PER_DPS;
        float gzDps = rgz / GYRO_SENSITIVITY_LSB_PER_DPS;

        float yawRateDps = gxDps * upX + gyDps * upY + gzDps * upZ;

        print("gx:");
        print(gxDps);
        print(" gy:");
        print(gyDps);
        print(" gz:");
        print(gzDps);
        print(" yaw:");
        println(yawRateDps);
        delay(100);
      }
      TelnetStream.read();
    } else if (cmd.length() > 0) {
      println("Unknown command: " + cmd);
    }
  }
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
  Serial.begin(115200);
  println("Telnet server started!");

  //OTA
  ArduinoOTA.setHostname("moto-telematics");
  ArduinoOTA.setPassword("ota1234");  // change this

  ArduinoOTA.onStart([]() {
    println("OTA update starting...");
  });

  ArduinoOTA.onEnd([]() {
    println("OTA complete - rebooting");
  });

  ArduinoOTA.onError([](ota_error_t error) {
    print("OTA error: ");
    println(error);
  });

  ArduinoOTA.begin();
  println("OTA ready");

  // MPU6050
  Wire.begin(21, 22);
  mpu.initialize();
  println(mpu.getFullScaleGyroRange());

  if (!mpu.testConnection()) {
    println("MPU6050 connection failed!");
  } else {
    println("MPU6050 connected!");
  }

  // Pins
  pinMode(BUZZER, OUTPUT);
  digitalWrite(BUZZER, HIGH);

  pinMode(LED_STATUS, OUTPUT);
  pinMode(LED_NETWORK, OUTPUT);
  pinMode(SIM808_PWRKEY, OUTPUT);

  digitalWrite(LED_STATUS, HIGH);

  // --------- HW-589 POWER ON SEQUENCE ---------
  digitalWrite(SIM808_PWRKEY, LOW);  // Ensure it starts low
  delay(100);

  println("HW-589: Triggering Power via D9...");
  digitalWrite(SIM808_PWRKEY, HIGH);  // Pulse HIGH to "press" the power key
  delay(2000);                        // Hold for 2 seconds
  digitalWrite(SIM808_PWRKEY, LOW);   // Release (Return to LOW)

  sim808.begin(9600, SERIAL_8N1, 16, 17);
  delay(2000);

  println("Waiting for SIM808 boot...");
  unsigned long bootStart = millis();
  while (!sendAT("AT", 1000)) {
    if (millis() - bootStart > 30000) {
      println("SIM808 boot timeout!");
      break;
    }
    delay(500);
  }
  println("SIM808 ready");



  // Turn ON GPS
  sim808.println("AT+CGNSPWR=1");
  delay(2000);

  connectGPRS();
  bearerConnected = true;  // assume success; checkBearer() corrects if not

  // SD Card
  if (!SD.begin(SD_CS)) {
    println("SD Card Failed!");
    sdWorking = false;
  } else {
    println("SD Card Ready");
  }

  if (loadCalibration()) {
    calibrated = true;
    println("Loaded saved calibration from flash");
  } else {
    calibrateOrientation();
  }

  loadThresholds();

  println("System Initialized");
}

// ------------------- LOOP -------------------
void loop() {
  ArduinoOTA.handle();
  unsigned long now = millis();

  // ---- High-rate accel sampling (harsh event detection) ----
  if (now - lastMpuSample >= MPU_SAMPLE_INTERVAL) {
    lastMpuSample = now;
    sampleMotion();
  }

  // ---- GPS poll + distance/overspeed/SD logging ----
  if (now - lastGpsPoll >= GPS_POLL_INTERVAL) {
    lastGpsPoll = now;
    pollGPS();
  }

  if (now - lastBearerCheck >= BEARER_CHECK_INTERVAL) {
    lastBearerCheck = now;
    checkBearer();
  }
  // ---- Network registration LED ----
  if (now - lastNetworkCheck >= NETWORK_CHECK_INTERVAL) {
    lastNetworkCheck = now;
    checkNetwork();
  }

  // ---- Firebase upload (rate-limited, independent of GPS poll rate) ----
  if (now - lastFirebaseSend >= FIREBASE_SEND_INTERVAL && networkRegistered && bearerConnected) {
    lastFirebaseSend = now;
    sendToFirebase();
  }

  if (now - lastTelnetCheck >= TELNET_CHECK_INTERVAL) {
    lastTelnetCheck = now;
    handleTelnet();
  }
}