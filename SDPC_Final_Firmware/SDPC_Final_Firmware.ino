

#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <ctype.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include <esp_sntp.h>
#include "esp_system.h"
#include "esp_task_wdt.h"

// STEP 8: Use the 2.4 GHz SSID (the one WITHOUT the "-5G" suffix).
// Enter credentials on your computer; never post your password.
const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

const unsigned long WIFI_CONNECT_TIMEOUT_MS = 15000UL;
const unsigned long NTP_SYNC_TIMEOUT_MS = 12000UL;
const unsigned long NTP_RETRY_INTERVAL_MS = 300000UL;
const unsigned long NTP_REFRESH_INTERVAL_MS = 3600000UL;

// Wi-Fi is switched off while sampling because GPIO13 and GPIO14 use ADC2.
enum SyncPhase { IDLE, CONNECTING, SYNCING };
SyncPhase syncPhase = IDLE;
unsigned long phaseStartMillis = 0;
unsigned long lastSyncAttemptMillis = 0;
unsigned long lastSuccessfulSyncMillis = 0;
bool timeHasSynced = false;
volatile bool ntpUpdateReceived = false;

const uint8_t photoPins[12] = {3, 8, 7, 6, 5, 4, 1, 2, 14, 13, 10, 9};

// These names identify sensors, NOT permanent geographic directions.
// IMPORTANT: Assumes sensor IDs run clockwise around the hat.
const char* sensorIDs[12] = {
  "S01", "S02", "S03", "S04", "S05", "S06",
  "S07", "S08", "S09", "S10", "S11", "S12"
};

const float sensorAngles[12] = {
  0, 30, 60, 90, 120, 150, 180, 210, 240, 270, 300, 330
};

// Measured geometry of the printed hat.
const float TOP_DIAMETER_MM = 30.1625f;
const float BASE_DIAMETER_MM = 42.8625f;
const float BASE_HEIGHT_MM = 6.35f;
const float CROWN_HEIGHT_MM = 26.9875f;
const float SENSOR_DIAMETER_MM = 4.7625f;
const float SENSOR_RADIUS_MM =
  (TOP_DIAMETER_MM + BASE_DIAMETER_MM) / 4.0f;
const float CROWN_RADIUS_MM = TOP_DIAMETER_MM / 2.0f;

// Original provisional validation thresholds.
const int MIN_SHADOW_CONTRAST = 250;
const float MIN_DIRECTION_STRENGTH = 0.35f;
const float MIN_SUN_ELEVATION = 5.0f;

// LOW-LIGHT LAB MODE.
// Averaging reduces noise but cannot create a solar signal
// when illumination is purely diffuse.
const int LOW_LIGHT_ADC_READS = 8;
const float DIAGNOSTIC_MIN_CONTRAST = 250.0f;
const float DIAGNOSTIC_MIN_STRENGTH = 0.10f;
const int DIAGNOSTIC_HISTORY = 8;

// Manually supplied outdoor coordinates.
// These are NOT measured by the photoresistors.
const double LATITUDE = 0.0;
const double LONGITUDE = 0.0;

constexpr double DEG2RAD = PI / 180.0;
constexpr double RAD2DEG = 180.0 / PI;

// --------------------------------------------------
// Guided photoresistor calibration
// --------------------------------------------------

const uint32_t CAL_MAGIC = 0x53445043UL;
const uint32_t CAL_VERSION = 1;
const char* CAL_NAMESPACE = "sdpc_cal";
const char* CAL_KEY = "gain_v1";

const unsigned long START_MENU_MS = 15000UL;
const unsigned long CAL_SAMPLE_INTERVAL_MS = 100UL;
const int CAL_SAMPLE_COUNT = 50;
const float CAL_MIN_ADC = 250.0f;
const float CAL_MAX_ADC = 3850.0f;
const float CAL_MIN_GAIN = 0.50f;
const float CAL_MAX_GAIN = 2.00f;

struct CalibrationRecord
{
  uint32_t magic;
  uint32_t version;
  uint32_t pinSignature;
  float gains[12];
};

enum CalibrationState {
  START_MENU,
  INSTRUCTIONS,
  WAIT_FOR_WIFI_OFF,
  COUNTDOWN,
  COLLECTING,
  RUNNING,
  RESET_CONFIRM
};

CalibrationState calibrationState = START_MENU;
bool calibrationActive = false;
bool calibrationValid = false;

enum CalibrationLoadStatus {
  CAL_NOT_SAVED,
  CAL_VALID,
  CAL_INCOMPATIBLE,
  CAL_STORAGE_ERROR
};

CalibrationLoadStatus loadCalibration();
CalibrationLoadStatus calibrationLoadStatus = CAL_NOT_SAVED;

float sensorGain[12] = {
  1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1
};

unsigned long menuStartMillis = 0;
unsigned long calibrationStateStartMillis = 0;
unsigned long lastCalibrationSampleMillis = 0;
unsigned long calibrationSums[12] = {0};
int calibrationMin[12] = {0};
int calibrationMax[12] = {0};
int calibrationSamplesTaken = 0;

uint32_t currentPinSignature()
{
  uint32_t hash = 2166136261UL;

  for (int i = 0; i < 12; i++)
  {
    hash = (hash ^ photoPins[i]) * 16777619UL;
  }

  return hash;
}

CalibrationLoadStatus loadCalibration()
{
  Preferences prefs;

  if (!prefs.begin(CAL_NAMESPACE, false))
    return CAL_STORAGE_ERROR;

  if (!prefs.isKey(CAL_KEY))
  {
    prefs.end();
    return CAL_NOT_SAVED;
  }

  CalibrationRecord saved = {};

  bool correctSize =
    prefs.getBytesLength(CAL_KEY) == sizeof(saved);

  bool readOK =
    correctSize &&
    prefs.getBytes(CAL_KEY, &saved, sizeof(saved)) == sizeof(saved);

  prefs.end();

  if (!readOK ||
      saved.magic != CAL_MAGIC ||
      saved.version != CAL_VERSION ||
      saved.pinSignature != currentPinSignature())
  {
    return CAL_INCOMPATIBLE;
  }

  for (int i = 0; i < 12; i++)
  {
    if (!isfinite(saved.gains[i]) ||
        saved.gains[i] < CAL_MIN_GAIN ||
        saved.gains[i] > CAL_MAX_GAIN)
    {
      return CAL_INCOMPATIBLE;
    }
  }

  for (int i = 0; i < 12; i++)
    sensorGain[i] = saved.gains[i];

  return CAL_VALID;
}

bool saveCalibration(const float newGains[12])
{
  CalibrationRecord saved = {};

  saved.magic = CAL_MAGIC;
  saved.version = CAL_VERSION;
  saved.pinSignature = currentPinSignature();

  for (int i = 0; i < 12; i++)
    saved.gains[i] = newGains[i];

  Preferences prefs;

  if (!prefs.begin(CAL_NAMESPACE, false))
    return false;

  bool ok =
    prefs.putBytes(CAL_KEY, &saved, sizeof(saved)) == sizeof(saved);

  prefs.end();
  return ok;
}

bool eraseCalibration()
{
  Preferences prefs;

  if (!prefs.begin(CAL_NAMESPACE, false))
    return false;

  bool ok = prefs.remove(CAL_KEY);
  prefs.end();

  if (ok)
  {
    calibrationValid = false;
    calibrationLoadStatus = CAL_NOT_SAVED;

    for (int i = 0; i < 12; i++)
      sensorGain[i] = 1.0f;
  }

  return ok;
}

void printCalibrationStatus()
{
  if (calibrationValid)
  {
    Serial.println(
      "Calibration check: saved calibration found and accepted."
    );

    Serial.println(
      "Recalibration not indicated by stored-data checks."
    );

    Serial.println(
      "Optical drift cannot be verified without uniform reference light."
    );

    for (int i = 0; i < 12; i++)
    {
      Serial.printf(
        "  %s: gain x%.3f\n",
        sensorIDs[i],
        sensorGain[i]
      );
    }
  }
  else if (calibrationLoadStatus == CAL_NOT_SAVED)
  {
    Serial.println(
      "Calibration check: no saved calibration found."
    );

    Serial.println(
      "Initial calibration recommended (optional to start)."
    );
  }
  else if (calibrationLoadStatus == CAL_INCOMPATIBLE)
  {
    Serial.println(
      "Calibration check: saved data incompatible with current wiring/code."
    );

    Serial.println(
      "Recalibration recommended. Previous values were NOT applied."
    );
  }
  else
  {
    Serial.println(
      "Calibration check: flash storage could not be read."
    );

    Serial.println(
      "Calibration status unknown; no corrections applied."
    );
  }
}

void printStartMenu()
{
  Serial.println("\n=== SDPC STARTUP CALIBRATION CHECK ===");
  printCalibrationStatus();

  Serial.println("C = Calibrate (optional if saved record is valid)");
  Serial.println("S = Start without calibrating");
  Serial.println("P = Show saved calibration status/gains");
  Serial.println("R = Request erase (with confirmation)");
  Serial.println("No input in 15 seconds: start compass automatically.");
  Serial.println("Serial Monitor: 115200 baud; send a letter then press Send.");

  menuStartMillis = millis();
  calibrationState = START_MENU;
  calibrationActive = false;
}

void showInstructions()
{
  calibrationState = INSTRUCTIONS;
  calibrationActive = true;

  Serial.println("\n=== GUIDED CALIBRATION ===");
  Serial.println("1. Place the hat LEVEL in bright, DIFFUSE, steady light.");
  Serial.println("2. All 12 upward-facing sensors must receive EVEN illumination.");
  Serial.println("3. Avoid direct sunlight, hard shadows, flashing lamps and glare.");
  Serial.println("4. Keep your hands away from the sensor ring and do not move it.");
  Serial.println("5. Type B to BEGIN; sampling starts after a 3-second countdown.");
  Serial.println("   Type X to cancel. An earlier saved calibration is kept on failure.");
  Serial.println("NOTE: One-point correction cannot guarantee compass accuracy.");
}

void startCalibrationSamples()
{
  for (int i = 0; i < 12; i++)
  {
    calibrationSums[i] = 0;
    calibrationMin[i] = 4095;
    calibrationMax[i] = 0;
  }

  calibrationSamplesTaken = 0;

  lastCalibrationSampleMillis =
    millis() - CAL_SAMPLE_INTERVAL_MS;

  calibrationState = COLLECTING;

  Serial.println(
    "Measuring all 12 sensors for approximately 5 seconds..."
  );
}

void finishCalibration()
{
  float mean[12];
  float total = 0.0f;
  bool readingsOK = true;

  Serial.println("\nCalibration results:");

  for (int i = 0; i < 12; i++)
  {
    mean[i] =
      float(calibrationSums[i]) / CAL_SAMPLE_COUNT;

    total += mean[i];

    const float swing =
      float(calibrationMax[i] - calibrationMin[i]);

    const float maxSwing =
      fmaxf(200.0f, mean[i] * 0.15f);

    Serial.printf(
      "  %s: average %.0f, range %d..%d\n",
      sensorIDs[i],
      mean[i],
      calibrationMin[i],
      calibrationMax[i]
    );

    if (mean[i] < CAL_MIN_ADC ||
        mean[i] > CAL_MAX_ADC ||
        swing > maxSwing)
    {
      readingsOK = false;

      Serial.printf(
        "    WARNING: too dim, near saturation, or changing too much.\n"
      );
    }
  }

  float newGains[12];
  float referenceMean = total / 12.0f;

  for (int i = 0; i < 12; i++)
  {
    if (mean[i] <= 0.0f)
    {
      readingsOK = false;
      continue;
    }

    newGains[i] = referenceMean / mean[i];

    if (newGains[i] < CAL_MIN_GAIN ||
        newGains[i] > CAL_MAX_GAIN)
    {
      readingsOK = false;

      Serial.printf(
        "  %s: gain outside expected range (%.2f).\n",
        sensorIDs[i],
        newGains[i]
      );
    }
  }

  if (readingsOK && saveCalibration(newGains))
  {
    for (int i = 0; i < 12; i++)
      sensorGain[i] = newGains[i];

    calibrationValid = true;
    calibrationLoadStatus = CAL_VALID;

    Serial.println(
      "CALIBRATION SAVED in ESP32 nonvolatile memory."
    );

    printCalibrationStatus();
  }
  else
  {
    Serial.println(
      "CALIBRATION NOT SAVED. Check light uniformity and try again."
    );

    Serial.println(
      "Any previously saved calibration remains unchanged."
    );
  }

  calibrationActive = false;
  calibrationState = RUNNING;

  Serial.println(
    "Compass running. Type C to recalibrate or P for status.\n"
  );
}

void processSerialCommands()
{
  while (Serial.available() > 0)
  {
    char c =
      char(toupper((unsigned char) Serial.read()));

    if (c == '\n' ||
        c == '\r' ||
        c == ' ' ||
        c == '\t')
    {
      continue;
    }

    if (calibrationState == RESET_CONFIRM)
    {
      if (c == 'Y')
      {
        Serial.println(
          eraseCalibration()
          ? "Saved calibration erased."
          : "Could not erase calibration."
        );
      }
      else
      {
        Serial.println("Erase canceled.");
      }

      printStartMenu();
    }
    else if (calibrationState == INSTRUCTIONS)
    {
      if (c == 'B')
      {
        calibrationState = WAIT_FOR_WIFI_OFF;

        Serial.println(
          "Preparing to sample. Waiting for Wi-Fi to turn off if necessary..."
        );
      }
      else if (c == 'X')
      {
        calibrationState = RUNNING;
        calibrationActive = false;

        Serial.println(
          "Calibration canceled; compass running."
        );
      }
    }
    else if (
      calibrationState == COUNTDOWN ||
      calibrationState == COLLECTING ||
      calibrationState == WAIT_FOR_WIFI_OFF
    )
    {
      if (c == 'X')
      {
        calibrationState = RUNNING;
        calibrationActive = false;

        Serial.println(
          "Calibration canceled; no new values saved."
        );
      }
    }
    else if (
      calibrationState == START_MENU ||
      calibrationState == RUNNING
    )
    {
      if (c == 'C')
      {
        showInstructions();
      }
      else if (c == 'S')
      {
        calibrationState = RUNNING;

        Serial.println(
          "Calibration skipped; compass running."
        );
      }
      else if (c == 'P')
      {
        printCalibrationStatus();
      }
      else if (c == 'R')
      {
        calibrationState = RESET_CONFIRM;

        Serial.println(
          "Erase saved calibration? Type Y to confirm, N to cancel."
        );
      }
    }
  }
}

void updateCalibrationState()
{
  unsigned long now = millis();

  if (
    calibrationState == START_MENU &&
    now - menuStartMillis >= START_MENU_MS
  )
  {
    calibrationState = RUNNING;

    Serial.println(
      "Starting compass. Type C later to recalibrate, or P for status."
    );
  }
  else if (
    calibrationState == WAIT_FOR_WIFI_OFF &&
    syncPhase == IDLE
  )
  {
    calibrationState = COUNTDOWN;
    calibrationStateStartMillis = now;

    Serial.println(
      "Keep lighting even and hat stationary. Sampling in 3 seconds..."
    );
  }
  else if (
    calibrationState == COUNTDOWN &&
    now - calibrationStateStartMillis >= 3000UL
  )
  {
    startCalibrationSamples();
  }
  else if (
    calibrationState == COLLECTING &&
    syncPhase == IDLE &&
    now - lastCalibrationSampleMillis >=
      CAL_SAMPLE_INTERVAL_MS
  )
  {
    lastCalibrationSampleMillis = now;

    for (int i = 0; i < 12; i++)
    {
      int value = analogRead(photoPins[i]);

      calibrationSums[i] += value;

      if (value < calibrationMin[i])
        calibrationMin[i] = value;

      if (value > calibrationMax[i])
        calibrationMax[i] = value;
    }

    calibrationSamplesTaken++;

    if (calibrationSamplesTaken >= CAL_SAMPLE_COUNT)
      finishCalibration();
  }
}

// --------------------------------------------------
// NTP time synchronization
// --------------------------------------------------

void onNtpTimeSync(struct timeval* /*tv*/)
{
  ntpUpdateReceived = true;
}

bool wifiCredentialsConfigured()
{
  return
    strlen(WIFI_SSID) > 0 &&
    strcmp(WIFI_SSID, "YOUR_WIFI_NAME") != 0 &&
    strcmp(WIFI_PASSWORD, "YOUR_WIFI_PASSWORD") != 0;
}

void printWiFiFailure(int status)
{
  Serial.printf(
    "Wi-Fi connection timed out (status %d).\n",
    status
  );

  if (status == WL_NO_SSID_AVAIL)
  {
    Serial.println(
      "Network not found. Check the exact 2.4 GHz SSID and signal range."
    );
  }
  else if (status == WL_CONNECT_FAILED)
  {
    Serial.println(
      "Connection failed. Check password and router security settings."
    );
  }
  else
  {
    Serial.println(
      "Check 2.4 GHz SSID, password, signal strength, and router settings."
    );
  }

  Serial.println(
    "Will retry in five minutes. Compass sensor readings continue."
  );
}

void beginTimeSync()
{
  lastSyncAttemptMillis = millis();

  if (!wifiCredentialsConfigured())
  {
    Serial.println(
      "Wi-Fi credentials not configured. Edit WIFI_SSID/WIFI_PASSWORD in the sketch."
    );

    Serial.println(
      "Use the network WITHOUT the -5G suffix; no internet time is available yet."
    );

    return;
  }

  ntpUpdateReceived = false;
  sntp_set_time_sync_notification_cb(onNtpTimeSync);

  phaseStartMillis = millis();
  syncPhase = CONNECTING;

  Serial.printf(
    "Connecting to 2.4 GHz Wi-Fi network: %s\n",
    WIFI_SSID
  );

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void stopWiFi()
{
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  syncPhase = IDLE;

  Serial.println(
    "Wi-Fi off; resuming all 12 photoresistor readings."
  );
}

void updateTimeSync()
{
  unsigned long nowMillis = millis();

  if (syncPhase == IDLE)
  {
    if (calibrationActive)
      return;

    bool refreshDue =
      timeHasSynced &&
      (nowMillis - lastSuccessfulSyncMillis >=
       NTP_REFRESH_INTERVAL_MS);

    bool retryAllowed =
      nowMillis - lastSyncAttemptMillis >=
      NTP_RETRY_INTERVAL_MS;

    if (
      retryAllowed &&
      (!timeHasSynced || refreshDue)
    )
    {
      beginTimeSync();
    }

    return;
  }

  if (syncPhase == CONNECTING)
  {
    int status = WiFi.status();

    if (status == WL_CONNECTED)
    {
      Serial.printf(
        "Wi-Fi connected (RSSI: %d dBm). Requesting UTC time...\n",
        WiFi.RSSI()
      );

      ntpUpdateReceived = false;

      configTime(
        0,
        0,
        "pool.ntp.org",
        "time.google.com"
      );

      syncPhase = SYNCING;
      phaseStartMillis = millis();
    }
    else if (
      nowMillis - phaseStartMillis >=
      WIFI_CONNECT_TIMEOUT_MS
    )
    {
      printWiFiFailure(status);
      stopWiFi();
    }

    return;
  }

  if (syncPhase == SYNCING)
  {
    if (
      ntpUpdateReceived &&
      time(nullptr) >= 1735689600
    )
    {
      timeHasSynced = true;
      lastSuccessfulSyncMillis = millis();

      Serial.println(
        "UTC clock successfully synchronized via NTP."
      );

      stopWiFi();
    }
    else if (
      nowMillis - phaseStartMillis >=
      NTP_SYNC_TIMEOUT_MS
    )
    {
      Serial.println(
        "Connected to Wi-Fi, but NTP timed out. Check internet access and DNS."
      );

      Serial.println(
        "Will retry in five minutes. Compass sensor readings continue."
      );

      stopWiFi();
    }
  }
}

// --------------------------------------------------
// Solar-position mathematics
// --------------------------------------------------

double julianDate(
  int Y, int M, int D,
  int h, int m, int s
)
{
  if (M <= 2)
  {
    Y -= 1;
    M += 12;
  }

  int A = Y / 100;
  int B = 2 - A + A / 4;

  double dayFrac =
    (h + m / 60.0 + s / 3600.0) / 24.0;

  return
    int(365.25 * (Y + 4716)) +
    int(30.6001 * (M + 1)) +
    D + B - 1524.5 + dayFrac;
}

// NOAA/Meeus-style approximation.
// Azimuth is measured clockwise from true north.
// Elevation is geometric, without atmospheric refraction.

namespace NOAAApproxSolar
{
  double wrapDegrees(double angle)
  {
    angle = fmod(angle, 360.0);

    if (angle < 0.0)
      angle += 360.0;

    return angle;
  }

  void solarPosition(
    double jd,
    double lat,
    double lon,
    int utcHour,
    int utcMinute,
    int utcSecond,
    double &azimuth,
    double &elevation
  )
  {
    const double T =
      (jd - 2451545.0) / 36525.0;

    const double meanLongitude =
      wrapDegrees(
        280.46646 +
        T * (36000.76983 + 0.0003032 * T)
      );

    const double meanAnomaly =
      357.52911 +
      T * (35999.05029 - 0.0001537 * T);

    const double eccentricity =
      0.016708634 -
      T * (0.000042037 + 0.0000001267 * T);

    const double anomalyRad =
      meanAnomaly * DEG2RAD;

    const double center =
      sin(anomalyRad) *
        (1.914602 -
         T * (0.004817 + 0.000014 * T)) +
      sin(2.0 * anomalyRad) *
        (0.019993 - 0.000101 * T) +
      sin(3.0 * anomalyRad) * 0.000289;

    const double omegaRad =
      (125.04 - 1934.136 * T) * DEG2RAD;

    const double apparentLongitude =
      meanLongitude +
      center -
      0.00569 -
      0.00478 * sin(omegaRad);

    const double meanObliquity =
      23.0 +
      (
        26.0 +
        (
          21.448 -
          T *
          (
            46.8150 +
            T * (0.00059 - T * 0.001813)
          )
        ) / 60.0
      ) / 60.0;

    const double obliquityRad =
      (
        meanObliquity +
        0.00256 * cos(omegaRad)
      ) * DEG2RAD;

    const double declinationRad =
      asin(
        sin(obliquityRad) *
        sin(apparentLongitude * DEG2RAD)
      );

    const double tanHalfObliquity =
      tan(obliquityRad / 2.0);

    const double y =
      tanHalfObliquity * tanHalfObliquity;

    const double Lrad =
      meanLongitude * DEG2RAD;

    const double equationOfTimeMinutes =
      4.0 * RAD2DEG *
      (
        y * sin(2.0 * Lrad) -
        2.0 * eccentricity * sin(anomalyRad) +
        4.0 * eccentricity * y *
          sin(anomalyRad) * cos(2.0 * Lrad) -
        0.5 * y * y * sin(4.0 * Lrad) -
        1.25 * eccentricity * eccentricity *
          sin(2.0 * anomalyRad)
      );

    const double utcMinutes =
      utcHour * 60.0 +
      utcMinute +
      utcSecond / 60.0;

    double trueSolarMinutes =
      fmod(
        utcMinutes +
        equationOfTimeMinutes +
        4.0 * lon,
        1440.0
      );

    if (trueSolarMinutes < 0.0)
      trueSolarMinutes += 1440.0;

    const double hourAngleRad =
      (
        trueSolarMinutes / 4.0 -
        180.0
      ) * DEG2RAD;

    const double latitudeRad =
      lat * DEG2RAD;

    double sinElevation =
      sin(latitudeRad) *
        sin(declinationRad) +
      cos(latitudeRad) *
        cos(declinationRad) *
        cos(hourAngleRad);

    if (sinElevation > 1.0)
      sinElevation = 1.0;

    if (sinElevation < -1.0)
      sinElevation = -1.0;

    elevation =
      asin(sinElevation) * RAD2DEG;

    const double eastComponent =
      -sin(hourAngleRad);

    const double northComponent =
      tan(declinationRad) *
        cos(latitudeRad) -
      sin(latitudeRad) *
        cos(hourAngleRad);

    azimuth =
      wrapDegrees(
        atan2(
          eastComponent,
          northComponent
        ) * RAD2DEG
      );
  }
}

// --------------------------------------------------
// Sensor angle estimation
// --------------------------------------------------

float wrap360(float angle)
{
  angle = fmodf(angle, 360.0f);

  return
    angle < 0.0f
    ? angle + 360.0f
    : angle;
}

bool estimateShadowDirection(
  const float values[],
  float &shadowAngle,
  float &sunRelativeAngle,
  float &strength,
  int &darkestID,
  int &brightestID,
  float &contrast
)
{
  float low = values[0];
  float high = values[0];

  darkestID = 0;
  brightestID = 0;

  for (int i = 1; i < 12; i++)
  {
    if (values[i] < low)
    {
      low = values[i];
      darkestID = i;
    }

    if (values[i] > high)
    {
      high = values[i];
      brightestID = i;
    }
  }

  contrast = high - low;
  strength = 0.0f;

  if (contrast < 1.0f)
    return false;

  float x = 0.0f;
  float y = 0.0f;
  float sum = 0.0f;

  for (int i = 0; i < 12; i++)
  {
    const float shadeWeight =
      float(high - values[i]);

    const float angleRad =
      radians(sensorAngles[i]);

    x += shadeWeight * cosf(angleRad);
    y += shadeWeight * sinf(angleRad);
    sum += shadeWeight;
  }

  if (sum <= 0.0f)
    return false;

  strength =
    sqrtf(x * x + y * y) / sum;

  shadowAngle =
    wrap360(
      degrees(atan2f(y, x))
    );

  sunRelativeAngle =
    wrap360(shadowAngle + 180.0f);

  return
    contrast >= MIN_SHADOW_CONTRAST &&
    strength >= MIN_DIRECTION_STRENGTH;
}

float approximateShadowLengthMM(
  float solarElevationDeg
)
{
  if (
    solarElevationDeg <= 0.0f ||
    solarElevationDeg >= 90.0f
  )
  {
    return NAN;
  }

  return
    CROWN_HEIGHT_MM /
    tanf(radians(solarElevationDeg));
}

// --------------------------------------------------
// Arduino setup
// --------------------------------------------------

void setup()
{
  Serial.begin(115200);
  delay(200);

  Serial.println(
    "SDPC low-light LAB MODE: original calibration + diagnostic bearings."
  );

  Serial.println(
    "WARNING: experimental angles are NOT validated compass headings or GPS coordinates."
  );

  Serial.printf(
    "Hat: top %.2f mm, base %.2f mm, ring thickness %.2f mm, crown height %.2f mm\n",
    TOP_DIAMETER_MM,
    BASE_DIAMETER_MM,
    BASE_HEIGHT_MM,
    CROWN_HEIGHT_MM
  );

  Serial.printf(
    "Sensor-center radius: %.2f mm, sensor diameter: %.2f mm\n",
    SENSOR_RADIUS_MM,
    SENSOR_DIAMETER_MM
  );

  for (int i = 0; i < 12; i++)
    pinMode(photoPins[i], INPUT);

  esp_err_t wdtState =
    esp_task_wdt_status(NULL);

  if (wdtState == ESP_ERR_INVALID_STATE)
  {
    esp_task_wdt_config_t wdt_config = {
      .timeout_ms = 5000,
      .idle_core_mask =
        (1 << portNUM_PROCESSORS) - 1,
      .trigger_panic = true
    };

    esp_err_t result =
      esp_task_wdt_init(&wdt_config);

    if (result != ESP_OK)
    {
      Serial.printf(
        "Watchdog initialization returned error %d\n",
        int(result)
      );
    }

    wdtState =
      esp_task_wdt_status(NULL);
  }

  if (wdtState == ESP_ERR_NOT_FOUND)
  {
    esp_err_t result =
      esp_task_wdt_add(NULL);

    if (result != ESP_OK)
    {
      Serial.printf(
        "Watchdog task subscription returned error %d\n",
        int(result)
      );
    }
  }

  calibrationLoadStatus =
    loadCalibration();

  calibrationValid =
    (calibrationLoadStatus == CAL_VALID);

  printStartMenu();
  beginTimeSync();
}

// --------------------------------------------------
// Arduino main loop
// --------------------------------------------------

void loop()
{
  updateTimeSync();
  processSerialCommands();
  updateCalibrationState();

  if (
    calibrationState != RUNNING ||
    syncPhase != IDLE
  )
  {
    esp_task_wdt_reset();
    delay(20);
    return;
  }

  static unsigned long lastReportMillis = 0;

  if (
    millis() - lastReportMillis <
    1000UL
  )
  {
    esp_task_wdt_reset();
    delay(20);
    return;
  }

  lastReportMillis = millis();

  Serial.printf(
    "Configured location: latitude %.7f, longitude %.7f (MANUALLY ENTERED, NOT measured)\n",
    LATITUDE,
    LONGITUDE
  );

  int raw[12];
  float corrected[12];

  bool saturated = false;
  bool extremelyDark = true;

  Serial.println(
    "Photoresistor readings (raw -> normalized):"
  );

  for (int i = 0; i < 12; i++)
  {
    uint32_t adcTotal = 0;

    for (
      int j = 0;
      j < LOW_LIGHT_ADC_READS;
      j++
    )
    {
      adcTotal +=
        analogRead(photoPins[i]);
    }

    raw[i] =
      int(
        (adcTotal + LOW_LIGHT_ADC_READS / 2) /
        LOW_LIGHT_ADC_READS
      );

    corrected[i] =
      float(raw[i]) * sensorGain[i];

    Serial.printf(
      "  %s GPIO%u: %d -> %.0f\n",
      sensorIDs[i],
      unsigned(photoPins[i]),
      raw[i],
      corrected[i]
    );

    if (raw[i] >= 4090)
      saturated = true;

    if (raw[i] >= 150)
      extremelyDark = false;
  }

  static bool previouslySaturated = false;
  static bool previouslyDark = false;

  if (saturated && !previouslySaturated)
  {
    Serial.println(
      "Lighting warning: sensor saturation; shadow heading unreliable."
    );
  }

  if (extremelyDark && !previouslyDark)
  {
    Serial.println(
      "Lighting status: too dark for optical heading (not a calibration error)."
    );
  }

  previouslySaturated = saturated;
  previouslyDark = extremelyDark;

  float shadowAngle = 0.0f;
  float sunRelativeAngle = 0.0f;
  float directionStrength = 0.0f;
  float contrast = 0.0f;

  int darkestID = -1;
  int brightestID = -1;

  bool shadowFound =
    estimateShadowDirection(
      corrected,
      shadowAngle,
      sunRelativeAngle,
      directionStrength,
      darkestID,
      brightestID,
      contrast
    );

  Serial.printf(
    "Darkest: %s; brightest: %s; corrected contrast: %.0f\n",
    sensorIDs[darkestID],
    sensorIDs[brightestID],
    contrast
  );

  // Experimental low-light diagnostic.
  bool experimentalPattern =
    calibrationValid &&
    !saturated &&
    !extremelyDark &&
    contrast >= DIAGNOSTIC_MIN_CONTRAST &&
    directionStrength >= DIAGNOSTIC_MIN_STRENGTH;

  static float
    directionHistory[DIAGNOSTIC_HISTORY] = {0};

  static int historyCount = 0;
  static int historyNext = 0;

  float smoothedShadowAngle =
    shadowAngle;

  float angularConsistency = 0.0f;

  if (experimentalPattern)
  {
    directionHistory[historyNext] =
      shadowAngle;

    historyNext =
      (historyNext + 1) %
      DIAGNOSTIC_HISTORY;

    if (historyCount < DIAGNOSTIC_HISTORY)
      historyCount++;

    float sumX = 0.0f;
    float sumY = 0.0f;

    for (int j = 0; j < historyCount; j++)
    {
      sumX +=
        cosf(
          radians(directionHistory[j])
        );

      sumY +=
        sinf(
          radians(directionHistory[j])
        );
    }

    smoothedShadowAngle =
      wrap360(
        degrees(
          atan2f(sumY, sumX)
        )
      );

    angularConsistency =
      sqrtf(
        sumX * sumX +
        sumY * sumY
      ) / historyCount;

    Serial.printf(
      "LOW-LIGHT LAB: raw shadow-pattern angle %.2f deg; %d-scan smoothed %.2f deg\n",
      shadowAngle,
      historyCount,
      smoothedShadowAngle
    );

    Serial.printf(
      "LOW-LIGHT LAB: strength %.3f (strict validation requires %.2f); angle consistency %.3f (NOT accuracy)\n",
      directionStrength,
      MIN_DIRECTION_STRENGTH,
      angularConsistency
    );
  }
  else
  {
    historyCount = 0;
    historyNext = 0;

    Serial.println(
      "LOW-LIGHT LAB: not enough credible contrast for even an experimental light-pattern angle."
    );
  }

  if (shadowFound && !saturated)
  {
    Serial.printf(
      "Strict sensor-pattern check passed (strength %.3f); solar elevation still matters.\n",
      directionStrength
    );
  }
  else
  {
    Serial.println(
      "Strict sensor-pattern check FAILED: no validated solar-shadow direction."
    );
  }

  Serial.println(
    "One-point calibration and stable sensor readings do not prove an accurate bearing."
  );

  if (timeHasSynced)
  {
    time_t nowUTC = time(nullptr);

    struct tm utc;
    gmtime_r(&nowUTC, &utc);

    int year = utc.tm_year + 1900;
    int month = utc.tm_mon + 1;
    int day = utc.tm_mday;
    int hours = utc.tm_hour;
    int minutes = utc.tm_min;
    int seconds = utc.tm_sec;

    Serial.printf(
      "UTC: %04d-%02d-%02d %02d:%02d:%02d\n",
      year,
      month,
      day,
      hours,
      minutes,
      seconds
    );

    double jd =
      julianDate(
        year,
        month,
        day,
        hours,
        minutes,
        seconds
      );

    double gAzimuth;
    double gElevation;

    NOAAApproxSolar::solarPosition(
      jd,
      LATITUDE,
      LONGITUDE,
      hours,
      minutes,
      seconds,
      gAzimuth,
      gElevation
    );

    Serial.printf(
      "Calculated Sun azimuth (clockwise from true north): %.2f deg\n",
      gAzimuth
    );

    Serial.printf(
      "Calculated Sun GEOMETRIC elevation (not sensor-measured): %.2f deg\n",
      gElevation
    );

    bool adequateShadowGeometry = true;

    if (gElevation > 0.0)
    {
      float shadowLength =
        approximateShadowLengthMM(
          float(gElevation)
        );

      float radialGap =
        SENSOR_RADIUS_MM -
        CROWN_RADIUS_MM;

      Serial.printf(
        "Idealized crown shadow reach: %.1f mm on ring plane\n",
        shadowLength
      );

      Serial.printf(
        "Crown edge to sensor center: %.2f mm\n",
        radialGap
      );

      if (shadowLength < radialGap)
      {
        adequateShadowGeometry = false;

        Serial.println(
          "Sun too high: crown may not shade sensor centers enough."
        );
      }
    }

    // Experimental bearing, not a confirmed compass heading.
    if (experimentalPattern)
    {
      float guessedSunRelative =
        wrap360(
          smoothedShadowAngle +
          180.0f
        );

      float experimentalS01 =
        wrap360(
          float(gAzimuth) -
          guessedSunRelative
        );

      Serial.printf(
        "UNVALIDATED experimental S01 bearing: %.2f deg true (NOT a reliable compass heading)\n",
        experimentalS01
      );

      Serial.print(
        "UNVALIDATED experimental S01..S12 bearings (deg): "
      );

      for (int i = 0; i < 12; i++)
      {
        Serial.printf(
          "%s=%.1f%s",
          sensorIDs[i],
          wrap360(
            experimentalS01 +
            sensorAngles[i]
          ),
          i == 11 ? "\n" : ", "
        );
      }

      if (gElevation <= MIN_SUN_ELEVATION)
      {
        Serial.println(
          "TWILIGHT WARNING: Sun too low. Values above describe ambient light, NOT verified Sun direction."
        );
      }

      if (
        historyCount < DIAGNOSTIC_HISTORY ||
        angularConsistency < 0.98f
      )
      {
        Serial.println(
          "TRANSIENT/CHANGING PATTERN: allow at least 8 seconds stationary; no accuracy guarantee."
        );
      }
    }

    if (!calibrationValid)
    {
      Serial.println(
        "Geographic bearings unavailable: no valid saved sensor calibration.\n"
      );
    }
    else if (
      gElevation <= MIN_SUN_ELEVATION
    )
    {
      Serial.println(
        "Geographic bearings unavailable: Sun below/near horizon.\n"
      );
    }
    else if (!adequateShadowGeometry)
    {
      Serial.println(
        "Geographic bearings unavailable: inadequate shadow geometry.\n"
      );
    }
    else if (
      !shadowFound ||
      saturated
    )
    {
      Serial.println(
        "Geographic bearings unavailable: unreliable sensor contrast.\n"
      );
    }
    else
    {
      float sensor1Bearing =
        wrap360(
          float(gAzimuth) -
          sunRelativeAngle
        );

      Serial.println(
        "PROVISIONAL bearings from true north (not yet validated):"
      );

      for (int i = 0; i < 12; i++)
      {
        float bearing =
          wrap360(
            sensor1Bearing +
            sensorAngles[i]
          );

        Serial.printf(
          "  %s (GPIO%u): %.1f deg\n",
          sensorIDs[i],
          unsigned(photoPins[i]),
          bearing
        );
      }

      Serial.println(
        "Not GPS/geolocation; requires validated sensor direction, level hat and known location.\n"
      );
    }
  }
  else
  {
    Serial.println(
      "UTC not synchronized; astronomy unavailable.\n"
    );
  }

  esp_task_wdt_reset();
}


