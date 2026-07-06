#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L1X.h>

// =====================================================
// ESP32 Shelf Sensing Prototype
// V1 - ToF Shelf Depth Firmware
// Hardware:
// - ESP32-S3
// - SSD1306 OLED I2C 128x64
// - VL53L1X Time-of-Flight distance sensor
// - Push button
//
// Wiring:
// OLED SCL     -> ESP32 GPIO8
// OLED SDA     -> ESP32 GPIO9
// OLED VDD     -> ESP32 3V3
// OLED GND     -> ESP32 GND
//
// VL53L1X SCL  -> ESP32 GPIO8
// VL53L1X SDA  -> ESP32 GPIO9
// VL53L1X VIN  -> ESP32 3V3
// VL53L1X GND  -> ESP32 GND
//
// Button side 1 -> ESP32 GPIO4
// Button side 2 -> ESP32 GND
// =====================================================


// =====================================================
// PIN SETTINGS
// =====================================================

#define I2C_SDA_PIN 9
#define I2C_SCL_PIN 8
#define BUTTON_PIN 4


// =====================================================
// OLED SETTINGS
// =====================================================

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);


// =====================================================
// VL53L1X SENSOR SETTINGS
// =====================================================

#define VL53L1X_ADDR 0x29

VL53L1X sensor;


// =====================================================
// PROJECT / FIRMWARE SETTINGS
// =====================================================

#define FIRMWARE_VERSION "V1.0"

const char* PREF_NAMESPACE = "shelf_final";

const char* PREF_BACK_MM = "back_mm";
const char* PREF_LOG_COUNT = "log_count";

Preferences prefs;


// =====================================================
// MEASUREMENT VALIDATION SETTINGS
// =====================================================

// Physical sensor sanity limits.
const int MIN_SENSOR_RAW_MM = 30;
const int MAX_SENSOR_RAW_MM = 2200;

// Object cannot be this close in a useful shelf-depth reading.
const int MIN_OBJECT_MM = 50;

// Realistic shelf-back calibration range.
const int MIN_BACK_CALIBRATION_MM = 200;
const int MAX_BACK_CALIBRATION_MM = 1200;

// Allow a little distance beyond the saved back before marking it invalid.
const int BACK_DISTANCE_TOLERANCE_MM = 60;

// Tiny depth values near the shelf back are treated as empty shelf.
const int EMPTY_NOISE_MM = 10;

// Stability requirement before saving/calibrating.
const int STABLE_SPAN_REQUIRED_MM = 35;
const int MIN_FILTER_SAMPLES_REQUIRED = 5;


// =====================================================
// FILTER SETTINGS
// =====================================================

// Odd number is good for median filtering.
const int FILTER_SIZE = 9;

int distanceBuffer[FILTER_SIZE];
int distanceBufferIndex = 0;
int distanceBufferCount = 0;

int lastRawDistanceMm = -1;
int filteredDistanceMm = -1;
int filterMinMm = -1;
int filterMaxMm = -1;
int filterSpanMm = -1;

int invalidReadStreak = 0;


// =====================================================
// SHELF DEPTH STATE
// =====================================================

bool hasBackReference = false;

int backDistanceMm = -1;
int occupiedDepthMm = 0;
int occupiedPercent = 0;

String measurementStatus = "STARTING";
bool measurementReady = false;
bool measurementSavable = false;


// =====================================================
// LOGGER SETTINGS
// =====================================================

const int MAX_LOGS = 30;

int logBackMm[MAX_LOGS];
int logObjMm[MAX_LOGS];
int logDepthMm[MAX_LOGS];
int logPercent[MAX_LOGS];
uint32_t logTimeMs[MAX_LOGS];
String logStatus[MAX_LOGS];

int logCount = 0;


// =====================================================
// BUTTON STATE
// =====================================================

bool lastReading = HIGH;
bool stableButtonState = HIGH;

unsigned long lastDebounceTime = 0;
unsigned long pressStartTime = 0;

const unsigned long DEBOUNCE_MS = 40;
const unsigned long DUMP_HOLD_MS = 2000;
const unsigned long CLEAR_HOLD_MS = 5000;


// =====================================================
// TIMING
// =====================================================

unsigned long lastDisplayUpdate = 0;
unsigned long lastSerialPrint = 0;
unsigned long lastHoldDisplayUpdate = 0;

const unsigned long DISPLAY_UPDATE_MS = 150;
const unsigned long SERIAL_PRINT_MS = 400;


// =====================================================
// PREFERENCES KEY HELPERS
// =====================================================

String keyBack(int index) {
  return "b" + String(index);
}

String keyObj(int index) {
  return "o" + String(index);
}

String keyDepth(int index) {
  return "d" + String(index);
}

String keyPercent(int index) {
  return "p" + String(index);
}

String keyTime(int index) {
  return "t" + String(index);
}

String keyStatus(int index) {
  return "s" + String(index);
}


// =====================================================
// BASIC I2C CHECK
// =====================================================

bool i2cDeviceFound(byte address) {
  Wire.beginTransmission(address);
  byte error = Wire.endTransmission();
  return error == 0;
}

void printI2CCheck() {
  Serial.println();
  Serial.println("I2C device check:");

  Serial.print("OLED 0x3C: ");
  Serial.println(i2cDeviceFound(OLED_ADDR) ? "FOUND" : "MISSING");

  Serial.print("VL53L1X 0x29: ");
  Serial.println(i2cDeviceFound(VL53L1X_ADDR) ? "FOUND" : "MISSING");

  Serial.println();
}


// =====================================================
// OLED HELPERS
// =====================================================

void showMessage(String line1, String line2 = "", String line3 = "", String line4 = "") {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.println(line1);

  display.setCursor(0, 16);
  display.println(line2);

  display.setCursor(0, 32);
  display.println(line3);

  display.setCursor(0, 48);
  display.println(line4);

  display.display();
}

void showHoldScreen(unsigned long duration) {
  if (millis() - lastHoldDisplayUpdate < 250) {
    return;
  }

  lastHoldDisplayUpdate = millis();

  if (duration >= CLEAR_HOLD_MS) {
    showMessage("Release button:", "CLEAR ALL DATA", "Back + logs", "");
  } else if (duration >= DUMP_HOLD_MS) {
    showMessage("Release button:", "DUMP CSV DATA", "Serial 115200", "");
  } else {
    showMessage("Holding button...", "Short = save", "2s = dump CSV", "5s = clear all");
  }
}

void showMainScreen() {
  if (millis() - lastDisplayUpdate < DISPLAY_UPDATE_MS) {
    return;
  }

  lastDisplayUpdate = millis();

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  if (!hasBackReference) {
    display.setCursor(0, 0);
    display.println("Shelf Depth V1");

    display.setCursor(0, 12);
    display.print("Status: ");
    display.println(measurementStatus);

    display.setCursor(0, 24);
    display.print("Live: ");
    if (filteredDistanceMm > 0) {
      display.print(filteredDistanceMm);
      display.println(" mm");
    } else {
      display.println("NO READ");
    }

    display.setCursor(0, 36);
    display.print("Span: ");
    if (filterSpanMm >= 0) {
      display.print(filterSpanMm);
      display.println(" mm");
    } else {
      display.println("-");
    }

    display.setCursor(0, 48);
    display.println("Aim at empty back");

    display.setCursor(0, 56);
    display.println("Short = save back");
  } else {
    display.setCursor(0, 0);
    display.println("Shelf Depth V1");

    display.setCursor(0, 12);
    display.print("B:");
    display.print(backDistanceMm);
    display.print(" O:");
    if (filteredDistanceMm > 0) {
      display.print(filteredDistanceMm);
    } else {
      display.print("-");
    }

    display.setCursor(0, 24);
    display.print("D:");
    display.print(occupiedDepthMm);
    display.print("mm ");
    display.print(occupiedPercent);
    display.println("%");

    display.setCursor(0, 36);
    display.print("Status: ");
    display.println(measurementStatus);

    display.setCursor(0, 48);
    display.print("Saved: ");
    display.print(logCount);
    display.print("/");
    display.println(MAX_LOGS);

    display.setCursor(0, 56);
    display.println("S=log 2s=CSV 5s=CLR");
  }

  display.display();
}


// =====================================================
// FILTER HELPERS
// =====================================================

void resetDistanceFilter() {
  distanceBufferIndex = 0;
  distanceBufferCount = 0;

  for (int i = 0; i < FILTER_SIZE; i++) {
    distanceBuffer[i] = -1;
  }

  lastRawDistanceMm = -1;
  filteredDistanceMm = -1;
  filterMinMm = -1;
  filterMaxMm = -1;
  filterSpanMm = -1;
  invalidReadStreak = 0;
}

void sortSmallArray(int arr[], int count) {
  for (int i = 0; i < count - 1; i++) {
    for (int j = i + 1; j < count; j++) {
      if (arr[j] < arr[i]) {
        int temp = arr[i];
        arr[i] = arr[j];
        arr[j] = temp;
      }
    }
  }
}

void updateFilterStats() {
  if (distanceBufferCount <= 0) {
    filteredDistanceMm = -1;
    filterMinMm = -1;
    filterMaxMm = -1;
    filterSpanMm = -1;
    return;
  }

  int validValues[FILTER_SIZE];
  int validCount = 0;

  for (int i = 0; i < distanceBufferCount; i++) {
    if (distanceBuffer[i] > 0) {
      validValues[validCount] = distanceBuffer[i];
      validCount++;
    }
  }

  if (validCount <= 0) {
    filteredDistanceMm = -1;
    filterMinMm = -1;
    filterMaxMm = -1;
    filterSpanMm = -1;
    return;
  }

  sortSmallArray(validValues, validCount);

  filteredDistanceMm = validValues[validCount / 2];
  filterMinMm = validValues[0];
  filterMaxMm = validValues[validCount - 1];
  filterSpanMm = filterMaxMm - filterMinMm;
}

void addDistanceToFilter(int distanceMm) {
  distanceBuffer[distanceBufferIndex] = distanceMm;
  distanceBufferIndex = (distanceBufferIndex + 1) % FILTER_SIZE;

  if (distanceBufferCount < FILTER_SIZE) {
    distanceBufferCount++;
  }

  updateFilterStats();
}


// =====================================================
// MEASUREMENT LOGIC
// =====================================================

bool filterIsStable() {
  if (distanceBufferCount < MIN_FILTER_SAMPLES_REQUIRED) {
    return false;
  }

  if (filteredDistanceMm <= 0) {
    return false;
  }

  if (filterSpanMm < 0) {
    return false;
  }

  return filterSpanMm <= STABLE_SPAN_REQUIRED_MM;
}

void calculateMeasurementState() {
  measurementReady = false;
  measurementSavable = false;
  occupiedDepthMm = 0;
  occupiedPercent = 0;

  if (invalidReadStreak >= 5) {
    measurementStatus = "NO_SIGNAL";
    return;
  }

  if (filteredDistanceMm <= 0) {
    measurementStatus = "NO_READ";
    return;
  }

  if (!filterIsStable()) {
    measurementStatus = "WAIT_STABLE";
    return;
  }

  measurementReady = true;

  if (!hasBackReference) {
    if (filteredDistanceMm < MIN_BACK_CALIBRATION_MM) {
      measurementStatus = "BACK_TOO_CLOSE";
      return;
    }

    if (filteredDistanceMm > MAX_BACK_CALIBRATION_MM) {
      measurementStatus = "BACK_TOO_FAR";
      return;
    }

    measurementStatus = "READY_CAL";
    measurementSavable = true;
    return;
  }

  if (filteredDistanceMm < MIN_OBJECT_MM) {
    measurementStatus = "TOO_CLOSE";
    return;
  }

  if (filteredDistanceMm > backDistanceMm + BACK_DISTANCE_TOLERANCE_MM) {
    measurementStatus = "OUTSIDE";
    return;
  }

  int rawDepth = backDistanceMm - filteredDistanceMm;

  if (rawDepth < EMPTY_NOISE_MM) {
    rawDepth = 0;
  }

  if (rawDepth < 0) {
    rawDepth = 0;
  }

  if (rawDepth > backDistanceMm) {
    rawDepth = backDistanceMm;
  }

  occupiedDepthMm = rawDepth;

  if (backDistanceMm > 0) {
    occupiedPercent = (occupiedDepthMm * 100) / backDistanceMm;
  } else {
    occupiedPercent = 0;
  }

  if (occupiedDepthMm == 0) {
    measurementStatus = "EMPTY_BACK";
  } else {
    measurementStatus = "VALID";
  }

  measurementSavable = true;
}


// =====================================================
// STORAGE
// =====================================================

void resetLogArrays() {
  for (int i = 0; i < MAX_LOGS; i++) {
    logBackMm[i] = -1;
    logObjMm[i] = -1;
    logDepthMm[i] = -1;
    logPercent[i] = -1;
    logTimeMs[i] = 0;
    logStatus[i] = "";
  }
}

void loadSavedData() {
  backDistanceMm = prefs.getInt(PREF_BACK_MM, -1);

  if (backDistanceMm > 0) {
    hasBackReference = true;
    Serial.print("Loaded back reference: ");
    Serial.print(backDistanceMm);
    Serial.println(" mm");
  } else {
    hasBackReference = false;
    backDistanceMm = -1;
    Serial.println("No saved back reference.");
  }

  logCount = prefs.getInt(PREF_LOG_COUNT, 0);

  if (logCount < 0) {
    logCount = 0;
  }

  if (logCount > MAX_LOGS) {
    logCount = MAX_LOGS;
  }

  resetLogArrays();

  for (int i = 0; i < logCount; i++) {
    logBackMm[i] = prefs.getInt(keyBack(i).c_str(), -1);
    logObjMm[i] = prefs.getInt(keyObj(i).c_str(), -1);
    logDepthMm[i] = prefs.getInt(keyDepth(i).c_str(), -1);
    logPercent[i] = prefs.getInt(keyPercent(i).c_str(), -1);
    logTimeMs[i] = prefs.getUInt(keyTime(i).c_str(), 0);
    logStatus[i] = prefs.getString(keyStatus(i).c_str(), "");
  }

  Serial.print("Loaded saved logs: ");
  Serial.println(logCount);
}

void saveBackReference() {
  calculateMeasurementState();

  if (!measurementSavable || hasBackReference) {
    showMessage("Cannot save back", "Status:", measurementStatus, "Adjust distance");
    delay(1200);
    return;
  }

  backDistanceMm = filteredDistanceMm;
  hasBackReference = true;

  prefs.putInt(PREF_BACK_MM, backDistanceMm);

  Serial.println();
  Serial.print("SAVED_BACK_REFERENCE_MM,");
  Serial.println(backDistanceMm);

  showMessage(
    "Back saved",
    "Empty shelf:",
    String(backDistanceMm) + " mm",
    "Place product"
  );

  delay(1200);
}

void saveCurrentLog() {
  calculateMeasurementState();

  if (!hasBackReference) {
    saveBackReference();
    return;
  }

  if (!measurementSavable) {
    Serial.println();
    Serial.print("LOG_REJECTED,status,");
    Serial.print(measurementStatus);
    Serial.print(",raw_mm,");
    Serial.print(lastRawDistanceMm);
    Serial.print(",filtered_mm,");
    Serial.print(filteredDistanceMm);
    Serial.print(",span_mm,");
    Serial.println(filterSpanMm);

    showMessage(
      "Not saved",
      "Invalid reading:",
      measurementStatus,
      "Try again"
    );

    delay(1200);
    return;
  }

  if (logCount >= MAX_LOGS) {
    showMessage("Log full", "Hold 2s dump CSV", "Hold 5s clear", "");
    delay(1200);
    return;
  }

  int index = logCount;

  logBackMm[index] = backDistanceMm;
  logObjMm[index] = filteredDistanceMm;
  logDepthMm[index] = occupiedDepthMm;
  logPercent[index] = occupiedPercent;
  logTimeMs[index] = millis();
  logStatus[index] = measurementStatus;

  prefs.putInt(keyBack(index).c_str(), logBackMm[index]);
  prefs.putInt(keyObj(index).c_str(), logObjMm[index]);
  prefs.putInt(keyDepth(index).c_str(), logDepthMm[index]);
  prefs.putInt(keyPercent(index).c_str(), logPercent[index]);
  prefs.putUInt(keyTime(index).c_str(), logTimeMs[index]);
  prefs.putString(keyStatus(index).c_str(), logStatus[index]);

  logCount++;
  prefs.putInt(PREF_LOG_COUNT, logCount);

  Serial.println();
  Serial.print("SAVED_LOG,");
  Serial.print(index + 1);
  Serial.print(",back_mm,");
  Serial.print(logBackMm[index]);
  Serial.print(",obj_front_mm,");
  Serial.print(logObjMm[index]);
  Serial.print(",occupied_depth_mm,");
  Serial.print(logDepthMm[index]);
  Serial.print(",occupied_percent,");
  Serial.print(logPercent[index]);
  Serial.print(",status,");
  Serial.println(logStatus[index]);

  showMessage(
    "Measurement saved",
    "Sample #" + String(index + 1),
    "Depth: " + String(occupiedDepthMm) + " mm",
    "Saved: " + String(logCount) + "/" + String(MAX_LOGS)
  );

  delay(1200);
}

void clearAllData() {
  prefs.clear();

  hasBackReference = false;
  backDistanceMm = -1;

  logCount = 0;
  resetLogArrays();

  occupiedDepthMm = 0;
  occupiedPercent = 0;

  resetDistanceFilter();

  Serial.println();
  Serial.println("CLEARED_ALL_SHELF_DEPTH_DATA");

  showMessage("All data cleared", "Back ref deleted", "Logs deleted", "Recalibrate");
  delay(1500);
}

void dumpCsvData() {
  calculateMeasurementState();

  Serial.println();
  Serial.println("BEGIN_SHELF_DEPTH_FINAL_CSV");

  Serial.println("BEGIN_METADATA");
  Serial.print("project,");
  Serial.println("ESP32 Shelf Sensing Prototype - ToF Depth V1");
  Serial.print("firmware,");
  Serial.println(FIRMWARE_VERSION);
  Serial.println("sensor,VL53L1X");
  Serial.println("display,SSD1306_128x64");
  Serial.println("unit,mm");
  Serial.print("i2c_sda_gpio,");
  Serial.println(I2C_SDA_PIN);
  Serial.print("i2c_scl_gpio,");
  Serial.println(I2C_SCL_PIN);
  Serial.print("button_gpio,");
  Serial.println(BUTTON_PIN);

  Serial.println();
  Serial.println("BEGIN_CURRENT_STATE");
  Serial.println("back_mm,raw_mm,filtered_obj_mm,occupied_depth_mm,occupied_percent,status,filter_span_mm,log_count");

  if (hasBackReference) {
    Serial.print(backDistanceMm);
  } else {
    Serial.print(-1);
  }

  Serial.print(",");
  Serial.print(lastRawDistanceMm);
  Serial.print(",");
  Serial.print(filteredDistanceMm);
  Serial.print(",");
  Serial.print(occupiedDepthMm);
  Serial.print(",");
  Serial.print(occupiedPercent);
  Serial.print(",");
  Serial.print(measurementStatus);
  Serial.print(",");
  Serial.print(filterSpanMm);
  Serial.print(",");
  Serial.println(logCount);

  Serial.println();
  Serial.println("BEGIN_LOG_CSV");
  Serial.println("sample_id,time_ms,back_mm,obj_front_mm,occupied_depth_mm,occupied_percent,status");

  for (int i = 0; i < logCount; i++) {
    Serial.print(i + 1);
    Serial.print(",");
    Serial.print(logTimeMs[i]);
    Serial.print(",");
    Serial.print(logBackMm[i]);
    Serial.print(",");
    Serial.print(logObjMm[i]);
    Serial.print(",");
    Serial.print(logDepthMm[i]);
    Serial.print(",");
    Serial.print(logPercent[i]);
    Serial.print(",");
    Serial.println(logStatus[i]);
  }

  Serial.println("END_SHELF_DEPTH_FINAL_CSV");
  Serial.println();

  showMessage(
    "CSV dumped",
    "Check Serial",
    "Baud: 115200",
    "Logs: " + String(logCount)
  );

  delay(1500);
}


// =====================================================
// SENSOR READING
// =====================================================

void readDistance() {
  int rawDistance = sensor.read();

  if (sensor.timeoutOccurred()) {
    lastRawDistanceMm = -1;
    invalidReadStreak++;

    if (invalidReadStreak >= 5) {
      resetDistanceFilter();
      invalidReadStreak = 5;
    }

    calculateMeasurementState();

    if (millis() - lastSerialPrint >= SERIAL_PRINT_MS) {
      lastSerialPrint = millis();
      Serial.println("live,status,TIMEOUT");
    }

    return;
  }

  lastRawDistanceMm = rawDistance;

  if (rawDistance < MIN_SENSOR_RAW_MM || rawDistance > MAX_SENSOR_RAW_MM) {
    invalidReadStreak++;

    if (invalidReadStreak >= 5) {
      resetDistanceFilter();
      invalidReadStreak = 5;
    }

    calculateMeasurementState();

    if (millis() - lastSerialPrint >= SERIAL_PRINT_MS) {
      lastSerialPrint = millis();
      Serial.print("live,status,RAW_INVALID,raw_mm,");
      Serial.println(rawDistance);
    }

    return;
  }

  invalidReadStreak = 0;

  addDistanceToFilter(rawDistance);
  calculateMeasurementState();

  if (millis() - lastSerialPrint >= SERIAL_PRINT_MS) {
    lastSerialPrint = millis();

    Serial.print("live,raw_mm,");
    Serial.print(lastRawDistanceMm);

    Serial.print(",filtered_mm,");
    Serial.print(filteredDistanceMm);

    Serial.print(",back_mm,");
    if (hasBackReference) {
      Serial.print(backDistanceMm);
    } else {
      Serial.print("not_set");
    }

    Serial.print(",depth_mm,");
    Serial.print(occupiedDepthMm);

    Serial.print(",percent,");
    Serial.print(occupiedPercent);

    Serial.print(",status,");
    Serial.print(measurementStatus);

    Serial.print(",span_mm,");
    Serial.print(filterSpanMm);

    Serial.print(",logs,");
    Serial.println(logCount);
  }
}


// =====================================================
// BUTTON HANDLING
// =====================================================

void handleShortPress() {
  if (!hasBackReference) {
    saveBackReference();
  } else {
    saveCurrentLog();
  }
}

void handleReleasedPress(unsigned long duration) {
  if (duration >= CLEAR_HOLD_MS) {
    clearAllData();
  } else if (duration >= DUMP_HOLD_MS) {
    dumpCsvData();
  } else {
    handleShortPress();
  }
}

void handleButton() {
  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastReading) {
    lastDebounceTime = millis();
    lastReading = reading;
  }

  if ((millis() - lastDebounceTime) > DEBOUNCE_MS) {
    if (reading != stableButtonState) {
      stableButtonState = reading;

      if (stableButtonState == LOW) {
        pressStartTime = millis();
        lastHoldDisplayUpdate = 0;
      } else {
        unsigned long duration = millis() - pressStartTime;
        handleReleasedPress(duration);
      }
    }
  }

  if (stableButtonState == LOW) {
    unsigned long duration = millis() - pressStartTime;
    showHoldScreen(duration);
  }
}


// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(700);

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);

  Serial.println();
  Serial.println("ESP32 Shelf Sensing Prototype - ToF Depth V1");
  Serial.print("Firmware: ");
  Serial.println(FIRMWARE_VERSION);
  Serial.println();

  printI2CCheck();

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED failed. Check OLED wiring/address.");
    while (true) {
      delay(1000);
    }
  }

  showMessage("Shelf Depth", "ToF depth v1", "Starting sensor...", "");
  delay(800);

  sensor.setTimeout(500);

  if (!sensor.init()) {
    Serial.println("VL53L1X failed to start.");
    showMessage("VL53L1X FAILED", "Sensor init failed", "Check wiring/lib", "");
    while (true) {
      delay(1000);
    }
  }

  sensor.setDistanceMode(VL53L1X::Long);
  sensor.setMeasurementTimingBudget(50000);
  sensor.startContinuous(50);

  prefs.begin(PREF_NAMESPACE, false);
  loadSavedData();

  resetDistanceFilter();

  Serial.println();
  Serial.println("Controls:");
  Serial.println("No back saved:");
  Serial.println("  Short press = save empty shelf back reference");
  Serial.println("Back saved:");
  Serial.println("  Short press = save shelf-depth measurement");
  Serial.println("Hold 2 seconds = dump CSV");
  Serial.println("Hold 5 seconds = clear all calibration and logs");
  Serial.println();

  Serial.println("Validation:");
  Serial.print("  Back calibration accepted from ");
  Serial.print(MIN_BACK_CALIBRATION_MM);
  Serial.print(" mm to ");
  Serial.print(MAX_BACK_CALIBRATION_MM);
  Serial.println(" mm");

  Serial.print("  Object minimum distance: ");
  Serial.print(MIN_OBJECT_MM);
  Serial.println(" mm");

  Serial.print("  Stability required: max span <= ");
  Serial.print(STABLE_SPAN_REQUIRED_MM);
  Serial.println(" mm");

  Serial.println();

  showMessage("Shelf Depth Ready", "Short=save/log", "2s=dump CSV", "5s=clear");
  delay(1500);
}


// =====================================================
// LOOP
// =====================================================

void loop() {
  readDistance();
  handleButton();

  if (stableButtonState == HIGH) {
    showMainScreen();
  }
}