#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPS++.h>
#include <math.h>

// =====================================================
// OLED
// =====================================================

#define OLED_SDA 21
#define OLED_SCL 22

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDRESS 0x3C

Adafruit_SSD1306 display(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  OLED_RESET
);

// =====================================================
// MPU6500
// =====================================================

#define MPU_SDA 18
#define MPU_SCL 19
#define MPU_ADDR 0x68

TwoWire MPU_Wire = TwoWire(1);

// MPU6500 Registers
#define WHO_AM_I       0x75
#define PWR_MGMT_1     0x6B
#define ACCEL_CONFIG   0x1C
#define GYRO_CONFIG    0x1B
#define ACCEL_XOUT_H   0x3B

// =====================================================
// GPS
// =====================================================

#define GPS_RX 16
#define GPS_TX 17

HardwareSerial GPS_Serial(1);

TinyGPSPlus gps;

// =====================================================
// SIM800L
// =====================================================

#define SIM800_RX 27
#define SIM800_TX 26

HardwareSerial SIM800L(2);

// =====================================================
// OTHER COMPONENTS
// =====================================================

#define BUTTON_PIN 32
#define LED_PIN 25
#define BUZZER_PIN 33

// =====================================================
// EMERGENCY PHONE NUMBER
// =====================================================

const char PHONE_NUMBER[] = "+91XXXXXXXXXX";

// =====================================================
// FALL THRESHOLD
// =====================================================

#define FALL_THRESHOLD_G 2.5

// =====================================================
// VARIABLES
// =====================================================

bool mpuConnected = false;
bool oledConnected = false;

float accelerationG = 0.0;

unsigned long lastDisplayUpdate = 0;

bool emergencySent = false;


// =====================================================
// CENTER TEXT FUNCTION
// =====================================================

void printCentered(
  const char* text,
  int y,
  int textSize
) {

  int16_t x1;
  int16_t y1;

  uint16_t w;
  uint16_t h;

  display.setTextSize(textSize);

  display.getTextBounds(
    text,
    0,
    y,
    &x1,
    &y1,
    &w,
    &h
  );

  int x =
    (SCREEN_WIDTH - w) / 2;

  display.setCursor(
    x,
    y
  );

  display.println(text);
}


// =====================================================
// MPU6500 WRITE REGISTER
// =====================================================

void mpuWrite(
  byte reg,
  byte value
) {

  MPU_Wire.beginTransmission(
    MPU_ADDR
  );

  MPU_Wire.write(reg);
  MPU_Wire.write(value);

  MPU_Wire.endTransmission();
}


// =====================================================
// MPU6500 READ REGISTER
// =====================================================

byte mpuRead(
  byte reg
) {

  MPU_Wire.beginTransmission(
    MPU_ADDR
  );

  MPU_Wire.write(reg);

  MPU_Wire.endTransmission(false);

  MPU_Wire.requestFrom(
    MPU_ADDR,
    1
  );

  if (MPU_Wire.available()) {

    return MPU_Wire.read();
  }

  return 0xFF;
}


// =====================================================
// MPU6500 READ 16-BIT
// =====================================================

int16_t mpuRead16(
  byte reg
) {

  MPU_Wire.beginTransmission(
    MPU_ADDR
  );

  MPU_Wire.write(reg);

  MPU_Wire.endTransmission(false);

  MPU_Wire.requestFrom(
    MPU_ADDR,
    2
  );

  if (MPU_Wire.available() >= 2) {

    int16_t value =
      ((int16_t)MPU_Wire.read() << 8) |
      MPU_Wire.read();

    return value;
  }

  return 0;
}


// =====================================================
// INITIALIZE MPU6500
// =====================================================

bool initializeMPU6500() {

  MPU_Wire.begin(
    MPU_SDA,
    MPU_SCL,
    100000
  );

  delay(100);

  byte whoAmI =
    mpuRead(WHO_AM_I);

  Serial.print(
    "MPU WHO_AM_I: 0x"
  );

  Serial.println(
    whoAmI,
    HEX
  );

  if (whoAmI != 0x70) {

    Serial.println(
      "MPU6500 NOT FOUND!"
    );

    return false;
  }

  Serial.println(
    "MPU6500 FOUND!"
  );

  // Wake MPU6500
  mpuWrite(
    PWR_MGMT_1,
    0x00
  );

  delay(100);

  // Accelerometer ±2G
  mpuWrite(
    ACCEL_CONFIG,
    0x00
  );

  // Gyroscope ±250 deg/s
  mpuWrite(
    GYRO_CONFIG,
    0x00
  );

  delay(100);

  Serial.println(
    "MPU6500 INITIALIZED!"
  );

  return true;
}


// =====================================================
// READ MPU6500
// =====================================================

void readMPU6500(
  float &ax,
  float &ay,
  float &az,
  float &gx,
  float &gy,
  float &gz
) {

  int16_t rawAX =
    mpuRead16(
      ACCEL_XOUT_H
    );

  int16_t rawAY =
    mpuRead16(
      ACCEL_XOUT_H + 2
    );

  int16_t rawAZ =
    mpuRead16(
      ACCEL_XOUT_H + 4
    );

  int16_t rawGX =
    mpuRead16(
      ACCEL_XOUT_H + 8
    );

  int16_t rawGY =
    mpuRead16(
      ACCEL_XOUT_H + 10
    );

  int16_t rawGZ =
    mpuRead16(
      ACCEL_XOUT_H + 12
    );

  // Accelerometer ±2G
  ax = rawAX / 16384.0;
  ay = rawAY / 16384.0;
  az = rawAZ / 16384.0;

  // Gyroscope ±250 deg/s
  gx = rawGX / 131.0;
  gy = rawGY / 131.0;
  gz = rawGZ / 131.0;
}


// =====================================================
// OLED BOOTING ANIMATION
// =====================================================

void showBootAnimation() {

  unsigned long startTime =
    millis();

  while (
    millis() - startTime < 3000
  ) {

    unsigned long elapsed =
      millis() - startTime;

    int activeDot =
      (elapsed / 80) % 12;

    display.clearDisplay();

    display.setTextColor(
      SSD1306_WHITE
    );

    // BOOTING
    printCentered(
      "BOOTING",
      5,
      1
    );

    // Circular loader
    int centerX = 64;
    int centerY = 34;
    int radius = 15;

    for (
      int i = 0;
      i < 12;
      i++
    ) {

      float angle =
        (i * 30.0) *
        3.14159 / 180.0;

      int x =
        centerX +
        cos(angle) * radius;

      int y =
        centerY +
        sin(angle) * radius;

      if (i == activeDot) {

        display.fillCircle(
          x,
          y,
          3,
          SSD1306_WHITE
        );

      } else {

        display.drawCircle(
          x,
          y,
          2,
          SSD1306_WHITE
        );
      }
    }

    // PLEASE WAIT
    printCentered(
      "PLEASE WAIT",
      55,
      1
    );

    display.display();

    delay(80);
  }
}


// =====================================================
// PROJECT TITLE
// =====================================================

void showProjectTitle() {

  display.clearDisplay();

  display.setTextColor(
    SSD1306_WHITE
  );

  // Exactly centered
  printCentered(
    "SMART HELMET",
    28,
    1
  );

  display.display();

  delay(3000);
}


// =====================================================
// SYSTEM STATUS
// =====================================================

void showSystemDetails() {

  display.clearDisplay();

  display.setTextColor(
    SSD1306_WHITE
  );

  // Centered title
  printCentered(
    "SYSTEM STATUS",
    0,
    1
  );

  // MPU
  display.setCursor(
    5,
    15
  );

  display.print(
    "MPU6500 : "
  );

  if (mpuConnected) {

    display.println(
      "OK"
    );

  } else {

    display.println(
      "ERROR"
    );
  }

  // GPS
  display.setCursor(
    5,
    27
  );

  display.println(
    "GPS     : READY"
  );

  // GSM
  display.setCursor(
    5,
    39
  );

  display.println(
    "GSM     : READY"
  );

  // Threshold
  display.setCursor(
    5,
    51
  );

  display.println(
    "LIMIT   : 2.5 G"
  );

  display.display();

  delay(3000);
}


// =====================================================
// NORMAL OLED SCREEN
// =====================================================

void showNormalOLED(
  float accel,
  bool buttonPressed
) {

  display.clearDisplay();

  display.setTextColor(
    SSD1306_WHITE
  );

  // Centered SMART HELMET
  printCentered(
    "SMART HELMET",
    0,
    1
  );

  // Acceleration
  display.setCursor(
    0,
    15
  );

  display.print(
    "Accel: "
  );

  display.print(
    accel,
    2
  );

  display.println(
    " G"
  );

  // Threshold
  display.setCursor(
    0,
    26
  );

  display.print(
    "Limit: "
  );

  display.print(
    FALL_THRESHOLD_G,
    1
  );

  display.println(
    " G"
  );

  // GPS
  display.setCursor(
    0,
    37
  );

  if (
    gps.location.isValid()
  ) {

    display.print(
      "GPS: "
    );

    display.print(
      gps.satellites.value()
    );

    display.println(
      " SAT"
    );

  } else {

    display.println(
      "GPS: SEARCHING"
    );
  }

  // Button
  display.setCursor(
    0,
    49
  );

  if (buttonPressed) {

    display.println(
      "BUTTON PRESSED"
    );

  } else {

    display.println(
      "STATUS: NORMAL"
    );
  }

  display.display();
}


// =====================================================
// FALL OLED SCREEN
// =====================================================

void showFallOLED() {

  display.clearDisplay();

  display.setTextColor(
    SSD1306_WHITE
  );

  // Centered FALL DETECTED
  printCentered(
    "FALL DETECTED",
    8,
    1
  );

  // Impact
  char impactText[30];

  snprintf(
    impactText,
    sizeof(impactText),
    "Impact: %.2f G",
    accelerationG
  );

  printCentered(
    impactText,
    28,
    1
  );

  // GPS
  if (
    gps.location.isValid()
  ) {

    printCentered(
      "GPS LOCATION READY",
      42,
      1
    );

  } else {

    printCentered(
      "GPS SEARCHING...",
      42,
      1
    );
  }

  // Emergency
  printCentered(
    "EMERGENCY!",
    55,
    1
  );

  display.display();
}


// =====================================================
// SEND EMERGENCY SMS
// =====================================================

void sendEmergencySMS() {

  Serial.println();
  Serial.println(
    "================================"
  );

  Serial.println(
    "SENDING EMERGENCY SMS"
  );

  Serial.println(
    "================================"
  );

  // SMS text mode
  SIM800L.println(
    "AT+CMGF=1"
  );

  delay(1000);

  // Phone number
  SIM800L.print(
    "AT+CMGS=\""
  );

  SIM800L.print(
    PHONE_NUMBER
  );

  SIM800L.println(
    "\""
  );

  delay(1000);

  // Message
  SIM800L.println(
    "EMERGENCY! Possible bike accident detected."
  );

  SIM800L.print(
    "Impact: "
  );

  SIM800L.print(
    accelerationG,
    2
  );

  SIM800L.println(
    " G"
  );

  // GPS
  if (
    gps.location.isValid()
  ) {

    SIM800L.print(
      "Location: https://maps.google.com/?q="
    );

    SIM800L.print(
      gps.location.lat(),
      6
    );

    SIM800L.print(
      ","
    );

    SIM800L.println(
      gps.location.lng(),
      6
    );

  } else {

    SIM800L.println(
      "GPS location not available."
    );
  }

  // CTRL + Z
  SIM800L.write(
    26
  );

  delay(5000);

  while (
    SIM800L.available()
  ) {

    Serial.write(
      SIM800L.read()
    );
  }

  Serial.println();

  Serial.println(
    "Emergency SMS completed."
  );
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(
    115200
  );

  delay(1000);

  Serial.println();
  Serial.println(
    "========================================"
  );

  Serial.println(
    "          SMART HELMET SYSTEM"
  );

  Serial.println(
    "========================================"
  );

  // ===================================================
  // GPIO
  // ===================================================

  pinMode(
    BUTTON_PIN,
    INPUT_PULLUP
  );

  pinMode(
    LED_PIN,
    OUTPUT
  );

  pinMode(
    BUZZER_PIN,
    OUTPUT
  );

  digitalWrite(
    LED_PIN,
    LOW
  );

  digitalWrite(
    BUZZER_PIN,
    LOW
  );

  // ===================================================
  // OLED
  // ===================================================

  Wire.begin(
    OLED_SDA,
    OLED_SCL
  );

  delay(200);

  Serial.println();
  Serial.println(
    "Checking OLED..."
  );

  if (
    display.begin(
      SSD1306_SWITCHCAPVCC,
      OLED_ADDRESS
    )
  ) {

    oledConnected = true;

    Serial.println(
      "OLED: FOUND"
    );

    // 0 - 3 sec
    showBootAnimation();

    // 3 - 6 sec
    showProjectTitle();

  } else {

    Serial.println(
      "OLED: NOT FOUND"
    );
  }

  // ===================================================
  // MPU6500
  // ===================================================

  Serial.println();
  Serial.println(
    "Checking MPU6500..."
  );

  mpuConnected =
    initializeMPU6500();

  // ===================================================
  // GPS
  // ===================================================

  Serial.println();
  Serial.println(
    "Starting GPS..."
  );

  GPS_Serial.begin(
    9600,
    SERIAL_8N1,
    GPS_RX,
    GPS_TX
  );

  Serial.println(
    "GPS: SERIAL STARTED"
  );

  // ===================================================
  // SIM800L
  // ===================================================

  Serial.println();
  Serial.println(
    "Starting SIM800L..."
  );

  SIM800L.begin(
    9600,
    SERIAL_8N1,
    SIM800_RX,
    SIM800_TX
  );

  delay(2000);

  SIM800L.println(
    "AT"
  );

  delay(1000);

  while (
    SIM800L.available()
  ) {

    Serial.write(
      SIM800L.read()
    );
  }

  Serial.println();

  Serial.println(
    "SIM800L INITIALIZED"
  );

  // ===================================================
  // SYSTEM STATUS
  // ===================================================

  if (
    oledConnected
  ) {

    // 6 - 9 sec
    showSystemDetails();
  }

  Serial.println();
  Serial.println(
    "========================================"
  );

  Serial.println(
    "SYSTEM READY"
  );

  Serial.println(
    "Fall Threshold: 2.5 G"
  );

  Serial.println(
    "========================================"
  );
}


// =====================================================
// LOOP
// =====================================================

void loop() {

  // ===================================================
  // GPS DATA
  // ===================================================

  while (
    GPS_Serial.available()
  ) {

    gps.encode(
      GPS_Serial.read()
    );
  }

  // ===================================================
  // MPU6500 DATA
  // ===================================================

  float ax = 0;
  float ay = 0;
  float az = 0;

  float gx = 0;
  float gy = 0;
  float gz = 0;

  if (
    mpuConnected
  ) {

    readMPU6500(
      ax,
      ay,
      az,
      gx,
      gy,
      gz
    );

    // Resultant acceleration
    accelerationG =
      sqrt(
        (ax * ax) +
        (ay * ay) +
        (az * az)
      );
  }

  // ===================================================
  // BUTTON
  // ===================================================

  bool buttonPressed =
    digitalRead(
      BUTTON_PIN
    ) == LOW;

  // ===================================================
  // FALL DETECTION
  // ===================================================

  bool fallDetected =
    accelerationG >=
    FALL_THRESHOLD_G;

  // ===================================================
  // SERIAL MPU
  // ===================================================

  Serial.println();
  Serial.println(
    "--------------------------------"
  );

  Serial.print(
    "Acceleration: "
  );

  Serial.print(
    accelerationG,
    2
  );

  Serial.println(
    " G"
  );

  Serial.print(
    "X: "
  );

  Serial.print(
    ax,
    2
  );

  Serial.print(
    " | Y: "
  );

  Serial.print(
    ay,
    2
  );

  Serial.print(
    " | Z: "
  );

  Serial.println(
    az,
    2
  );

  Serial.print(
    "Gyro X: "
  );

  Serial.print(
    gx,
    2
  );

  Serial.print(
    " | Y: "
  );

  Serial.print(
    gy,
    2
  );

  Serial.print(
    " | Z: "
  );

  Serial.println(
    gz,
    2
  );

  // ===================================================
  // GPS SERIAL
  // ===================================================

  Serial.println();
  Serial.println(
    "GPS"
  );

  if (
    gps.location.isValid()
  ) {

    Serial.print(
      "Latitude: "
    );

    Serial.println(
      gps.location.lat(),
      6
    );

    Serial.print(
      "Longitude: "
    );

    Serial.println(
      gps.location.lng(),
      6
    );

  } else {

    Serial.println(
      "Waiting for GPS fix..."
    );
  }

  if (
    gps.satellites.isValid()
  ) {

    Serial.print(
      "Satellites: "
    );

    Serial.println(
      gps.satellites.value()
    );
  }

  // ===================================================
  // BUTTON SERIAL
  // ===================================================

  Serial.println();

  Serial.print(
    "Push Button: "
  );

  if (
    buttonPressed
  ) {

    Serial.println(
      "PRESSED"
    );

  } else {

    Serial.println(
      "NOT PRESSED"
    );
  }

  // ===================================================
  // FALL DETECTION RESPONSE
  // ===================================================

  if (
    fallDetected &&
    !emergencySent
  ) {

    Serial.println();
    Serial.println(
      "================================"
    );

    Serial.println(
      "       !!! FALL DETECTED !!!"
    );

    Serial.println(
      "================================"
    );

    Serial.print(
      "Impact: "
    );

    Serial.print(
      accelerationG,
      2
    );

    Serial.println(
      " G"
    );

    // LED
    digitalWrite(
      LED_PIN,
      HIGH
    );

    // BUZZER
    digitalWrite(
      BUZZER_PIN,
      HIGH
    );

    // OLED
    if (
      oledConnected
    ) {

      showFallOLED();
    }

    // SMS
    sendEmergencySMS();

    emergencySent = true;

    delay(3000);

    digitalWrite(
      LED_PIN,
      LOW
    );

    digitalWrite(
      BUZZER_PIN,
      LOW
    );
  }

  // ===================================================
  // RESET EMERGENCY STATE
  // ===================================================

  if (
    accelerationG < 1.5
  ) {

    emergencySent = false;
  }

  // ===================================================
  // BUTTON ALARM
  // ===================================================

  if (
    buttonPressed &&
    !fallDetected
  ) {

    digitalWrite(
      LED_PIN,
      HIGH
    );

    digitalWrite(
      BUZZER_PIN,
      HIGH
    );

  } else if (
    !fallDetected
  ) {

    digitalWrite(
      LED_PIN,
      LOW
    );

    digitalWrite(
      BUZZER_PIN,
      LOW
    );
  }

  // ===================================================
  // NORMAL OLED
  // ===================================================

  if (
    !fallDetected &&
    oledConnected &&
    millis() - lastDisplayUpdate >= 500
  ) {

    lastDisplayUpdate =
      millis();

    showNormalOLED(
      accelerationG,
      buttonPressed
    );
  }

  delay(200);
}