#include <Wire.h>
#include <RTClib.h>
#include <Servo.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/interrupt.h>

RTC_DS3231 rtc;
Servo pillServo;

// OLED configuration
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

Adafruit_SSD1306 display(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  -1);

// Change this to true once if the RTC clock needs to be reset.
// After uploading once, change it back to false.
#define SET_RTC_TIME_ON_UPLOAD false

// Pushbutton pins
#define PIN_OVERRIDE_BUTTON 3
#define PIN_OLED_WAKE_BUTTON 18

// Ultrasonic sensor, buzzer, and servo pins
#define PIN_TRIG 4
#define PIN_ECHO 5
#define PIN_BUZZER 6
#define PIN_SERVO 9

// Starting alarm time.
// This can later be changed through Bluetooth or Serial Monitor
// by sending a command such as: SET 18:30
int alarmHour = 6;
int alarmMinute = 50;

// Servo positions
#define SERVO_HOME 0
#define SERVO_DISPENSE 180

// Hand must be this close to the ultrasonic sensor
#define HAND_DISTANCE_CM 15

// Buzzer switches on/off every 400 milliseconds
#define ALARM_BEEP_INTERVAL 400UL

// Maximum amount of time the buzzer is allowed to sound.
// 300,000 milliseconds = 5 minutes.
#define ALARM_MAX_DURATION 300000UL
//#define ALARM_MAX_DURATION 500UL

// OLED normally stays on for 10 seconds
#define OLED_ON_TIME 10000UL

// Missed-pill message flashes every 500 milliseconds
#define MISSED_FLASH_INTERVAL 500UL

// Button debounce time
#define BUTTON_DEBOUNCE_TIME 300UL

// Buzzer timing
unsigned long lastBeepTime = 0;

// Stores the time when the current alarm began
unsigned long alarmStartTime = 0;

// OLED timing
unsigned long lastOledUpdateTime = 0;
unsigned long oledTurnOffTime = 0;

// Missed-pill flashing timing
unsigned long lastMissedFlashTime = 0;

// Button debounce timing
unsigned long lastOverridePressTime = 0;
unsigned long lastOledButtonPressTime = 0;

// Buzzer and alarm status
bool buzzerOn = false;
bool alarmActive = false;

// Becomes true after the alarm has sounded for the maximum duration
// without detecting a hand
bool missedPill = false;

// Tracks whether a pill has been dispensed today
bool pillDispensedToday = false;

// Tracks whether the OLED is currently on
bool oledAwake = true;

// Controls whether the missed-pill message or a blank screen is shown
bool missedMessageVisible = true;

// Tracks the day of the month when the pill was last dispensed
int lastDispensedDay = -1;

// Stores characters received from Bluetooth
String bluetoothCommand = "";

// Stores characters received through the USB Serial Monitor
String usbCommand = "";

// Interrupt flags.
// The ISR functions only set these flags.
// The actual work is performed later in loop().
volatile bool overrideButtonFlag = false;
volatile bool oledButtonFlag = false;

void setup() {
  // USB serial connection to computer
  Serial.begin(9600);

  // HM-10 Bluetooth module using Serial3 on the Mega:
  // HM-10 TXD -> Mega pin 15, RX3
  // HM-10 RXD -> Mega pin 14, TX3
  Serial3.begin(9600);

  // Start I2C communication for the RTC and OLED
  Wire.begin();

  // Buttons use the Mega's internal pull-up resistors.
  // Each button connects its input pin to GND when pressed.
  pinMode(PIN_OVERRIDE_BUTTON, INPUT_PULLUP);
  pinMode(PIN_OLED_WAKE_BUTTON, INPUT_PULLUP);

  // Ultrasonic sensor and buzzer pins
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  // Make sure the buzzer begins turned off
  noTone(PIN_BUZZER);
  digitalWrite(PIN_BUZZER, LOW);

  // Set up button interrupts
  attachInterrupt(
    digitalPinToInterrupt(PIN_OVERRIDE_BUTTON),
    overrideButtonISR,
    FALLING);

  attachInterrupt(
    digitalPinToInterrupt(PIN_OLED_WAKE_BUTTON),
    oledButtonISR,
    FALLING);

  // Move servo to its home position at startup
  pillServo.attach(PIN_SERVO);
  pillServo.write(SERVO_HOME);
  delay(500);
  pillServo.detach();

  // Start the RTC
  if (!rtc.begin()) {
    Serial.println(F("RTC not found"));
    while (1) {
      // Stop here if the RTC cannot be found
    }
  }

  // Set the RTC from the computer's compile time when enabled
  if (SET_RTC_TIME_ON_UPLOAD) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    Serial.println(F("RTC time set"));
  }

  // Program the RTC alarm
  setupRtcAlarm();

  // Start the OLED at I2C address 0x3C
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("OLED failed"));
    while (1) {
      // Stop here if the OLED cannot be started
    }
  }

  display.setTextColor(SSD1306_WHITE);

  // Turn OLED on for the first 10 seconds
  turnOledOnFor10Seconds();

  Serial.println(F("Ready"));
  Serial.println(F("Type SET HH:MM or STATUS"));

  Serial3.println(F("Bluetooth ready"));
  Serial3.println(F("Type SET HH:MM"));
  Serial3.println(F("Example: SET 18:22"));
}

void loop() {
  DateTime now = rtc.now();

  // Check all incoming commands and button flags
  checkBluetooth();
  checkUsbSerial();
  handleButtonInterrupts();
  checkRtcAlarm();

  // Reset the taken status when the date changes
  if (now.day() != lastDispensedDay) {
    pillDispensedToday = false;
  }

  // Handle the active alarm
  if (alarmActive) {
    playAlarm();

    // If a hand is detected before the five-minute limit,
    // stop the alarm and dispense normally.
    if (handDetected()) {
      stopAlarm();

      missedPill = false;

      dispensePill();

      pillDispensedToday = true;
      lastDispensedDay = now.day();
    }

    // If no hand was detected before the alarm duration expired,
    // stop the buzzer and enter missed-pill mode.
    else if (millis() - alarmStartTime >= ALARM_MAX_DURATION) {
      enterMissedPillMode();
    }
  }

  // The missed-pill screen continues flashing until override is pressed
  if (missedPill) {
    updateMissedPillOled();
  }

  // Otherwise, show the normal OLED information
  else if (oledAwake) {
    updateOled(now);

    // Turn the OLED off after its normal 10-second period,
    // but not while the alarm is active.
    if (!alarmActive && millis() >= oledTurnOffTime) {
      turnOledOff();
    }
  }
}

// Handles button events that were recorded by the interrupt routines
void handleButtonInterrupts() {
  // OLED wake button
  if (oledButtonFlag) {
    oledButtonFlag = false;

    if (millis() - lastOledButtonPressTime > BUTTON_DEBOUNCE_TIME) {
      lastOledButtonPressTime = millis();

      // During missed-pill mode, the OLED is already controlled
      // by the flashing warning, so this button changes nothing.
      if (!missedPill) {
        turnOledOnFor10Seconds();
      }
    }
  }

  // Override button
  if (overrideButtonFlag) {
    overrideButtonFlag = false;

    if (millis() - lastOverridePressTime > BUTTON_DEBOUNCE_TIME) {
      lastOverridePressTime = millis();

      DateTime now = rtc.now();

      // The override button always cancels any alarm or missed state
      stopAlarm();
      missedPill = false;

      // Turn on the OLED and dispense the pill
      turnOledOnFor10Seconds();
      dispensePill();

      // Register the pill as taken today so a later scheduled alarm
      // will not activate
      pillDispensedToday = true;
      lastDispensedDay = now.day();
    }
  }
}

// Checks whether the DS3231 alarm has fired
void checkRtcAlarm() {
  if (rtc.alarmFired(1)) {
    // Clear the DS3231 alarm flag
    rtc.clearAlarm(1);

    // Do not start an alarm if the pill has already been taken today
    if (!pillDispensedToday) {
      alarmActive = true;
      missedPill = false;

      // Record the exact time when the alarm began
      alarmStartTime = millis();

      // Reset buzzer timing
      lastBeepTime = millis();
      buzzerOn = false;

      turnOledOnFor10Seconds();

      Serial.println(F("Pill alarm started"));
      Serial3.println(F("Pill alarm started"));
    }
  }
}

// Changes from normal alarm mode to missed-pill mode
void enterMissedPillMode() {
  // Stop the buzzer and clear alarmActive
  stopAlarm();

  missedPill = true;

  // Force OLED on continuously during missed-pill mode
  display.ssd1306_command(SSD1306_DISPLAYON);
  oledAwake = true;

  // Start the message in the visible state
  missedMessageVisible = true;
  lastMissedFlashTime = millis();

  Serial.println(F("MISSED PILL - press override"));
  Serial3.println(F("MISSED PILL - press override"));
}

// Flashes the missed-pill warning on the OLED
void updateMissedPillOled() {
  if (millis() - lastMissedFlashTime >= MISSED_FLASH_INTERVAL) {
    lastMissedFlashTime = millis();

    // Alternate between showing and hiding the warning
    missedMessageVisible = !missedMessageVisible;

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    if (missedMessageVisible) {
      display.setCursor(24, 6);
      display.print(F("MISSED PILL"));

      display.setCursor(14, 26);
      display.print(F("PRESS OVERRIDE"));

      display.setCursor(25, 42);
      display.print(F("BUTTON NOW"));
    }

    // When missedMessageVisible is false, the cleared screen is sent,
    // creating the flashing effect.
    display.display();
  }
}

// Reads Bluetooth data one character at a time
void checkBluetooth() {
  while (Serial3.available()) {
    char c = Serial3.read();

    Serial.print(F("BT char received: "));
    Serial.println(c);

    // Echo the received character back to the phone
    Serial3.print(F("Arduino received: "));
    Serial3.println(c);

    // Process the command when a newline is received
    if (c == '\n' || c == '\r') {
      if (bluetoothCommand.length() > 0) {
        processCommand(bluetoothCommand);
        bluetoothCommand = "";
      }
    } else {
      bluetoothCommand += c;

      // Process a complete SET HH:MM command
      if (bluetoothCommand.length() >= 9) {
        if (
          bluetoothCommand.startsWith("SET") || bluetoothCommand.startsWith("set")) {
          processCommand(bluetoothCommand);
          bluetoothCommand = "";
        }
      }

      // Process STATUS
      if (bluetoothCommand.equalsIgnoreCase("STATUS")) {
        processCommand(bluetoothCommand);
        bluetoothCommand = "";
      }

      // Prevent accidental long commands from filling memory
      if (bluetoothCommand.length() > 25) {
        bluetoothCommand = "";
        Serial3.println(F("Command cleared"));
      }
    }
  }
}

// Reads commands from the Arduino Serial Monitor
void checkUsbSerial() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (usbCommand.length() > 0) {
        processCommand(usbCommand);
        usbCommand = "";
      }
    } else {
      usbCommand += c;

      if (usbCommand.length() >= 9) {
        if (
          usbCommand.startsWith("SET") || usbCommand.startsWith("set")) {
          processCommand(usbCommand);
          usbCommand = "";
        }
      }

      if (usbCommand.equalsIgnoreCase("STATUS")) {
        processCommand(usbCommand);
        usbCommand = "";
      }
    }
  }
}

// Processes SET and STATUS commands
void processCommand(String command) {
  command.trim();
  command.toUpperCase();

  Serial.print(F("Command received: "));
  Serial.println(command);

  Serial3.print(F("Command received: "));
  Serial3.println(command);

  // Change alarm time
  if (command.startsWith("SET ")) {
    int colonIndex = command.indexOf(':');

    if (colonIndex > 0) {
      int newHour = command.substring(4, colonIndex).toInt();
      int newMinute = command.substring(colonIndex + 1).toInt();

      if (
        newHour >= 0 && newHour <= 23 && newMinute >= 0 && newMinute <= 59) {
        alarmHour = newHour;
        alarmMinute = newMinute;

        // Reprogram the DS3231 with the new alarm time
        setupRtcAlarm();

        // Only use the normal OLED timer if not in missed mode
        if (!missedPill) {
          turnOledOnFor10Seconds();
        }

        Serial.print(F("Alarm updated to "));
        print2Serial(alarmHour);
        Serial.print(F(":"));
        print2Serial(alarmMinute);
        Serial.println();

        Serial3.print(F("Alarm updated to "));
        print2Bluetooth(alarmHour);
        Serial3.print(F(":"));
        print2Bluetooth(alarmMinute);
        Serial3.println();
      } else {
        Serial.println(F("Invalid time. Use SET HH:MM"));
        Serial3.println(F("Invalid time. Use SET HH:MM"));
      }
    } else {
      Serial.println(F("Invalid format. Use SET HH:MM"));
      Serial3.println(F("Invalid format. Use SET HH:MM"));
    }
  }

  // Report device status
  else if (command == "STATUS") {
    Serial.print(F("Alarm: "));
    print2Serial(alarmHour);
    Serial.print(F(":"));
    print2Serial(alarmMinute);
    Serial.println();

    Serial.print(F("Taken today: "));
    Serial.println(pillDispensedToday ? F("YES") : F("NO"));

    Serial.print(F("Missed pill: "));
    Serial.println(missedPill ? F("YES") : F("NO"));

    Serial3.print(F("Alarm: "));
    print2Bluetooth(alarmHour);
    Serial3.print(F(":"));
    print2Bluetooth(alarmMinute);
    Serial3.println();

    Serial3.print(F("Taken today: "));
    Serial3.println(pillDispensedToday ? F("YES") : F("NO"));

    Serial3.print(F("Missed pill: "));
    Serial3.println(missedPill ? F("YES") : F("NO"));
  }

  else {
    Serial.println(F("Unknown command. Use SET HH:MM or STATUS"));
    Serial3.println(F("Unknown command. Use SET HH:MM or STATUS"));
  }
}

// Programs DS3231 Alarm 1 for the selected hour and minute
void setupRtcAlarm() {
  rtc.disableAlarm(1);
  rtc.disableAlarm(2);

  rtc.clearAlarm(1);
  rtc.clearAlarm(2);

  rtc.writeSqwPinMode(DS3231_OFF);

  rtc.setAlarm1(
    DateTime(2000, 1, 1, alarmHour, alarmMinute, 0),
    DS3231_A1_Hour);
}

// Turns the OLED on for its normal 10-second period
void turnOledOnFor10Seconds() {
  display.ssd1306_command(SSD1306_DISPLAYON);

  oledAwake = true;
  oledTurnOffTime = millis() + OLED_ON_TIME;
}

// Turns the OLED off
void turnOledOff() {
  display.ssd1306_command(SSD1306_DISPLAYOFF);
  oledAwake = false;
}

// Shows the normal time, alarm, and pill status
void updateOled(DateTime now) {
  if (millis() - lastOledUpdateTime >= 500) {
    lastOledUpdateTime = millis();

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    display.setCursor(0, 0);
    display.print(F("Pill Reminder"));

    display.setCursor(0, 16);
    display.print(F("Time: "));
    oledPrint2(now.hour());
    display.print(F(":"));
    oledPrint2(now.minute());
    display.print(F(":"));
    oledPrint2(now.second());

    display.setCursor(0, 32);
    display.print(F("Alarm: "));
    oledPrint2(alarmHour);
    display.print(F(":"));
    oledPrint2(alarmMinute);

    display.setCursor(0, 48);

    if (alarmActive) {
      display.print(F("Wave hand now!"));
    } else if (pillDispensedToday) {
      display.print(F("Today: TAKEN"));
    } else {
      display.print(F("Today: NOT TAKEN"));
    }

    display.display();
  }
}

// Creates the alarm's beeping sound
void playAlarm() {
  if (millis() - lastBeepTime >= ALARM_BEEP_INTERVAL) {
    lastBeepTime = millis();

    if (buzzerOn) {
      noTone(PIN_BUZZER);
      digitalWrite(PIN_BUZZER, LOW);
      buzzerOn = false;
    } else {
      tone(PIN_BUZZER, 1000);
      buzzerOn = true;
    }
  }
}

// Stops the buzzer and clears alarmActive
void stopAlarm() {
  noTone(PIN_BUZZER);
  digitalWrite(PIN_BUZZER, LOW);

  buzzerOn = false;
  alarmActive = false;
}

// Returns true when a hand is within the selected range
bool handDetected() {
  long distance = getDistanceCM();

  if (distance > 0 && distance <= HAND_DISTANCE_CM) {
    delay(200);
    return true;
  }

  return false;
}

// Measures distance with the ultrasonic sensor
long getDistanceCM() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  long duration = pulseIn(PIN_ECHO, HIGH, 30000);

  if (duration == 0) {
    return -1;
  }

  return duration * 0.034 / 2;
}

// Moves the servo to dispense a pill and then return home
void dispensePill() {
  turnOledOnFor10Seconds();

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 24);
  display.print(F("Dispensing..."));
  display.display();

  pillServo.attach(PIN_SERVO);

  pillServo.write(SERVO_DISPENSE);
  delay(1000);

  pillServo.write(SERVO_HOME);
  delay(1000);

  pillServo.detach();
}

// Prints a two-digit number to the OLED
void oledPrint2(int value) {
  if (value < 10) {
    display.print(F("0"));
  }

  display.print(value);
}

// Prints a two-digit number to USB Serial
void print2Serial(int value) {
  if (value < 10) {
    Serial.print(F("0"));
  }

  Serial.print(value);
}

// Prints a two-digit number to Bluetooth
void print2Bluetooth(int value) {
  if (value < 10) {
    Serial3.print(F("0"));
  }

  Serial3.print(value);
}

// Override-button interrupt service routine
void overrideButtonISR() {
  overrideButtonFlag = true;
}

// OLED-button interrupt service routine
void oledButtonISR() {
  oledButtonFlag = true;
}