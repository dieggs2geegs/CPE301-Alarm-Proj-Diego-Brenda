// CPE 301 - FINAL PROJECT - Annoying Smart Alarm Clock
// Brenda Huaman Solano and Diego Garcia
#include <Wire.h>
#include <RTClib.h>
#include <LiquidCrystal.h>
#include <IRremote.hpp>

// ******** RTC *********

RTC_DS1307 rtc;
DateTime now;

// ******* LCD PINS ***********

const int RS = 11;
const int EN = 12;
const int D4 = 2;
const int D5 = 3;
const int D6 = 4;
const int D7 = 5;

LiquidCrystal lcd(RS, EN, D4, D5, D6, D7);

// ********* COMPONENT PINS ********

const int IR_PIN = 7;
const int BUZZER_PIN = 8;
const int PRESSURE_PIN = A0;

// State LEDs
const int LED_OFF = 22;
const int LED_IDLE = 23;
const int LED_ACTIVE = 24;
const int LED_ERROR = 25;

// Physical buttons
const int BUTTON_ON = 18;
const int BUTTON_OFF = 26;
const int BUTTON_RESET = 27;

// *********** SYSTEM STATES *************

enum SystemState {
    OFF,
    IDLE,
    ACTIVE,
    ERROR
};

SystemState currentState = OFF;

// ON button interrupt flag
volatile bool startRequested = false;

// *********** PRESSURE SENSOR SETTINGS **************

// Pressure reading to detect a person
const int PRESSURE_THRESHOLD = 100;

// Automatic open-circuit detection requires a 220k ohm
// resistor across the FSR at the sensor end and a 10k pull-down.
// Enable ONLY after verifying the 220k/10k sensor circuit.
const bool AUTOMATIC_SENSOR_FAULT_ENABLED = false;
const int SENSOR_ERROR_THRESHOLD = 15;
const unsigned long SENSOR_ERROR_DURATION = 2000;
const unsigned long SENSOR_CHECK_INTERVAL = 100;
unsigned long sensorErrorStart = 0;
unsigned long lastSensorCheck = 0;
bool sensorFaultPending = false;

// Time required out of bed (10 seconds)
const unsigned long REQUIRED_TIME = 10000;

unsigned long outOfBedStart = 0;
unsigned long lastPressureCheck = 0;

bool counting = false;

// Prevent unnecessary LCD updates
int previousRemaining = -1;

// *************** ALARM SETTINGS ***************
//default alarm time
int alarmHour = 7;
int alarmMinute = 30;

bool alarmEnabled = false;
bool alarmActive = false;

// Prevent repeated alarm activation
unsigned long lastAlarmDate = 0;

// ********** DISPLAY SETTINGS ************

// 0 = Current time
// 1 = Set alarm
// 2 = View alarm

int mode = 0;

int digits[4];
int digitCount = 0;

unsigned long lastUpdate = 0;
unsigned long lastSensorReport = 0;
unsigned long sensorReportStart = 0;
bool sensorReportVisible = false;
unsigned int reportedPressure = 0;
unsigned long lastOverlayDraw = 0;

// ************* BUZZER SETTINGS *************

unsigned long lastBuzzerToggle = 0;
unsigned long alarmStart = 0;

bool buzzerState = false;

// Low-level register pointers
#define RDA 0x80
#define TBE 0x20
volatile unsigned char *ddr_a = (unsigned char *) 0x21;
volatile unsigned char *port_a = (unsigned char *) 0x22;
volatile unsigned char *pin_a = (unsigned char *) 0x20;
volatile unsigned char *ddr_d = (unsigned char *) 0x2A;
volatile unsigned char *port_d = (unsigned char *) 0x2B;
volatile unsigned char *ddr_h = (unsigned char *) 0x101;
volatile unsigned char *port_h = (unsigned char *) 0x102;
volatile unsigned char *ddr_f = (unsigned char *) 0x30;
volatile unsigned char *port_f = (unsigned char *) 0x31;
volatile unsigned char *my_DIDR0 = (unsigned char *) 0x7E;
volatile unsigned char *my_ADMUX = (unsigned char *) 0x7C;
volatile unsigned char *my_ADCSRB = (unsigned char *) 0x7B;
volatile unsigned char *my_ADCSRA = (unsigned char *) 0x7A;
volatile unsigned int *my_ADC_DATA = (unsigned int *) 0x78;
volatile unsigned char *myUCSR0A = (unsigned char *) 0x00C0;
volatile unsigned char *myUCSR0B = (unsigned char *) 0x00C1;
volatile unsigned char *myUCSR0C = (unsigned char *) 0x00C2;
volatile unsigned int *myUBRR0 = (unsigned int *) 0x00C4;
volatile unsigned char *myUDR0 = (unsigned char *) 0x00C6;

void adc_init() {
    *my_ADCSRA = 0x87; // enable ADC, prescaler 128, manual conversion
    *my_ADCSRB &= ~0x0F; // MUX5 and trigger selection cleared
    *my_ADMUX = 0x40; // AVCC, right adjusted, ADC0
    *my_DIDR0 |= 0x01;
}

unsigned int adc_read(unsigned char adc_channel_num) {
    // External single-ended channels ADC0 through ADC15.
    *my_ADMUX &= 0xE0;
    *my_ADCSRB &= ~0x08;
    if (adc_channel_num & 0x08) *my_ADCSRB |= 0x08;
    *my_ADMUX |= adc_channel_num & 0x07;
    *my_ADCSRA |= 0x40;
    while ((*my_ADCSRA & 0x40) != 0) {}
    return *my_ADC_DATA & 0x03FF;
}

void U0init(unsigned long U0baud) {
    unsigned long FCPU = 16000000UL;
    unsigned int tbaud = FCPU / 16 / U0baud - 1;
    *myUCSR0B = 0x00;
    *myUCSR0A = 0x00; // normal speed
    *myUBRR0 = tbaud;
    *myUCSR0C = 0x06; // 8 data bits, 1 stop bit
    *myUCSR0B = 0x18; // enable TX and RX
}

void U0putchar(unsigned char U0pdata) {
    while ((*myUCSR0A & TBE) == 0) {}
    *myUDR0 = U0pdata;
}

void hardwareInit() {
    *port_a &= ~0x0F; // LEDs initially LOW
    *ddr_a |= 0x0F; // PA0-PA3 output
    *ddr_a &= ~0x30; // PA4-PA5 input
    *port_a |= 0x30; // button pull-ups
    *ddr_d &= ~0x08; // PD3 ON button input
    *port_d |= 0x08;
    *port_h &= ~0x20;
    *ddr_h |= 0x20; // PH5 buzzer output
    *ddr_f &= ~0x01;
    *port_f &= ~0x01; // PF0 analog input, no pull-up
    adc_init();
    U0init(9600);
}

void buzzerWrite(bool high) {
    if (high) *port_h |= 0x20;
    else *port_h &= ~0x20;
}

void uartText(const char* s) {
    while (*s) U0putchar(*s++);
}

// convert digits with division and remainder.
void uartNumber(unsigned long n, unsigned char base) {
    if (base != 10 && base != 16) return;
    char digits[10];
    unsigned char count = 0;
    do {
        unsigned char digit = n % base;
        digits[count++] = digit < 10 ? '0' + digit : 'A' + digit - 10;
        n /= base;
    } while (n != 0);
    while (count > 0) U0putchar(digits[--count]);
}
void uartTwo(unsigned char n) {
    if (n < 10) U0putchar('0');
    uartNumber(n, 10);
}
void uartLine(const char* s) {
    uartText(s);
    uartText("\r\n");
}
void logPrefix() {
    now = rtc.now();
    U0putchar('[');
    uartNumber(now.year(), 10); U0putchar('-');
    uartTwo(now.month()); U0putchar('-'); uartTwo(now.day()); U0putchar(' ');
    uartTwo(now.hour()); U0putchar(':'); uartTwo(now.minute()); U0putchar(':'); uartTwo(now.second());
    uartText("] ");
}
void logEvent(const char* s) {
    logPrefix();
    uartLine(s);
}

// Forward declarations
void updateLEDs();
void startISR();
void checkButtons();

// *********** PRINT TWO DIGITS *************

void printTwoDigits(int number) {

  if (number < 10) {
    lcd.print('0');
  }

  lcd.print(number);
}

// ************ REMOTE NUMBER COMMANDS ************

int getNumber(unsigned int command) {

  switch (command) {

    case 0x16: return 0;
    case 0x0C: return 1;
    case 0x18: return 2;
    case 0x5E: return 3;
    case 0x08: return 4;
    case 0x1C: return 5;
    case 0x5A: return 6;
    case 0x42: return 7;
    case 0x52: return 8;
    case 0x4A: return 9;

    default: return -1;
  }
}

// ********* DISPLAY CURRENT TIME ************

void displayClock() {

  lcd.setCursor(0, 0);
  lcd.print("Current Time:   ");

  lcd.setCursor(0, 1);

  printTwoDigits(now.hour());
  lcd.print(':');

  printTwoDigits(now.minute());
  lcd.print(':');

  printTwoDigits(now.second());

  if (alarmEnabled) {
    lcd.print(" AL:ON  ");
  }
  else {
    lcd.print(" AL:OFF ");
  }
}

// ************ DISPLAY ALARM SETTING ************

void displaySetAlarm() {

  lcd.setCursor(0, 0);
  lcd.print("Set Alarm Time: ");

  lcd.setCursor(0, 1);

  for (int i = 0; i < 4; i++) {

    if (i == 2) {
      lcd.print(':');
    }

    if (i < digitCount) {
      lcd.print(digits[i]);
    }
    else {
      lcd.print('_');
    }
  }

  lcd.print("           ");
}

// ********** DISPLAY SAVED ALARM *********

void displayAlarm() {

  lcd.setCursor(0, 0);
  lcd.print("Saved Alarm:    ");

  lcd.setCursor(0, 1);

  printTwoDigits(alarmHour);
  lcd.print(':');
  printTwoDigits(alarmMinute);

  if (alarmEnabled) {
    lcd.print(" ON        ");
  }
  else {
    lcd.print(" OFF       ");
  }
}

// ************ START ALARM *************

void startAlarm() {

  // Only activate the alarm from IDLE
  if (currentState != IDLE) {
    return;
  }

  // Transition to ACTIVE
  currentState = ACTIVE;
  updateLEDs();

  alarmActive = true;
  alarmStart = millis();

  // Reset pressure countdown
  counting = false;
  previousRemaining = -1;

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("WAKE UP!");

  lcd.setCursor(0, 1);
  lcd.print("GET OUT OF BED!");

  logEvent("ALARM ACTIVATED!");
}

// ************* STOP ALARM **************

void stopAlarm() {

    alarmActive = false;
    buzzerState = false;

    counting = false;
    previousRemaining = -1;

    buzzerWrite(false);

    if (currentState == ACTIVE) {
        currentState = IDLE;
    }

    mode = 0;

    lcd.clear();
    displayClock();

    updateLEDs();
    logEvent("ALARM STOPPED!");
}

void enterErrorState() {

    sensorFaultPending = false;

    alarmActive = false;
    counting = false;
    buzzerState = false;

    buzzerWrite(false);

    currentState = ERROR;

    updateLEDs();

    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("SYSTEM ERROR");

    lcd.setCursor(0, 1);
    lcd.print("Sensor Failure");

    logEvent("ERROR: Sensor malfunction or test");
}

// ********* AUTOMATIC SENSOR FAULT DETECTION ***********

void checkSensorError() {
    if (!AUTOMATIC_SENSOR_FAULT_ENABLED) {
        sensorFaultPending = false;
        return;
    }
    if (currentState != IDLE && currentState != ACTIVE) {
        sensorFaultPending = false;
        return;
    }

    unsigned long currentTime = millis();
    if (currentTime - lastSensorCheck < SENSOR_CHECK_INTERVAL) {
        return;
    }
    lastSensorCheck = currentTime;

    int pressure = adc_read(0);

    if (pressure < SENSOR_ERROR_THRESHOLD) {
        if (!sensorFaultPending) {
            sensorFaultPending = true;
            sensorErrorStart = currentTime;
        }

        if (currentTime - sensorErrorStart >= SENSOR_ERROR_DURATION) {
            sensorFaultPending = false;
            enterErrorState();
        }
    } else {
        sensorFaultPending = false;
    }
}

// ********* PASSIVE BUZZER ***********

void updateBuzzer() {

  if (!alarmActive) {

    buzzerWrite(false);
    buzzerState = false;

    return;
  }

  unsigned long elapsed = millis() - alarmStart;

  // 700 ms ON and 300 ms OFF
  if (elapsed % 1000 < 700) {

    unsigned long currentMicros = micros();

    // Approximately 2000 Hz
    if (currentMicros - lastBuzzerToggle >= 250) {

      lastBuzzerToggle = currentMicros;

      buzzerState = !buzzerState;

      buzzerWrite(buzzerState);
    }
  }
  else {

    buzzerWrite(false);
    buzzerState = false;
  }
}

// ************ PRESSURE SENSOR ************

void updatePressureSensor() {

  // Only operate when alarm is active
  if (!alarmActive) {
    counting = false;
    return;
  }

  // Read sensor every 50 milliseconds
  if (millis() - lastPressureCheck < 50) {
    return;
  }

  lastPressureCheck = millis();

  int pressure = adc_read(0);

  // An invalid sensor reading must not count as time out of bed.
  if (AUTOMATIC_SENSOR_FAULT_ENABLED && pressure < SENSOR_ERROR_THRESHOLD) {
    counting = false;
    previousRemaining = -1;
    return;
  }

  // Check if pressure has been removed
  if (pressure < PRESSURE_THRESHOLD) {

    // Start countdown
    if (!counting) {

      counting = true;

      outOfBedStart = millis();

      previousRemaining = -1;

      logEvent("User out of bed!");
    }

    unsigned long elapsed =
      millis() - outOfBedStart;

    // Stop alarm after 10 seconds
    if (elapsed >= REQUIRED_TIME) {

      logEvent("Required time completed!");

      stopAlarm();

      return;
    }

    // Calculate remaining seconds
    int remaining =
      (REQUIRED_TIME - elapsed + 999) / 1000;

    // Update LCD only when seconds change
    if (remaining != previousRemaining) {

      previousRemaining = remaining;

      lcd.setCursor(0, 0);
      lcd.print("Stay Out of Bed!");

      lcd.setCursor(0, 1);
      lcd.print("Time Left: ");

      lcd.print(remaining);
      lcd.print("s   ");

      logPrefix(); uartText("Time remaining: ");
      uartNumber(remaining, 10); uartText("\r\n");
    }
  }

  // Pressure is detected again
  else {

    // Reset countdown if user returns to bed
    if (counting) {

      counting = false;

      previousRemaining = -1;

      lcd.setCursor(0, 0);
      lcd.print("WAKE UP!        ");

      lcd.setCursor(0, 1);
      lcd.print("GET OUT OF BED! ");

      logEvent("Pressure detected!");
      logEvent("Countdown reset!");
    }
  }
}

// ************* SETUP **************

void setup() {

  hardwareInit();

  // ON button interrupt
  attachInterrupt(
    digitalPinToInterrupt(BUTTON_ON),
    startISR,
    FALLING
  );

  // Display initial state
  updateLEDs();

  // Initialize LCD
  lcd.begin(16, 2);

  // Initialize RTC
  if (!rtc.begin()) {

    lcd.print("RTC not found!");
    uartLine("RTC not found!");

    while (1);
  }

  // Set RTC if not running
  if (!rtc.isrunning()) {

    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  // Initialize IR receiver
  IrReceiver.begin(IR_PIN, DISABLE_LED_FEEDBACK);

  now = rtc.now();

  lcd.clear();

  displayClock();
  lcd.setCursor(0, 1);
  lcd.print("System OFF      ");

  logEvent("Smart Alarm Clock Ready!");
}

void updateLEDs() {

    *port_a &= ~0x0F;
    if (currentState == OFF) *port_a |= 0x01;
    else if (currentState == IDLE) *port_a |= 0x02;
    else if (currentState == ACTIVE) *port_a |= 0x04;
    else if (currentState == ERROR) *port_a |= 0x08;
}

void startISR() {

    startRequested = true;
}
void checkButtons() {

    // OFF button
    if (!(*pin_a & 0x10)) {

        startRequested = false;

        if (currentState != OFF) {

            stopAlarm();
            currentState = OFF;
            sensorFaultPending = false;
            updateLEDs();

            lcd.setCursor(0, 1);
            lcd.print("System OFF      ");

            logEvent("System OFF");
        }

        return;
    }

    // RESET button
    if (!(*pin_a & 0x20)) {

        startRequested = false;

        if (currentState != IDLE) {

            logEvent("RESET BUTTON PRESSED");

            // Prevent immediate scheduled reactivation
            now = rtc.now();

            if (now.hour() == alarmHour &&
                now.minute() == alarmMinute) {

                lastAlarmDate =
                    (unsigned long)now.year() * 10000UL +
                    (unsigned long)now.month() * 100UL +
                    now.day();
            }

            stopAlarm();

            currentState = IDLE;
            sensorFaultPending = false;
            outOfBedStart = 0;

            updateLEDs();

            logEvent("System RESET - IDLE");
        }

        return;
    }

    // ON button interrupt
    if (startRequested) {

        startRequested = false;

        if (currentState == OFF) {

            currentState = IDLE;
            sensorFaultPending = false;
            updateLEDs();

            logEvent("System ON - IDLE");
        }
    }
}

// ************** MAIN LOOP **************

void loop() {

    checkButtons();
    checkSensorError();

    if (currentState == OFF || currentState == ERROR) {
        sensorReportVisible = false;
        lastSensorReport = millis();
        buzzerWrite(false);
        // Discard remote input while system is unavailable.
        if (IrReceiver.decode()) IrReceiver.resume();
        if (millis() - lastUpdate >= 1000) {
            lastUpdate = millis();
            now = rtc.now();
            lcd.setCursor(0, 0);
            lcd.print("Time: ");
            printTwoDigits(now.hour());
            lcd.print(':');
            printTwoDigits(now.minute());
            lcd.print(':');
            printTwoDigits(now.second());
            lcd.print("  ");
            lcd.setCursor(0, 1);
            lcd.print(currentState == OFF ? "System OFF      " : "ERROR           ");
        }
        return;
    }

  // Update buzzer and pressure sensor
  updateBuzzer();
  updatePressureSensor();

  // Update RTC every second
  if (millis() - lastUpdate >= 1000) {

    lastUpdate = millis();

    now = rtc.now();

    if (mode == 0 && !alarmActive) {

      displayClock();
    }
  }

  // Check remote input
  if (IrReceiver.decode()) {

    unsigned int command =
      IrReceiver.decodedIRData.command;

    bool repeated =
      IrReceiver.decodedIRData.flags
      & IRDATA_FLAGS_IS_REPEAT;

    IrReceiver.resume();

    if (!repeated) {

      logPrefix(); uartText("Command: 0x");
      uartNumber(command, 16); uartText("\r\n");

      // POWER: Cannot stop active alarm
      if (command == 0x45 && alarmActive) {

        logEvent("Get out of bed!");
      }

      // FUNC/STOP: Set alarm time
      else if (command == 0x47 && !alarmActive) {

        mode = 1;
        digitCount = 0;

        lcd.clear();
        displaySetAlarm();
      }

      // POWER: Enable or disable scheduled alarm
      else if (command == 0x45 && !alarmActive) {

        alarmEnabled = !alarmEnabled;

        mode = 2;

        lcd.clear();
        displayAlarm();
      }

      // EQ: View saved alarm
      else if (command == 0x19 && !alarmActive) {

        mode = 2;

        lcd.clear();
        displayAlarm();
      }

      // ST/REPT: Return to clock
      else if (command == 0x0D && !alarmActive) {

        mode = 0;

        lcd.clear();
        displayClock();
      }

      // PLAY/PAUSE: Confirm alarm
      else if (command == 0x40 && !alarmActive) {

        if (mode == 1 && digitCount == 4) {

          int newHour = digits[0] * 10 + digits[1];

          int newMinute = digits[2] * 10 + digits[3];

          // Validate time
          if (newHour < 24 && newMinute < 60) {

            alarmHour = newHour;
            alarmMinute = newMinute;

            alarmEnabled = true;
            lastAlarmDate = 0;

            mode = 2;

            lcd.clear();
            displayAlarm();

            logEvent("Alarm successfully set!");
          }else{

            digitCount = 0;

            lcd.clear();
            lcd.print("Invalid Time!");

            lcd.setCursor(0, 1);
            lcd.print("Enter HHMM");

            logEvent("Invalid alarm time!");
          }
        }
        else if (mode == 2) {

          mode = 0;

          lcd.clear();
          displayClock();
        }
      }

      // VOL+: Immediately test alarm
      else if (command == 0x46 && !alarmActive) {

        startAlarm();
      }
      // VOL-: Simulate sensor malfunction
      else if (command == 0x15) {

          enterErrorState();
      }

      // Numerical buttons
      else if (mode == 1 && !alarmActive) {

        int number = getNumber(command);

        if (number >= 0 && digitCount < 4) {

          digits[digitCount] = number;
          digitCount++;

          displaySetAlarm();
        }
      }
    }
  }

  // Create unique value for current date
  unsigned long today = (unsigned long)now.year() * 10000UL +
                        (unsigned long)now.month() * 100UL + now.day();

  // Activate scheduled alarm
  if (currentState == IDLE && 
    alarmEnabled && 
    !alarmActive &&
    now.hour() == alarmHour &&
    now.minute() == alarmMinute &&
    lastAlarmDate != today) {

    lastAlarmDate = today;

    int pressure = adc_read(0);

    if (pressure >= PRESSURE_THRESHOLD) {

        startAlarm();

    } else {

        logEvent("User already out of bed!");
    }
}
  // Report pressure once per minute during IDLE or ACTIVE.
  if (currentState == IDLE || currentState == ACTIVE) {
    unsigned long t = millis();
    if (t - lastSensorReport >= 60000UL) {
      lastSensorReport = t;
      sensorReportStart = t;
      sensorReportVisible = true;
      reportedPressure = adc_read(0);
      logPrefix(); uartText("Pressure ADC: ");
      uartNumber(reportedPressure, 10); uartText("\r\n");
    }
    if (sensorReportVisible) {
      if (t - sensorReportStart < 3000UL) {
        if (t - lastOverlayDraw >= 250UL) {
          lastOverlayDraw = t;
          lcd.setCursor(0, 1);
          lcd.print("ADC: "); lcd.print(reportedPressure);
          for (unsigned char i = (reportedPressure >= 1000 ? 4 : 
              reportedPressure >= 100 ? 3 : 
              reportedPressure >= 10 ? 2 : 1); i < 11; ++i) lcd.print(' ');
        }
      } else {
        sensorReportVisible = false;
        if (currentState == ACTIVE) {
          if (counting) previousRemaining = -1;
          else { lcd.setCursor(0, 1); lcd.print("GET OUT OF BED! "); }
        } else if (mode == 1) displaySetAlarm();
        else if (mode == 2) displayAlarm();
        else displayClock();
      }
    }
  }
}

