#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <OneButton.h>
#include <avr/sleep.h>
#include <avr/power.h>
#include <avr/interrupt.h>

#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT   64
#define OLED_ADDRESS   0x3C
#define OLED_RESET     -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

#define BUTTON_1 1 // LEFT TOP
#define BUTTON_2 4   // LEFT BOTTOM
#define BUTTON_3 10  // MIDDLE
#define BUTTON_4 0   // RIGHT TOP
#define BUTTON_5 9  // RIGHT BOTTOM

OneButton button3(BUTTON_3, true);
OneButton button4(BUTTON_4, true);
OneButton button5(BUTTON_5, true);

#define RELAY_1 11 // PRESSURE
#define RELAY_2 17 // VACUUM
#define RELAY_3 8  // 8 LED
#define RELAY_4 6  // 2 LED
#define RELAY_5 13 // spare

#define BUZZER 5
#define DIST_SENSOR A0
#define CHRG_4056 7
#define STDBY_4056 12


const uint16_t BANDGAP_MV = 1100;
const float    BAT_MIN_V  = 3.0;  
const float    BAT_MAX_V  = 4.2;  

int  batteryPercent = 0;
bool isCharging     = false;

float batteryFiltered       = 0.0f;
const float BAT_ALPHA       = 0.2f;
int   batteryPercentStable  = 0;
const int BAT_HYST          = 2;
unsigned long lastBatRead   = 0;
const unsigned long BAT_READ_INTERVAL = 500;


unsigned long chrgLastChangeMs = 0;
const unsigned long CHRG_DEBOUNCE_MS = 800;
static int chrgLastRaw = HIGH;

enum ProgramState { IDLE, PROGRAM_3_RUNNING, PROGRAM_4_RUNNING, PROGRAM_5_RUNNING, OFF };
ProgramState currentState = IDLE;


const unsigned long PROGRAM_3_TOTAL_TIME = 362000UL;
const unsigned long P3_OUT1_ON_TIME      = 10000UL;  
const unsigned long P3_OUT2_ON_TIME      = 10000UL;  
const unsigned long P3_PAUSE_TIME        = 20000UL;  
const uint8_t       P3_TOTAL_CYCLES      = 6;

unsigned long program3OverallStartTime = 0;  
unsigned long program3LastChange       = 0; 
uint8_t       program3Cycle            = 0; 
uint8_t       program3Phase            = 0;  
// ─── PROGRAM 4/5 ──────────────────────────────
unsigned long program4Duration   = 0;
unsigned long program4StartTime  = 0;
unsigned long program5Duration   = 0;
unsigned long program5StartTime  = 0;


const uint8_t STATUS_BAR_H = 12;
const uint8_t PADDING      = 2;

uint16_t readVcc_mV() {
  
  ADMUX  = _BV(REFS0) | 0x1E; 
  ADCSRB &= ~_BV(MUX5);            
  delay(2);                         
  ADCSRA |= _BV(ADSC);               
  while (ADCSRA & _BV(ADSC)) {}      
  uint16_t raw = ADC;
  if (raw == 0) raw = 1;            
  uint32_t vcc = (uint32_t)BANDGAP_MV * 1023UL / raw;
  return (uint16_t)vcc;
}

float readBatteryVolts() {
  return readVcc_mV() / 1000.0f;
}

int calcBatteryPercent(float volts) {
  int pct = (int)((volts - BAT_MIN_V) * 100.0f / (BAT_MAX_V - BAT_MIN_V));
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

void formatMillis(unsigned long ms, char* out, size_t len) {
  unsigned long totalSec = ms / 1000UL;
  unsigned int s = totalSec % 60UL;
  unsigned int m = (totalSec / 60UL) % 60UL;
  unsigned int h = totalSec / 3600UL;
  if (h > 0) snprintf(out, len, "%02u:%02u:%02u", h, m, s);
  else       snprintf(out, len, "%02u:%02u", m, s);
}

void drawBatteryIcon(int16_t x, int16_t y, uint8_t w, uint8_t h, int percent, bool charging) {
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  display.drawRect(x, y, w, h, SSD1306_WHITE);
  int nubW = max(2, w / 8);
  display.fillRect(x + w, y + (h/4), nubW, h/2, SSD1306_WHITE);
  int innerW = w - 3;
  int innerH = h - 2;
  int innerX = x + 1;
  int innerY = y + 1;
  int fillW  = (innerW * percent) / 100;
  display.fillRect(innerX, innerY, fillW, innerH, SSD1306_WHITE);
  if (charging) {
    int cx = x + w/2 - 2;
    int cy = y + 2;
    display.drawLine(cx,   cy,   cx+3, cy+3, SSD1306_BLACK);
    display.drawLine(cx+3, cy+3, cx+1, cy+3, SSD1306_BLACK);
    display.drawLine(cx+1, cy+3, cx+4, cy+6, SSD1306_BLACK);
  }
}

void drawStatusBar() {
  const int battW = 18;
  const int battH = 8;
  int battX = SCREEN_WIDTH - battW - 40;
  int battY = (STATUS_BAR_H - battH) / 2 - 1;
  drawBatteryIcon(battX, battY, battW, battH, batteryPercent, isCharging);

  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  char buf[6];
  snprintf(buf, sizeof(buf), "%d%%", batteryPercent);
  display.setCursor(battX + battW + 6, battY - 1);
  display.print(buf);

  display.setCursor(PADDING, 2);
  display.print("HUD");
  display.drawLine(0, STATUS_BAR_H, SCREEN_WIDTH - 1, STATUS_BAR_H, SSD1306_WHITE);
}

void drawTimersArea(unsigned long start) {
  const int bottomY = SCREEN_HEIGHT - 1;
  char elapsedBuf[12];
  unsigned long elapsedMs = millis() - start;
  formatMillis(elapsedMs, elapsedBuf, sizeof(elapsedBuf));
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(PADDING, bottomY - 7);
  display.print("ELP:");
  display.print(elapsedBuf);
}

void drawBigCountdown(unsigned long start, unsigned long total) {
  unsigned long elapsed   = millis() - start;
  unsigned long remaining = (elapsed < total) ? total - elapsed : 0;
  unsigned int sec = remaining / 1000UL;

  display.clearDisplay();
  drawStatusBar();

  display.setTextSize(4);
  display.setTextColor(SSD1306_WHITE);
  char buf[12];
  snprintf(buf, sizeof(buf), "%u", sec);
  int16_t x,y; uint16_t w,h;
  display.getTextBounds(buf,0,0,&x,&y,&w,&h);
  display.setCursor((SCREEN_WIDTH-w)/2, (SCREEN_HEIGHT-h)/2);
  display.print(buf);

  drawTimersArea(start);
  display.display();
}

void showMessage(const char* msg) {
  display.clearDisplay();
  drawStatusBar();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  int16_t x,y; uint16_t w,h;
  display.getTextBounds(msg,0,0,&x,&y,&w,&h);
  display.setCursor((SCREEN_WIDTH-w)/2, (SCREEN_HEIGHT-h)/2);
  display.println(msg);
  display.display();
  delay(200);
}

void wakeUP() {}

void enterDeepSleep() {
  digitalWrite(RELAY_1, LOW);
  digitalWrite(RELAY_2, LOW);
  digitalWrite(RELAY_3, LOW);
  digitalWrite(RELAY_4, LOW);
  display.ssd1306_command(SSD1306_DISPLAYOFF);

  UDCON  |= _BV(DETACH);
  USBCON |= _BV(FRZCLK);
  PLLCSR &= ~_BV(PLLE);
  power_usb_disable();

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  noInterrupts();
  sleep_enable();
  attachInterrupt(digitalPinToInterrupt(0), wakeUP, FALLING);

  #ifdef sleep_bod_disable
  sleep_bod_disable();
  #endif

  interrupts();
  sleep_cpu();   
  // SLEPING until the INT shit 
  sleep_disable();
  detachInterrupt(digitalPinToInterrupt(0));
  power_usb_enable();

  while (digitalRead(BUTTON_3) == LOW) {}
  delay(50);

  display.ssd1306_command(SSD1306_DISPLAYON);
  currentState = IDLE;
  showMessage("Ready");
}

void singleclick() {
  if (currentState != PROGRAM_3_RUNNING && currentState != PROGRAM_5_RUNNING && currentState != OFF) {
    delay(200);
    currentState      = PROGRAM_4_RUNNING;
    program4StartTime = millis();
    program4Duration  = 30000UL;
    digitalWrite(RELAY_3, HIGH);
    digitalWrite(RELAY_4, HIGH);
  }
}

void doubleclick() {
  if (currentState != PROGRAM_3_RUNNING && currentState != PROGRAM_5_RUNNING && currentState != OFF) {
    delay(200);
    currentState      = PROGRAM_4_RUNNING;
    program4StartTime = millis();
    program4Duration  = 60000UL;
    digitalWrite(RELAY_3, HIGH);
    digitalWrite(RELAY_4, HIGH);
  }
}

void singleclick_5() {
  if (currentState != PROGRAM_3_RUNNING && currentState != PROGRAM_4_RUNNING && currentState != OFF) {
    delay(200);
    currentState      = PROGRAM_5_RUNNING;
    program5StartTime = millis();
    program5Duration  = 30000UL;
    digitalWrite(RELAY_3, HIGH);
  }
}

void doubleclick_5() {
  if (currentState != PROGRAM_3_RUNNING && currentState != PROGRAM_4_RUNNING && currentState != OFF) {
    delay(200);
    currentState      = PROGRAM_5_RUNNING;
    program5StartTime = millis();
    program5Duration  = 60000UL;
    digitalWrite(RELAY_3, HIGH);
  }
}

void longclick_3() {
  if (currentState == PROGRAM_3_RUNNING ||
      currentState == PROGRAM_4_RUNNING ||
      currentState == PROGRAM_5_RUNNING) {
    return;
  }

  showMessage("Shutting down");
  delay(800);

  while (digitalRead(BUTTON_3) == LOW) {}
  delay(50);

  currentState = OFF;
  enterDeepSleep();  
}

void setup() {
  pinMode(BUTTON_1, INPUT_PULLUP);
  pinMode(BUTTON_2, INPUT_PULLUP);
  pinMode(BUTTON_3, INPUT_PULLUP);
  pinMode(BUTTON_4, INPUT_PULLUP);
  pinMode(BUTTON_5, INPUT_PULLUP);

  button3.attachLongPressStart(longclick_3);
  button4.attachDoubleClick(doubleclick);
  button4.attachClick(singleclick);
  button5.attachDoubleClick(doubleclick_5);
  button5.attachClick(singleclick_5);

  pinMode(RELAY_1, OUTPUT);
  pinMode(RELAY_2, OUTPUT);
  pinMode(RELAY_3, OUTPUT);
  pinMode(RELAY_4, OUTPUT);
  digitalWrite(RELAY_1, LOW);
  digitalWrite(RELAY_2, LOW);
  digitalWrite(RELAY_3, LOW);
  digitalWrite(RELAY_4, LOW);


  pinMode(CHRG_4056, INPUT_PULLUP);
  pinMode(STDBY_4056, INPUT_PULLUP);

  Wire.begin();
  display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS);

  float vbat0 = readBatteryVolts();
  batteryPercent        = calcBatteryPercent(vbat0);
  batteryFiltered       = batteryPercent;
  batteryPercentStable  = batteryPercent;
  isCharging            = (digitalRead(CHRG_4056) == LOW);
  chrgLastRaw           = digitalRead(CHRG_4056);
  chrgLastChangeMs      = millis();

  showMessage("Ready");
}

void loop() {
  bool btn1 = !digitalRead(BUTTON_1);
  bool btn2 = !digitalRead(BUTTON_2);
  bool btn3 = !digitalRead(BUTTON_3);
  bool btn4 = !digitalRead(BUTTON_4);
  bool btn5 = !digitalRead(BUTTON_5);

  button3.tick();
  button4.tick();
  button5.tick();

  unsigned long now = millis();

  if (now - lastBatRead >= BAT_READ_INTERVAL) {
    lastBatRead = now;
    float vbat = readBatteryVolts();
    int percentInstant = calcBatteryPercent(vbat);
    batteryFiltered = BAT_ALPHA * percentInstant + (1.0f - BAT_ALPHA) * batteryFiltered;
    int percentFiltered = (int)(batteryFiltered + 0.5f);
    if (abs(percentFiltered - batteryPercentStable) >= BAT_HYST) {
      batteryPercentStable = percentFiltered;
    }
    batteryPercent = batteryPercentStable;

    int chrgRaw = digitalRead(CHRG_4056);
    if (chrgRaw != chrgLastRaw) {
      chrgLastRaw = chrgRaw;
      chrgLastChangeMs = now;
    } else {
      if ((now - chrgLastChangeMs) >= CHRG_DEBOUNCE_MS) {
        isCharging = (chrgRaw == LOW);
      }
    }
  }

  switch (currentState) {
    case IDLE: {
      digitalWrite(RELAY_1, btn1 ? HIGH : LOW);
      digitalWrite(RELAY_2, btn2 ? HIGH : LOW);

      display.clearDisplay();
      drawStatusBar();
      display.setTextSize(3);
      display.setTextColor(SSD1306_WHITE);
      int16_t x,y; uint16_t w,h;
      display.getTextBounds("READY",0,0,&x,&y,&w,&h);
      display.setCursor((SCREEN_WIDTH-w)/2, (SCREEN_HEIGHT-h)/2);
      display.print("READY");
      drawTimersArea(millis());
      display.display();
      break;
    }

    case PROGRAM_3_RUNNING: {
      if (btn3) {
        digitalWrite(RELAY_1, LOW);
        digitalWrite(RELAY_2, LOW);
        currentState = IDLE;
        showMessage("Canceled");
        delay(1000);
        showMessage("Ready");
        break;
      }

      drawBigCountdown(program3OverallStartTime, PROGRAM_3_TOTAL_TIME);
      unsigned long elapsed = now - program3LastChange;

      switch (program3Phase) {
        case 0:
          if (elapsed >= P3_OUT1_ON_TIME) {
            digitalWrite(RELAY_1, LOW);
            program3Phase = 1;
            program3LastChange = now;
          }
          break;

        case 1:
          if (elapsed >= P3_PAUSE_TIME) {
            digitalWrite(RELAY_2, HIGH);
            program3Phase = 2;
            program3LastChange = now;
          }
          break;

        case 2:
          if (elapsed >= P3_OUT2_ON_TIME) {
            digitalWrite(RELAY_2, LOW);
            program3Phase = 3;
            program3LastChange = now;
          }
          break;

        case 3:
          if (elapsed >= P3_PAUSE_TIME) {
            program3Cycle++;
            if (program3Cycle >= P3_TOTAL_CYCLES) {
              digitalWrite(RELAY_1, LOW);
              digitalWrite(RELAY_2, LOW);
              currentState = IDLE;
              showMessage("Completed");
              tone(BUZZER, 4000, 1000);
              delay(1000);
              showMessage("Ready");
            } else {
              digitalWrite(RELAY_1, HIGH);
              program3Phase = 0;
              program3LastChange = now;
            }
          }
          break;
      }
      break;
    }

    case PROGRAM_4_RUNNING: {
      if (btn4) {
        digitalWrite(RELAY_3, LOW);
        digitalWrite(RELAY_4, LOW);
        currentState = IDLE;
        showMessage("Canceled");
        delay(1000);
        showMessage("Ready");
        break;
      }
      drawBigCountdown(program4StartTime, program4Duration);
      if (now - program4StartTime >= program4Duration) {
        digitalWrite(RELAY_3, LOW);
        digitalWrite(RELAY_4, LOW);
        currentState = IDLE;
        showMessage("Completed");
        tone(BUZZER, 4000, 1000);
        delay(1000);
        showMessage("Ready");
      }
      break;
    }

    case PROGRAM_5_RUNNING: {
      if (btn5) {
        digitalWrite(RELAY_3, LOW);
        currentState = IDLE;
        showMessage("Canceled");
        delay(1000);
        showMessage("Ready");
        break;
      }
      drawBigCountdown(program5StartTime, program5Duration);
      if (now - program5StartTime >= program5Duration) {
        digitalWrite(RELAY_3, LOW);
        currentState = IDLE;
        showMessage("Completed");
        tone(BUZZER, 4000, 1000);
        delay(1000);
        showMessage("Ready");
      }
      break;
    }

    case OFF: {
      digitalWrite(RELAY_1, LOW);
      digitalWrite(RELAY_2, LOW);
      digitalWrite(RELAY_3, LOW);
      digitalWrite(RELAY_4, LOW);
      break;
    }
  }
}
