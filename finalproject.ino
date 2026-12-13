//Author: Nicole Maldonado

#include <Wire.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(22, 23, 24, 25, 26, 27);

#define DS1307_ADDR 0x68

#define idleLED 8
#define fanOffLED 9
#define slowLED 10
#define medLED 11
#define fastLED 12
#define errorLED 13


enum SystemState{
  STATE_IDLE,
  STATE_FAN_OFF,
  STATE_FAN_SPINNING,
  STATE_ERROR
};

volatile SystemState currentState = STATE_IDLE;
volatile bool startInterruptFlag = false;
volatile unsigned long lastStartInterruptTime = 0;

int lastPrintedMinute = -1;
int lastSpeedTier = -1;
unsigned long lastDHTRead = 0;
unsigned long lastSerialReport = 0;
const unsigned long SERIAL_REPORT_INTERVAL_MS = 60000;

byte lastRecordedTempC = 255;
unsigned long lastSensorChangeTime = 0;
const unsigned long STUCK_TIMEOUT_MS = 300000;

uint8_t lastStopState = 1;
uint8_t lastResetState = 1;
unsigned long lastButtonTime = 0;
const unsigned long debounceDelay = 50;


void uartInit(){
  uint16_t ubrr = 103;
  UBRR0H = (uint8_t)(ubrr >> 8);
  UBRR0L = (uint8_t)ubrr;
  UCSR0B = (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void uartWriteChar(char c){
  while (!(UCSR0A & (1 << UDRE0)));
  UDR0 = c;
}

void uartPrint(const char* str){
  while(*str){
    uartWriteChar(*str++);
  }
}

void uartPrintln(const char* str){
  uartPrint(str);
  uartWriteChar('\r');
  uartWriteChar('\n');
}


void initTimer1(){
  TCCR1A = 0;
  TCCR1B = (1 << CS11);
}

void waitMicroseconds(uint16_t us){
  uint16_t ticks = us * 2;
  TCNT1 = 0;
  while(TCNT1 < ticks);
}

void waitMilliseconds(uint16_t ms){
  while(ms--){
    waitMicroseconds(1000);
  }
}


void initHardwareRegisters(){
  DDRE |= (1 << DDE3) | (1 << DDE5);
  DDRG |= (1 << DDG5);

  TCCR3A = (1 << COM3A1) | (1 << WGM30);
  TCCR3B = (1 << WGM32) | (1 << CS31) | (1 << CS30);
  OCR3A = 0;

  DDRH |= (1 << DDH5) | (1 << DDH6);
  DDRB |= (1 << DDB4) | (1 << DDB5) | (1 << DDB6) | (1 << DDB7);

  DDRE &= ~(1 << DDE4);
  PORTE |= (1 << PE4);

  DDRH &= ~((1 << DDH3) | (1 << DDH4));
  PORTH |= (1 << PH3) | (1 << PH4);

  EICRB = (EICRB & ~(1 << ISC40)) | (1 << ISC41);
  EIFR |= (1 << INTF4);
  EIMSK |= (1 << INT4);
}

ISR(INT4_vect){
  if(currentState != STATE_IDLE) {
    return;
  }

  unsigned long interruptTime = millis();
  if(interruptTime - lastStartInterruptTime > 200){
    startInterruptFlag = true;
    lastStartInterruptTime = interruptTime;
  }
}

void setLED(uint8_t activePin){
  PORTH &= ~((1 << PH5) | (1 << PH6));
  PORTB &= ~ ((1 << PB4) | (1 << PB5) | (1 << PB6) | (1 << PB7));

  switch(activePin){
    case idleLED: 
      PORTH |= (1 << PH5); 
      break;
    case 
      fanOffLED: PORTH |= (1 << PH6); 
      break;
    case slowLED: 
      PORTB |= (1 << PB4); 
      break;
    case medLED: 
      PORTB |= (1 << PB5); 
      break;
    case fastLED: 
      PORTB |= (1 << PB6); 
      break;
    case errorLED: 
      PORTB |= (1 << PB7); 
      break;
  }
}

void setFanMotor(uint8_t pwmDuty, bool forward){
  if(forward && pwmDuty > 0){
    PORTE |= (1 << PE5);
    PORTG &= ~(1 << PG5);
    OCR3A = pwmDuty;
  }
  else{
    OCR3A = 0;
    PORTE &= ~(1 << PE5);
    PORTG &= ~(1 << PG5);
  }
}

int readDHT11(byte &humidity, byte &tempC) {
  byte data[5] = {0, 0, 0, 0, 0};

  DDRK |= (1 << DDK7);
  PORTK &= ~(1 << PK7);
  waitMilliseconds(20);

  DDRK &= ~(1 << DDK7);
  PORTK |= (1 << PK7);

  noInterrupts();

  TCNT1 = 0;
  while(PINK & (1 << PK7)){
    if(TCNT1 > 400) { 
      interrupts(); 
      return -1;
      }
  }

  TCNT1 = 0;
  while(!(PINK & (1 << PK7))){
    if(TCNT1 > 300){
      interrupts();
      return -2;
    }
  }

  TCNT1 = 0;
  while(PINK & (1 << PK7)){
    if(TCNT1 > 300){
      interrupts();
      return -2;
    }
  }

  for(int i = 0; i < 40; i++){
    TCNT1 = 0;
    while(!(PINK & (1 << PK7))){
      if(TCNT1 > 300){
      interrupts();
      return -3;
      }
    }

    TCNT1 = 0;
    while(PINK & (1 << PK7)){
      if(TCNT1 > 300){
        interrupts();
        return -4;
        }
      }
    uint16_t highTicks = TCNT1;

    data[i / 8] <<= 1;
    if(highTicks > 90){
      data[i / 8] |= 1;
    }
  }
  
  interrupts();

  byte sum = data[0] + data[1] + data[2] + data[3];
  if (data[4] != sum) return -5;

  humidity = data[0];
  tempC = data[2];
  return 0;
}


byte bcdToDec(byte val) {
  return ((val / 16) * 10) + (val % 16);
}

byte decToBcd(byte val){
  return ((val / 10) * 16) + (val % 10);
}

bool initDS1307(){
  Wire.begin();
  Wire.beginTransmission(DS1307_ADDR);
  Wire.write(0x00);
  if(Wire.endTransmission() != 0){
    return false;
  }

  Wire.requestFrom(DS1307_ADDR, 1);
  if(Wire.available()){
    byte secReg = Wire.read();
    if(secReg & 0x80){
      Wire.begin();
      Wire.beginTransmission(DS1307_ADDR);
      Wire.write(0x00);
      Wire.write(secReg & 0x7F);
      Wire.endTransmission();
    }
  }
  return true;
}


bool readDS1307Time(byte &hour, byte &minute, byte &second){
  Wire.beginTransmission(DS1307_ADDR);
  Wire.write(0x00);
  if(Wire.endTransmission() != 0) return false;

  if(Wire.requestFrom(DS1307_ADDR, 3) < 3) return false;

  second = bcdToDec(Wire.read() & 0x7F);
  minute = bcdToDec(Wire.read() & 0x7F);
  hour = bcdToDec(Wire.read() & 0x3F);
  return true;
}

void printTimeStamp(){
  byte hr = 0, min = 0, sec = 0;
  if(readDS1307Time(hr, min, sec)){
    char timeBuf[12];
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", hr, min, sec);
    uartPrint(timeBuf);
  }
}


void updateLCDState(const char* stateText){
  lcd.setCursor(0, 0);
  char line0[17];
  snprintf(line0, sizeof(line0), "STATE %-10s", stateText);
  lcd.print(line0);
}

void updateLCDSensor(float tempF, byte humidity){
  lcd.setCursor(0, 1);
  char line1[17];
  int wholeF = (int)tempF;
  int tenthF = (int)((tempF - wholeF) * 10);
  snprintf(line1, sizeof(line1), "T:%d.%dF H:%d%%  ", wholeF, tenthF, humidity);
  lcd.print(line1);
}

void clearLCDSensor(){
  lcd.setCursor(0, 1);
  lcd.print("T:--.-F H:--%  ");
}

bool isActiveState(SystemState s){
  return (s == STATE_FAN_OFF || s == STATE_FAN_SPINNING);
}

void transitionToState(SystemState nextState){
  if(currentState == nextState) return;

  currentState = nextState;
  lastSpeedTier = -1;

  printTimeStamp();
  switch(nextState){
    case STATE_IDLE:
      uartPrintln(" - State -> IDLE");
      setFanMotor(0, false);
      setLED(idleLED);
      updateLCDState("IDLE");
      break;

      case STATE_FAN_OFF:
      uartPrintln(" - State -> FAN OFF");
      setFanMotor(0, false);
      setLED(fanOffLED);
      updateLCDState("FAN OFF");
      break;

      case STATE_FAN_SPINNING:
      uartPrintln(" - State -> FAN SPINNING");
      updateLCDState("FAN SPIN");
      break;

      case STATE_ERROR:
      uartPrintln(" - State -> ERROR");
      setFanMotor(0, false);
      setLED(errorLED);
      updateLCDState("ERROR");
      break;
  }
}

void triggerError(const char* reason){
  printTimeStamp();
  uartPrint(" - ");
  uartPrintln(reason);
  transitionToState(STATE_ERROR);
}

void tempCheck(float tempF) {
  if(tempF <= 72.0){
    transitionToState(STATE_FAN_OFF);
    return;
  }

  if(currentState != STATE_FAN_SPINNING) {
    transitionToState(STATE_FAN_SPINNING);
  } 
  int speedTier = 1;
  if(tempF >= 77.0){
    speedTier = 3;
  }
  else if (tempF >= 75.0){
    speedTier = 2;
  }

  if(speedTier != lastSpeedTier){
    lastSpeedTier = speedTier;
    printTimeStamp();

    switch (speedTier) {
      case 1:
        uartPrintln(" - Fan speed: Slow");
        setFanMotor(120, true);
        setLED(slowLED);
        updateLCDState("Fan SLOW");
        break;

      case 2:
        uartPrintln(" - Fan speed: Medium");
        setFanMotor(180, true);
        setLED(medLED);
        updateLCDState("Fan MED");
        break;

      case 3:
        uartPrintln( "- Fan speed: Fast");
        setFanMotor(255, true);
        setLED(fastLED);
        updateLCDState("Fan FAST");
        break;
    }
  }
}


void setup(){
  initTimer1();
  initHardwareRegisters();
  uartInit();

  waitMilliseconds(50);
  lcd.begin(16, 2);
  updateLCDState("IDLE");
  clearLCDSensor();

  uartPrintln("System Initialized -> STATE_IDLE");

  if (!initDS1307()) {
    uartPrintln("WARNING: DS1307 RTC not found on SDA/SCL!");
  }

  setFanMotor(0, false);
  setLED(idleLED);
}

void loop() {
  unsigned long now = millis();

  if(startInterruptFlag){
    noInterrupts();
    startInterruptFlag = false;
    interrupts();

    if(currentState == STATE_IDLE){
      lastDHTRead = now - 2000;
      lastSerialReport = now - SERIAL_REPORT_INTERVAL_MS;
      lastPrintedMinute =-1;
      lastRecordedTempC = 255;
      lastSensorChangeTime = now;

      printTimeStamp();
      uartPrintln(" - Start Triggered");
      transitionToState(STATE_FAN_OFF);
    }
  }

  uint8_t stopReading = (PINH & (1 << PH3)) ? 1 : 0;
  uint8_t resetReading = (PINH & (1 << PH4)) ? 1 : 0;

  if(stopReading == 0 && lastStopState == 1 && (now - lastButtonTime > debounceDelay)){
    lastButtonTime = now;
    if(isActiveState(currentState)){
      uartPrintln(" - Transition: RUNNING -> IDLE (Stop Button Pressed)");
      transitionToState(STATE_IDLE);
      clearLCDSensor();
    }
  }

  if(resetReading == 0 && lastResetState == 1 && (now - lastButtonTime > debounceDelay)){
    lastButtonTime = now;
    uartPrintln(" - Transition: RESET -> IDLE (Reset Button Pressed)");
    lcd.begin(16, 2);
    currentState = STATE_FAN_OFF;
    transitionToState(STATE_IDLE);
    clearLCDSensor();
  }

  lastStopState = stopReading;
  lastResetState = resetReading;

  if (!isActiveState(currentState)) {
    return;
  }

  if (now - lastDHTRead >= 2000) {
    lastDHTRead = now;

    byte humidity = 0;
    byte tempC = 0;
    int status = readDHT11(humidity, tempC);

    if (status != 0) {
      char errBuf[45];
      snprintf(errBuf, sizeof(errBuf), "ERROR: DHT11 read failure code %d", status);
      triggerError(errBuf);
      return;
    }

    if (tempC < 15 || tempC > 35 || humidity == 0 || humidity > 95) {
      triggerError("ERROR: Temperature/Humidity out of valid range!");
      return;
    }

    if(tempC != lastRecordedTempC){
      lastRecordedTempC = tempC;
      lastSensorChangeTime = now;
    }
    else if(now - lastSensorChangeTime >= STUCK_TIMEOUT_MS){
      triggerError(" - Transition: RUNNING -> ERROR: Temp frozen for 5 minutes!");
      return;
    }

    float tempF = tempC * 1.8 + 32.0;

    byte hr = 0, min = 0, sec = 0;
    bool rtcOK = readDS1307Time(hr, min, sec);
    bool shouldPrintMinute = false;

    if (rtcOK) {
      if (min != lastPrintedMinute) {
        lastPrintedMinute = min;
        shouldPrintMinute = true;
      }
    } else {
      shouldPrintMinute = (now - lastSerialReport >= SERIAL_REPORT_INTERVAL_MS);
      if (shouldPrintMinute) lastSerialReport = now;
    }

    if (shouldPrintMinute) {
      char sensorBuf[48];
      int wholeF = (int)tempF;
      int tenthF = (int)((tempF - wholeF) * 10);
      snprintf(sensorBuf, sizeof(sensorBuf)," - Humidity %d%% | Temp: %d.%d F", humidity, wholeF, tenthF);
      
      printTimeStamp();
      uartPrintln(sensorBuf);
      updateLCDSensor(tempF, humidity);
    }

    tempCheck(tempF);
  }
}
