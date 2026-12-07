/* TEJ 201 - Traffic Light Engineering Project
   City of Tillsonburg | Arduino Uno R3
   NW/SE synchronized; NE/SW synchronized.
   Model only. Start/reset with both railway gates physically UP.
   Unwired pedestrian, 556 crosswalk, rail lights/audio are logical only.
   Set computer time manually with T followed by HHMM.
   Current limiting required; shared output current <=20 mA.
*/
#include <Arduino.h>
#include <avr/pgmspace.h>
#include <stdio.h>
#include <string.h>

// Existing wiring: do not change pins.
const byte lamps[] = {8,9,10,5,6,7,A0,A1,A2,A3};
const byte motors[] = {2,3,4,11};
const int TRAVEL = 512;
const uint32_t STEP_MS = 8, CLEAR_MS = 700;

// Mask bits correspond to lamps[]; one LED per head.
const uint16_t RED = (1U<<0)|(1U<<3)|(1U<<8)|(1U<<9);
const uint16_t TURN = (1U<<0)|(1U<<3)|(1U<<6)|(1U<<7);
const uint16_t ADV_GREEN = (1U<<0)|(1U<<3)|(1U<<5);
const uint16_t ADV_YELLOW = (1U<<0)|(1U<<3)|(1U<<4);
const uint16_t STD_GREEN = (1U<<2)|(1U<<8)|(1U<<9);
const uint16_t STD_YELLOW = (1U<<1)|(1U<<8)|(1U<<9);
const uint16_t NIGHT_YELLOW = (1U<<1)|(1U<<4);
const uint16_t masks[] = {
  TURN, ADV_GREEN, ADV_YELLOW, RED,
  STD_GREEN, STD_YELLOW, RED
};
const uint32_t durations[] = {2000,3000,1000,700,3000,1000,700};

uint16_t currentMask = 0xffff;
byte phase = 6;
uint32_t since = 0, lastStep = 0, lastReport = 0, clockTick = 0;
int motorPhase = 0, gatePosition = 0, clockMinutes = 0;
bool started = false, train = false, coilOn = false;
bool clockSet = false, nightDemo = false, nightWas = false;
bool pedestrian = false, pedestrianRequested = false;
uint32_t pedestrianSince = 0;
bool readingTime = false;
byte timeDigits = 0;
int timeValue = 0;

// Bounded nonblocking serial output keeps motor timing independent.
char output[384];
size_t outPos = 0, outLen = 0;
bool menuPending = true, statusPending = true;
PGM_P notice = NULL;

void show(uint16_t mask) {
  if (mask == currentMask) return;
  for (byte i=0; i<10; i++) digitalWrite(lamps[i], LOW);
  for (byte i=0; i<10; i++) {
    if (mask & (1U<<i)) digitalWrite(lamps[i], HIGH);
  }
  currentMask = mask;
}

void releaseMotors() {
  for (byte i=0; i<4; i++) digitalWrite(motors[i], LOW);
  coilOn = false;
}

void clearTraffic(uint32_t now) {
  pedestrian = false;
  phase = 6;
  since = now;
  show(RED);
}

bool gatesUp() { return gatePosition == 0 && !coilOn; }

void updateClock(uint32_t now) {
  if (!clockSet) return;
  uint32_t minutes = (now-clockTick)/60000UL;
  if (minutes) {
    clockMinutes = (clockMinutes + minutes%1440UL)%1440UL;
    clockTick += minutes*60000UL;
  }
}

bool night() {
  return nightDemo || (clockSet &&
         (clockMinutes >= 1410 || clockMinutes < 300));
}

// One coil at a time; retain calibrated direction and distance.
void updateGates(uint32_t now) {
  int target = train ? TRAVEL : 0;
  if (now-lastStep < STEP_MS) return;
  if (gatePosition == target) {
    if (coilOn) {
      releaseMotors();
      if (!train) clearTraffic(now);
      notice = train ? PSTR("Gate travel DOWN complete") :
                       PSTR("Gate travel UP complete");
      statusPending = true;
    }
    return;
  }
  lastStep = now;
  int delta = target > gatePosition ? 1 : -1;
  releaseMotors();
  motorPhase = (motorPhase-delta+4)%4;
  digitalWrite(motors[motorPhase], HIGH);
  coilOn = true;
  gatePosition += delta;
}

void updateTraffic(uint32_t now) {
  // Train and gate motion always override all traffic modes.
  if (train || !gatesUp() || !started) {
    show(RED);
    return;
  }
  bool n = night();
  if (n != nightWas) {
    nightWas = n;
    pedestrianRequested = false;
    clearTraffic(now);
  }
  if (n) {
    if (now-since < CLEAR_MS) show(RED);
    else show(((now-since-CLEAR_MS)/500UL)%2 ? 0 : NIGHT_YELLOW);
    return;
  }
  if (pedestrian) {
    show(RED);
    if (now-pedestrianSince >= 5000UL) clearTraffic(now);
    return;
  }
  if (now-since >= durations[phase]) {
    if ((phase==3 || phase==6) && pedestrianRequested) {
      pedestrianRequested = false;
      pedestrian = true;
      pedestrianSince = now;
      show(RED);
    } else {
      phase = (phase+1)%7;
      since = now;
      show(masks[phase]);
    }
    statusPending = true;
  }
}

const char* lampState(uint16_t r, uint16_t y, uint16_t g, uint16_t a) {
  if (currentMask&r) return "RED";
  if (currentMask&y) return "YELLOW";
  if (currentMask&g) return "GREEN";
  if (currentMask&a) return "ARROW";
  return "OFF";
}

// Commands are case-insensitive. No command blocks the motors.
void commands() {
  // Bound the work per loop even if the host floods serial input.
  for (byte i=0; i<16 && Serial.available(); i++) {
    char c = Serial.read();
    if (c>='a' && c<='z') c-=32;
    uint32_t now = millis();
    if (readingTime) {
      if (c>='0' && c<='9') {
        timeValue = timeValue*10+c-'0';
        if (++timeDigits==4) {
          readingTime = false;
          int h=timeValue/100, m=timeValue%100;
          if (h<24 && m<60) {
            clockMinutes=h*60+m;
            clockTick=now;
            clockSet=true;
            nightDemo=false;
            notice=PSTR("Clock synchronized");
          } else notice=PSTR("Invalid time; use T2359 format");
          statusPending=true;
        }
        continue;
      }
      if (c==' ' || c==':') continue;
      readingTime=false;
    }
    switch (c) {
      case 'S':
        if (!started) { started=true; clearTraffic(now); }
        notice=PSTR("Traffic enabled; train retains priority");
        break;
      case 'D':
        if (!train) {
          train=true;
          pedestrianRequested=false;
          clearTraffic(now);
        }
        notice=PSTR("TRAIN: all red, gates commanded down");
        break;
      case 'A':
        if (train) {
          train=false;
          clearTraffic(now);
        }
        notice=PSTR("TRAIN CLEAR: gates commanded up");
        break;
      case 'N':
        nightDemo=!nightDemo;
        notice=PSTR("Night demo toggled; clock schedule still applies");
        break;
      case 'P':
        if (started && !train && gatesUp() && !night()) {
          if (!pedestrian) pedestrianRequested=true;
          notice=PSTR("Pedestrian request accepted (logical)");
        } else notice=PSTR("Pedestrian crossing unavailable");
        break;
      case 'T':
        readingTime=true;
        timeDigits=0;
        timeValue=0;
        notice=PSTR("Enter time: T followed by HHMM");
        break;
      case 'X':
        started=false;
        pedestrianRequested=false;
        clearTraffic(now);
        notice=PSTR("Traffic stopped: all red");
        break;
      case 'H': case '?':
        menuPending=true;
        break;
      case '\r': case '\n': case ' ': continue;
      default:
        notice=PSTR("Unknown command; enter H for controls");
    }
    statusPending=true;
  }
}

// Print complete controls at startup and whenever H or ? is entered.
void serialOutput(uint32_t now) {
  if (now-lastReport >= 1000UL) {
    lastReport=now;
    statusPending=true;
  }
  if (outPos==outLen) {
    outPos=0;
    if (menuPending) {
      menuPending=false;
      strcpy_P(output,PSTR(
        "\r\n=== TEJ 201 CONTROLS (9600 baud) ===\r\n"
        "S - Start traffic\r\n"
        "D - Train arrives / gates down\r\n"
        "A - Train clears / gates up\r\n"
        "N - Toggle night demo\r\n"
        "T1320 - Set time to 13:20 (T + HHMM)\r\n"
        "P - Pedestrian request (logical)\r\n"
        "X - Stop traffic / all red\r\n"
        "H or ? - Controls and status\r\n"
        "Start/reset with gates physically UP.\r\n"));
    } else if (notice) {
      strcpy_P(output,notice);
      strcat(output,"\r\n");
      notice=NULL;
    } else if (statusPending) {
      statusPending=false;
      bool walk=pedestrian && started && !train && gatesUp() && !night();
      uint32_t elapsed=now-pedestrianSince;
      unsigned int count=walk && elapsed<5000UL ?
        (5000UL-elapsed+999UL)/1000UL : 0;
      char timeText[16];
      if (clockSet) snprintf_P(timeText,sizeof(timeText),PSTR("%02d:%02d"),
                               clockMinutes/60,clockMinutes%60);
      else strcpy(timeText,"not set");
      snprintf_P(output,sizeof(output),PSTR(
        "NW=%s SE=%s NE=%s SW=%s | %s | Gates=%d/512 %s | Train=%s\r\n"
        "Pedestrian(logical)=%s %us | East crosswalk(logical)=%s | "
        "Rail flash/audio(logical)=%s | Time=%s | Night=%s\r\n"),
        lampState(1,2,4,0),lampState(8,2,4,0),
        lampState(256,16,32,64),lampState(512,16,32,128),
        started?"RUN":"STOP",gatePosition,coilOn?"MOVING":"IDLE",
        train?"YES":"NO",walk?"WALK":"DONT WALK",count,
        walk?"AVAILABLE":"UNAVAILABLE",train||!gatesUp()?"ACTIVE":"OFF",
        timeText,night()?"YES":"NO");
    } else return;
    outLen=strlen(output);
  }
  int room=Serial.availableForWrite();
  if (room<=0) return;
  size_t n=outLen-outPos;
  if (n>(size_t)room) n=room;
  if (n>16) n=16;
  outPos+=Serial.write((const uint8_t*)output+outPos,n);
}

void setup() {
  for (byte i=0; i<10; i++) {
    digitalWrite(lamps[i],LOW);
    pinMode(lamps[i],OUTPUT);
  }
  for (byte i=0; i<4; i++) {
    digitalWrite(motors[i],LOW);
    pinMode(motors[i],OUTPUT);
  }
  releaseMotors();
  clearTraffic(millis());
  Serial.begin(9600);
}

void loop() {
  commands();
  uint32_t now=millis();
  updateClock(now);
  updateGates(now);
  updateTraffic(now);
  serialOutput(now);
}
