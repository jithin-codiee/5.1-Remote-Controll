// ============================================================================
// R2S15902FP 5.1 Audio Controller — Arduino Nano Receiver
// ============================================================================
// Architecture:
//   RECEIVES commands from ESP32 transmitter via BLE module
//   CONTROLS R2S15902FP audio IC via DATA/CLK bit-bang protocol
//
// Hardware:
//   Arduino Nano
//   BLE Module (labeled "HC-05" but actually HM-10/JDY-23 type)
//     — SoftwareSerial on D2=RX, D3=TX @ 38400 baud
//     — BLE side: Nordic UART Service (NUS), 6e400001/6e400002/6e400003
//     — Serial side: transparent UART bridge to Nano
//   R2S15902FP audio processor IC (DATA=D4, CLK=D5)
//   Status LED on D13
//
// Communication Protocol (from ESP32 transmitter):
//   State Sync: "S:vol,bass,treb,in,fg,fv,rg,rv,cg,cv,sg,sv,mu,mc\n"
//     vol: 0-50 master volume display value
//     bass: 0-14 chip-native bass
//     treb: 0-14 chip-native treble
//     in: 0-3 input select
//     fg: 0-7 front gain, fv: 0-50 front volume display value
//     rg: 0-7 rear gain,  rv: 0-50 rear volume display value
//     cg: 0-7 center gain, cv: 0-50 center volume display value
//     sg: 0-7 sub gain,   sv: 0-50 sub volume display value
//     mu: 0 or 1 (muted), mc: 0 or 1 (multi-channel)
//   Heartbeat: "H\n"
//
// Pin Assignment:
//   D2  = HC-05 RX (receives from HC-05 TXD) — SoftwareSerial
//   D3  = HC-05 TX (sends to HC-05 RXD via voltage divider) — SoftwareSerial
//   D4  = R2S15902FP DATA
//   D5  = R2S15902FP CLK
//   D6  = HC-05 EN (optional, for AT mode)
//   D13 = Status LED
// ============================================================================

#include <SoftwareSerial.h>
#include "R2S15902FP.h"

// ============================================================================
// Pin Definitions
// ============================================================================
// BLE Module (labeled "HC-05" but actually HM-10/JDY-23 — uses BLE, not Classic BT)
// The module acts as a BLE-UART bridge: ESP32 connects via BLE NUS,
// and the module transparently forwards data to/from the Nano's serial port.
// Confirmed working on these pins at 38400 baud.
#define HC05_RX  2   // Arduino D2 <- BLE module TXD
#define HC05_TX  3   // Arduino D3 -> BLE module RXD (via voltage divider)
#define HC05_EN  6   // BLE module EN/KEY pin (optional, for AT mode)

// Status LED
#define STATUS_LED 13  // Built-in LED

// R2S15902FP chip pins — moved to D4/D5 because D2/D3 are now HC-05
// (defined in R2S15902FP.h: DATA=4, CLK=5)

// ============================================================================
// BLE Module Baud Rate
// ============================================================================
// Confirmed working at 38400 baud (tested with SoftwareSerial)
// This is the UART baud rate between the BLE module and the Nano,
// NOT the BLE over-the-air rate (which is handled by the BLE module internally)
#define HC05_BAUD 38400

// ============================================================================
// Objects
// ============================================================================
SoftwareSerial hc05(HC05_RX, HC05_TX);  // RX=D2, TX=D3

// ============================================================================
// State Variables (received from transmitter)
// ============================================================================
int vol = 25;
int bass = 7;
int treb = 7;
int inSel = 0;
int frontGain = 0;
int frontVol = 25;
int rearGain = 0;
int rearVol = 25;
int centerGain = 0;
int centerVol = 25;
int subGain = 0;
int subVol = 25;
bool isMuted = false;
bool isMultiChannel = false;

// ============================================================================
// Serial Input Buffer
// ============================================================================
const byte CMD_BUF_SIZE = 80;
char cmdBuffer[CMD_BUF_SIZE];
byte cmdIndex = 0;

// ============================================================================
// Volume Conversion — display value (0-50) to chip value (0-99)
// ============================================================================
static int volToChip(int displayVol) {
  if (displayVol < 0) displayVol = 0;
  if (displayVol > 50) displayVol = 50;
  return (50 - displayVol) * 99 / 50;
}

// ============================================================================
// Apply Audio State to R2S15902FP Chip
// ============================================================================
void applyAudioState() {
  int effFront  = (isMuted || vol == 0) ? 0 : frontVol;
  int effRear   = (isMuted || vol == 0) ? 0 : rearVol;
  int effCenter = (isMuted || vol == 0) ? 0 : centerVol;
  int effSub    = (isMuted || vol == 0) ? 0 : subVol;

  Slot1(inSel, 0, 0, isMultiChannel, bass, treb, 0);
  Slot2(frontGain,  volToChip(effFront),  frontGain,  volToChip(effFront));
  Slot3(rearGain,   volToChip(effRear),   rearGain,   volToChip(effRear));
  Slot4(centerGain, volToChip(effCenter),  subGain,   volToChip(effSub));
}

// ============================================================================
// Parse State Sync Command
// ============================================================================
bool parseStateSync(const char* cmd) {
  if (cmd[0] != 'S' || cmd[1] != ':') return false;
  const char* p = cmd + 2;

  int values[14];
  byte idx = 0;
  int acc = 0;
  bool negative = false;

  while (*p && idx < 14) {
    if (*p == '-') {
      negative = true;
      p++;
    } else if (*p >= '0' && *p <= '9') {
      acc = acc * 10 + (*p - '0');
      p++;
    } else if (*p == ',') {
      values[idx++] = negative ? -acc : acc;
      acc = 0;
      negative = false;
      p++;
    } else {
      p++;
    }
  }
  if (idx < 14) {
    values[idx++] = negative ? -acc : acc;
  }

  if (idx != 14) return false;

  vol        = constrain(values[0],  0, 50);
  bass       = constrain(values[1],  0, 14);
  treb       = constrain(values[2],  0, 14);
  inSel      = constrain(values[3],  0, 3);
  frontGain  = constrain(values[4],  0, 7);
  frontVol   = constrain(values[5],  0, 50);
  rearGain   = constrain(values[6],  0, 7);
  rearVol    = constrain(values[7],  0, 50);
  centerGain = constrain(values[8],  0, 7);
  centerVol  = constrain(values[9],  0, 50);
  subGain    = constrain(values[10], 0, 7);
  subVol     = constrain(values[11], 0, 50);
  isMuted    = (values[12] != 0);
  isMultiChannel = (values[13] != 0);

  return true;
}

// ============================================================================
// Process Incoming Command
// ============================================================================
void processCommand(const char* cmd) {
  if (cmd[0] == 'S' && cmd[1] == ':') {
    if (parseStateSync(cmd)) {
      applyAudioState();
      digitalWrite(STATUS_LED, HIGH);
      delay(5);
      digitalWrite(STATUS_LED, LOW);
      hc05.println("OK");
    }
  } else if (cmd[0] == 'H') {
    hc05.println("PONG");
  }
}

// ============================================================================
// Read Serial Data
// ============================================================================
void readSerialData() {
  hc05.listen();
  while (hc05.available()) {
    char c = hc05.read();
    Serial.write(c); // debug received bytes from BLE module
    if (c == '\n' || c == '\r') {
      if (cmdIndex > 0) {
        cmdBuffer[cmdIndex] = '\0';
        Serial.print(F("RX: "));
        Serial.println(cmdBuffer);
        processCommand(cmdBuffer);
        cmdIndex = 0;
      }
    } else if (cmdIndex < CMD_BUF_SIZE - 1) {
      cmdBuffer[cmdIndex++] = c;
    } else {
      cmdIndex = 0;
    }
  }
}

// ============================================================================
// Setup
// ============================================================================
void setup() {
  Serial.begin(9600);
  Serial.println(F("=== R2S15902FP Audio Receiver (Nano) ==="));

  // HC-05 Bluetooth serial at 38400 baud
  hc05.begin(HC05_BAUD);
  Serial.print(F("HC-05 serial started at "));
  Serial.println(HC05_BAUD);

  // Status LED
  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  // HC-05 EN pin (LOW = normal data mode)
  pinMode(HC05_EN, OUTPUT);
  digitalWrite(HC05_EN, LOW);

  // R2S15902FP chip control pins (DATA=D4, CLK=D5)
  pinMode(DATA, OUTPUT);
  pinMode(CLK, OUTPUT);

  // Ensure SoftwareSerial is listening for BLE UART data
  hc05.listen();

  // Power-on indication
  for (byte i = 0; i < 3; i++) {
    digitalWrite(STATUS_LED, HIGH);
    delay(100);
    digitalWrite(STATUS_LED, LOW);
    delay(100);
  }

  // Start muted for safety
  vol = 0;
  applyAudioState();

  Serial.println(F("Ready — waiting for Bluetooth commands..."));
}

// ============================================================================
// Main Loop
// ============================================================================
void loop() {
  readSerialData();

  // Debug: forward USB serial commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdIndex > 0) {
        cmdBuffer[cmdIndex] = '\0';
        Serial.print(F("Debug CMD: "));
        Serial.println(cmdBuffer);
        processCommand(cmdBuffer);
        cmdIndex = 0;
      }
    } else if (cmdIndex < CMD_BUF_SIZE - 1) {
      cmdBuffer[cmdIndex++] = c;
    }
  }
}
