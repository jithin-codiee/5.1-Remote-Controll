#include <Arduino.h>

#define DATA 4 // pin DATA — moved to D4 (D2/D3 used by BLE SoftwareSerial)
#define CLK  5 // pin CLK  — moved to D5 (D2/D3 used by BLE SoftwareSerial)

void Slot1(int in, int out_gain, int att, bool R_L_in, int bass, int treb, int in_gain);
          // input selector (0-3), REC-Output Gain Control (0-3), ADC Input ATT (0-3),
          // bass (0=+14dB, 7=0dB, 14=-14dB), treble (0=+14dB, 7=0dB, 14=-14dB),
          // Input Gain (0-7)
void Slot2(int gain0, int vol0, int gain1, int vol1); // gain0 (0-7), volume0 (0-99), gain1 (0-7), volume1 (0-99)
void Slot3(int gain2, int vol2, int gain3, int vol3); // gain2 (0-7), volume2 (0-99), gain3 (0-7), volume3 (0-99)
void Slot4(int gain4, int vol4, int gain5, int vol5); // gain4 (0-7), volume4 (0-99), gain5 (0-7), volume5 (0-99)
