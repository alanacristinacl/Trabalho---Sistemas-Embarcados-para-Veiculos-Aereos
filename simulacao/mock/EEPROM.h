#pragma once
#include "Arduino.h"
struct EEPROMMock { uint8_t mem[64]; uint8_t read(int a) { return mem[a]; } void write(int a, uint8_t v) { mem[a] = v; } };
extern EEPROMMock EEPROM;
