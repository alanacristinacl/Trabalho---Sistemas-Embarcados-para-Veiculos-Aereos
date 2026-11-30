// Ambiente Arduino/AVR simulado no PC para rodar o YMFC-AL_Flight_controller sem hardware.
// Apenas o que o sketch usa: portas D/B, ISR de pin change, micros/delay, EEPROM, Wire (MPU-6050), analogRead.
#pragma once
#include <cstdint>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include "binary.h"
typedef uint8_t byte;
typedef bool boolean;
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define PCIE0 0
#define PCINT0 0
#define PCINT1 1
#define PCINT2 2
#define PCINT3 3
#define ISR(vector) void isr_pcint0()
#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(x) for(int _atomic_once = 1; _atomic_once; _atomic_once = 0)
using std::abs;

unsigned long micros();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
void digitalWrite(int pin, int v);
int digitalRead(int pin);
int analogRead(int pin);

// Porta D: registra o instante de cada borda dos pinos 4-7 (sinais dos ESCs).
struct PortD {
  uint8_t v = 0;
  operator uint8_t() const { return v; }
  PortD& operator|=(uint8_t m) { set(v | m); return *this; }
  PortD& operator&=(uint8_t m) { set(v & m); return *this; }
  void set(uint8_t nv);
};
extern PortD PORTD;
extern uint8_t DDRD, DDRB, PINB, PCICR, PCMSK0, TWBR;
