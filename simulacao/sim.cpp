// Simulador do YMFC-AL_Flight_controller no PC (sem hardware).
//
// O sketch roda sem alteracoes contra:
//  - um radio PWM simulado (pulsos de 1000-2000 us a cada 20 ms nas entradas 8-11, gerando a interrupcao PCINT0);
//  - um MPU-6050 simulado (drone nivelado e parado);
//  - um "osciloscopio" na porta D que mede a largura de cada pulso enviado aos ESCs (pinos 4-7).
//
// Roteiro (tempo simulado):
//   0-16 s  setup do controlador (espera, calibracao do giroscopio, espera do radio)
//   16 s    yaw para a esquerda com acelerador baixo (passo 1 do arme)
//   17 s    yaw no centro -> motores armados (start = 2)
//   18 s    acelerador em 1600 us ("voando")
//   ~21 s   micros() estoura (passa de 4294967295 para 0); DESLOCAMENTO_US muda a fase do estouro (padrao 1000 us)
//   25 s    o radio para de mandar sinal (perda de sinal)
//   40 s    o radio volta, com acelerador baixo
//   45 s    fim
//
// Compilado com -m32 para que "long" tenha 32 bits, como no AVR (essencial para o estouro do micros()).
// Diferenca que sobra: no PC "int" tem 32 bits (no AVR, 16). Por isso, no codigo base, "Wire.read()<<8|Wire.read()"
// le o giroscopio -50 como 65486 - o mesmo erro de uma placa de 32 bits (ESP32, Due); read_int16() corrige.
//
// Uso: ./rodar.sh caminho/YMFC-AL_Flight_controller.ino saida.csv   (resumo no stderr)

#include "mock/Arduino.h"
#include "mock/EEPROM.h"
#include "mock/Wire.h"

// Globais do sketch que o simulador observa (existem no codigo base e no modificado).
extern int start, esc_1, esc_2, esc_3, esc_4;
void setup();
void loop();
void isr_pcint0();

PortD PORTD;
uint8_t DDRD, DDRB, PINB, PCICR, PCMSK0, TWBR;
EEPROMMock EEPROM;
WireMock Wire;

static const uint64_t S = 1000000ULL;              // 1 s em us
static uint64_t t_us = 0;                          // tempo simulado desde o reset
static uint32_t micros_offset = 0;                 // micros() = t_us + offset (para forcar o estouro)
static bool in_isr = false;
static int led = 0;

// ---------------- radio simulado ----------------
static bool radio_on = true;
static int rc[5] = {0, 1500, 1500, 1000, 1500};    // entradas 8..11: roll, pitch, acelerador, yaw (us)

static void script() {                             // comandos do piloto ao longo do tempo
  if (t_us >= 16 * S && t_us < 17 * S) rc[4] = 1000;               // yaw esquerda (arme passo 1)
  if (t_us >= 17 * S) rc[4] = 1500;                                // yaw centro (arme passo 2)
  if (t_us >= 18 * S && t_us < 25 * S) rc[3] = 1600;               // acelerador de voo
  radio_on = !(t_us >= 25 * S && t_us < 40 * S);                   // perda de sinal entre 25 e 40 s
  if (t_us >= 40 * S) rc[3] = 1000;                                // radio volta com acelerador baixo
}

static void radio_update() {
  uint8_t want = 0;
  if (radio_on) {
    uint64_t f = t_us % 20000;                     // quadro de 20 ms
    for (int ch = 1; ch <= 4; ch++) if (f < (uint64_t)rc[ch]) want |= 1 << (ch - 1);
  }
  if (want != PINB) {                              // mudou algum pino: dispara a interrupcao PCINT0
    PINB = want;
    if (!in_isr) { in_isr = true; isr_pcint0(); in_isr = false; }
  }
}

static uint64_t rise[4];
static void check_stuck_pulse();
static void advance(uint64_t us) { while (us--) { t_us++; script(); radio_update(); check_stuck_pulse(); } }

unsigned long micros() { advance(1); return (uint32_t)(t_us + micros_offset); }
void delay(unsigned long ms) { advance(ms * 1000ULL); }
void delayMicroseconds(unsigned int us) { advance(us); }
void digitalWrite(int pin, int v) { if (pin == 12) led = v; }
int digitalRead(int pin) { return pin == 12 ? led : 0; }
int analogRead(int) { return 836; }               // bateria ~11,1 V (3S)

// ---------------- MPU-6050 simulado: nivelado e parado ----------------
static void put16(uint8_t* b, int v) { int16_t s = v; b[0] = (uint16_t)s >> 8; b[1] = s & 0xFF; }
int WireMock::requestFrom(int, int count) {
  n = pos = 0;
  if (reg == 0x3B && count == 14) {
    put16(buf + 0, 0); put16(buf + 2, 0); put16(buf + 4, 4096);      // acel: 1 g no eixo Z
    put16(buf + 6, 0);                                               // temperatura
    put16(buf + 8, -50); put16(buf + 10, 30); put16(buf + 12, 12);   // giro: so o offset (bias)
    n = 14;
  } else if (reg == 0x1B && count == 1) { buf[0] = 0x08; n = 1; }    // GYRO_CONFIG = 500 dps
  advance(350);                                                      // tempo da transferencia I2C a 400 kHz
  return n;
}

// ---------------- "osciloscopio" nos pinos dos ESCs ----------------
static long last_width[4];
// Pulso de ESC preso em nivel alto por mais de 3 ms: o ESC deixa de receber um sinal valido. Encerra a simulacao.
static void check_stuck_pulse() {
  for (int k = 0; k < 4; k++) {
    if ((PORTD.v & (1 << (4 + k))) && t_us - rise[k] > 3000) {
      fprintf(stderr, "PULSO PRESO: saida do ESC %d em nivel alto desde t = %.6f s (micros() = %lu) -> simulacao encerrada\n",
              k + 1, rise[k] / 1e6, (unsigned long)(uint32_t)(rise[k] + micros_offset));
      exit(2);
    }
  }
}
static long armed_pulses = 0, glitch_pulses = 0, glitch_min = 100000;
void PortD::set(uint8_t nv) {
  for (int k = 0; k < 4; k++) {
    uint8_t m = 1 << (4 + k);
    if (!(v & m) && (nv & m)) rise[k] = t_us;
    if ((v & m) && !(nv & m)) {
      long w = (long)(t_us - rise[k]);
      last_width[k] = w;
      if (start == 2) {                            // com os motores armados todo pulso deve ter 1100-2000 us
        armed_pulses++;
        if (w < 1000 || w > 2100) { glitch_pulses++; if (w < glitch_min) glitch_min = w; }
      }
    }
  }
  v = nv;
}

int main() {
  // EEPROM como o YMFC-AL_setup deixaria: centro 1500, max 2000, min 1000; canais 1-4 diretos; eixos 1-3; MPU-6050 em 0x68.
  for (int ch = 0; ch < 4; ch++) {
    EEPROM.mem[ch * 2] = 1500 & 0xFF;  EEPROM.mem[ch * 2 + 1] = 1500 >> 8;
    EEPROM.mem[8 + ch * 2] = 2000 & 0xFF;  EEPROM.mem[9 + ch * 2] = 2000 >> 8;
    EEPROM.mem[16 + ch * 2] = 1000 & 0xFF; EEPROM.mem[17 + ch * 2] = 1000 >> 8;
    EEPROM.mem[24 + ch] = ch + 1;
  }
  EEPROM.mem[28] = 1; EEPROM.mem[29] = 2; EEPROM.mem[30] = 3;
  EEPROM.mem[31] = 1; EEPROM.mem[32] = 0x68;
  EEPROM.mem[33] = 'J'; EEPROM.mem[34] = 'M'; EEPROM.mem[35] = 'B';

  // micros() estoura em t = 21 s (+ deslocamento opcional em us, para variar a fase do estouro em relacao ao loop)
  const char* shift = getenv("DESLOCAMENTO_US");
  micros_offset = (uint32_t)(4294967296ULL - 21 * S - (shift ? atoll(shift) : 1000));

  printf("t_s,radio,acelerador_radio,start,led,esc1_us,esc2_us,esc3_us,esc4_us\n");
  setup();
  uint64_t next_print = 0;
  while (t_us < 45 * S) {
    loop();
    if (t_us >= next_print) {
      printf("%.2f,%d,%d,%d,%d,%ld,%ld,%ld,%ld\n", t_us / 1e6, radio_on, rc[3], start, led,
             last_width[0], last_width[1], last_width[2], last_width[3]);
      next_print = t_us + 100000;                  // uma linha a cada 100 ms
    }
  }
  fprintf(stderr, "pulsos com motores armados: %ld | pulsos fora de 1000-2100 us: %ld", armed_pulses, glitch_pulses);
  if (glitch_pulses) fprintf(stderr, " (menor: %ld us)", glitch_min);
  fprintf(stderr, "\n");
  return 0;
}
