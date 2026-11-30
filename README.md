# Trabalho – Sistemas Embarcados para Veículos Aéreos

**Grupo:**
- Alana Cristina Curvelo de Lucena – NUSP 15572452
- Maria Eduarda Silviano Brandao Marreco – NUSP 15476152
- Nathan Saraiva Rocha – NUSP 15481610

**Repositório base:** [arthurUsp/Trabalho---Sistemas-Embarcados-para-Veiculos-Aereos](https://github.com/arthurUsp/Trabalho---Sistemas-Embarcados-para-Veiculos-Aereos)

Este fork contém o controlador de voo YMFC-AL (quadricóptero com Arduino Uno + MPU-6050) com **10 alterações** que corrigem falhas do código base ou deixam o drone mais seguro. Cada alteração está marcada no código com `[ALTERACAO n]` e explicada abaixo. Todos os sketches foram compilados, e as mudanças do controlador de voo foram testadas num simulador que roda o código no PC.

---

## 1. Como o código funciona

O projeto tem três programas, usados nesta ordem:

| Sketch | Função |
|---|---|
| `YMFC-AL_setup` | Identifica os canais do rádio (centro, mínimo, máximo, inversão), encontra o giroscópio e os eixos de roll/pitch/yaw e grava tudo na EEPROM (bytes 0–35, assinatura `JMB`). |
| `YMFC-AL_esc_calibrate` | Calibra os ESCs e testa motores, vibração e os ângulos calculados, usando os dados da EEPROM. |
| `YMFC-AL_Flight_controller` | O controlador de voo. |

O controlador de voo roda um laço fixo de **4 ms (250 Hz)**. Em cada ciclo:

1. **Receptor (interrupção):** a ISR `PCINT0` mede a largura dos pulsos PWM do rádio nas entradas 8–11 (1000–2000 µs). `convert_receiver_channel()` aplica a calibração da EEPROM.
2. **IMU:** o MPU-6050 é lido por I²C (14 bytes a partir do registrador `0x3B`), com giroscópio a ±500 °/s (65,5 LSB por °/s) e acelerômetro a ±8 g.
3. **Ângulos:** o giroscópio é integrado (`0,0000611 = 1 / (250 Hz × 65,5)`). O termo com `sin(gyro_yaw · 0,000001066)` transfere roll para pitch quando o drone gira em yaw. O acelerômetro dá o ângulo absoluto pela gravidade. Um **filtro complementar** (0,9996 giroscópio + 0,0004 acelerômetro) junta os dois: o giroscópio responde rápido e o acelerômetro corrige o drift.
4. **Auto-level:** o ângulo × 15 é subtraído do comando do stick. Assim, com o stick no centro o setpoint de velocidade angular leva o drone de volta ao nível.
5. **PID:** três controladores PID (roll, pitch, yaw) controlam a velocidade angular, com saturação de ±400 no integrador e na saída.
6. **Mixer:** combina acelerador e saídas do PID nos 4 motores (configuração em X):

   | Motor | Fórmula |
   |---|---|
   | ESC 1 – frente direita (CCW) | acelerador − pitch + roll − yaw |
   | ESC 2 – trás direita (CW) | acelerador + pitch + roll + yaw |
   | ESC 3 – trás esquerda (CCW) | acelerador + pitch − roll − yaw |
   | ESC 4 – frente esquerda (CW) | acelerador − pitch − roll + yaw |

   O resultado é compensado pela tensão da bateria e limitado a 1100–2000 µs.
7. **ESCs:** os pinos 4–7 vão para nível alto ao mesmo tempo. Enquanto o pulso mais curto (≥ 1000 µs) não termina, o código aproveita o tempo para ler a IMU. Depois cada pino desce no tempo certo.

Para armar: acelerador baixo e yaw à esquerda, depois yaw no centro. Para desarmar: acelerador baixo e yaw à direita.

---

## 2. Como compilar

1. Abrir no Arduino IDE a pasta de cada sketch (ex.: `YMFC-AL_Flight_controller/YMFC-AL_Flight_controller.ino`).
2. Selecionar a placa **Arduino Uno** e clicar em **Verificar**.

> **Por que três pastas?** No repositório base os três `.ino` estavam na mesma pasta. O Arduino IDE junta todos os `.ino` de uma pasta num programa só, e a compilação falha com `redefinition of 'byte last_channel_1'`, `setup()` duplicado e outros erros. Agora cada sketch tem a sua pasta, com o mesmo nome do arquivo (alteração 0).

### Resultado da compilação

Arduino Uno (ATmega328P), core Arduino AVR 1.8.6, avr-gcc 7.3.0, com `-Wall -Wextra`. Os três sketches modificados também foram compilados no Arduino IDE 2.3.6 (placa Arduino Uno), sem erros e com exatamente os mesmos tamanhos:

| Sketch | Flash (base → modificado) | RAM (base → modificado) | Avisos |
|---|---|---|---|
| YMFC-AL_setup | 19 890 → 19 856 bytes (61%) | 515 → 515 bytes (25%) | 0 |
| YMFC-AL_esc_calibrate | 13 042 → 13 042 bytes (40%) | 1 106 → 1 114 bytes (54%) | 0 |
| YMFC-AL_Flight_controller | 12 374 → 12 680 bytes (39%) | 495 → 522 bytes (25%) | 0 |

(Limites do Uno: 32 256 bytes de flash e 2 048 bytes de RAM.)

---

## 3. Alterações e justificativas

### Alteração 0 – Um sketch por pasta (todos)
Explicada na seção 2. Sem ela, o repositório não compila no Arduino IDE.

### Alteração 1 – Parar se o giroscópio não for MPU-6050 (flight controller)
```cpp
if(eeprom_data[31] == 2 || eeprom_data[31] == 3)delay(10);      // antes
while(eeprom_data[31] == 2 || eeprom_data[31] == 3)delay(10);   // depois
```
O comentário do próprio código diz que o programa deve parar se o setup encontrou um giroscópio L3G4200D/L3GD20H (tipos 2 e 3). Esses sensores não têm acelerômetro, e as funções de leitura só leem o MPU-6050. Com `if`, o código esperava 10 ms e seguia com giroscópio e acelerômetro em zero: o auto-level ficaria "cego" e o drone poderia ser armado. Com `while`, o programa fica parado com o LED aceso.

### Alteração 2 – Leitura atômica dos canais do rádio (todos)
Os valores dos canais são `int` (2 bytes) escritos pela ISR e lidos no programa principal. O ATmega328P é de 8 bits, então lê um `int` em duas instruções. Se a interrupção ocorrer entre elas, o valor lido mistura o byte antigo com o novo. Por exemplo, na passagem de 1023 (`0x03FF`) para 1024 (`0x0400`), pode-se ler 1279 (`0x04FF`) ou 768 (`0x0300`).

- **Flight controller e esc_calibrate:** `receiver_input[]` agora é `volatile` (antes não era, então o compilador podia reaproveitar um valor antigo). Ele é copiado dentro de `ATOMIC_BLOCK(ATOMIC_RESTORESTATE)`, que desliga as interrupções só durante a cópia, por poucos ciclos.
- **Setup:** é o caso mais grave, porque `register_min_max()` **grava na EEPROM** o menor e o maior valor lidos. Uma leitura "misturada" viraria uma calibração errada permanente. Todas as leituras fora da ISR passam agora por `read_receiver(n)`.

Detalhe: no flight controller, as variáveis `volatile` do código base eram `receiver_input_channel_x`, que **não** são escritas pela ISR. A que precisava de `volatile` era `receiver_input[]`.

### Alteração 3 – Pulsos dos ESCs seguros no estouro do `micros()` (flight controller e esc_calibrate)
`micros()` é um contador de 32 bits que volta a zero a cada ~71,6 minutos. O código base calculava o **instante absoluto** em que cada pulso termina e comparava com `micros()`:
```cpp
timer_channel_1 = esc_1 + loop_timer;                 // pode estourar e virar um número pequeno
if(timer_channel_1 <= micros())PORTD &= B11101111;    // verdadeiro na hora -> pulso curto demais
```
Se o pulso começa nos últimos ~2 ms antes do estouro, a soma vira um número pequeno e o pulso termina na primeira verificação. Agora o código guarda a **largura** do pulso e compara com o **tempo decorrido**, que em aritmética sem sinal continua certo no estouro:
```cpp
timer_channel_1 = esc_1;
if(micros() - loop_timer >= timer_channel_1)PORTD &= B11101111;
```
Pelo mesmo motivo, `while(zero_timer + 4000 > micros())` virou `while(micros() - zero_timer < 4000)` no esc_calibrate. O laço de 4 ms do flight controller já usava a forma segura.

**Teste:** no simulador (seção 4), forçando o estouro em 8 fases diferentes do laço, o código base mandou aos **quatro motores, em pleno voo, um pulso de 351 µs** (abaixo de 1000 µs, ou seja, "motor desligado") em 2 das 8 fases. O código modificado não gerou nenhum pulso fora da faixa em nenhuma fase.

### Alteração 4 – Leitura dos 16 bits do MPU-6050 com ordem garantida (todos)
```cpp
acc_axis[1] = Wire.read()<<8|Wire.read();   // antes
acc_axis[1] = read_int16();                 // depois
```
Em C++ a ordem de avaliação dos dois lados do `|` **não é definida**. Se o compilador chamasse o segundo `read()` primeiro, os bytes alto e baixo seriam trocados. O avr-gcc atual chama na ordem certa, mas isso é comportamento do compilador, não garantia da linguagem. `read_int16()` lê o byte alto e depois o baixo em instruções separadas e converte para `int16_t`. Isso também mantém o sinal em placas onde `int` tem 32 bits. No simulador do PC, onde `int` tem 32 bits, o código base leu o giroscópio −50 como 65486 e começou o laço achando que o drone estava inclinado 4°. O pico do código base aos 17 s, no gráfico da seção 4, é consequência disso.

### Alteração 5 – Proteção contra NaN no modo de ângulos (esc_calibrate)
O flight controller já protegia o `asin()`, mas o modo `a` do esc_calibrate não. Com vibração, `|acc_y|` pode igualar o módulo do vetor por arredondamento, e `asin()` de um valor fora de [−1, 1] devolve NaN. Um NaN que entra no filtro complementar nunca mais sai (`NaN × 0,9996 = NaN`). Foi adicionada a mesma verificação do flight controller.

### Alteração 6 – Failsafe de perda de sinal do rádio (flight controller)
No código base, se o rádio perde o sinal (fora de alcance, bateria do controle, fio solto), a ISR para de atualizar os canais e o controlador **continua com o último comando para sempre**. Com acelerador alto, o drone vai embora.

Agora a ISR anota o instante de cada pulso. A cada ciclo, `check_failsafe()` verifica se algum canal está há mais de 250 ms sem pulso (o rádio manda um pulso a cada ~20 ms). Se estiver:
- roll, pitch e yaw vão para o centro, e o auto-level nivela o drone;
- o acelerador fica limitado a `FAILSAFE_THROTTLE` (1300 µs) para o drone descer;
- o LED acende;
- depois de `FAILSAFE_DISARM_TIME` (10 s), os motores são desligados;
- se o drone estava no chão (não armado), ele não pode ser armado sem sinal;
- se o sinal volta antes dos 10 s, o piloto retoma o controle.

Todas as contas de tempo usam a forma segura da alteração 3, e a cópia dos instantes usa `ATOMIC_BLOCK` (alteração 2). O custo é de algumas dezenas de µs por ciclo, bem dentro da folga do laço de 4 ms (o LED do pino 12 continua avisando se o laço passar de 4050 µs).

> ⚠️ **Os valores precisam ser ajustados no drone real, sempre sem hélices.** `FAILSAFE_THROTTLE` deve ficar **abaixo do acelerador de hover** daquele drone. Se ficar acima, ele sobe em vez de descer. O receptor também não pode estar configurado para continuar mandando pulsos quando perde o sinal (failsafe do próprio receptor em "hold"), senão a perda não é detectada.

**Teste:** no simulador, o rádio para de transmitir aos 25 s com o drone a 1600 µs de acelerador:

![Perda de sinal: código base x modificado](simulacao/resultados/failsafe.svg)

- **Código base:** os motores continuam em 1659 µs durante os 15 s sem sinal.
- **Código modificado:** em 0,25 s cai para 1348 µs (1300 µs mais a compensação de bateria) com o LED aceso, e aos 35,25 s os motores desligam (1000 µs). Quando o rádio volta aos 40 s, o drone continua desarmado.

### Alteração 7 – Comentários corrigidos (todos)
- `0,0000611 = 1 / (250 Hz / 65,5)` → `1 / (250 Hz × 65,5)`. A conta certa é a do código: 1/(250·65,5) = 0,0000611.
- `ACCEL_CONFIG register (1A hex)` → `(1C hex)`, que é o registrador realmente escrito.
- `Start reading @ register 43h` → `3Bh (ACCEL_XOUT_H)`. A leitura começa no acelerômetro (`0x3B`), não no giroscópio (`0x43`).
- `delay(4) // Wait 3 milliseconds` → `4 milliseconds` (setup).

### Alteração 8 – Variável de laço local no teste de vibração (esc_calibrate)
O `for` que calcula a média do vetor de aceleração usava como contador a variável global `start`, que no modo `r` guarda o estado de arme. Agora usa uma variável local, e um laço auxiliar não altera mais o estado do programa.

### Alteração 9 – Setup exige os 4 canais do rádio (setup)
`wait_for_receiver()` só dava erro se **nenhum** canal fosse válido (`if(zero == 0)`). Com 1, 2 ou 3 canais ligados, o setup seguia normalmente. Agora exige os quatro (`if(zero != 15)`).

### Alteração 10 – Chaves explícitas em `check_gyro_axes()` (setup)
No código base, o `else` sem chaves só valia para a primeira das três atribuições de eixo. O resultado era correto, porque em caso de erro o setup é abortado, mas o código enganava quem lia. As chaves deixam a intenção explícita.

---

## 4. Testes no simulador (`simulacao/`)

Sem acesso ao drone, o flight controller foi testado num simulador que compila o `.ino` **sem modificações** junto com versões simuladas do hardware (`simulacao/mock/`):

- **Rádio PWM:** pulsos a cada 20 ms nas entradas 8–11, que disparam a ISR `PCINT0` real do sketch.
- **MPU-6050:** drone nivelado e parado, com offset no giroscópio.
- **EEPROM:** preenchida como o setup deixaria.
- **"Osciloscópio" na porta D:** mede cada pulso dos 4 ESCs.

O simulador é compilado com `-m32` para que `long` tenha 32 bits como no AVR. Isso é essencial para reproduzir o estouro do `micros()`.

Roteiro: setup → arme aos 17 s → acelerador 1600 µs aos 18 s → estouro do `micros()` aos ~21 s → perda de sinal aos 25 s → sinal volta aos 40 s.

| | Código base | Código modificado |
|---|---|---|
| Pulsos fora de 1000–2100 µs com motores armados | 4 (351 µs, no estouro do `micros()`) | 0 |
| Fases do estouro com pulso inválido (8 testadas) | 2 | 0 |
| Comportamento sem sinal do rádio | mantém 1659 µs por 15 s | 1348 µs e desarma após 10 s |

Para reproduzir (Linux, com `g++-multilib`):
```bash
cd simulacao
bash rodar.sh ../YMFC-AL_Flight_controller/YMFC-AL_Flight_controller.ino resultados/codigo_modificado.csv
git show 8747c1c:YMFC-AL_Flight_controller.ino > /tmp/base.ino     # código base
bash rodar.sh /tmp/base.ino resultados/codigo_base.csv
DESLOCAMENTO_US=1500 bash rodar.sh ../YMFC-AL_Flight_controller/YMFC-AL_Flight_controller.ino /tmp/x.csv   # outra fase do estouro
python3 grafico.py resultados/codigo_base.csv resultados/codigo_modificado.csv   # gera resultados/failsafe.svg
```

**Limitações:** o simulador não reproduz a dinâmica de voo (o drone simulado não se move), nem o tempo real de execução no ATmega328P. No PC, `int` tem 32 bits (no AVR, 16), por isso a leitura atômica da alteração 2 não pode ser demonstrada aqui. Ela foi justificada pela arquitetura de 8 bits.

---

## 5. O que foi mantido de propósito

- **Ganhos do PID** (roll/pitch 1,0 / 0,01 / 12,0; yaw 4,0 / 0,02 / 0): dependem do frame, motores e hélices. Mudá-los sem testar no drone seria chute. O ajuste deve ser feito em voo, começando pelo P, depois o D e por último o I.
- **Constantes do filtro complementar (0,9996 / 0,0004) e do auto-level (× 15):** coerentes com o laço de 250 Hz. A constante de tempo do filtro fica em torno de 10 s, o que dá peso grande ao giroscópio e é adequado com as vibrações dos motores.
- **Sinal do acoplamento de yaw** (`angle_pitch -= angle_roll·sin(...)`, `angle_roll += angle_pitch·sin(...)`): conferido para a convenção do YMFC-AL (pitch positivo = nariz para cima, roll positivo = asa esquerda para cima, yaw positivo = nariz para a direita).
- **Timeout no I²C:** foi considerado, mas não adotado. Se o sensor parar de responder, um timeout faria a leitura (feita durante o pulso dos ESCs) demorar mais do que o pulso, e os motores receberiam pulsos longos (acelerador alto) a cada ciclo. Tratar isso exigiria reorganizar o laço, o que não dá para validar sem o drone.

> **Segurança:** sempre tirar as hélices ao testar qualquer um destes programas.
