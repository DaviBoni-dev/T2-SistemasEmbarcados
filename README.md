# Controle de Nível de Água com PID (ATmega328P Bare-Metal + TTS + ESP32-CAM)

Sistema embarcado de controle de nível de água em malha fechada (PID) desenvolvido em **C bare-metal** para o microcontrolador **ATmega328P** (Arduino Nano), estruturado sobre um **Escalonador Orientado a Tempo (TTS — *Time-Triggered Scheduler*)** cooperativo e integrado a um dashboard web em tempo real via **ESP32-CAM**.

---

## Principais Funcionalidades

- **Controle PID em Malha Fechada:** Malha de controle executada a cada `100 ms` (`10 Hz`) com anti-windup por banda de integração (`35 mm`), teto de integral (`220.0`) e corte suave de segurança acima do setpoint.
- **Escalonador TTS Cooperativo:** Substitui o *super-loop* tradicional por tarefas periódicas sincronizadas pelo tick de `1 ms` do `Timer0`, com modo `SLEEP_MODE_IDLE` e leitura não-bloqueante do sensor ultrassônico.
- **Filtragem de Sinal em Cascata:** Combina filtro de **mediana de 3 amostras** (elimina picos falsos causados por respingos) com **média móvel de 5 amostras** (suaviza marolas na superfície).
- **Segurança Redundante contra Transbordamento:**
  - Limite máximo por software (`13,9 cm`).
  - Sensor analógico de nível no topo do tanque (`A0`, lido via ADC bare-metal) que interrompe a bomba imediatamente e exibe alerta crítico no LCD (`!! TRANSBORDO !!`).
  - Proteção contra falha do sensor ultrassônico (`5` leituras inválidas seguidas zeram o PWM).
- **Interface Local (IHM):** Display LCD 16x2 em modo 4 bits exibindo nível atual, setpoint, PWM e erro dinâmico (`E:+/- X.X`), com menu interativo navegado por encoder rotativo **KY-040** (leitura em quadratura e debounce de botão na interrupção de `1 ms`).
- **Perturbação Controlada:** Servo motor contínuo 360° **MG995** (PWM 50 Hz no `Timer1`) acionado remotamente para elevar ou abaixar a mangueira de saída do tanque.
- **Supervisório Web (ESP32-CAM):** Interface em tempo real para visualização gráfica do nível/setpoint, ajuste remoto de `Kp`, `Ki`, `Kd`, alteração de setpoint e controle do servo.

---

## Arquitetura de Hardware

Para evitar quedas de tensão no sensor ultrassônico e reinícios por ruído indutivo da bomba, o circuito é dividido fisicamente em **duas protoboards** com barramento `GND` comum:

1. **Protoboard 1 (Controle e Interface):** Arduino Nano (ATmega328P), LCD 16x2, Encoder KY-040, HC-SR04, Sensor Analógico de Transbordamento e divisor de tensão da UART.
2. **Protoboard 2 (Potência e IoT):** Fontes externas de `5V` e `12V`, capacitor eletrolítico de `1000 µF / 25V` (com cerâmico de `100 nF` em paralelo) entre `+5V` e `GND`, ESP32-CAM, Servo MG995 e estágio de potência da bomba 12V com MOSFET **IRFZ44N**.

### Tabela de Pinagem (ATmega328P / Arduino Nano)

| Pino Arduino | Registrador AVR | Periférico / Função | Observação |
| :---: | :---: | :--- | :--- |
| `D0` | `PD0` (RX) | UART RX (ESP32-CAM `GPIO15`) | Desconectar durante upload USB |
| `D1` | `PD1` (TX) | UART TX (ESP32-CAM `GPIO14`) | Usar divisor de tensão (`5V -> 3,3V`) |
| `D2` | `PD2` (`INT0`) | HC-SR04 `ECHO` | Interrupção externa em ambas as bordas |
| `D3` | `PD3` | Encoder KY-040 `CLK` | Pull-up interno + leitura no `Timer0` |
| `D4`–`D7` | `PD4`–`PD7` | LCD 16x2 `D4`–`D7` | Barramento de dados (modo 4 bits) |
| `D8` | `PB0` | LCD 16x2 `RS` | Seleção de registro/dado |
| `D9` | `PB1` (`OC1A`) | Servo MG995 (Sinal PWM) | `Timer1` — 50 Hz (`0,5 µs/tick`) |
| `D10` | `PB2` | LCD 16x2 `EN` | Pulso de habilitação do LCD |
| `D11` | `PB3` (`OC2A`) | Bomba 12V (Gate do IRFZ44N) | `Timer2` — Fast PWM (`~976 Hz`) |
| `D12` | `PB4` | HC-SR04 `TRIG` | Pulso de `10 µs` |
| `A0` | `PC0` (`ADC0`) | Sensor Analógico de Topo (`S`) | Corte de transbordamento (`ADC >= 200`) |
| `A1` | `PC1` | Encoder KY-040 `DT` | Pull-up interno + leitura no `Timer0` |
| `A2` | `PC2` | Encoder KY-040 `SW` | Botão de menu (ativo em `LOW`) |

---

## Arquitetura de Software (Escalonador TTS)

O `Timer0` gera uma interrupção determinística a cada `1 ms` (`OCR0A = 249`, prescaler `64`), responsável por incrementar o relógio do sistema, amostrar o encoder em quadratura e decrementar os contadores do escalonador. O disparo e a leitura do HC-SR04 são separados por uma defasagem de fase (*offset*) de `35 ms`, eliminando qualquer espera bloqueante.

| Tarefa | Período | Offset | Descrição |
| :--- | :---: | :---: | :--- |
| `tarefa_ultrassonico_disparar` | `100 ms` | `0 ms` | Emite o pulso `TRIG` de `10 µs` no HC-SR04 |
| `tarefa_uart_e_servo` | `10 ms` | `1 ms` | Processa comandos da UART e encerra o passo do servo no tempo certo |
| `tarefa_encoder` | `20 ms` | `2 ms` | Consome cliques/botão do KY-040 e atualiza o menu no LCD |
| `tarefa_seguranca_transbordo` | `50 ms` | `5 ms` | Lê o ADC em `A0`, corta a bomba se molhar e atualiza o alerta no LCD |
| `tarefa_controle_pid` | `100 ms` | `35 ms` | Aplica mediana + média móvel, calcula o PID e atualiza `OCR2A` |
| `tarefa_telemetria_e_lcd` | `200 ms` | `40 ms` | Envia telemetria ao ESP32-CAM e atualiza a tela principal do LCD |

### Parâmetros Padrão do PID

- **`Kp = 7.0`** | **`Ki = 0.6`** | **`Kd = 2.5`**
- **Setpoint inicial:** `8,5 cm` (`85 mm`)
- **Faixa útil de PWM:** `90` a `255` (abaixo de `5.0` na saída calculada, a bomba é desligada)

---

## Protocolo de Comunicação UART (`9600 bps`)

- **Telemetria (ATmega328P $\rightarrow$ ESP32-CAM):**
  ```text
  D,<Kp>,<Ki>,<Kd>,<Nivel_cm>,<Setpoint_cm>,<PWM>\n
  ```
- **Comandos (ESP32-CAM $\rightarrow$ ATmega328P):**
  - Ajustar ganhos PID: `K,<Kp>,<Ki>,<Kd>\n`
  - Ajustar setpoint: `SP,<valor_cm>\n`
  - Controlar servo: `SV,U\n` (elevar), `SV,D\n` (abaixar), `SV,0\n` (parar)

---

## Instruções de Gravação e Uso

1. **Gravação do ATmega328P:**
   - **Desconecte os fios dos pinos `D0` e `D1`** antes de conectar o cabo USB para evitar conflito com o ESP32-CAM.
   - Compile e faça o upload do firmware (`final_tts.ino`) selecionando a placa **Arduino Nano (ATmega328P)**.
   - Desconecte o cabo USB e reconecte `D0` e `D1`.
2. **Alimentação da Bancada:**
   - Não utilize a porta USB do computador para alimentar o sistema completo em operação (a queda de tensão prejudica o HC-SR04 e o servo).
   - Ligue as fontes externas de **`5V`** (controle, ESP32-CAM e servo) e **`12V`** (bomba), verificando se os `GND`s estão interligados.
3. **Operação Local (Encoder + LCD):**
   - Na tela principal (`MENU_RUN`), o LCD mostra `N:` (nível), `SP:` (setpoint), `PWM:` e `E:` (erro).
   - Pressione o botão do encoder (`SW`) para alternar entre `MENU_RUN` $\rightarrow$ `EDIT SETPOINT` $\rightarrow$ `EDIT GANHO Kp` $\rightarrow$ `EDIT GANHO Ki` $\rightarrow$ `EDIT GANHO Kd`.
   - Gire o eixo para ajustar o parâmetro selecionado.
4. **Operação Remota (Dashboard Web):**
   - Conecte-se à rede do ESP32-CAM e acesse o endereço IP exibido no monitor serial para monitorar o gráfico em tempo real, enviar novos ganhos/setpoint e movimentar a mangueira de saída.