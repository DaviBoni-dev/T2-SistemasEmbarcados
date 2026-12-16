/**
 * @file controle_reservatorio_tts.ino
 * @brief Sistema Embarcado de Controle PID de Nível de Água em Bare-Metal (ATmega328P)
 *
 * Arquitetura:
 *  - Escalonador Cooperativo Orientado a Tempo (TTS) com tick de 1 ms (Timer0) e SLEEP_MODE_IDLE.
 *  - Sensoriamento ultrassônico HC-SR04 não-bloqueante via interrupção externa INT0 (PD2/D2).
 *  - Filtragem digital em cascata: mediana de 3 amostras (respingos) + média móvel de 5 (marolas).
 *  - Controlador PID discreto (10 Hz) com integração condicional (anti-windup) e zona morta.
 *  - Atuação da bomba 12 V por PWM em hardware via Timer2 (PB3/D11 -> MOSFET IRFZ44N).
 *  - Perturbação controlada via servomotor 360° MG995 em Timer1 50 Hz (PB1/D9).
 *  - Segurança redundante contra transbordamento via ADC0 (PC0/A0).
 *  - Interface local: LCD 16x2 (4 bits) e encoder rotativo KY-040 decodificado em quadratura.
 *  - Supervisão remota: UART 9600 bps (PD0/PD1) conectada ao ESP32-CAM.
 */

#define F_CPU 16000000UL
#include <avr/io.h>         // Registradores de I/O, Timers, ADC, UART e Interrupções do AVR
#include <avr/interrupt.h>  // Macros ISR() e controle global de interrupções (sei/cli)
#include <avr/sleep.h>      // Modos de economia de energia da CPU (SLEEP_MODE_IDLE)
#include <util/delay.h>     // Atrasos curtos calibrados (_delay_us / _delay_ms)
#include <util/atomic.h>    // Blocos atômicos para leitura segura de variáveis multibyte de ISRs
#include <stdint.h>         // Tipos inteiros de largura fixa (uint8_t, uint16_t, uint32_t)
#include <stdlib.h>         // Conversão ASCII para float (atof)
#include <string.h>         // Manipulação de strings (strncpy, strtok)

// =========================================================
// GEOMETRIA DO TANQUE E FILTRAGEM (em milímetros)
// =========================================================
#define TANQUE_DIST_FUNDO_MM    189   // Distância calibrada do HC-SR04 até o fundo seco (mm)
#define NIVEL_MAX_SEGURO_MM     139   // Teto de segurança: 13,9 cm (5,0 cm abaixo do sensor)
#define DIST_MIN_VALIDA_MM      20    // Zona cega mínima do HC-SR04 (2,0 cm)
#define DIST_MAX_VALIDA_MM      400   // Distância máxima aceita como eco válido (40,0 cm)
#define FILTRO_TAM              5     // Tamanho da janela da média móvel
#define MAX_FALHAS_SENSOR       5     // Nº de leituras inválidas seguidas antes de desligar a bomba

// =========================================================
// PARÂMETROS DO CONTROLADOR PID DISCRETO
// =========================================================
#define DT_CONTROLE_S           0.1f  // Período de amostragem fixo: 100 ms (10 Hz)
#define BANDA_INTEGRAL_MM       35.0f // Ação integral atua apenas quando |erro| < 3,5 cm
#define PWM_MIN_OPERACAO        90    // Duty cycle mínimo para bomba RS-385 vencer a coluna d'água
#define PWM_MAX                 255   // Duty cycle máximo (8 bits = 100%)
#define INTEGRAL_MAX            220.0f // Limite superior do acumulador integral (anti-windup)
#define INTEGRAL_MIN            0.0f   // Limite inferior do acumulador integral

// =========================================================
// SERVOMOTOR 360° MG995 (Timer1 em PB1 / D9, 0,5 us/tick)
// =========================================================
#define SERVO_PWM_PARAR         3000  // 3000 * 0,5 us = 1500 us (pulso neutro: freia o motor)
#define SERVO_PWM_SUBIR         2650  // 1325 us: gira no sentido de elevar a mangueira
#define SERVO_PWM_DESCER        3350  // 1675 us: gira no sentido de abaixar a mangueira
#define SERVO_TEMPO_PASSO_MS    400   // Duração de cada pulso de movimento remoto (ms)

// =========================================================
// MAPEAMENTO DE PINOS (LCD, ENCODER E SENSOR ANALÓGICO)
// =========================================================
#define LCD_RS_PIN              PB0   // Pino D8: Register Select (0 = comando, 1 = caractere)
#define LCD_EN_PIN              PB2   // Pino D10: Enable (borda de descida valida o nibble)
// Barramento de dados do LCD (D4..D7) ligado diretamente em PD4..PD7 (pinos D4..D7)

#define ENC_CLK_PIN             PD3   // Pino D3: Canal A (CLK) do encoder KY-040
#define ENC_DT_PIN              PC1   // Pino A1: Canal B (DT) do encoder KY-040
#define ENC_SW_PIN              PC2   // Pino A2: Botão push-button (SW, ativo em nível LOW)

#define CANAL_SENSOR_TOPO       0     // Pino A0 (PC0 / ADC0): sensor analógico de transbordamento
#define LIMIAR_TRANSBORDO_ADC   200   // Seco ~0; contato com água eleva leitura acima de 200 (~1 V)

// =========================================================
// ESTRUTURA DO ESCALONADOR TTS (TIME-TRIGGERED SCHEDULER)
// =========================================================
#define TTS_MAX_TAREFAS         8     // Capacidade máxima da tabela de tarefas

typedef struct {
    void (*funcao)(void);   // Ponteiro para a função da tarefa periódica ou única
    uint16_t atraso_ms;     // Contagem regressiva (em ms) até a próxima execução
    uint16_t periodo_ms;    // Intervalo de repetição em ms (0 = tarefa única / one-shot)
    uint8_t  executar;      // Semáforo/contador de execuções pendentes
} TarefaTTS;

static volatile TarefaTTS tts_tarefas[TTS_MAX_TAREFAS];
static uint8_t tts_qtd_tarefas = 0;

// =========================================================
// VARIÁVEIS DE CONTROLE E ESTADO GLOBAL
// =========================================================
// Parâmetros ajustáveis em tempo real pelo encoder ou via interface web (ESP32-CAM)
static uint16_t setpoint_mm = 85;     // Alvo inicial: 8,5 cm (85 mm)
static float    kp = 7.0f;            // Ganho proporcional
static float    ki = 0.6f;            // Ganho integral
static float    kd = 2.5f;            // Ganho derivativo

// Variáveis compartilhadas com as rotinas de interrupção (volatile impede otimização indevida)
volatile uint32_t ms_count = 0;         // Relógio monotônico em milissegundos (Timer0)
volatile uint32_t echo_inicio = 0;      // Timestamp (us) da borda de subida do ECHO
volatile uint32_t echo_duracao_us = 0;  // Largura total do pulso ECHO (us)
volatile uint8_t  leitura_pronta = 0;   // Flag indicando novo eco capturado pela INT0

// Controle de movimento temporizado do servomotor
static uint8_t  servo_ativo = 0;        // 1 = servo em movimento; 0 = parado
static uint32_t servo_fim_ms = 0;       // Instante (ms) em que o servo deve frear

// Tabela de transição de estados em quadratura para o encoder KY-040
// Índice formado por: (estado_anterior << 2) | estado_atual
static const int8_t qtab[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};
static volatile uint8_t enc_prev = 0;     // Último estado de 2 bits (CLK|DT)
static volatile int8_t  enc_acc = 0;      // Acumulador de sub-passos da quadratura
static volatile int8_t  enc_delta = 0;    // Saldo de cliques acumulados para consumo
static volatile uint8_t btn_evento = 0;   // Flag de clique válido após debounce
static volatile uint8_t btn_debounce = 0; // Contador de estabilidade do botão (ms)
static volatile uint8_t btn_travado = 0;  // Trava para evitar múltiplos disparos ao segurar

// Buffer de recepção serial UART (ESP32-CAM -> ATmega328P)
#define RX_BUF_TAM 64
static volatile char    uart_rx_buf[RX_BUF_TAM];
static volatile uint8_t uart_rx_idx = 0;
static volatile uint8_t uart_linha_pronta = 0;

// Estado do filtro de média móvel
static uint16_t filtro_buf[FILTRO_TAM] = {0};
static uint32_t filtro_soma = 0;
static uint8_t  filtro_idx = 0;
static uint8_t  filtro_qtd = 0;

// Estado interno do PID, proteções e interface LCD
static float    integral_acumulada = 0.0f;
static uint8_t  alerta_transbordo = 0;
static uint8_t  falhas_seguidas = 0;
static uint16_t ultimo_nivel_mm = 0;
static uint8_t  ultimo_pwm = 0;

typedef enum {
    MENU_RUN = 0, // Tela principal de operação (Nível, Setpoint, PWM e Erro)
    MENU_SP,      // Tela de ajuste local do Setpoint
    MENU_KP,      // Tela de ajuste local de Kp
    MENU_KI,      // Tela de ajuste local de Ki
    MENU_KD       // Tela de ajuste local de Kd
} MenuModo;

static MenuModo menu_modo = MENU_RUN;

// =========================================================
// NÚCLEO DO ESCALONADOR TTS (TIME-TRIGGERED SCHEDULER)
// =========================================================

/**
 * @brief Limpa a tabela de tarefas e configura o modo de repouso SLEEP_MODE_IDLE.
 * Em SLEEP_MODE_IDLE, apenas o clock da CPU para; Timers, UART, ADC e INT0 seguem ativos.
 */
static void tts_init(void) {
    for (uint8_t i = 0; i < TTS_MAX_TAREFAS; i++) {
        tts_tarefas[i].funcao     = NULL;
        tts_tarefas[i].atraso_ms  = 0;
        tts_tarefas[i].periodo_ms = 0;
        tts_tarefas[i].executar   = 0;
    }
    tts_qtd_tarefas = 0;
    set_sleep_mode(SLEEP_MODE_IDLE);
}

/**
 * @brief Registra uma tarefa na tabela do escalonador.
 * @param funcao            Ponteiro da função a ser executada.
 * @param atraso_inicial_ms Offset inicial (em ms) para escalonar fases entre tarefas.
 * @param periodo_ms        Período de repetição em ms (0 para execução única).
 * @return 1 se registrada com sucesso, 0 se a tabela estiver cheia.
 */
static uint8_t tts_adicionar_tarefa(void (*funcao)(void), uint16_t atraso_inicial_ms, uint16_t periodo_ms) {
    if (tts_qtd_tarefas >= TTS_MAX_TAREFAS) return 0;

    uint8_t idx = tts_qtd_tarefas++;
    tts_tarefas[idx].funcao     = funcao;
    tts_tarefas[idx].atraso_ms  = atraso_inicial_ms;
    tts_tarefas[idx].periodo_ms = periodo_ms;
    tts_tarefas[idx].executar   = 0;
    return 1;
}

/**
 * @brief Atualiza os temporizadores de todas as tarefas (chamada a cada 1 ms na ISR do Timer0).
 */
static inline void tts_tick_isr(void) {
    for (uint8_t i = 0; i < tts_qtd_tarefas; i++) {
        if (tts_tarefas[i].funcao != NULL) {
            if (tts_tarefas[i].atraso_ms == 0) {
                tts_tarefas[i].executar++;
                if (tts_tarefas[i].periodo_ms > 0) {
                    tts_tarefas[i].atraso_ms = tts_tarefas[i].periodo_ms - 1;
                }
            } else {
                tts_tarefas[i].atraso_ms--;
            }
        }
    }
}

/**
 * @brief Despacha cooperativamente as tarefas pendentes no loop principal.
 * Coloca a CPU em Idle caso nenhuma tarefa esteja pronta naquele milissegundo.
 */
static void tts_despachar(void) {
    uint8_t executou_alguma = 0;

    for (uint8_t i = 0; i < tts_qtd_tarefas; i++) {
        uint8_t pendente = 0;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            if (tts_tarefas[i].executar > 0) {
                tts_tarefas[i].executar--;
                pendente = 1;
            }
        }

        if (pendente) {
            executou_alguma = 1;
            tts_tarefas[i].funcao();

            // Remove automaticamente tarefas únicas (one-shot) após execução
            if (tts_tarefas[i].periodo_ms == 0) {
                ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                    tts_tarefas[i].funcao = NULL;
                }
            }
        }
    }

    if (!executou_alguma) {
        sleep_mode(); // Aguarda a próxima interrupção economizando energia
    }
}

// =========================================================
// TEMPORIZAÇÃO DE ALTA RESOLUÇÃO E INTERRUPÇÕES (ISRs)
// =========================================================

/**
 * @brief Retorna o tempo decorrido em microssegundos com resolução de 4 us.
 * Combina ms_count (1 ms) com o contador instantâneo TCNT0 (prescaler 64 -> 4 us/tick).
 */
static inline uint32_t micros_atual(void) {
    uint32_t m = ms_count;
    uint8_t t = TCNT0;
    // Se ocorreu comparação pendente antes de atualizar ms_count, compensa +1 ms
    if ((TIFR0 & (1 << OCF0A)) && (t < 249)) {
        m++;
    }
    return (m * 1000UL) + ((uint32_t)t * 4UL);
}

/**
 * @brief ISR do Timer0 (dispara exatamente a cada 1 ms).
 * Responsável pelo tick do TTS, decodificação em quadratura do encoder e debounce do botão.
 */
ISR(TIMER0_COMPA_vect) {
    ms_count++;

    // 1. Atualiza base de tempo do escalonador TTS
    tts_tick_isr();

    // 2. Leitura em quadratura do encoder rotativo (CLK = PD3, DT = PC1)
    uint8_t curr = (((PIND & (1 << ENC_CLK_PIN)) ? 1 : 0) << 1) |
                   ((PINC & (1 << ENC_DT_PIN))  ? 1 : 0);
    int8_t mov = qtab[(enc_prev << 2) | curr];
    enc_prev = curr;

    if (mov != 0) {
        enc_acc += mov;
        if (enc_acc >= 2) {
            enc_delta++;
            enc_acc = 0;
        } else if (enc_acc <= -2) {
            enc_delta--;
            enc_acc = 0;
        }
    }

    // 3. Debounce de 30 ms do botão SW (PC2, ativo em LOW)
    if (!(PINC & (1 << ENC_SW_PIN))) {
        if (!btn_travado) {
            if (++btn_debounce >= 30) {
                btn_evento = 1;
                btn_travado = 1;
            }
        }
    } else {
        btn_debounce = 0;
        btn_travado = 0;
    }
}

/**
 * @brief ISR da Interrupção Externa INT0 (PD2 / D2 - pino ECHO do HC-SR04).
 * Mede a largura do pulso de eco sem bloquear o microcontrolador.
 */
ISR(INT0_vect) {
    if (PIND & (1 << PD2)) {
        echo_inicio = micros_atual();                    // Borda de subida: inicia contagem
    } else {
        echo_duracao_us = micros_atual() - echo_inicio;  // Borda de descida: calcula duração
        leitura_pronta = 1;
    }
}

/**
 * @brief ISR de recepção serial UART (ESP32-CAM -> ATmega328P).
 * Armazena bytes recebidos até encontrar '\n', sinalizando comando completo.
 */
ISR(USART_RX_vect) {
    char c = UDR0; // Leitura obrigatória de UDR0 limpa a flag RXC0
    if (uart_linha_pronta) return;

    if (c == '\n') {
        uart_rx_buf[uart_rx_idx] = '\0';
        uart_rx_idx = 0;
        uart_linha_pronta = 1;
    } else if (c != '\r') {
        if (uart_rx_idx < RX_BUF_TAM - 1) {
            uart_rx_buf[uart_rx_idx++] = c;
        } else {
            uart_rx_idx = 0; // Descarta comando se exceder o tamanho do buffer
        }
    }
}

/**
 * @brief Leitura atômica de ms_count (evita corrupção de 32 bits em arquitetura 8 bits).
 */
uint32_t millis_seguro(void) {
    uint32_t m;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        m = ms_count;
    }
    return m;
}

// =========================================================
// DRIVER DO SERVO 360° MG995 (TIMER1 - PB1 / D9)
// =========================================================

/**
 * @brief Configura o Timer1 em Fast PWM (Modo 14, topo em ICR1) para 50 Hz (20 ms).
 * Clock 16 MHz / prescaler 8 = 2 MHz -> cada tick equivale a 0,5 us.
 */
static void servo_init(void) {
    DDRB |= (1 << PB1);                                 // PB1 (D9 / OC1A) como saída
    TCCR1A = (1 << COM1A1) | (1 << WGM11);              // Saída não-invertida em OC1A
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11); // Modo 14 + Prescaler 8
    ICR1   = 39999;                                     // 40.000 ticks * 0,5 us = 20 ms
    OCR1A  = SERVO_PWM_PARAR;                           // Inicia em pulso neutro (1500 us)
}

static void servo_parar(void) {
    OCR1A = SERVO_PWM_PARAR;
    servo_ativo = 0;
}

static void servo_mover_passo(uint16_t pwm_ticks, uint16_t duracao_ms) {
    OCR1A = pwm_ticks;
    servo_fim_ms = millis_seguro() + duracao_ms;
    servo_ativo = 1;
}

static void servo_atualizar(void) {
    if (servo_ativo && ((int32_t)(millis_seguro() - servo_fim_ms) >= 0)) {
        servo_parar();
    }
}

// =========================================================
// DRIVER DO DISPLAY LCD 16x2 (MODO 4 BITS)
// =========================================================

static void lcd_pulse_en(void) {
    PORTB |= (1 << LCD_EN_PIN);
    _delay_us(1);
    PORTB &= ~(1 << LCD_EN_PIN);
    _delay_us(50);
}

static void lcd_send_nibble(uint8_t nibble_high) {
    PORTD = (PORTD & 0x0F) | (nibble_high & 0xF0);
    lcd_pulse_en();
}

static void lcd_cmd(uint8_t cmd) {
    PORTB &= ~(1 << LCD_RS_PIN); // RS = 0 (modo comando)
    lcd_send_nibble(cmd & 0xF0);
    lcd_send_nibble((cmd << 4) & 0xF0);
    if (cmd == 0x01 || cmd == 0x02) _delay_ms(2); // Clear/Home exigem >1,52 ms
}

static void lcd_data(char c) {
    PORTB |= (1 << LCD_RS_PIN);  // RS = 1 (modo dados/caractere)
    lcd_send_nibble((uint8_t)c & 0xF0);
    lcd_send_nibble(((uint8_t)c << 4) & 0xF0);
}

/**
 * @brief Sequência padrão de inicialização HD44780 em interface de 4 bits.
 */
static void lcd_init(void) {
    DDRB |= (1 << LCD_RS_PIN) | (1 << LCD_EN_PIN);
    DDRD |= 0xF0; // PD4..PD7 como saída
    PORTB &= ~((1 << LCD_RS_PIN) | (1 << LCD_EN_PIN));

    _delay_ms(50);
    lcd_send_nibble(0x30); _delay_ms(5);
    lcd_send_nibble(0x30); _delay_us(150);
    lcd_send_nibble(0x30); _delay_us(150);
    lcd_send_nibble(0x20); // Ativa modo 4 bits

    lcd_cmd(0x28); // 2 linhas, matriz 5x8
    lcd_cmd(0x0C); // Display ligado, cursor desligado
    lcd_cmd(0x06); // Incremento automático do cursor à direita
    lcd_cmd(0x01); // Limpa tela
}

static void lcd_goto(uint8_t linha, uint8_t col) {
    lcd_cmd((linha == 0 ? 0x80 : 0xC0) + col);
}

static void lcd_print(const char *s) {
    while (*s) lcd_data(*s++);
}

static void lcd_print_uint_pad3(uint16_t v) {
    lcd_data(v >= 100 ? ('0' + (v / 100) % 10) : ' ');
    lcd_data(v >= 10  ? ('0' + (v / 10) % 10)  : ' ');
    lcd_data('0' + (v % 10));
}

static void lcd_print_cm1(uint16_t mm) {
    uint16_t cm = mm / 10;
    uint8_t dec = mm % 10;
    lcd_data(cm >= 10 ? ('0' + (cm / 10) % 10) : ' ');
    lcd_data('0' + (cm % 10));
    lcd_data('.');
    lcd_data('0' + dec);
}

static void lcd_print_float2(float v) {
    if (v < 0.0f) { lcd_data('-'); v = -v; }
    uint32_t cent = (uint32_t)(v * 100.0f + 0.5f);
    uint32_t inteiro = cent / 100UL;
    uint8_t frac = cent % 100UL;

    if (inteiro >= 10) lcd_data('0' + (inteiro / 10) % 10);
    else               lcd_data(' ');
    lcd_data('0' + (inteiro % 10));
    lcd_data('.');
    lcd_data('0' + (frac / 10));
    lcd_data('0' + (frac % 10));
}

/**
 * @brief Renderiza no LCD 16x2 o alerta de transbordo, a telemetria ou o menu de ajuste.
 */
static void lcd_atualizar(void) {
    if (alerta_transbordo) {
        lcd_goto(0, 0);
        lcd_print("!! TRANSBORDO !!");
        lcd_goto(1, 0);
        lcd_print("ERRO: BOMBA OFF ");
        return;
    }

    if (menu_modo == MENU_RUN) {
        lcd_goto(0, 0);
        lcd_print("N:");
        lcd_print_cm1(ultimo_nivel_mm);
        lcd_print("cm SP:");
        lcd_print_cm1(setpoint_mm);

        int16_t erro_mm = (int16_t)setpoint_mm - (int16_t)ultimo_nivel_mm;
        uint16_t abs_erro_mm = (erro_mm < 0) ? (uint16_t)(-erro_mm) : (uint16_t)erro_mm;

        lcd_goto(1, 0);
        lcd_print("PWM:");
        lcd_print_uint_pad3(ultimo_pwm);
        lcd_print("  E:");
        lcd_data(erro_mm < 0 ? '-' : '+');
        lcd_print_cm1(abs_erro_mm);
    } else if (menu_modo == MENU_SP) {
        lcd_goto(0, 0);
        lcd_print(">EDIT SETPOINT  ");
        lcd_goto(1, 0);
        lcd_print("SP: ");
        lcd_print_cm1(setpoint_mm);
        lcd_print(" cm     ");
    } else if (menu_modo == MENU_KP) {
        lcd_goto(0, 0);
        lcd_print(">EDIT GANHO Kp  ");
        lcd_goto(1, 0);
        lcd_print("Kp: ");
        lcd_print_float2(kp);
        lcd_print("       ");
    } else if (menu_modo == MENU_KI) {
        lcd_goto(0, 0);
        lcd_print(">EDIT GANHO Ki  ");
        lcd_goto(1, 0);
        lcd_print("Ki: ");
        lcd_print_float2(ki);
        lcd_print("       ");
    } else if (menu_modo == MENU_KD) {
        lcd_goto(0, 0);
        lcd_print(">EDIT GANHO Kd  ");
        lcd_goto(1, 0);
        lcd_print("Kd: ");
        lcd_print_float2(kd);
        lcd_print("       ");
    }
}

// =========================================================
// ENCODER ROTATIVO KY-040: INICIALIZAÇÃO E MENU LOCAL
// =========================================================

static void encoder_init(void) {
    DDRD  &= ~(1 << ENC_CLK_PIN); // Entrada
    PORTD |=  (1 << ENC_CLK_PIN); // Pull-up interno habilitado

    DDRC  &= ~((1 << ENC_DT_PIN) | (1 << ENC_SW_PIN));
    PORTC |=  ((1 << ENC_DT_PIN) | (1 << ENC_SW_PIN));

    enc_prev = (((PIND & (1 << ENC_CLK_PIN)) ? 1 : 0) << 1) |
               ((PINC & (1 << ENC_DT_PIN))  ? 1 : 0);
}

/**
 * @brief Consome os eventos gerados pela ISR do Timer0 e atualiza Setpoint ou ganhos PID.
 * @return 1 se houve alteração que exige atualização do LCD, 0 caso contrário.
 */
static uint8_t encoder_processar(void) {
    int8_t delta = 0;
    uint8_t clique = 0;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        delta = enc_delta;
        enc_delta = 0;
        clique = btn_evento;
        btn_evento = 0;
    }

    uint8_t mudou = 0;

    if (clique) {
        menu_modo = (MenuModo)((menu_modo + 1) % 5); // Alterna entre RUN -> SP -> Kp -> Ki -> Kd
        mudou = 1;
    }

    if (delta != 0) {
        if (menu_modo == MENU_SP) {
            int16_t novo = (int16_t)setpoint_mm + (delta * 5); // Passo de 5 mm (0,5 cm)
            if (novo < 0) novo = 0;
            if (novo > NIVEL_MAX_SEGURO_MM) novo = NIVEL_MAX_SEGURO_MM;
            setpoint_mm = (uint16_t)novo;
            mudou = 1;
        } else if (menu_modo == MENU_KP) {
            kp += delta * 0.1f;
            if (kp < 0.0f) kp = 0.0f;
            mudou = 1;
        } else if (menu_modo == MENU_KI) {
            ki += delta * 0.05f;
            if (ki < 0.0f) ki = 0.0f;
            mudou = 1;
        } else if (menu_modo == MENU_KD) {
            kd += delta * 0.1f;
            if (kd < 0.0f) kd = 0.0f;
            mudou = 1;
        }
    }

    return mudou;
}

// =========================================================
// FILTROS DIGITAIS E CONTROLADOR PID DISCRETO
// =========================================================

/**
 * @brief Filtro de média móvel circular com soma incremental O(1) de 5 amostras.
 */
static uint16_t filtro_media_movel(uint16_t nova_amostra) {
    filtro_soma -= filtro_buf[filtro_idx];
    filtro_buf[filtro_idx] = nova_amostra;
    filtro_soma += nova_amostra;

    filtro_idx++;
    if (filtro_idx >= FILTRO_TAM) filtro_idx = 0;
    if (filtro_qtd < FILTRO_TAM)  filtro_qtd++;

    return (uint16_t)(filtro_soma / filtro_qtd);
}

/**
 * @brief Filtro não-linear de mediana de 3 amostras.
 * Rejeita picos espúrios causados por respingos antes que contaminem a média móvel.
 */
static uint16_t filtro_mediana3(uint16_t nova_leitura_mm) {
    static uint16_t buf[3] = {0, 0, 0};
    static uint8_t idx = 0;
    static uint8_t preenchido = 0;

    buf[idx] = nova_leitura_mm;
    idx = (idx + 1) % 3;

    if (preenchido < 3) {
        preenchido++;
        return nova_leitura_mm;
    }

    uint16_t a = buf[0], b = buf[1], c = buf[2];

    if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
    if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
    return c;
}

/**
 * @brief Calcula a ação de controle PID discreta (0 a 255) com anti-windup e zona morta.
 */
static uint8_t calcular_pid(float sp_mm, float nivel_mm) {
    static float erro_anterior = 0.0f;
    float erro = sp_mm - nivel_mm;

    // 1. Integração condicional: acumula apenas dentro da banda de ±35 mm do setpoint
    if (erro > -BANDA_INTEGRAL_MM && erro < BANDA_INTEGRAL_MM) {
        integral_acumulada += ki * erro * DT_CONTROLE_S;
        if (integral_acumulada > INTEGRAL_MAX) integral_acumulada = INTEGRAL_MAX;
        if (integral_acumulada < INTEGRAL_MIN) integral_acumulada = INTEGRAL_MIN;
    } else if (erro >= BANDA_INTEGRAL_MM) {
        integral_acumulada = 0.0f; // Evita windup quando o tanque ainda está muito vazio
    }

    // 2. Corte de segurança se passar 6 mm acima do alvo (sem zerar a integral acumulada)
    if (erro <= -6.0f) {
        erro_anterior = erro;
        return 0;
    }

    // 3. Termo derivativo sobre o erro (estabilizado pelo filtro de mediana)
    float derivativo = kd * (erro - erro_anterior) / DT_CONTROLE_S;
    erro_anterior = erro;

    float saida = (kp * erro) + integral_acumulada + derivativo;

    // 4. Compensação da zona morta da bomba RS-385 e saturação em 8 bits
    if (saida <= 5.0f) return 0;
    if (saida < PWM_MIN_OPERACAO) saida = PWM_MIN_OPERACAO;
    if (saida > PWM_MAX)          saida = PWM_MAX;

    return (uint8_t)saida;
}

// =========================================================
// INICIALIZAÇÃO DE TIMERS, ADC, ULTRASSÔNICO E UART
// =========================================================

/**
 * @brief Timer0 em modo CTC (1 ms): 16 MHz / 64 = 250 kHz -> 250 ticks = 1000 us.
 */
static void timer0_init(void) {
    TCCR0A = (1 << WGM01);              // Modo CTC (topo em OCR0A)
    TCCR0B = (1 << CS01) | (1 << CS00); // Prescaler 64 (4 us por tick)
    OCR0A  = 249;                       // 0..249 = 250 ticks = 1 ms
    TIMSK0 = (1 << OCIE0A);             // Habilita ISR(TIMER0_COMPA_vect)
}

/**
 * @brief Timer2 em Fast PWM de 8 bits (~976,5 Hz) no pino PB3 (D11 / OC2A).
 */
static void bomba_pwm_init(void) {
    DDRB  |= (1 << PB3);                                  // PB3 como saída
    TCCR2A = (1 << COM2A1) | (1 << WGM21) | (1 << WGM20); // Fast PWM não-invertido
    TCCR2B = (1 << CS22);                                 // Prescaler 64
    OCR2A  = 0;                                           // Inicia com bomba desligada
}

/**
 * @brief Configura TRIG (PB4 / D12) e ECHO (PD2 / D2 com interrupção INT0 em ambas as bordas).
 */
static void ultrassonico_init(void) {
    DDRB  |= (1 << PB4);   // TRIG como saída
    PORTB &= ~(1 << PB4);
    DDRD  &= ~(1 << PD2);  // ECHO como entrada
    EICRA |= (1 << ISC00); // Qualquer mudança lógica em INT0 gera interrupção
    EIMSK |= (1 << INT0);  // Habilita INT0
}

/**
 * @brief Inicializa o ADC de 10 bits com referência AVcc (5 V) e clock de 125 kHz.
 */
static void adc_init(void) {
    DDRC  &= ~(1 << PC0);                                             // A0 (PC0) como entrada
    ADMUX  = (1 << REFS0);                                            // Referência AVcc (5 V)
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // Habilita ADC + prescaler 128
}

/**
 * @brief Realiza uma conversão analógica bloqueante (~104 us) no canal especificado.
 */
static uint16_t adc_ler(uint8_t canal) {
    ADMUX   = (ADMUX & 0xF0) | (canal & 0x0F); // Seleciona canal (0..7) mantendo REFS0
    ADCSRA |= (1 << ADSC);                     // Inicia conversão
    while (ADCSRA & (1 << ADSC));              // Aguarda fim da conversão
    return ADC;                                // Retorna valor de 0 a 1023
}

/**
 * @brief Configura UART0 em 9600 bps, 8N1, com interrupção de recepção (RXCIE0).
 */
static void uart_init(void) {
    UBRR0  = 103;                                         // 16 MHz / (16 * 9600) - 1 = 103
    UCSR0B = (1 << TXEN0) | (1 << RXEN0) | (1 << RXCIE0); // TX + RX + Interrupção RX
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);               // Frame de 8 bits, 1 stop bit
}

static void uart_tx(char c) {
    while (!(UCSR0A & (1 << UDRE0))); // Aguarda buffer de transmissão esvaziar
    UDR0 = c;
}

static void uart_print(const char *s) {
    while (*s) uart_tx(*s++);
}

static void uart_print_uint(uint32_t n) {
    char buf[12];
    uint8_t i = 0;
    if (n == 0) { uart_tx('0'); return; }
    while (n > 0) { buf[i++] = '0' + (n % 10); n /= 10; }
    while (i > 0) uart_tx(buf[--i]);
}

static void uart_print_float3(float v) {
    if (v < 0.0f) { uart_tx('-'); v = -v; }
    uint32_t mil = (uint32_t)(v * 1000.0f + 0.5f);
    uart_print_uint(mil / 1000UL);
    uart_tx('.');
    uint16_t frac = mil % 1000UL;
    if (frac < 100) uart_tx('0');
    if (frac < 10)  uart_tx('0');
    uart_print_uint(frac);
}

static void uart_print_float2(float v) {
    if (v < 0.0f) { uart_tx('-'); v = -v; }
    uint32_t cent = (uint32_t)(v * 100.0f + 0.5f);
    uart_print_uint(cent / 100UL);
    uart_tx('.');
    uint8_t frac = cent % 100UL;
    if (frac < 10) uart_tx('0');
    uart_print_uint(frac);
}

/**
 * @brief Envia pacote CSV de telemetria ao ESP32-CAM:
 * Formato: D,<kp>,<ki>,<kd>,<nivel_cm>,<setpoint_cm>,<pwm>\n
 */
static void uart_enviar_telemetria(uint16_t nivel_mm, uint8_t pwm) {
    uart_print("D,");
    uart_print_float3(kp);                    uart_tx(',');
    uart_print_float3(ki);                    uart_tx(',');
    uart_print_float3(kd);                    uart_tx(',');
    uart_print_float2(nivel_mm / 10.0f);      uart_tx(',');
    uart_print_float2(setpoint_mm / 10.0f);   uart_tx(',');
    uart_print_uint(pwm);
    uart_tx('\n');
}

/**
 * @brief Interpreta comandos recebidos do ESP32-CAM:
 *  - "K,<kp>,<ki>,<kd>" : atualiza ganhos do controlador PID
 *  - "SP,<cm>"          : atualiza setpoint (limitado a 13,9 cm)
 *  - "SV,U|D|0"         : move ou para o servomotor da mangueira
 */
static void uart_processar_comandos(void) {
    if (!uart_linha_pronta) return;

    char linha[RX_BUF_TAM];
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        strncpy(linha, (const char *)uart_rx_buf, RX_BUF_TAM);
        uart_linha_pronta = 0;
    }

    if (linha[0] == 'K' && linha[1] == ',') {
        char *p1 = strtok(linha + 2, ",");
        char *p2 = strtok(NULL, ",");
        char *p3 = strtok(NULL, ",");
        if (p1 && p2 && p3) {
            float nkp = (float)atof(p1);
            float nki = (float)atof(p2);
            float nkd = (float)atof(p3);
            if (nkp >= 0.0f && nki >= 0.0f && nkd >= 0.0f) {
                kp = nkp;
                ki = nki;
                kd = nkd;
            }
        }
    } else if (linha[0] == 'S' && linha[1] == 'P' && linha[2] == ',') {
        float sp_cm = (float)atof(linha + 3);
        if (sp_cm >= 0.0f) {
            uint16_t novo_sp_mm = (uint16_t)(sp_cm * 10.0f + 0.5f);
            if (novo_sp_mm > NIVEL_MAX_SEGURO_MM) {
                novo_sp_mm = NIVEL_MAX_SEGURO_MM;
            }
            setpoint_mm = novo_sp_mm;
        }
    } else if (linha[0] == 'S' && linha[1] == 'V' && linha[2] == ',') {
        if (linha[3] == 'U') {
            servo_mover_passo(SERVO_PWM_SUBIR, SERVO_TEMPO_PASSO_MS);
        } else if (linha[3] == 'D') {
            servo_mover_passo(SERVO_PWM_DESCER, SERVO_TEMPO_PASSO_MS);
        } else if (linha[3] == '0') {
            servo_parar();
        }
    }
}

/**
 * @brief Gera pulso de disparo de 10 us no pino TRIG (PB4 / D12) do HC-SR04.
 */
static void disparar_trigger(void) {
    leitura_pronta = 0;
    PORTB |= (1 << PB4);
    _delay_us(10);
    PORTB &= ~(1 << PB4);
}

// =========================================================
// TAREFAS PERIÓDICAS DO ESCALONADOR TTS (NÃO-BLOQUEANTES)
// =========================================================

// Tarefa 1 (Offset: 0 ms | Período: 100 ms): Inicia medição ultrassônica
static void tarefa_ultrassonico_disparar(void) {
    disparar_trigger();
}

// Tarefa 2 (Offset: 1 ms | Período: 10 ms): Atende comandos web e para o servo no tempo certo
static void tarefa_uart_e_servo(void) {
    uart_processar_comandos();
    servo_atualizar();
}

// Tarefa 3 (Offset: 2 ms | Período: 20 ms): Atualiza menu local via encoder KY-040
static void tarefa_encoder(void) {
    if (encoder_processar()) {
        lcd_atualizar();
    }
}

// Tarefa 4 (Offset: 5 ms | Período: 50 ms): Proteção redundante por sensor de água em A0
static void tarefa_seguranca_transbordo(void) {
    uint8_t alerta_anterior = alerta_transbordo;
    alerta_transbordo = (adc_ler(CANAL_SENSOR_TOPO) >= LIMIAR_TRANSBORDO_ADC);

    if (alerta_transbordo) {
        OCR2A = 0;                  // Corta imediatamente a bomba
        integral_acumulada = 0.0f;  // Zera termo integral
        ultimo_pwm = 0;
    }

    if (alerta_transbordo != alerta_anterior) {
        lcd_atualizar();
    }
}

// Tarefa 5 (Offset: 35 ms | Período: 100 ms): Processa eco pronto, filtra e executa PID
static void tarefa_controle_pid(void) {
    if (leitura_pronta) {
        uint32_t duracao;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            duracao = echo_duracao_us;
        }

        // Converte tempo de ida e volta (us) em distância (mm): (t * 0,34 mm/us) / 2
        uint32_t dist_mm = (duracao * 17UL) / 100UL;

        if (dist_mm >= DIST_MIN_VALIDA_MM && dist_mm <= DIST_MAX_VALIDA_MM) {
            falhas_seguidas = 0;

            // Filtragem em cascata: mediana (respingos) -> média móvel (ondulações)
            uint16_t dist_mediana  = filtro_mediana3((uint16_t)dist_mm);
            uint16_t dist_filtrada = filtro_media_movel(dist_mediana);

            uint16_t nivel_mm = (dist_filtrada >= TANQUE_DIST_FUNDO_MM)
                                ? 0
                                : (TANQUE_DIST_FUNDO_MM - dist_filtrada);
            ultimo_nivel_mm = nivel_mm;

            // Só aciona o PID após preencher o buffer inicial da média móvel
            if (filtro_qtd == FILTRO_TAM) {
                if (alerta_transbordo || nivel_mm >= NIVEL_MAX_SEGURO_MM) {
                    OCR2A = 0;
                    integral_acumulada = 0.0f;
                } else {
                    OCR2A = calcular_pid(setpoint_mm, nivel_mm);
                }
            }
            ultimo_pwm = OCR2A;
        } else {
            falhas_seguidas++;
        }
    } else {
        falhas_seguidas++;
    }

    // Trava de segurança se o sensor ultrassônico falhar 5 ciclos seguidos
    if (falhas_seguidas >= MAX_FALHAS_SENSOR) {
        OCR2A = 0;
        ultimo_pwm = 0;
    }
}

// Tarefa 6 (Offset: 40 ms | Período: 200 ms): Envia telemetria ao ESP32-CAM e atualiza LCD
static void tarefa_telemetria_e_lcd(void) {
    uart_enviar_telemetria(ultimo_nivel_mm, ultimo_pwm);
    if (menu_modo == MENU_RUN) {
        lcd_atualizar();
    }
}

// =========================================================
// FUNÇÃO PRINCIPAL (ENTRY POINT)
// =========================================================
int main(void) {
    // 1. Inicialização determinística de todos os periféricos em bare-metal
    tts_init();
    timer0_init();
    bomba_pwm_init();
    servo_init();
    ultrassonico_init();
    adc_init();
    uart_init();
    encoder_init();
    lcd_init();

    // 2. Registro das tarefas periódicas no escalonador TTS (função, offset ms, período ms)
    tts_adicionar_tarefa(tarefa_ultrassonico_disparar,  0, 100);
    tts_adicionar_tarefa(tarefa_uart_e_servo,           1,  10);
    tts_adicionar_tarefa(tarefa_encoder,                2,  20);
    tts_adicionar_tarefa(tarefa_seguranca_transbordo,   5,  50);
    tts_adicionar_tarefa(tarefa_controle_pid,          35, 100);
    tts_adicionar_tarefa(tarefa_telemetria_e_lcd,      40, 200);

    lcd_atualizar();
    sei(); // 3. Habilita interrupções globais somente após todas as tarefas registradas

    // 4. Laço infinito controlado exclusivamente pelo despachante TTS
    while (1) {
        tts_despachar();
    }
}
