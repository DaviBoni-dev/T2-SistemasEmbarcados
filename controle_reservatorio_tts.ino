#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <util/delay.h>
#include <util/atomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// === Geometria do Tanque (mm) ===
#define TANQUE_DIST_FUNDO_MM    189
#define NIVEL_MAX_SEGURO_MM     139   // 13,9 cm (5,0 cm abaixo do sensor)
#define DIST_MIN_VALIDA_MM      20
#define DIST_MAX_VALIDA_MM      400
#define FILTRO_TAM              5
#define MAX_FALHAS_SENSOR       5

// === Parâmetros do PID ===
#define DT_CONTROLE_S           0.1f  // 100 ms por ciclo
#define BANDA_INTEGRAL_MM       35.0f // Integral entra a partir de 3,5 cm do alvo
#define PWM_MIN_OPERACAO        90
#define PWM_MAX                 255
#define INTEGRAL_MAX            220.0f
#define INTEGRAL_MIN            0.0f

// === Parâmetros do Servo 360° (Timer1 em PB1 / D9, 0.5 us/tick) ===
#define SERVO_PWM_PARAR         3000  // 1500 us (ponto neutro para frear o servo)
#define SERVO_PWM_SUBIR         2650  // ~1325 us
#define SERVO_PWM_DESCER        3350  // ~1675 us
#define SERVO_TEMPO_PASSO_MS    400   // Duração de cada "toque" via web (ms)

// === Pinagem LCD 16x2 (4 bits) ===
#define LCD_RS_PIN              PB0   // D8
#define LCD_EN_PIN              PB2   // D10
// Dados D4..D7 em PD4..PD7 (D4..D7)

// === Pinagem Encoder Rotativo ===
#define ENC_CLK_PIN             PD3   // D3
#define ENC_DT_PIN              PC1   // A1
#define ENC_SW_PIN              PC2   // A2

// === Sensor Analógico de Transbordamento (A0 / PC0) ===
#define CANAL_SENSOR_TOPO       0     // A0 = canal ADC 0
#define LIMIAR_TRANSBORDO_ADC   200   // Seco ~0; encostou água sobe para 300–600

// === Configuração do Escalonador TTS ===
#define TTS_MAX_TAREFAS         8

typedef struct {
    void (*funcao)(void);   // Ponteiro para a função da tarefa
    uint16_t atraso_ms;     // Contagem regressiva até a próxima execução (ticks de 1 ms)
    uint16_t periodo_ms;    // Período de repetição (0 = tarefa única / one-shot)
    uint8_t  executar;      // Contador de execuções pendentes
} TarefaTTS;

static volatile TarefaTTS tts_tarefas[TTS_MAX_TAREFAS];
static uint8_t tts_qtd_tarefas = 0;

// === Variáveis editáveis via ESP32-CAM e Encoder ===
static uint16_t setpoint_mm = 85;     // 8,5 cm padrão
static float    kp = 7.0f;
static float    ki = 0.6f;
static float    kd = 2.5f;

// === Temporização e Ultrassônico ===
volatile uint32_t ms_count = 0;
volatile uint32_t echo_inicio = 0;
volatile uint32_t echo_duracao_us = 0;
volatile uint8_t  leitura_pronta = 0;

// === Estado do Servo Temporizado ===
static uint8_t  servo_ativo = 0;
static uint32_t servo_fim_ms = 0;

// === Encoder em Quadratura (lido no Timer0 a cada 1 ms) ===
static const int8_t qtab[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};
static volatile uint8_t enc_prev = 0;
static volatile int8_t  enc_acc = 0;
static volatile int8_t  enc_delta = 0;
static volatile uint8_t btn_evento = 0;
static volatile uint8_t btn_debounce = 0;
static volatile uint8_t btn_travado = 0;

// === Buffer de Recepção UART (ESP -> Nano) ===
#define RX_BUF_TAM 64
static volatile char    uart_rx_buf[RX_BUF_TAM];
static volatile uint8_t uart_rx_idx = 0;
static volatile uint8_t uart_linha_pronta = 0;

// === Filtro de Média Móvel ===
static uint16_t filtro_buf[FILTRO_TAM] = {0};
static uint32_t filtro_soma = 0;
static uint8_t  filtro_idx = 0;
static uint8_t  filtro_qtd = 0;

// === Estado do PID, Segurança e Menu ===
static float    integral_acumulada = 0.0f;
static uint8_t  alerta_transbordo = 0;
static uint8_t  falhas_seguidas = 0;
static uint16_t ultimo_nivel_mm = 0;
static uint8_t  ultimo_pwm = 0;

typedef enum {
    MENU_RUN = 0,
    MENU_SP,
    MENU_KP,
    MENU_KI,
    MENU_KD
} MenuModo;

static MenuModo menu_modo = MENU_RUN;

// =========================================================
// NÚCLEO DO ESCALONADOR TTS (TIME-TRIGGERED SCHEDULER)
// =========================================================
static void tts_init(void) {
    for (uint8_t i = 0; i < TTS_MAX_TAREFAS; i++) {
        tts_tarefas[i].funcao     = NULL;
        tts_tarefas[i].atraso_ms  = 0;
        tts_tarefas[i].periodo_ms = 0;
        tts_tarefas[i].executar   = 0;
    }
    tts_qtd_tarefas = 0;
    set_sleep_mode(SLEEP_MODE_IDLE); // Mantém Timers, INT0, UART e ADC ativos
}

static uint8_t tts_adicionar_tarefa(void (*funcao)(void), uint16_t atraso_inicial_ms, uint16_t periodo_ms) {
    if (tts_qtd_tarefas >= TTS_MAX_TAREFAS) return 0;

    uint8_t idx = tts_qtd_tarefas++;
    tts_tarefas[idx].funcao     = funcao;
    tts_tarefas[idx].atraso_ms  = atraso_inicial_ms;
    tts_tarefas[idx].periodo_ms = periodo_ms;
    tts_tarefas[idx].executar   = 0;
    return 1;
}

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

            // Se for tarefa única (one-shot), remove da tabela
            if (tts_tarefas[i].periodo_ms == 0) {
                ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                    tts_tarefas[i].funcao = NULL;
                }
            }
        }
    }

    // Se nenhuma tarefa estava pendente, coloca a CPU em Idle até a próxima interrupção
    if (!executou_alguma) {
        sleep_mode();
    }
}

// =========================================================
// INTERRUPÇÕES
// =========================================================
static inline uint32_t micros_atual(void) {
    uint32_t m = ms_count;
    uint8_t t = TCNT0;
    if ((TIFR0 & (1 << OCF0A)) && (t < 249)) {
        m++;
    }
    return (m * 1000UL) + ((uint32_t)t * 4UL);
}

ISR(TIMER0_COMPA_vect) {
    ms_count++;

    // 1. Atualiza contadores do escalonador TTS (tick de 1 ms)
    tts_tick_isr();

    // 2. Leitura em quadratura do encoder (CLK = PD3, DT = PC1)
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

    // 3. Debounce do botão SW (PC2, ativo em LOW)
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

ISR(INT0_vect) {
    if (PIND & (1 << PD2)) {
        echo_inicio = micros_atual();
    } else {
        echo_duracao_us = micros_atual() - echo_inicio;
        leitura_pronta = 1;
    }
}

ISR(USART_RX_vect) {
    char c = UDR0;
    if (uart_linha_pronta) return;

    if (c == '\n') {
        uart_rx_buf[uart_rx_idx] = '\0';
        uart_rx_idx = 0;
        uart_linha_pronta = 1;
    } else if (c != '\r') {
        if (uart_rx_idx < RX_BUF_TAM - 1) {
            uart_rx_buf[uart_rx_idx++] = c;
        } else {
            uart_rx_idx = 0;
        }
    }
}

uint32_t millis_seguro(void) {
    uint32_t m;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        m = ms_count;
    }
    return m;
}

// =========================================================
// SERVO 360° (TIMER1 - PB1 / D9)
// =========================================================
static void servo_init(void) {
    DDRB |= (1 << PB1);
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
    ICR1   = 39999;            // Período de 20 ms (50 Hz)
    OCR1A  = SERVO_PWM_PARAR;  // Começa parado com pulso neutro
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
// LCD 16x2 (MODO 4 BITS: RS=PB0, EN=PB2, D4..D7=PD4..PD7)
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
    PORTB &= ~(1 << LCD_RS_PIN);
    lcd_send_nibble(cmd & 0xF0);
    lcd_send_nibble((cmd << 4) & 0xF0);
    if (cmd == 0x01 || cmd == 0x02) _delay_ms(2);
}

static void lcd_data(char c) {
    PORTB |= (1 << LCD_RS_PIN);
    lcd_send_nibble((uint8_t)c & 0xF0);
    lcd_send_nibble(((uint8_t)c << 4) & 0xF0);
}

static void lcd_init(void) {
    DDRB |= (1 << LCD_RS_PIN) | (1 << LCD_EN_PIN);
    DDRD |= 0xF0;
    PORTB &= ~((1 << LCD_RS_PIN) | (1 << LCD_EN_PIN));

    _delay_ms(50);
    lcd_send_nibble(0x30); _delay_ms(5);
    lcd_send_nibble(0x30); _delay_us(150);
    lcd_send_nibble(0x30); _delay_us(150);
    lcd_send_nibble(0x20);

    lcd_cmd(0x28);
    lcd_cmd(0x0C);
    lcd_cmd(0x06);
    lcd_cmd(0x01);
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
// ENCODER: INICIALIZAÇÃO E PROCESSAMENTO
// =========================================================
static void encoder_init(void) {
    DDRD  &= ~(1 << ENC_CLK_PIN);
    PORTD |=  (1 << ENC_CLK_PIN);

    DDRC  &= ~((1 << ENC_DT_PIN) | (1 << ENC_SW_PIN));
    PORTC |=  ((1 << ENC_DT_PIN) | (1 << ENC_SW_PIN));

    enc_prev = (((PIND & (1 << ENC_CLK_PIN)) ? 1 : 0) << 1) |
               ((PINC & (1 << ENC_DT_PIN))  ? 1 : 0);
}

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
        menu_modo = (MenuModo)((menu_modo + 1) % 5);
        mudou = 1;
    }

    if (delta != 0) {
        if (menu_modo == MENU_SP) {
            int16_t novo = (int16_t)setpoint_mm + (delta * 5);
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
// FILTROS, PID E PERIFÉRICOS
// =========================================================
static uint16_t filtro_media_movel(uint16_t nova_amostra) {
    filtro_soma -= filtro_buf[filtro_idx];
    filtro_buf[filtro_idx] = nova_amostra;
    filtro_soma += nova_amostra;

    filtro_idx++;
    if (filtro_idx >= FILTRO_TAM) filtro_idx = 0;
    if (filtro_qtd < FILTRO_TAM)  filtro_qtd++;

    return (uint16_t)(filtro_soma / filtro_qtd);
}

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

static uint8_t calcular_pid(float sp_mm, float nivel_mm) {
    static float erro_anterior = 0.0f;
    float erro = sp_mm - nivel_mm;

    if (erro > -BANDA_INTEGRAL_MM && erro < BANDA_INTEGRAL_MM) {
        integral_acumulada += ki * erro * DT_CONTROLE_S;
        if (integral_acumulada > INTEGRAL_MAX) integral_acumulada = INTEGRAL_MAX;
        if (integral_acumulada < INTEGRAL_MIN) integral_acumulada = INTEGRAL_MIN;
    } else if (erro >= BANDA_INTEGRAL_MM) {
        integral_acumulada = 0.0f;
    }

    if (erro <= -6.0f) {
        erro_anterior = erro;
        return 0;
    }

    float derivativo = kd * (erro - erro_anterior) / DT_CONTROLE_S;
    erro_anterior = erro;

    float saida = (kp * erro) + integral_acumulada + derivativo;

    if (saida <= 5.0f) return 0;
    if (saida < PWM_MIN_OPERACAO) saida = PWM_MIN_OPERACAO;
    if (saida > PWM_MAX)          saida = PWM_MAX;

    return (uint8_t)saida;
}

static void timer0_init(void) {
    TCCR0A = (1 << WGM01);
    TCCR0B = (1 << CS01) | (1 << CS00); // Prescaler 64 -> 4 us/tick
    OCR0A  = 249;                       // 1 ms
    TIMSK0 = (1 << OCIE0A);
}

static void bomba_pwm_init(void) {
    DDRB  |= (1 << PB3);                // PB3 (D11 / OC2A)
    TCCR2A = (1 << COM2A1) | (1 << WGM21) | (1 << WGM20);
    TCCR2B = (1 << CS22);               // Prescaler 64 (~976 Hz)
    OCR2A  = 0;
}

static void ultrassonico_init(void) {
    DDRB  |= (1 << PB4);                // TRIG (D12)
    PORTB &= ~(1 << PB4);
    DDRD  &= ~(1 << PD2);               // ECHO (D2)
    EICRA |= (1 << ISC00);              // Qualquer borda em INT0
    EIMSK |= (1 << INT0);
}

static void adc_init(void) {
    DDRC  &= ~(1 << PC0);               // A0 (PC0) como entrada
    ADMUX  = (1 << REFS0);              // Referência AVcc (5V)
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // 125 kHz
}

static uint16_t adc_ler(uint8_t canal) {
    ADMUX   = (ADMUX & 0xF0) | (canal & 0x0F);
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;
}

static void uart_init(void) {
    UBRR0  = 103;                                         // 9600 bps @ 16 MHz
    UCSR0B = (1 << TXEN0) | (1 << RXEN0) | (1 << RXCIE0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void uart_tx(char c) {
    while (!(UCSR0A & (1 << UDRE0)));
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

static void disparar_trigger(void) {
    leitura_pronta = 0;
    PORTB |= (1 << PB4);
    _delay_us(10);
    PORTB &= ~(1 << PB4);
}

// =========================================================
// TAREFAS PERIÓDICAS DO TTS (NÃO-BLOQUEANTES)
// =========================================================

// 1. Dispara o HC-SR04 a cada 100 ms (offset 0 ms)
static void tarefa_ultrassonico_disparar(void) {
    disparar_trigger();
}

// 2. Atende comandos UART do ESP32-CAM e temporização do servo (10 ms)
static void tarefa_uart_e_servo(void) {
    uart_processar_comandos();
    servo_atualizar();
}

// 3. Processa o encoder KY-040 e atualiza o menu no LCD (20 ms)
static void tarefa_encoder(void) {
    if (encoder_processar()) {
        lcd_atualizar();
    }
}

// 4. Verifica o sensor analógico de transbordamento em A0 (50 ms)
static void tarefa_seguranca_transbordo(void) {
    uint8_t alerta_anterior = alerta_transbordo;
    alerta_transbordo = (adc_ler(CANAL_SENSOR_TOPO) >= LIMIAR_TRANSBORDO_ADC);

    if (alerta_transbordo) {
        OCR2A = 0;
        integral_acumulada = 0.0f;
        ultimo_pwm = 0;
    }

    if (alerta_transbordo != alerta_anterior) {
        lcd_atualizar();
    }
}

// 5. Lê o eco pronto (35 ms após o trigger), filtra e executa o PID (100 ms)
static void tarefa_controle_pid(void) {
    if (leitura_pronta) {
        uint32_t duracao;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            duracao = echo_duracao_us;
        }

        uint32_t dist_mm = (duracao * 17UL) / 100UL;

        if (dist_mm >= DIST_MIN_VALIDA_MM && dist_mm <= DIST_MAX_VALIDA_MM) {
            falhas_seguidas = 0;

            uint16_t dist_mediana  = filtro_mediana3((uint16_t)dist_mm);
            uint16_t dist_filtrada = filtro_media_movel(dist_mediana);

            uint16_t nivel_mm = (dist_filtrada >= TANQUE_DIST_FUNDO_MM)
                                ? 0
                                : (TANQUE_DIST_FUNDO_MM - dist_filtrada);
            ultimo_nivel_mm = nivel_mm;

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

    if (falhas_seguidas >= MAX_FALHAS_SENSOR) {
        OCR2A = 0;
        ultimo_pwm = 0;
    }
}

// 6. Envia telemetria ao ESP32-CAM e atualiza tela principal do LCD (200 ms)
static void tarefa_telemetria_e_lcd(void) {
    uart_enviar_telemetria(ultimo_nivel_mm, ultimo_pwm);
    if (menu_modo == MENU_RUN) {
        lcd_atualizar();
    }
}

// =========================================================
// FUNÇÃO PRINCIPAL
// =========================================================
int main(void) {
    // Inicialização dos periféricos
    tts_init();
    timer0_init();
    bomba_pwm_init();
    servo_init();
    ultrassonico_init();
    adc_init();
    uart_init();
    encoder_init();
    lcd_init();

    // Registro das tarefas no TTS (função, offset inicial em ms, período em ms)
    tts_adicionar_tarefa(tarefa_ultrassonico_disparar,  0, 100);
    tts_adicionar_tarefa(tarefa_uart_e_servo,           1,  10);
    tts_adicionar_tarefa(tarefa_encoder,                2,  20);
    tts_adicionar_tarefa(tarefa_seguranca_transbordo,   5,  50);
    tts_adicionar_tarefa(tarefa_controle_pid,          35, 100);
    tts_adicionar_tarefa(tarefa_telemetria_e_lcd,      40, 200);

    lcd_atualizar();
    sei(); // Habilita interrupções globais após registrar todas as tarefas

    while (1) {
        tts_despachar();
    }
}