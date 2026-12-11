/*
 * Controlador de rampa para centrifuga de mel - STM32 NUCLEO-F401RE          (versao 2)
 *
 * COMO O PROGRAMA ESTA ORGANIZADO
 *   Interrupcao do TIM4, 1000 vezes por segundo (tudo que e controle e protecao):
 *     - le as medidas do ADC (media de 32 amostras sincronizadas com o PWM)
 *     - confere se o corte de emergencia (BKIN) atuou
 *     - malha de CORRENTE (PI) -> calcula o duty do PWM
 *     - a cada 10 ms: botoes, chave, maquina de estados, rampa, malha de ROTACAO (PI), protecoes
 *   Laco principal (o que e lento e pode esperar): display, DS18B20, registro pela serial, watchdog.
 *   Assim, se o display ou o I2C travarem, o controle e as protecoes continuam funcionando.
 *
 * MAQUINA DE ESTADOS (igual ao diagrama do TCC)
 *   INICIALIZACAO -> AGUARDANDO REARME -> PARADO -> ACELERANDO -> EM REGIME -> DESACELERANDO -> PARADO
 *   EMERGENCIA (de qualquer estado; o PWM e cortado pelo hardware) -> AGUARDANDO REARME
 *   FALHA (de qualquer estado) -> reconhecida (chave em DESLIGA ou clique) -> INICIALIZACAO
 *
 * PERIFERICOS (os mesmos do CubeMX; nada precisa ser alterado no .ioc)
 *   TIM1 CH1 (PA8) PWM 25 kHz | TIM1 CH2 (interno) disparo do ADC | TIM1 BKIN (PA6) emergencia
 *   TIM2 CH2 (PB3) sensor Hall | TIM3 (PB4/PB5) encoder | TIM4 base de tempo de 1 kHz
 *   ADC1 + DMA: PA1 corrente (ACS712), PA4 VBUS, PA0 VAUX | I2C1 (PB8/PB9) OLED | USART2 registro
 */

#include "app.h"
#include "main.h"
#include "oled.h"
#include "ds18b20.h"
#include <stdio.h>
#include <string.h>

extern ADC_HandleTypeDef  hadc1;
extern TIM_HandleTypeDef  htim1, htim2, htim3, htim4;
extern UART_HandleTypeDef huart2;

/* =====================================================================
 *  AJUSTES DO PROJETO (mexa aqui)
 * ===================================================================== */
/* --- Maquina e sensor de rotacao --- */
#ifndef PULSOS_POR_VOLTA
#define PULSOS_POR_VOLTA    1          /* quantos imas passam pelo Hall a cada volta do cesto        */
#endif
#ifndef HALL_OBRIGATORIO
#define HALL_OBRIGATORIO    0          /* 0 = sem Hall funciona pela rotacao estimada (bancada)       */
#endif
                                       /* 1 = exige o Hall: sem pulsos -> FALHA 11 (maquina pronta)   */
#define RELACAO_POLIAS      3.82f      /* voltas do cesto para cada volta do eixo do motor            */
#define KE_MOTOR            0.525f     /* constante do motor medida no ensaio, V.s/rad                */
#define R_MOTOR_PADRAO      0.39f      /* resistencia usada se a medicao na partida falhar, ohm       */
#define V0_PADRAO           0.25f      /* queda fixa (escovas), V                                     */
#define VD_DIODO            0.45f      /* queda do diodo de roda livre D2, V                          */
#ifndef MEDE_R_NA_PARTIDA
#define MEDE_R_NA_PARTIDA   1          /* 1 = mede a resistencia do motor em toda partida (0,3 s)     */
#endif
#ifndef CHAVE_USA_NF
#define CHAVE_USA_NF        1          /* 1 = confere os dois contatos da chave (NA em PB6, NF em PA7) */
#endif
                                       /* 0 = usa so o contato NA (se o bloco NF nao estiver ligado)   */
#define USA_WATCHDOG        1          /* 1 = reinicia o micro se o programa travar por mais de 2 s    */
#define REGISTRO_SERIAL     1          /* 1 = envia as medidas pela USB (115200 baud) 10x por segundo  */
#define EXIGE_SENSOR_TEMP   1          /* 1 = exige o DS18B20 funcionando para partir                  */

/* --- Faixas dos parametros do menu --- */
#define ALVO_MIN            70         /* rpm do cesto */
#define ALVO_MAX            700
#define RAMPA_MIN           5          /* s */
#define RAMPA_MAX           120
#define TEMPO_MAX           3600       /* s; 0 = continuo (so para pela chave) */
#define ILIM_MIN            6          /* A */
#define ILIM_MAX            15

/* --- Ganhos dos controladores --- */
#define KP_W                0.10f      /* malha de rotacao: A por rpm de erro                         */
#define TI_W                2.5f       /* malha de rotacao: tempo integral, s                         */
#define KP_I                0.08f      /* malha de corrente: V por A de erro                          */
#define KI_I                50.0f      /* malha de corrente: V por (A.s)                              */
#define I_PARTIDA           3.0f       /* corrente inicial da partida, A (abaixo da que move o motor) */
#define I_REGIME_INICIAL    4.8f       /* corrente tipica para manter a rotacao (ensaio a vazio), A    */

/* --- PWM e potencia --- */
#define PWM_FREQ_HZ         25000U
#define V_MOTOR_MAX         12.0f      /* tensao maxima no motor                                      */
#define DUTY_ABS_MAX        0.95f

/* --- Escala das medidas analogicas (valores do esquematico) --- */
#define ADC_VREF            3.3f
#define VBUS_RATIO          ((100000.0f + 8200.0f) / 8200.0f)   /* divisor 100k/8k2 */
#define VAUX_RATIO          ((47000.0f + 6800.0f) / 6800.0f)    /* divisor 47k/6k8  */
#define ACS_V_POR_A         0.044f                               /* 66 mV/A * 20/30  */
#define ACS_ZERO_NOMINAL    1.667f                               /* 2,5 V * 20/30    */
#define ACS_ZERO_JANELA     0.20f      /* primeiro zero: aceito se estiver a +-0,20 V do nominal      */
#define ACS_ZERO_DERIVA     0.07f      /* depois: so acompanha variacoes de ate 0,07 V (1,6 A)        */
/* Ordem dos canais do ADC (Rank 1, 2, 3 do CubeMX): PA1 corrente, PA4 VBUS, PA0 VAUX */
#define ADC_N_SEQ           32U        /* sequencias guardadas (32 x 40 us = 1,28 ms de media)        */

/* --- Limites de protecao --- */
#define I_PICO_A            20.0f      /* acima disso por 3 ms -> FALHA 01                            */
#define VBUS_MIN_PARTIDA    15.0f
#define VBUS_MIN            11.0f      /* rodando, por 0,3 s -> FALHA 05                              */
#define VBUS_MAX            26.5f      /* seletora 127/220 errada -> FALHA 06                         */
#define VAUX_MIN            9.0f
#define VAUX_MAX            18.0f
#define TEMP_MAX_C          85.0f      /* desliga                                                     */
#define TEMP_START_MAX_C    70.0f      /* nao deixa partir                                            */
#define FAN_ON_C            45.0f
#define FAN_OFF_C           40.0f
#define RPM_START_MAX       60.0f      /* so parte com o cesto abaixo disso                           */
#define T_SEM_PROGRESSO_S   4.0f       /* no limite de corrente sem ganhar rotacao -> FALHA 02        */
#define T_LIMITE_MAX_S      30.0f      /* tempo total acumulado no limite de corrente -> FALHA 02     */

/* --- Encoder --- */
#define ENC_COUNTS_PER_STEP 4          /* contagens por "clique" (tente 2 se pular)                   */
#define ENC_INVERT          0

/* =====================================================================
 *  CONSTANTES DERIVADAS
 * ===================================================================== */
#define KE_RPM   (KE_MOTOR * 0.1047198f / RELACAO_POLIAS)   /* volts por rpm do cesto */
#define DT_1K    0.001f
#define DT_100   0.010f

/* =====================================================================
 *  TIPOS E VARIAVEIS
 * ===================================================================== */
typedef enum { ST_INIT = 0, ST_REARME, ST_PARADO, ST_ACELERA, ST_REGIME, ST_DESACELERA, ST_EMERG, ST_FALHA } estado_t;

enum { F_NENHUMA = 0, F_SOBRECORR, F_SOBRECARGA, F_SOBRETEMP, F_SENS_TEMP, F_VBUS_BAIXO, F_VBUS_ALTO,
       F_VAUX, F_SENS_CORR, F_ADC, F_MOTOR_ABERTO, F_SEM_HALL, F_CHAVE, F_I_PWM0 };

static const char *const falha_txt[] = { "", "SOBRECORR.", "SOBRECARGA", "SOBRETEMP.", "SENS.TEMP.", "VBUS BAIXO",
                                         "VBUS ALTO", "VAUX", "SENS.CORR.", "ADC PARADO", "MOTOR ABER.",
                                         "SEM HALL", "CHAVE NA/NF", "I C/ PWM=0" };

/* "Ultimo evento": fica na tela para explicar por que a maquina parou */
enum { EV_NENHUM = 0, EV_ENERGIZ, EV_RST_PINO, EV_RST_SOFT, EV_WDG, EV_EMERG, EV_PULSO, EV_FALHA, EV_CICLO };
static const char *const evento_txt[] = { "", "ENERGIZ./QUEDA", "RESET (NRST)", "RESET SOFTWARE", "RESET WATCHDOG",
                                          "EMERGENCIA", "PULSO NO BKIN", "FALHA", "CICLO CONCLUIDO" };

static volatile estado_t estado = ST_INIT;
static volatile uint8_t  falha = F_NENHUMA, evento = EV_NENHUM, evento_falha = 0;
static volatile uint32_t ms = 0;                    /* relogio do controle (conta na interrupcao)   */
static volatile uint32_t t_estado = 0;              /* ms desde a ultima troca de estado            */

/* parametros do menu */
static volatile uint16_t p_alvo = 300, p_sub = 30, p_desc = 30, p_tempo = 0, p_ilim = 12;
static volatile uint8_t  menu_sel = 0;

/* medidas */
static uint16_t adc_buf[ADC_N_SEQ * 3U];            /* preenchido sozinho pelo ADC + DMA            */
static volatile float i_med = 0, vbus = 0, vaux = 0;        /* media de 1,28 ms                     */
static volatile float i_tela = 0, vbus_tela = 0, vaux_tela = 0;
static float    acs_zero = ACS_ZERO_NOMINAL, v_acs = 0;
static volatile uint8_t  adc_ok = 0, acs_zerado = 0, acs_fora = 0;
static volatile uint16_t adc_parado_ms = 0, adc_vivo_ms = 0, pwm0_ms = 0, acs_fora_ms = 0;
static uint32_t ndtr_ant = 0;
static volatile uint8_t  pede_adc = 0;              /* pedido para o laco principal reiniciar o ADC */

/* temperatura (lida no laco principal) */
static volatile float   temp_c = 0;
static volatile uint8_t temp_ok = 0;
static uint8_t  temp_busy = 0;
static uint32_t temp_next = 0;
static volatile uint32_t temp_ultima_ms = 0;

/* controle */
static volatile uint8_t acionando = 0;              /* 1 = malha de corrente comandando o PWM       */
static volatile float sp = 0, i_ref = 0, duty = 0, v_cmd = 0;
static float integ_w = 0, integ_i = 0;
static float i_regime = I_REGIME_INICIAL;           /* corrente de regime aprendida (so atrito)     */
static uint16_t c_estavel = 0;
static uint8_t  em_rampa = 0, falha_viu_liga = 0;
static volatile uint8_t lim_i = 0, lim_v = 0;
static float rampa_desc = 10.0f;
static uint8_t fim_de_ciclo = 0;
static float t_regime = 0, t_semprog = 0, t_limite = 0, rpm_prog = 0;

/* modelo do motor e Hall */
static float r_motor = R_MOTOR_PADRAO, v0_motor = V0_PADRAO;
static float rpm_mod = 0, bias = 0, soma_mod = 0;
static uint16_t n_mod = 0;
static volatile float rpm_est = 0, rpm_hall = 0;
static float rpm_hall_ant = 0;
static volatile uint8_t hall_valido = 0, hall_visto = 0, hall_conf = 0;
static volatile uint16_t hall_ms = 0, hall_ok_ms = 0, sem_hall_ms = 0;
static uint32_t tim2_hz = 1000000U, hall_min_ticks = 1;
static volatile uint32_t hall_cap_ant = 0, hall_periodo = 0;      /* escritas na interrupcao do TIM2 */
static volatile uint8_t  hall_tem_ant = 0, hall_evt = 0;

/* medicao de R na partida */
static uint8_t  ident_fase = 0, ident_acum = 0;
static uint16_t ident_t = 0, ident_n = 0;
static float    ident_sv = 0, ident_si = 0, ident_v1 = 0, ident_i1 = 0;

/* emergencia */
enum { SRC_INDEF = 0, SRC_BOTAO, SRC_PULSO };
static volatile uint8_t  emerg_src = SRC_INDEF;
static volatile uint16_t brk_ruido = 0, t_solto = 0;

/* contadores de protecao */
static uint16_t c_pico = 0, c_sobre = 0, c_vbl = 0, c_vbh = 0, c_vaux = 0, c_aberto = 0, c_chave = 0;

/* PWM */
static uint32_t pwm_top = 3360;                     /* contagens em um periodo (ARR + 1)            */
static uint32_t janela_adc = 1176;                  /* contagens que o ADC leva nos 3 canais        */

/* encoder */
static int16_t enc_last = 0;

/* =====================================================================
 *  SAIDAS SIMPLES
 * ===================================================================== */
#define BUZZ(x)  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define FANW(x)  HAL_GPIO_WritePin(FAN_GPIO_Port, FAN_Pin, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define LEDB(x)  HAL_GPIO_WritePin(LED_BOTAO_GPIO_Port, LED_BOTAO_Pin, (x) ? GPIO_PIN_SET : GPIO_PIN_RESET)

static float absf(float x) { return (x < 0.0f) ? -x : x; }
static float limita(float x, float lo, float hi) { return (x < lo) ? lo : ((x > hi) ? hi : x); }
static int32_t limitai(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* Buzzer: "n" bipes de on_ms ligado / off_ms desligado (n = 255 -> toca ate mandar parar) */
static uint8_t  beep_n = 0, beep_fase = 0;
static uint16_t beep_on = 0, beep_off = 0, beep_t = 0;
static void beep(uint16_t on_ms, uint16_t off_ms, uint8_t n) { beep_on = on_ms; beep_off = off_ms; beep_n = n; beep_fase = 0; beep_t = off_ms; }
static void beep_para(void) { beep_n = 0; }

static void sinalizacao_1k(void)
{
    /* buzzer */
    if (beep_n == 0U) { BUZZ(0); beep_fase = 0; }
    else if (beep_fase == 0U) { if (++beep_t >= beep_off) { BUZZ(1); beep_fase = 1; beep_t = 0; } }
    else if (++beep_t >= beep_on) { BUZZ(0); beep_fase = 0; beep_t = 0; if (beep_n != 255U) beep_n--; }

    /* LED do botao: aceso = motor acionado; piscando rapido = falha/emergencia; lento = aguardando rearme */
    switch (estado) {
        case ST_ACELERA: case ST_REGIME: case ST_DESACELERA: LEDB(1); break;
        case ST_FALHA: case ST_EMERG: LEDB((ms % 250U) < 125U); break;
        case ST_REARME: LEDB((ms % 1000U) < 500U); break;
        default: LEDB(0); break;
    }
}

/* =====================================================================
 *  PWM
 * ===================================================================== */
static uint32_t tim_clk_apb1(void) { uint32_t p = HAL_RCC_GetPCLK1Freq(); return ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) ? p : 2U * p; }
static uint32_t tim_clk_apb2(void) { uint32_t p = HAL_RCC_GetPCLK2Freq(); return ((RCC->CFGR & RCC_CFGR_PPRE2) == RCC_CFGR_PPRE2_DIV1) ? p : 2U * p; }

static void pwm_init(void)
{
    uint32_t clk = tim_clk_apb2();
    pwm_top = clk / PWM_FREQ_HZ;
    janela_adc = (uint32_t)((float)clk * 14.0e-6f);          /* 3 canais x 4,6 us = ~14 us */
    __HAL_TIM_SET_AUTORELOAD(&htim1, pwm_top - 1U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);

    /* Canal 2 em PWM modo 2: a borda de subida (em CNT = CCR2) dispara o ADC */
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM2;
    oc.Pulse = pwm_top / 2U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2);

    htim1.Instance->EGR = TIM_EGR_UG;                         /* aplica o periodo novo ja */
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    __HAL_TIM_MOE_ENABLE(&htim1);
}

/* Aplica o duty (0 a 1) e escolhe o instante da leitura do ADC: no meio do intervalo mais longo
 * (MOSFET ligado ou desligado), longe das bordas de chaveamento, que e onde esta o ruido. */
static void pwm_aplica(float d)
{
    if (d < 0.0f) d = 0.0f;
    if (d > DUTY_ABS_MAX) d = DUTY_ABS_MAX;
    uint32_t c1 = (uint32_t)(d * (float)pwm_top);
    uint32_t ini, len;
    if (c1 >= pwm_top / 2U) { ini = 0U;  len = c1; }
    else                    { ini = c1;  len = pwm_top - c1; }
    uint32_t c2 = ini + (len - janela_adc) / 2U;
    if (c2 < 1U) c2 = 1U;
    if (c2 > pwm_top - 2U) c2 = pwm_top - 2U;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, c1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, c2);
    duty = d;
}

/* Rearma a saida do PWM depois de um corte pelo BKIN. So funciona com o botao de emergencia solto. */
static void pwm_rearma(void)
{
    pwm_aplica(0.0f);
    htim1.Instance->EGR = TIM_EGR_UG;                         /* garante duty 0 antes de liberar a saida */
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    __HAL_TIM_MOE_ENABLE(&htim1);
}

/* =====================================================================
 *  BOTOES (filtro de 30 ms)
 * ===================================================================== */
typedef struct { GPIO_TypeDef *port; uint16_t pin; GPIO_PinState ativo, estavel; uint8_t cnt, nivel, evt; } btn_t;

static btn_t b_na  = { CHAVE_NA_GPIO_Port, CHAVE_NA_Pin, GPIO_PIN_RESET, GPIO_PIN_SET, 0, 0, 0 };  /* fechado = LIGA    */
static btn_t b_nf  = { CHAVE_NF_GPIO_Port, CHAVE_NF_Pin, GPIO_PIN_RESET, GPIO_PIN_SET, 0, 0, 0 };  /* fechado = DESLIGA */
static btn_t b_enc = { ENC_SW_GPIO_Port,   ENC_SW_Pin,   GPIO_PIN_RESET, GPIO_PIN_SET, 0, 0, 0 };  /* clique do encoder */

static void btn_init(btn_t *b) { b->estavel = HAL_GPIO_ReadPin(b->port, b->pin); b->nivel = (b->estavel == b->ativo); b->cnt = 0; b->evt = 0; }
static void btn_scan(btn_t *b)
{
    GPIO_PinState raw = HAL_GPIO_ReadPin(b->port, b->pin);
    if (raw == b->estavel) b->cnt = 0;
    else if (++b->cnt >= 3U) { b->estavel = raw; b->cnt = 0; b->nivel = (raw == b->ativo); if (b->nivel) b->evt = 1; }
}

/* =====================================================================
 *  TROCAS DE ESTADO
 * ===================================================================== */
static void muda_estado(estado_t e) { estado = e; t_estado = 0; }

static void para_motor(void)
{
    acionando = 0; sp = 0; i_ref = 0; integ_w = 0; integ_i = 0; v_cmd = 0; lim_i = lim_v = 0; ident_fase = 0; ident_acum = 0;
    pwm_aplica(0.0f);
}

static void entra_falha(uint8_t f)
{
    if (estado == ST_FALHA) return;
    para_motor();
    falha = f; evento = EV_FALHA; evento_falha = f; falha_viu_liga = 0;
    muda_estado(ST_FALHA);
    beep(500, 300, 255);
}

static void entra_emerg(uint8_t pino)
{
    para_motor();
    emerg_src = pino ? SRC_BOTAO : SRC_INDEF;
    t_solto = 0;
    muda_estado(ST_EMERG);
    beep(150, 150, 255);
}

/* =====================================================================
 *  MEDIDAS ANALOGICAS (1 kHz)
 * ===================================================================== */
static void medidas_1k(void)
{
    /* O ADC esta vivo se o contador do DMA mudou desde a ultima vez */
    uint32_t ndtr = __HAL_DMA_GET_COUNTER(hadc1.DMA_Handle);
    if (ndtr != ndtr_ant) { ndtr_ant = ndtr; adc_parado_ms = 0; if (adc_vivo_ms < 1000U) adc_vivo_ms++; }
    else { if (adc_parado_ms < 60000U) adc_parado_ms++; if (adc_parado_ms >= 3U) adc_vivo_ms = 0; }
    adc_ok = (adc_vivo_ms >= 4U);                       /* 4 ms seguidos = buffer inteiro renovado */

    if (duty == 0.0f) { if (pwm0_ms < 60000U) pwm0_ms++; } else pwm0_ms = 0;
    if (!adc_ok) return;                                /* mantem os ultimos valores */

    uint32_t s_i = 0, s_vb = 0, s_va = 0;
    const volatile uint16_t *p = adc_buf;
    for (uint32_t k = 0; k < ADC_N_SEQ; k++) { s_i += p[0]; s_vb += p[1]; s_va += p[2]; p += 3; }
    const float k_adc = ADC_VREF / (4095.0f * (float)ADC_N_SEQ);
    v_acs = (float)s_i * k_adc;
    vbus  = (float)s_vb * k_adc * VBUS_RATIO;
    vaux  = (float)s_va * k_adc * VAUX_RATIO;

    /* Zero do ACS712: reajustado sempre que o PWM esta desligado ha mais de 0,3 s. Assim a deriva
     * com a temperatura nao vira erro de corrente. Se com o PWM desligado a leitura estiver longe
     * do zero, ha corrente de verdade (MOSFET em curto) ou o sensor esta com defeito. */
    if (pwm0_ms >= 300U) {
        uint8_t perto = acs_zerado ? (absf(v_acs - acs_zero) <= ACS_ZERO_DERIVA)
                                   : (absf(v_acs - ACS_ZERO_NOMINAL) <= ACS_ZERO_JANELA);
        if (perto) {
            if (!acs_zerado) { acs_zero = v_acs; acs_zerado = 1; }
            else acs_zero += 0.002f * (v_acs - acs_zero);
            acs_fora_ms = 0; acs_fora = 0;
        } else if (pwm0_ms >= 1500U) {
            if (acs_fora_ms < 60000U) acs_fora_ms++;
            if (acs_fora_ms >= 500U) acs_fora = 1;
        }
    }

    /* Corrente em modulo: funciona mesmo se o ACS712 estiver ligado com o sentido invertido */
    i_med = absf(v_acs - acs_zero) / ACS_V_POR_A;

    i_tela    += 0.01f * (i_med - i_tela);              /* valores "calmos" para o display */
    vbus_tela += 0.01f * (vbus - vbus_tela);
    vaux_tela += 0.01f * (vaux - vaux_tela);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)     /* estouro (overrun) do ADC: os canais podem embaralhar */
{
    (void)hadc;
    pede_adc = 1;                                       /* o laco principal reinicia o ADC + DMA */
    adc_vivo_ms = 0; adc_ok = 0;
}

/* =====================================================================
 *  EMERGENCIA / BKIN (1 kHz)
 *  O corte do PWM e feito pelo hardware do TIM1 no mesmo instante. Aqui o programa so percebe
 *  que o corte aconteceu (bit MOE zerado) e leva a maquina de estados para EMERGENCIA.
 * ===================================================================== */
static void emergencia_1k(void)
{
    uint8_t pino = (HAL_GPIO_ReadPin(EMERG_GPIO_Port, EMERG_Pin) == GPIO_PIN_SET);   /* 1 = botao acionado */
    uint8_t moe  = ((htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U);

    if (estado == ST_EMERG) {
        if (pino) { emerg_src = SRC_BOTAO; t_solto = 0; } else if (t_solto < 60000U) t_solto++;
        if (emerg_src == SRC_INDEF && t_estado >= 20U) { emerg_src = SRC_PULSO; if (brk_ruido < 65535U) brk_ruido++; }
        if (t_estado >= 1000U && t_solto >= 300U) {     /* botao solto: libera a saida (duty 0) e espera o rearme */
            pwm_rearma();
            evento = (emerg_src == SRC_BOTAO) ? EV_EMERG : EV_PULSO;
            beep_para();
            muda_estado(ST_REARME);
        }
        return;
    }
    if (estado == ST_FALHA) { if (!moe && !pino) pwm_rearma(); return; }

    if (!moe) {
        if (acionando || pino) entra_emerg(pino);       /* cortou com o motor acionado, ou o botao esta acionado */
        else { pwm_rearma(); evento = EV_PULSO; if (brk_ruido < 65535U) brk_ruido++; }   /* pulso de ruido, motor parado */
    } else if (pino) {                                  /* botao acionado e o hardware nao cortou: corta por software */
        __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
        entra_emerg(1);
    }
}

/* =====================================================================
 *  SENSOR HALL
 * ===================================================================== */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)   /* interrupcao: um pulso do Hall */
{
    if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) {
        uint32_t cap = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
        if (hall_tem_ant) {
            uint32_t p = cap - hall_cap_ant;
            if (p < hall_min_ticks) return;             /* rapido demais = ruido, ignora */
            hall_periodo = p;
            hall_evt = 2;                               /* periodo valido */
        } else {
            hall_evt = 1;                               /* primeiro pulso: so marca o instante */
        }
        hall_cap_ant = cap;
        hall_tem_ant = 1;
    }
}

/* Rotacao estimada = modelo do motor (continuo) + correcao pelo Hall (a cada pulso).
 * O Hall da 1 pulso por volta: em baixa rotacao isso e menos de 2 medidas por segundo, pouco para
 * controlar. O modelo (tensao aplicada menos a queda R.I, dividida pela constante do motor) da a
 * rotacao a todo instante; o Hall, que e exato, corrige o erro do modelo aos poucos. */
static void rotacao_1k(void)
{
    /* modelo */
    float vm = (duty > 0.0f) ? (duty * (vbus + VD_DIODO) - VD_DIODO) : 0.0f;    /* tensao media no motor */
    float r  = (vm - v0_motor - r_motor * i_med) / KE_RPM;
    if (r < 0.0f || !acionando || ident_fase != 0U) r = 0.0f;   /* durante a medicao de R o motor esta parado */
    rpm_mod += 0.04f * (r - rpm_mod);                   /* filtro de 25 ms */
    soma_mod += rpm_mod; if (n_mod < 60000U) n_mod++;
    if (ident_acum) { ident_sv += vm; ident_si += i_med; ident_n++; }

    /* Hall */
    uint8_t evt; uint32_t per;
    __disable_irq(); evt = hall_evt; per = hall_periodo; hall_evt = 0; __enable_irq();
    if (evt != 0U) {
        hall_ms = 0;
        if (evt == 2U && per > 0U) {
            float rh = 60.0f * (float)tim2_hz / ((float)per * (float)PULSOS_POR_VOLTA);
            float rh_ant = rpm_hall_ant;
            rpm_hall_ant = rh; rpm_hall = rh; hall_valido = 1;
            if (acionando && ident_fase == 0U && n_mod > 0U) {
                float est = soma_mod / (float)n_mod + bias;   /* media do modelo no mesmo intervalo do pulso */
                if (est < 0.0f) est = 0.0f;
                /* So confia no Hall se a leitura for coerente com o modelo E com o pulso anterior, duas
                 * vezes seguidas. Isso descarta pulsos falsos de ruido (ex.: sensor desconectado). */
                if (absf(rh - est) <= 30.0f + 0.4f * est && absf(rh - rh_ant) <= 10.0f + 0.25f * rh_ant) {
                    if (hall_conf < 3U) hall_conf++;
                    if (hall_conf >= 2U) {
                        float lim = 30.0f + 0.2f * rh;
                        bias += 0.35f * limita(rh - est, -lim, lim);
                        lim = 40.0f + 0.35f * est;
                        bias = limita(bias, -lim, lim);
                        hall_visto = 1; hall_ok_ms = 0; sem_hall_ms = 0;
                    }
                } else hall_conf = 0;
            }
        }
        soma_mod = 0; n_mod = 0;
    } else if (hall_ms < 60000U) {
        hall_ms++;
        if (hall_ms >= 2500U && hall_valido) {          /* sem pulsos ha 2,5 s: descarta o historico */
            hall_valido = 0;
            __disable_irq(); hall_tem_ant = 0; __enable_irq();
        }
    }

    if (acionando) {
        if (hall_ok_ms < 60000U) hall_ok_ms++;          /* tempo desde o ultimo pulso aceito */
        float e = rpm_mod + bias;
        rpm_est = (e > 0.0f) ? e : 0.0f;
    } else if (hall_valido) {                           /* motor desligado: so o Hall sabe se o cesto ainda gira */
        float rh = rpm_hall;
        float teto = 60000.0f / ((float)hall_ms * (float)PULSOS_POR_VOLTA + 1.0f);
        rpm_est = (teto < rh) ? teto : rh;
    } else {
        rpm_est = 0.0f;
    }
}

/* =====================================================================
 *  MALHA DE CORRENTE (1 kHz) - PI que calcula a tensao a aplicar no motor
 * ===================================================================== */
static void malha_corrente_1k(void)
{
    if (!acionando || adc_parado_ms > 20U || !(htim1.Instance->BDTR & TIM_BDTR_MOE)) {
        integ_i = 0; v_cmd = 0; lim_v = 0;
        pwm_aplica(0.0f);
        return;
    }
    float vmax = DUTY_ABS_MAX * (vbus + VD_DIODO) - VD_DIODO;     /* o que o barramento consegue entregar */
    if (vmax > V_MOTOR_MAX) vmax = V_MOTOR_MAX;
    if (vmax < 0.0f) vmax = 0.0f;

    float e = i_ref - i_med;
    float u = KP_I * e + integ_i;
    uint8_t sat = 0;
    if (u > vmax)      { u = vmax; sat = 1; if (e < 0.0f) integ_i += KI_I * e * DT_1K; }   /* anti-windup */
    else if (u < 0.0f) { u = 0.0f;          if (e > 0.0f) integ_i += KI_I * e * DT_1K; }
    else               { integ_i += KI_I * e * DT_1K; }
    integ_i = limita(integ_i, 0.0f, vmax);
    lim_v = sat;
    v_cmd = u;

    /* tensao -> duty. Dividir por VBUS a cada milissegundo cancela a ondulacao de 120 Hz do barramento. */
    pwm_aplica((u > 0.02f) ? (u + VD_DIODO) / (vbus + VD_DIODO) : 0.0f);
}

/* =====================================================================
 *  MALHA DE ROTACAO (100 Hz) - PI que calcula a corrente pedida a malha interna
 * ===================================================================== */
static void malha_rotacao_100(void)
{
    float ilim = (float)p_ilim;
    float e = sp - rpm_est;
    float u = KP_W * e + integ_w;
    uint8_t sat_hi = 0, sat_lo = 0;
    if (u > ilim) { u = ilim; sat_hi = 1; } else if (u < 0.0f) { u = 0.0f; sat_lo = 1; }
    /* anti-windup: nao integra quando a saida (corrente ou tensao) ja esta no limite; */
    /* erro grande conta so ate 15 rpm no integrador: longe do alvo quem trabalha e o proporcional,
     * e o integrador nao "enche" a ponto de fazer a rotacao passar do alvo */
    if (!((sat_hi || lim_v) && e > 0.0f) && !(sat_lo && e < 0.0f)) integ_w += (KP_W / TI_W) * limita(e, -15.0f, 15.0f) * DT_100;
    integ_w = limita(integ_w, 0.0f, ilim);
    i_ref = u;
    lim_i = (uint8_t)(sat_hi && !lim_v);                 /* limite de corrente de verdade (nao falta de tensao) */
}

/* Fim de rampa: durante a aceleracao o integrador guarda a corrente de atrito MAIS a corrente que
 * acelera o cesto. Quando a rampa acaba, a parcela de aceleracao deixa de ser necessaria; se ela
 * ficasse no integrador, a rotacao passaria do alvo (sobressinal), principalmente com o cesto cheio.
 * Por isso o integrador volta para a corrente de regime aprendida nas ultimas vezes. */
static void fim_de_rampa(uint8_t subindo)
{
    if (subindo)  { if (integ_w > i_regime) integ_w = i_regime; }
    else          { if (integ_w < i_regime) integ_w = i_regime; }
    c_estavel = 0;
}

/* Aprende a corrente de regime: rotacao no alvo e estavel ha mais de 3 s */
static void aprende_regime(void)
{
    float e = sp - rpm_est;
    if (!em_rampa && e > -5.0f && e < 5.0f && !lim_i && !lim_v) { if (c_estavel < 60000U) c_estavel++; } else c_estavel = 0;
    if (c_estavel >= 300U) i_regime += 0.01f * (limita(i_ref, 1.0f, (float)p_ilim) - i_regime);
}

/* =====================================================================
 *  MEDICAO DA RESISTENCIA DO MOTOR NA PARTIDA (0,3 s, motor ainda parado)
 *  Dois degraus de corrente abaixo da corrente que move o motor: R = dV / dI.
 *  Retorna 1 quando terminou.
 * ===================================================================== */
static uint8_t ident_100(void)
{
    ident_t += 10U;
    if (ident_fase == 1U) {
        i_ref = 0.5f * I_PARTIDA;
        if (ident_t == 100U) { ident_sv = ident_si = 0; ident_n = 0; ident_acum = 1; }
        if (ident_t >= 150U) {
            ident_acum = 0;
            ident_v1 = ident_sv / (float)ident_n; ident_i1 = ident_si / (float)ident_n;
            if (ident_i1 < 0.3f && v_cmd > 3.0f) { entra_falha(F_MOTOR_ABERTO); return 0; }
            ident_fase = 2; ident_t = 0;
        }
        return 0;
    }
    i_ref = I_PARTIDA;
    if (ident_t == 100U) { ident_sv = ident_si = 0; ident_n = 0; ident_acum = 1; }
    if (ident_t >= 150U) {
        ident_acum = 0;
        float v2 = ident_sv / (float)ident_n, i2 = ident_si / (float)ident_n;
        if (i2 < 0.3f && v_cmd > 3.0f) { entra_falha(F_MOTOR_ABERTO); return 0; }
        float di = i2 - ident_i1;
        if (di > 0.4f * I_PARTIDA && v2 > ident_v1) {
            float r = (v2 - ident_v1) / di;
            v0_motor = limita(v2 - r * i2, -0.3f, 1.2f);
            r_motor  = limita(0.95f * r, 0.25f, 0.60f);   /* um pouco abaixo do medido: compensar R a mais deixa o controle instavel */
        }
        ident_fase = 0;
        return 1;
    }
    return 0;
}

/* =====================================================================
 *  MENU (encoder)
 * ===================================================================== */
static void aplica_param(int16_t n)
{
    switch (menu_sel) {
        case 0:  p_alvo  = (uint16_t)limitai((int32_t)p_alvo  + n * 10, ALVO_MIN, ALVO_MAX);   break;
        case 1:  p_sub   = (uint16_t)limitai((int32_t)p_sub   + n * 5,  RAMPA_MIN, RAMPA_MAX); break;
        case 2:  p_desc  = (uint16_t)limitai((int32_t)p_desc  + n * 5,  RAMPA_MIN, RAMPA_MAX); break;
        case 3:  p_tempo = (uint16_t)limitai((int32_t)p_tempo + n * 10, 0, TEMPO_MAX);         break;
        default: p_ilim  = (uint16_t)limitai((int32_t)p_ilim  + n,      ILIM_MIN, ILIM_MAX);   break;
    }
}

/* =====================================================================
 *  PARTIDA
 * ===================================================================== */
static uint8_t intertravamentos(void)       /* devolve o codigo da falha que impede a partida (0 = tudo certo) */
{
    if (!adc_ok)                                    return F_ADC;
    if (!acs_zerado || acs_fora)                    return F_SENS_CORR;
    if (vbus > VBUS_MAX)                            return F_VBUS_ALTO;
    if (vbus < VBUS_MIN_PARTIDA)                    return F_VBUS_BAIXO;
    if (vaux < VAUX_MIN || vaux > VAUX_MAX)         return F_VAUX;
#if EXIGE_SENSOR_TEMP
    if (!temp_ok)                                   return F_SENS_TEMP;
#endif
    if (temp_ok && temp_c >= TEMP_START_MAX_C)      return F_SOBRETEMP;
    return F_NENHUMA;
}

static void parte(void)
{
    uint8_t f = intertravamentos();
    if (f != F_NENHUMA) { entra_falha(f); return; }

    em_rampa = 0; c_estavel = 0;
    sp = 0; integ_w = I_PARTIDA; integ_i = 0; i_ref = 0; bias = 0; rpm_mod = 0; soma_mod = 0; n_mod = 0;
    hall_visto = 0; hall_conf = 0; hall_ok_ms = 0; sem_hall_ms = 0;
    t_regime = 0; t_semprog = 0; t_limite = 0; rpm_prog = 0; fim_de_ciclo = 0;
    c_pico = c_sobre = c_vbl = c_vaux = c_aberto = 0;
#if MEDE_R_NA_PARTIDA
    ident_fase = 1; ident_t = 0; ident_acum = 0;
#else
    ident_fase = 0;
#endif
    acionando = 1;
    muda_estado(ST_ACELERA);
    beep(100, 100, 1);
}

/* =====================================================================
 *  PROTECOES
 * ===================================================================== */
static void protecao_rapida_1k(void)        /* sobrecorrente: reage em 3 ms */
{
    if (!acionando || !adc_ok) { c_pico = 0; return; }
    if (i_med > I_PICO_A) { if (++c_pico >= 3U) entra_falha(F_SOBRECORR); } else c_pico = 0;
}

static void protecoes_100(void)
{
    uint8_t moe = ((htim1.Instance->BDTR & TIM_BDTR_MOE) != 0U);
    uint8_t f = F_NENHUMA;

    /* --- valem em qualquer estado --- */
    c_vbh = (adc_ok && vbus > VBUS_MAX) ? (uint16_t)(c_vbh + 1U) : 0U;
    if (c_vbh >= 30U) f = F_VBUS_ALTO;
    if (temp_ok && temp_c >= TEMP_MAX_C) f = F_SOBRETEMP;
    if (moe && adc_parado_ms > (acionando ? 200U : 2000U)) f = F_ADC;
    if (acs_fora && !acionando)                          /* corrente com o PWM desligado ha mais de 2 s */
        f = (v_acs < 0.3f || v_acs > 3.0f) ? F_SENS_CORR : F_I_PWM0;   /* sensor solto x MOSFET em curto */
    if (c_chave >= 200U) f = F_CHAVE;

    /* --- so com o motor acionado --- */
    if (acionando) {
        float ilim = (float)p_ilim;
        c_sobre = (i_med > ilim + 4.0f) ? (uint16_t)(c_sobre + 1U) : 0U;
        c_vbl   = (vbus < VBUS_MIN) ? (uint16_t)(c_vbl + 1U) : 0U;
        c_vaux  = (vaux < VAUX_MIN || vaux > VAUX_MAX) ? (uint16_t)(c_vaux + 1U) : 0U;
        if (c_sobre >= 15U) f = F_SOBRECORR;
        if (c_vbl >= 30U)   f = F_VBUS_BAIXO;
        if (c_vaux >= 50U)  f = F_VAUX;
#if EXIGE_SENSOR_TEMP
        if (!temp_ok && (ms - temp_ultima_ms) > 5000U) f = F_SENS_TEMP;
#endif
        /* Sobrecarga: no limite de corrente e a rotacao nao sobe (travado), ou tempo demais no limite */
        if (lim_i && ident_fase == 0U && i_med > 0.85f * ilim) {
            t_limite += DT_100;
            if (rpm_est > rpm_prog + 5.0f) { rpm_prog = rpm_est; t_semprog = 0; } else t_semprog += DT_100;
            if (t_semprog >= T_SEM_PROGRESSO_S || t_limite >= T_LIMITE_MAX_S) f = F_SOBRECARGA;
        } else {
            t_semprog = 0; rpm_prog = rpm_est;
            if (t_limite > 0.0f) t_limite -= 0.5f * DT_100;
        }
        /* Motor aberto: ha tensao aplicada e nao passa corrente (rodando, o motor sempre consome > 3 A) */
        if (ident_fase == 0U && estado != ST_DESACELERA && v_cmd > 2.0f && i_med < 0.4f) { if (++c_aberto >= 150U) f = F_MOTOR_ABERTO; }
        else c_aberto = 0;
        /* Hall: se ja deu pulsos nesta partida e sumiu (ou e obrigatorio e nunca apareceu) com o motor girando */
        if ((hall_visto || HALL_OBRIGATORIO) && rpm_est > 120.0f && hall_ok_ms >= 2500U) {
            if (sem_hall_ms < 60000U) sem_hall_ms += 10U;
            if (sem_hall_ms >= 1500U) f = F_SEM_HALL;
        } else sem_hall_ms = 0;
    }
    if (f != F_NENHUMA && estado != ST_FALHA && estado != ST_EMERG) entra_falha(f);
}

/* =====================================================================
 *  TAREFA DE 10 ms: botoes, chave, menu, maquina de estados, rampa e malha de rotacao
 * ===================================================================== */
static void tarefa_100(void)
{
    static uint8_t liga = 0, fan = 0;
    static uint16_t c_desliga = 0, c_parado = 0;

    /* 1) botoes e chave LIGA/DESLIGA (por NIVEL: vale a posicao da chave, nao o instante em que virou) */
    btn_scan(&b_na); btn_scan(&b_nf); btn_scan(&b_enc);
    uint8_t ev_sw = b_enc.evt; b_enc.evt = 0;
#if CHAVE_USA_NF
    if (b_na.nivel && !b_nf.nivel)      { liga = 1; c_chave = 0; }
    else if (!b_na.nivel && b_nf.nivel) { liga = 0; c_chave = 0; }
    else {                                              /* os dois contatos iguais: fio solto ou contato ruim */
        if (c_chave < 60000U) c_chave++;
        if (c_chave >= 10U) liga = 0;                   /* 100 ms assim -> trata como DESLIGA (lado seguro)   */
    }
#else
    liga = b_na.nivel; c_chave = 0;
#endif
    c_desliga = liga ? 0U : (uint16_t)((c_desliga < 60000U) ? c_desliga + 1U : c_desliga);

    /* 2) encoder: clique troca o item; giro altera o valor (parado, aguardando rearme ou em regime) */
    if (ev_sw && estado != ST_FALHA) menu_sel = (uint8_t)((menu_sel + 1U) % 5U);
    int16_t cnt  = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    int16_t diff = (int16_t)(cnt - enc_last);
    if (estado != ST_PARADO && estado != ST_REARME && estado != ST_REGIME) enc_last = cnt;
    else if (diff >= ENC_COUNTS_PER_STEP || diff <= -ENC_COUNTS_PER_STEP) {
        int16_t n = (int16_t)(diff / ENC_COUNTS_PER_STEP);
        enc_last = (int16_t)(enc_last + n * ENC_COUNTS_PER_STEP);
#if ENC_INVERT
        n = (int16_t)-n;
#endif
        aplica_param(n);
    }

    /* 3) maquina de estados */
    float alvo = (float)p_alvo;
    switch (estado) {
        case ST_INIT:                                   /* autoteste com o PWM desligado */
            if (t_estado >= 500U) {
                uint8_t f = intertravamentos();
                if (f == F_NENHUMA) muda_estado(ST_REARME);
                else if (t_estado >= 4000U) entra_falha(f);
            }
            break;

        case ST_REARME:                                 /* so sai daqui com a chave em DESLIGA */
            if (c_desliga >= 20U) muda_estado(ST_PARADO);
            break;

        case ST_PARADO:
            if (liga && rpm_est < RPM_START_MAX) parte();
            break;

        case ST_ACELERA:
            if (!liga) { rampa_desc = alvo / (float)p_desc; muda_estado(ST_DESACELERA); break; }
            if (ident_fase != 0U) { ident_100(); break; }             /* "PARTINDO...": medindo R */
            if (!(lim_i && (sp - rpm_est) > 20.0f)) sp += (alvo / (float)p_sub) * DT_100;   /* segura a rampa no limite de corrente */
            if (sp >= alvo) { sp = alvo; t_regime = 0; em_rampa = 0; fim_de_rampa(1); muda_estado(ST_REGIME); beep(80, 80, 2); }
            malha_rotacao_100();
            break;

        case ST_REGIME:
            if (!liga) { rampa_desc = alvo / (float)p_desc; muda_estado(ST_DESACELERA); break; }
            if (sp < alvo) {                            /* alvo aumentado pelo encoder: sobe em rampa */
                if (!(lim_i && (sp - rpm_est) > 20.0f)) sp += (alvo / (float)p_sub) * DT_100;
                em_rampa = 1;
                if (sp >= alvo) { sp = alvo; em_rampa = 0; fim_de_rampa(1); }
            } else if (sp > alvo) {                     /* alvo reduzido: desce em rampa */
                sp -= (alvo / (float)p_desc) * DT_100;
                em_rampa = 1;
                if (sp <= alvo) { sp = alvo; em_rampa = 0; fim_de_rampa(0); }
            }
            aprende_regime();
            t_regime += DT_100;
            if (p_tempo > 0U && t_regime >= (float)p_tempo) { fim_de_ciclo = 1; rampa_desc = alvo / (float)p_desc; muda_estado(ST_DESACELERA); break; }
            malha_rotacao_100();
            break;

        case ST_DESACELERA:
            if (acionando) {
                sp -= rampa_desc * DT_100;
                if (sp <= 0.0f) { para_motor(); c_parado = 0; }
                else malha_rotacao_100();
            } else {                                    /* PWM ja desligado: espera o cesto parar */
                if (c_parado < 60000U) c_parado++;
                if ((c_parado >= 50U && rpm_est < 15.0f) || c_parado >= 500U) {
                    if (fim_de_ciclo) { evento = EV_CICLO; beep(300, 200, 3); } else beep(300, 200, 2);
                    muda_estado(liga ? ST_REARME : ST_PARADO);
                }
            }
            break;

        case ST_FALHA:                                  /* reconhecimento: levar a chave a DESLIGA, ou clique com ela em DESLIGA */
            if (liga) falha_viu_liga = 1;
            if (t_estado >= 500U && !liga && (falha_viu_liga || ev_sw)) {
                falha = F_NENHUMA; beep_para();
                acs_fora = 0; acs_fora_ms = 0; c_chave = 0; c_vbh = 0;
                pede_adc = 1;                           /* reinicia o ADC para garantir a ordem dos canais */
                muda_estado(ST_INIT);
            }
            break;

        default: break;                                 /* ST_EMERG e tratado em emergencia_1k() */
    }

    /* 4) protecoes lentas */
    protecoes_100();

    /* 5) ventilador */
    if (acionando || !temp_ok || temp_c >= FAN_ON_C) fan = 1;
    else if (temp_c <= FAN_OFF_C) fan = 0;
    FANW(fan);
}

/* =====================================================================
 *  INTERRUPCAO DE 1 kHz (TIM4)
 * ===================================================================== */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint8_t div10 = 0;
    if (htim->Instance != TIM4) return;
    ms++;
    if (t_estado < 0xFFFFFFF0U) t_estado++;

    medidas_1k();
    emergencia_1k();
    protecao_rapida_1k();
    if (++div10 >= 10U) { div10 = 0; tarefa_100(); }
    malha_corrente_1k();
    rotacao_1k();
    sinalizacao_1k();
}

/* =====================================================================
 *  TEMPERATURA (laco principal; nao bloqueia: inicia, espera 800 ms, le)
 * ===================================================================== */
static void temp_task(uint32_t now)
{
    if ((int32_t)(now - temp_next) < 0) return;
    if (!temp_busy) {
        if (ds18b20_start()) { temp_busy = 1; temp_next = now + 800U; }
        else                 { temp_ok = 0;   temp_next = now + 1000U; }
    } else {
        float t;
        temp_busy = 0; temp_next = now + 200U;
        if (ds18b20_read(&t) && t > -40.0f && t < 125.0f) { temp_c = t; temp_ok = 1; temp_ultima_ms = ms; }
        else temp_ok = 0;
    }
}

/* =====================================================================
 *  DISPLAY (laco principal)
 * ===================================================================== */
static void fmt1(char *out, size_t n, float v)          /* 12.3 sem usar printf de float */
{
    if (v < 0.0f) v = 0.0f;
    if (v > 99.9f) v = 99.9f;
    unsigned x = (unsigned)(v * 10.0f + 0.5f);
    snprintf(out, n, "%2u.%u", (x / 10U) % 100U, x % 10U);
}

static void ui_draw(uint32_t now)
{
    char l[64], a[12], b[12];
    estado_t st = estado;
    uint8_t fase = (uint8_t)((now / 1500U) % 3U);       /* alterna mensagens a cada 1,5 s */
    char ult[32];

    if (evento == EV_FALHA) snprintf(ult, sizeof ult, "ULT: FALHA %02u", (unsigned)evento_falha);
    else                    snprintf(ult, sizeof ult, "ULT: %s", evento_txt[evento]);

    oled_clear();
    switch (st) {
        case ST_INIT:   snprintf(l, sizeof l, "AUTOTESTE..."); break;
        case ST_REARME:
            if (fase == 0U)      snprintf(l, sizeof l, "AGUARDANDO REARME");
            else if (fase == 1U) snprintf(l, sizeof l, "PONHA CHAVE EM DESL.");
            else                 snprintf(l, sizeof l, "%s", ult);
            break;
        case ST_PARADO:
            if (rpm_est > RPM_START_MAX)                 snprintf(l, sizeof l, "PARANDO...");
            else if (fase == 2U && evento != EV_NENHUM)  snprintf(l, sizeof l, "%s", ult);
            else                                         snprintf(l, sizeof l, "PARADO - PRONTO");
            break;
        case ST_ACELERA:    snprintf(l, sizeof l, (ident_fase != 0U) ? "PARTINDO..." : "ACELERANDO"); break;
        case ST_REGIME:
            if (p_tempo > 0U) { int r = (int)p_tempo - (int)t_regime; snprintf(l, sizeof l, "EM REGIME  REST %4dS", r > 0 ? r : 0); }
            else snprintf(l, sizeof l, "EM REGIME");
            break;
        case ST_DESACELERA: snprintf(l, sizeof l, "DESACELERANDO"); break;
        case ST_EMERG:
            if (emerg_src == SRC_PULSO) snprintf(l, sizeof l, "EMERG: PULSO NO BKIN");
            else                        snprintf(l, sizeof l, "EMERGENCIA: BOTAO");
            break;
        default:
            if (fase == 1U) snprintf(l, sizeof l, "DESLIGA P/ RECONHECER");
            else            snprintf(l, sizeof l, "FALHA %02u %s", (unsigned)falha, falha_txt[falha]);
            break;
    }
    oled_text(0, 0, l);

    char h = ' ';
    if (acionando) h = (hall_conf >= 2U && hall_ok_ms < 2500U) ? 'H' : 'E';         /* H = corrigida pelo Hall, E = so estimada */
    snprintf(l, sizeof l, "RPM %4d%c SP %4d", (int)(rpm_est + 0.5f), h, (int)(sp + 0.5f));
    oled_text(0, 1, l);

    if (adc_ok) {
        fmt1(a, sizeof a, i_tela);
        snprintf(l, sizeof l, "I %sA PWM %2d%% %s", a, (int)(duty * 100.0f + 0.5f), lim_i ? "LIM I" : (lim_v ? "LIM V" : ""));
    } else snprintf(l, sizeof l, "I --.-A (ADC PARADO)");
    oled_text(0, 2, l);

    if (adc_ok) { fmt1(a, sizeof a, vbus_tela); fmt1(b, sizeof b, vaux_tela); }
    else { snprintf(a, sizeof a, "--.-"); snprintf(b, sizeof b, "--.-"); }
    if (temp_ok) snprintf(l, sizeof l, "VB%s VA%s T%3dC", a, b, (int)(temp_c + 0.5f));
    else         snprintf(l, sizeof l, "VB%s VA%s T ---", a, b);
    oled_text(0, 3, l);

    /* menu: 5 itens, 4 linhas visiveis */
    uint8_t topo = (menu_sel < 4U) ? 0U : 1U;
    for (uint8_t k = 0; k < 4U; k++) {
        uint8_t it = (uint8_t)(topo + k);
        char m = (it == menu_sel) ? '>' : ' ';
        switch (it) {
            case 0:  snprintf(l, sizeof l, "%cALVO    %4u RPM", m, (unsigned)p_alvo); break;
            case 1:  snprintf(l, sizeof l, "%cSUBIDA  %4u S",   m, (unsigned)p_sub);  break;
            case 2:  snprintf(l, sizeof l, "%cDESCIDA %4u S",   m, (unsigned)p_desc); break;
            case 3:  if (p_tempo == 0U) snprintf(l, sizeof l, "%cTEMPO   CONTINUO", m);
                     else               snprintf(l, sizeof l, "%cTEMPO   %4u S", m, (unsigned)p_tempo);
                     break;
            default: snprintf(l, sizeof l, "%cI LIM   %4u A",   m, (unsigned)p_ilim); break;
        }
        oled_text(0, (uint8_t)(4U + k), l);
    }
}

/* =====================================================================
 *  REGISTRO PELA SERIAL (USB do ST-Link, 115200 baud) - para as curvas do TCC
 *  t_ms;estado;sp;rpm;rpm_hall;i_mA;iref_mA;duty_x1000;vbus_mV;vaux_mV;temp_x10;falha;pulsos_bkin
 * ===================================================================== */
#if REGISTRO_SERIAL
static void registro(void)
{
    char l[112];
    __disable_irq();
    uint32_t t = ms; int e = (int)estado; float a = sp, b = rpm_est, c = hall_valido ? rpm_hall : 0.0f, d = i_med, f = i_ref, g = duty, h = vbus, i = vaux;
    __enable_irq();
    int n = snprintf(l, sizeof l, "%lu;%d;%d;%d;%d;%d;%d;%d;%d;%d;%d;%u;%u\r\n", (unsigned long)t, e, (int)a, (int)b, (int)c,
                     (int)(d * 1000.0f), (int)(f * 1000.0f), (int)(g * 1000.0f), (int)(h * 1000.0f), (int)(i * 1000.0f),
                     temp_ok ? (int)(temp_c * 10.0f) : -999, (unsigned)falha, (unsigned)brk_ruido);
    if (n > 0) HAL_UART_Transmit(&huart2, (uint8_t *)l, (uint16_t)n, 30);
}
#endif

/* =====================================================================
 *  WATCHDOG (acesso direto aos registradores; nao precisa habilitar nada no CubeMX)
 * ===================================================================== */
static void wdg_inicia(void)
{
#if USA_WATCHDOG
    IWDG->KR  = 0xCCCCU;       /* liga (so desliga com reset)   */
    IWDG->KR  = 0x5555U;       /* libera a escrita              */
    IWDG->PR  = 4U;            /* 32 kHz / 64 = 500 Hz          */
    IWDG->RLR = 1000U;         /* 1000 / 500 Hz = 2 s           */
    for (volatile uint32_t k = 0; k < 500000U && IWDG->SR != 0U; k++) { }   /* espera os valores serem aceitos */
    IWDG->KR  = 0xAAAAU;
#endif
}
static void wdg_alimenta(void)
{
#if USA_WATCHDOG
    IWDG->KR = 0xAAAAU;
#endif
}

/* =====================================================================
 *  INICIALIZACAO E LACO PRINCIPAL
 * ===================================================================== */
void app_init(void)
{
    BUZZ(0); FANW(0); LEDB(0);

    /* Por que o micro reiniciou? Fica na tela como "ultimo evento". */
    uint32_t csr = RCC->CSR;
    if (csr & RCC_CSR_IWDGRSTF)                           evento = EV_WDG;
    else if (csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF))   evento = EV_ENERGIZ;
    else if (csr & RCC_CSR_SFTRSTF)                       evento = EV_RST_SOFT;
    else                                                  evento = EV_RST_PINO;
    RCC->CSR |= RCC_CSR_RMVF;

    HAL_NVIC_DisableIRQ(DMA2_Stream0_IRQn);             /* o DMA do ADC trabalha sozinho, sem interrupcao   */
    HAL_NVIC_DisableIRQ(TIM1_BRK_TIM9_IRQn);            /* o corte de emergencia e feito pelo hardware      */
    __HAL_DBGMCU_FREEZE_TIM1();                         /* pausar no depurador = PWM desligado              */
    __HAL_DBGMCU_FREEZE_TIM4();
    __HAL_DBGMCU_FREEZE_IWDG();

    oled_init();
    oled_text(0, 3, "INICIANDO...");
    oled_update_all();

    pwm_init();

    tim2_hz = tim_clk_apb1() / (htim2.Init.Prescaler + 1U);
    hall_min_ticks = (uint32_t)(60.0f * (float)tim2_hz / ((float)PULSOS_POR_VOLTA * (float)ALVO_MAX * 2.0f));
    if (hall_min_ticks == 0U) hall_min_ticks = 1U;
    HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2);         /* Hall    */
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);     /* encoder */
    enc_last = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);

    ds18b20_init();
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_N_SEQ * 3U);

    btn_init(&b_na); btn_init(&b_nf); btn_init(&b_enc);
    muda_estado(ST_INIT);

    HAL_NVIC_EnableIRQ(TIM4_IRQn);
    HAL_TIM_Base_Start_IT(&htim4);                      /* a partir daqui o controle roda sozinho, 1000x por segundo */
    wdg_inicia();
#if REGISTRO_SERIAL
    static const char cab[] = "t_ms;estado;sp;rpm;rpm_hall;i_mA;iref_mA;duty_x1000;vbus_mV;vaux_mV;temp_x10;falha;pulsos_bkin\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t *)cab, (uint16_t)(sizeof cab - 1U), 50);
#endif
    beep(60, 60, 1);
}

void app_loop(void)
{
    static uint32_t t_ui = 0, t_log = 0, t_adc = 0, ms_ant = 0;
    uint32_t now = HAL_GetTick();

    /* Watchdog: so e alimentado se a interrupcao de controle continua rodando */
    if (ms != ms_ant) { ms_ant = ms; wdg_alimenta(); }

    /* Reinicio do ADC: pedido pelo controle (overrun, reconhecimento de falha) ou ADC parado com a saida liberada */
    if (!pede_adc && adc_parado_ms > 30U && (htim1.Instance->BDTR & TIM_BDTR_MOE) && (now - t_adc) >= 100U) pede_adc = 1;
    if (pede_adc) {
        pede_adc = 0; t_adc = now;
        HAL_ADC_Stop_DMA(&hadc1);
        HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_N_SEQ * 3U);
    }

    temp_task(now);

    if ((now - t_ui) >= 200U) { t_ui = now; ui_draw(now); }
    oled_task(now);

#if REGISTRO_SERIAL
    if ((now - t_log) >= 100U) { t_log = now; registro(); }
#else
    (void)t_log;
#endif
}
