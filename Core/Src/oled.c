/*
 * Display OLED SSD1306 128x64 por I2C - versao tolerante a ruido.
 *
 * O que mudou em relacao a versao anterior:
 *  - Toda transmissao e conferida. Depois de 3 erros seguidos o barramento I2C e destravado
 *    (9 pulsos de clock + STOP), o periferico I2C e reiniciado e o display e reconfigurado.
 *    Antes, um unico pulso de ruido deixava o I2C "ocupado" para sempre e a tela congelava.
 *  - A cada ~2 s a configuracao do SSD1306 e reenviada, porque ruido de chaveamento pode
 *    desconfigurar o controlador (tela apagada ou embaralhada) mesmo com o I2C funcionando.
 *  - Se o display nao responder na energizacao, o firmware continua tentando a cada 0,5 s.
 */
#include "oled.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c1;

#define OLED_ADDR        (0x3C << 1)   /* endereco I2C do SSD1306 (alguns modulos usam 0x3D) */
#define OLED_PERIODO_MS  10U           /* intervalo entre o envio de duas linhas (tela toda = 80 ms) */
#define OLED_ERROS_MAX   3U            /* erros seguidos antes de reiniciar o barramento            */
#define OLED_RETENTA_MS  500U          /* intervalo entre tentativas de recuperacao                 */
#define OLED_RECONF_CICLOS 25U         /* reenvia a configuracao a cada 25 telas (~2 s)             */

static uint8_t  fb[8][128];            /* "memoria de video": 8 linhas (paginas) x 128 colunas */
static uint8_t  page_idx = 0;          /* qual pagina sera enviada na proxima chamada          */
static uint8_t  disp_ok  = 0;          /* 1 = display respondendo                              */
static uint8_t  erros    = 0;          /* erros de I2C seguidos                                */
static uint8_t  ciclos   = 0;          /* telas completas desde a ultima reconfiguracao        */
static uint16_t n_recup  = 0;          /* contador de recuperacoes (diagnostico)               */
static uint32_t t_pagina = 0, t_retenta = 0;

/* Fonte 5x7, caracteres ASCII de 32 (espaco) ate 90 ('Z'). Letras minusculas viram maiusculas. */
static const uint8_t font5x7[59][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
  {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x56,0x20,0x50},{0x00,0x08,0x07,0x03,0x00},
  {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x2A,0x1C,0x7F,0x1C,0x2A},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x80,0x70,0x30,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x00,0x60,0x60,0x00},{0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x72,0x49,0x49,0x49,0x46},{0x21,0x41,0x49,0x4D,0x33},
  {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x31},{0x41,0x21,0x11,0x09,0x07},
  {0x36,0x49,0x49,0x49,0x36},{0x46,0x49,0x49,0x29,0x1E},{0x00,0x00,0x14,0x00,0x00},{0x00,0x40,0x34,0x00,0x00},
  {0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x59,0x09,0x06},
  {0x3E,0x41,0x5D,0x59,0x4E},{0x7C,0x12,0x11,0x12,0x7C},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x41,0x3E},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x41,0x51,0x73},
  {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x1C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x26,0x49,0x49,0x49,0x32},
  {0x03,0x01,0x7F,0x01,0x03},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
  {0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},{0x61,0x59,0x49,0x4D,0x43}
};
/* Sequencia de configuracao. Pode ser reenviada com o display ligado (nao pisca). */
static const uint8_t cfg[] = {
    0x00,                         /* byte de controle: "o que vem a seguir sao comandos" */
    0xD5, 0x80,                   /* frequencia do clock interno                        */
    0xA8, 0x3F,                   /* 64 linhas                                          */
    0xD3, 0x00,                   /* sem deslocamento vertical                          */
    0x40,                         /* comeca na linha 0                                  */
    0x8D, 0x14,                   /* liga a bomba de carga (gera a tensao do OLED)      */
    0x20, 0x02,                   /* modo de enderecamento por paginas                  */
    0xA1, 0xC8,                   /* orientacao normal (nao espelhada)                  */
    0xDA, 0x12,                   /* configuracao dos pinos de linha                    */
    0x81, 0xCF,                   /* contraste                                          */
    0xD9, 0xF1, 0xDB, 0x40,       /* tempos de pre-carga e nivel de Vcom                */
    0xA4, 0xA6,                   /* mostra a memoria, sem inverter cores               */
    0xAF                          /* display ligado                                     */
};

static uint8_t tx(const uint8_t *p, uint16_t n)
{
    if (HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, (uint8_t *)p, n, 10) == HAL_OK) { erros = 0; return 1; }
    if (erros < 255U) erros++;
    return 0;
}

static void espera_curta(void) { for (volatile uint32_t k = 0; k < 300U; k++) { __NOP(); } }   /* ~10 us */

/* Destrava o barramento: se o display ficou segurando o SDA em 0 no meio de um byte, 9 pulsos de
 * clock fazem ele soltar. Depois reinicia o periferico I2C do STM32 (HAL_I2C_Init faz o SWRST). */
static void i2c_recupera(void)
{
    GPIO_InitTypeDef g = {0};

    HAL_I2C_DeInit(&hi2c1);
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;              /* PB8 = SCL, PB9 = SDA */
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (uint8_t k = 0; k < 9U; k++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); espera_curta();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   espera_curta();
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET); espera_curta();      /* condicao de STOP */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   espera_curta();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);   espera_curta();
    HAL_I2C_Init(&hi2c1);                         /* reconfigura PB8/PB9 como I2C e zera o periferico */
    if (n_recup < 65535U) n_recup++;
}

static uint8_t configura(void)
{
    if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_ADDR, 2, 5) != HAL_OK) return 0;
    if (!tx(cfg, sizeof(cfg))) return 0;
    return 1;
}

/* Inicializacao: liga o display e configura o modo de paginas. */
uint8_t oled_init(void)
{
    HAL_Delay(100);                               /* tempo para o display ligar */
    oled_clear();
    disp_ok = configura();
    if (!disp_ok) { i2c_recupera(); disp_ok = configura(); }
    erros = 0; page_idx = 0; ciclos = 0;
    if (disp_ok) oled_update_all();
    return disp_ok;
}

uint8_t  oled_ok(void) { return disp_ok; }
uint16_t oled_recuperacoes(void) { return n_recup; }

void oled_clear(void)
{
    memset(fb, 0, sizeof(fb));
}

/* Escreve texto na memoria de video. Cada letra ocupa 6 colunas de pixels (5 + 1 de espaco). */
void oled_text(uint8_t col, uint8_t row, const char *s)
{
    if (row > 7) return;
    uint16_t x = (uint16_t)col * 6U;

    while (*s && x <= 122U) {
        char c = *s++;
        if (c >= 'a' && c <= 'z') c -= 32;        /* minuscula -> maiuscula               */
        if (c < 32 || c > 90) c = '?';            /* caractere sem desenho vira '?'       */
        const uint8_t *g = font5x7[c - 32];
        for (uint8_t i = 0; i < 5; i++) fb[row][x + i] = g[i];
        fb[row][x + 5] = 0;
        x += 6;
    }
}

/* Envia UMA linha (pagina) da memoria de video; a cada chamada avanca para a proxima. */
static void envia_pagina(void)
{
    static uint8_t cmd[4];
    static uint8_t data[129];

    cmd[0] = 0x00;                 /* controle: comandos            */
    cmd[1] = 0xB0 | page_idx;      /* escolhe a pagina              */
    cmd[2] = 0x00;                 /* coluna inicial (parte baixa)  */
    cmd[3] = 0x10;                 /* coluna inicial (parte alta)   */
    if (!tx(cmd, 4)) return;

    data[0] = 0x40;                /* controle: dados de imagem     */
    memcpy(&data[1], fb[page_idx], 128);
    if (!tx(data, 129)) return;

    page_idx = (page_idx + 1U) & 7U;
}

void oled_update_all(void)
{
    if (!disp_ok) return;
    for (uint8_t i = 0; i < 8U && erros == 0U; i++) envia_pagina();
}

/* Chamar sempre no laco principal. */
void oled_task(uint32_t agora)
{
    if (!disp_ok) {                                          /* display fora: tenta recuperar */
        if ((agora - t_retenta) < OLED_RETENTA_MS) return;
        t_retenta = agora;
        i2c_recupera();
        if (configura()) { disp_ok = 1; erros = 0; page_idx = 0; ciclos = 0; }
        return;
    }
    if ((agora - t_pagina) < OLED_PERIODO_MS) return;
    t_pagina = agora;

    if (page_idx == 0U && ++ciclos >= OLED_RECONF_CICLOS) {  /* reforca a configuracao do SSD1306 */
        ciclos = 0;
        tx(cfg, sizeof(cfg));
    }
    envia_pagina();
    if (erros >= OLED_ERROS_MAX) { disp_ok = 0; t_retenta = agora - OLED_RETENTA_MS; }
}
