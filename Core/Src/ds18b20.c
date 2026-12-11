#include "ds18b20.h"

/* Compatibiliza o User Label "DS18B20" (PA10 configurado no CubeMX) com as macros ONEWIRE */
#ifndef ONEWIRE_Pin
  #ifdef DS18B20_Pin
    #define ONEWIRE_GPIO_Port  DS18B20_GPIO_Port
    #define ONEWIRE_Pin        DS18B20_Pin
  #else
    #define ONEWIRE_GPIO_Port  GPIOA
    #define ONEWIRE_Pin        GPIO_PIN_10
  #endif
#endif

/* Pino do sensor: PA10 com User Label "DS18B20", modo Output Open Drain, sem pull (resistor de 4k7 externo). */
#define OW_LOW()    (ONEWIRE_GPIO_Port->BSRR = ((uint32_t)ONEWIRE_Pin << 16U))  /* puxa a linha para 0 V   */
#define OW_HIGH()   (ONEWIRE_GPIO_Port->BSRR = ONEWIRE_Pin)                      /* solta a linha (4k7 sobe) */
#define OW_READ()   ((ONEWIRE_GPIO_Port->IDR & ONEWIRE_Pin) != 0U)               /* le o nivel da linha      */

/* Liga o contador de ciclos do processador, usado como cronometro de microssegundos. */
void ds18b20_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    OW_HIGH();
}

/* Espera "us" microssegundos contando ciclos do processador. */
static void delay_us(uint32_t us)
{
    uint32_t t0 = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - t0) < ticks) { }
}

/* Pulso de reset: o sensor responde puxando a linha para baixo ("presenca"). */
static uint8_t ow_reset(void)
{
    uint8_t presence;
    OW_LOW();  delay_us(480);          /* este tempo pode ser maior sem problema: interrupcoes ligadas   */
    __disable_irq();                   /* so o trecho critico (70 us) fica com as interrupcoes desligadas, */
    OW_HIGH(); delay_us(70);           /* para nao atrasar a interrupcao de controle de 1 kHz             */
    presence = (OW_READ() == 0U);
    __enable_irq();
    delay_us(410);
    return presence;
}

/* Envia 1 bit: "1" = pulso curto, "0" = pulso longo. */
static void ow_write_bit(uint8_t b)
{
    __disable_irq();
    OW_LOW();
    if (b) { delay_us(6);  OW_HIGH(); delay_us(64); }
    else   { delay_us(60); OW_HIGH(); delay_us(10); }
    __enable_irq();
}

/* Le 1 bit: pulso curto e amostra a linha pouco depois. */
static uint8_t ow_read_bit(void)
{
    uint8_t b;
    __disable_irq();
    OW_LOW();  delay_us(3);
    OW_HIGH(); delay_us(10);
    b = OW_READ() ? 1U : 0U;
    delay_us(53);
    __enable_irq();
    return b;
}

static void ow_write_byte(uint8_t v)
{
    for (uint8_t i = 0; i < 8; i++) { ow_write_bit(v & 1U); v >>= 1; }   /* bit menos significativo primeiro */
}

static uint8_t ow_read_byte(void)
{
    uint8_t v = 0;
    for (uint8_t i = 0; i < 8; i++) v |= (uint8_t)(ow_read_bit() << i);
    return v;
}

/* CRC-8 do Dallas: confere se os 9 bytes chegaram sem erro. */
static uint8_t crc8(const uint8_t *d, uint8_t n)
{
    uint8_t c = 0;
    while (n--) {
        uint8_t x = *d++;
        for (uint8_t i = 0; i < 8; i++) {
            uint8_t m = (c ^ x) & 1U;
            c >>= 1;
            if (m) c ^= 0x8CU;
            x >>= 1;
        }
    }
    return c;
}

uint8_t ds18b20_start(void)
{
    if (!ow_reset()) return 0;
    ow_write_byte(0xCC);   /* SKIP ROM: so ha um sensor no fio */
    ow_write_byte(0x44);   /* CONVERT T: inicia a medicao      */
    return 1;
}

uint8_t ds18b20_read(float *temp_c)
{
    uint8_t d[9];

    if (!ow_reset()) return 0;
    ow_write_byte(0xCC);   /* SKIP ROM                       */
    ow_write_byte(0xBE);   /* READ SCRATCHPAD: le o resultado */
    for (uint8_t i = 0; i < 9; i++) d[i] = ow_read_byte();

    if (crc8(d, 8) != d[8]) return 0;               /* dados corrompidos */

    int16_t raw = (int16_t)((d[1] << 8) | d[0]);    /* 1 unidade = 1/16 grau */
    *temp_c = (float)raw / 16.0f;
    return 1;
}
