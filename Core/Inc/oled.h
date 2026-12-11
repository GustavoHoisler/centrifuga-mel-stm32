#ifndef OLED_H
#define OLED_H

#include "main.h"

uint8_t oled_init(void);                                    /* 1 = display encontrado, 0 = nao respondeu   */
void    oled_clear(void);                                   /* apaga a tela (so na memoria)                */
void    oled_text(uint8_t col, uint8_t row, const char *s); /* col 0..20, row 0..7                         */
void    oled_update_all(void);                              /* envia a tela inteira (bloqueante, ~30 ms)   */
void    oled_task(uint32_t agora_ms);                       /* chamar no laco principal: envia 1 linha por */
                                                            /* vez e recupera o I2C/display se travarem    */
uint8_t  oled_ok(void);                                     /* 1 = display respondendo                     */
uint16_t oled_recuperacoes(void);                           /* quantas vezes o I2C precisou ser reiniciado */

#endif
