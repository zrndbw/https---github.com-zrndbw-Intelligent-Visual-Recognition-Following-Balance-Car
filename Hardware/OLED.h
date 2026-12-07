#ifndef __OLED_H
#define __OLED_H

#include "main.h"

/* 0.96 寸 SSD1306，128x64，I2C 接口，器件地址 0x78（7 位 0x3C）
   本工程挂在 I2C2：PF0=SDA，PF1=SCL
   刷新采用"影子显存 + 脏页回写"，只有内容变化的页才会真正发到屏上，
   一次刷新通常只发 1~3 页（约 3~9ms @400kHz），不会拖慢控制任务。 */

void OLED_Init(void);
void OLED_Clear(void);                 /* 清显存，调用后需 OLED_Refresh() */
void OLED_Refresh(void);               /* 把变化的页发到屏幕 */

/* 8x16 字符：x 为像素列（0,8,16...120），page 为 0/2/4/6（每字符占两页） */
void OLED_ShowStr(uint8_t x, uint8_t page, const char *s);
void OLED_ShowInt(uint8_t x, uint8_t page, int32_t v, uint8_t width);

#endif /* __OLED_H */
