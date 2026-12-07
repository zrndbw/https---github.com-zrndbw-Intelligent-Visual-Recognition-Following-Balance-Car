#include "OLED.h"
#include "OLED_Font.h"
#include <string.h>

/* I2C2 句柄定义在 main.c，这里只做外部声明 */
extern I2C_HandleTypeDef hi2c2;

#define OLED_ADDR    0x78          /* 8 位写地址：0x3C << 1 */
#define OLED_WIDTH   128
#define OLED_PAGES   8
#define OLED_TX_MAX  (1 + OLED_WIDTH)
#define OLED_TMO     30            /* ms，100kHz 下发一页约 12ms，留余量 */

/* 影子显存。刷新时与屏幕内容比对，只有变化的页才发出去 */
static uint8_t OLED_Buf[OLED_PAGES][OLED_WIDTH];
static uint8_t OLED_Dirty;         /* bit0..bit7 对应 page0..7 */

/* ---------------------------------------------------------------- 底层 */

static void OLED_Send(uint8_t ctrl, const uint8_t *p, uint16_t n)
{
  static uint8_t tx[OLED_TX_MAX];
  if (n > OLED_WIDTH) return;
  tx[0] = ctrl;                       /* 0x00=命令，0x40=数据 */
  memcpy(&tx[1], p, n);
  (void)HAL_I2C_Master_Transmit(&hi2c2, OLED_ADDR, tx, (uint16_t)(n + 1), OLED_TMO);
}

static void OLED_Cmd(const uint8_t *c, uint16_t n)
{
  OLED_Send(0x00, c, n);
}

static void OLED_SetPos(uint8_t page)
{
  uint8_t c[3];
  c[0] = (uint8_t)(0xB0 | (page & 0x07));
  c[1] = 0x00;                        /* 列地址低 4 位 = 0 */
  c[2] = 0x10;                        /* 列地址高 4 位 = 0 */
  OLED_Cmd(c, 3);
}

/* ---------------------------------------------------------------- 对外 */

void OLED_Init(void)
{
  static const uint8_t seq[] = {
    0xAE,             /* 关显示 */
    0xD5, 0x80,       /* 时钟分频 */
    0xA8, 0x3F,       /* 复用率 1/64 */
    0xD3, 0x00,       /* 显示偏移 0 */
    0x40,             /* 起始行 0 */
    0x8D, 0x14,       /* 电荷泵开 */
    0x20, 0x00,       /* 水平寻址 */
    0xA1,             /* 段重映射 */
    0xC8,             /* COM 反向扫描 */
    0xDA, 0x12,       /* COM 引脚配置 */
    0x81, 0xCF,       /* 对比度 */
    0xD9, 0xF1,       /* 预充电 */
    0xDB, 0x40,       /* VCOMH */
    0xA4,             /* 按显存显示 */
    0xA6,             /* 正常（非反白） */
    0x2E,             /* 关滚动 */
    0xAF              /* 开显示 */
  };

  HAL_Delay(50);                      /* 上电稳定 */
  OLED_Cmd(seq, sizeof(seq));

  memset(OLED_Buf, 0x00, sizeof(OLED_Buf));
  OLED_Dirty = 0xFF;
  OLED_Refresh();
}

void OLED_Clear(void)
{
  memset(OLED_Buf, 0x00, sizeof(OLED_Buf));
  OLED_Dirty = 0xFF;
}

void OLED_Refresh(void)
{
  uint8_t p;
  if (OLED_Dirty == 0) return;

  for (p = 0; p < OLED_PAGES; p++) {
    if (OLED_Dirty & (1u << p)) {
      OLED_SetPos(p);
      OLED_Send(0x40, OLED_Buf[p], OLED_WIDTH);
      OLED_Dirty &= (uint8_t)~(1u << p);
    }
  }
}

/* 往显存写一个 8x16 字符：占 8 列 × 2 页 */
static void OLED_PutChar(uint8_t x, uint8_t page, char ch)
{
  const uint8_t *g;
  uint8_t i, v;

  if (ch < 32 || ch > 126) ch = ' ';
  g = FONT8X16[ch - 32];

  for (i = 0; i < 8; i++) {
    v = g[i];                         /* 上半页 */
    if (OLED_Buf[page][x + i] != v) {
      OLED_Buf[page][x + i] = v;
      OLED_Dirty |= (uint8_t)(1u << page);
    }
    v = g[8 + i];                     /* 下半页 */
    if (OLED_Buf[page + 1][x + i] != v) {
      OLED_Buf[page + 1][x + i] = v;
      OLED_Dirty |= (uint8_t)(1u << (page + 1));
    }
  }
}

void OLED_ShowStr(uint8_t x, uint8_t page, const char *s)
{
  if (page > 6) return;
  while (*s) {
    if (x > OLED_WIDTH - 8) break;
    OLED_PutChar(x, page, *s++);
    x = (uint8_t)(x + 8);
  }
}

void OLED_ShowInt(uint8_t x, uint8_t page, int32_t v, uint8_t width)
{
  char buf[12];
  char dig[11];
  uint8_t n = 0, dn = 0;
  uint32_t u;

  if (width > 10) width = 10;
  if (v < 0) { u = (uint32_t)(-v); buf[n++] = '-'; }
  else       { u = (uint32_t)v; }

  do {
    dig[dn++] = (char)('0' + (u % 10u));
    u /= 10u;
  } while (u && dn < 10);

  while ((uint8_t)(n + dn) < width) buf[n++] = ' ';
  while (dn) buf[n++] = dig[--dn];
  buf[n] = '\0';

  OLED_ShowStr(x, page, buf);
}
