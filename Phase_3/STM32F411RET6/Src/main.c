#include <display/ssd1306.h>
#include "stm32f4xx.h"
#include <stdbool.h>
#include <stdio.h>

#include "drivers/i2c1.h"
#include "drivers/rs485.h"
#include "modbus/modbus_rtu.h"
#include "modbus/regmap.h"
#include "sensor/bh1750.h"
#include "sensor/dht22.h"
#include "sensor/mq2.h"

/* ------------------------------ Cấu hình ------------------------------ */
#define MODBUS_UNIT_ID   1u

#define DHT_PERIOD_MS    2500u
#define DHT_FAIL_MS      7500u      /* 3 chu kỳ không có mẫu hợp lệ => lỗi */
#define MEAS_PERIOD_MS   500u       /* BH1750 + MQ2 + publish regmap + vẽ OLED */
#define LUX_FAIL_MS      1500u
#define MQ2_WARMUP_MS    180000u    /* 3 phút; 20 s là quá ngắn cho MQ-2 */
#define DIAG_PERIOD_MS   1000u
#define MASTER_LOST_MS   5000u

#define OLED_PAGES       (SSD1306_HEIGHT / 8)

/* ------------------------------ Thời gian ------------------------------ */
static volatile uint32_t msTicks;

void SysTick_Handler(void) {
    msTicks++;
}

static void SystemClock_Config(void) {
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY));

    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_2WS;

    /* HSI 16 MHz / M16 * N336 / P4 = 84 MHz */
    RCC->PLLCFGR = (16 << RCC_PLLCFGR_PLLM_Pos) |
                   (336 << RCC_PLLCFGR_PLLN_Pos) |
                   (1 << RCC_PLLCFGR_PLLP_Pos) |
                   (7 << RCC_PLLCFGR_PLLQ_Pos) |
                   (0 << RCC_PLLCFGR_PLLSRC_Pos);

    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY));

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE)  | RCC_CFGR_HPRE_DIV1;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_PPRE1) | RCC_CFGR_PPRE1_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_PPRE2) | RCC_CFGR_PPRE2_DIV1;  /* APB2 = 84 MHz, khớp RS485_USART_CLK_HZ */

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);

    SysTick->LOAD = 84000 - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

/* ------------------------- Reset cause và watchdog ------------------------- */
static regmap_reset_cause_t read_reset_cause(void) {
    uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;               /* xoá cờ, nếu không reset sau vẫn thấy cờ cũ */

    if (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) return REGMAP_RESET_WATCHDOG;
    if (csr & RCC_CSR_SFTRSTF)                       return REGMAP_RESET_SOFTWARE;
    if (csr & RCC_CSR_PORRSTF)                       return REGMAP_RESET_POWER_ON;  /* POR cũng set BORRSTF */
    if (csr & RCC_CSR_BORRSTF)                       return REGMAP_RESET_BROWN_OUT;
    if (csr & RCC_CSR_PINRSTF)                       return REGMAP_RESET_PIN;
    return REGMAP_RESET_POWER_ON;
}

static void IWDG_Init(void) {
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;  /* dừng IWDG khi debugger halt */

    IWDG->KR  = 0xCCCC;                     /* start (LSI tự bật) */
    IWDG->KR  = 0x5555;                     /* mở khoá PR/RLR */
    IWDG->PR  = 4;                          /* LSI / 64 */
    IWDG->RLR = 1000;                       /* ~2 s danh nghĩa; 1.4 - 3.8 s theo dải LSI 17-47 kHz */
    while (IWDG->SR);
    IWDG->KR  = 0xAAAA;
}

static inline void IWDG_Feed(void) { IWDG->KR = 0xAAAA; }

/* --------------------- Trạng thái cảm biến và đóng gói --------------------- */
static bool     dhtValid, luxValid;
static uint32_t lastDhtOk, lastLuxOk;

static int32_t clampi(int32_t v, int32_t lo, int32_t hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void build_measurements(regmap_measurements_t *m, float t, float h, float lux, float ppm) {
    uint16_t st = 0;

    if (!dhtValid || (msTicks - lastDhtOk) > DHT_FAIL_MS) st |= REGMAP_STATUS_DHT_FAIL;
    if (!luxValid || (msTicks - lastLuxOk) > LUX_FAIL_MS) st |= REGMAP_STATUS_BH1750_FAIL;
    if (msTicks < MQ2_WARMUP_MS)                          st |= REGMAP_STATUS_MQ2_WARMUP;

    /* làm tròn đúng cho số âm: cast thẳng sẽ cắt về 0 */
    m->temperature_x10 = (int16_t)clampi((int32_t)(t >= 0.0f ? t * 10.0f + 0.5f : t * 10.0f - 0.5f), -400, 1250);
    m->humidity_x10    = (uint16_t)clampi((int32_t)(h * 10.0f + 0.5f), 0, 1000);
    m->light_lux       = (uint16_t)clampi((int32_t)(lux + 0.5f), 0, 65535);

    if (ppm < 0.0f)           { m->smoke_ppm = 0;                      st |= REGMAP_STATUS_MQ2_RANGE; }
    else if (ppm >= 65535.0f) { m->smoke_ppm = REGMAP_SMOKE_SATURATED; st |= REGMAP_STATUS_MQ2_RANGE; }
    else                      { m->smoke_ppm = (uint16_t)(ppm + 0.5f); }

    m->status = st;
}

/* ------------------------------- OLED ------------------------------- */
typedef enum { LINK_WAITING, LINK_OK, LINK_LOST } link_state_t;

static void fmt_x10(int value, char *out, size_t n) {
    int a = (value < 0) ? -value : value;
    snprintf(out, n, "%s%d.%d", (value < 0) ? "-" : "", a / 10, a % 10);
}

/* Vẽ từ chính dữ liệu đã đóng gói: màn hình luôn khớp với cái master đọc được. */
static void render_display(const regmap_measurements_t *m, link_state_t link) {
    char line[22], num[12];

    SSD1306_Clear();
    SSD1306_WriteStringCentered("IIoT Env Node", 0);

    fmt_x10(m->temperature_x10, num, sizeof num);
    snprintf(line, sizeof line, "Nhiet do: %s C%s", num, (m->status & REGMAP_STATUS_DHT_FAIL) ? " !" : "");
    SSD1306_SetCursor(2, 10); SSD1306_WriteString(line);

    fmt_x10((int)m->humidity_x10, num, sizeof num);
    snprintf(line, sizeof line, "Do am: %s %%%s", num, (m->status & REGMAP_STATUS_DHT_FAIL) ? " !" : "");
    SSD1306_SetCursor(2, 20); SSD1306_WriteString(line);

    snprintf(line, sizeof line, "Anh sang: %u lux%s", (unsigned)m->light_lux,
             (m->status & REGMAP_STATUS_BH1750_FAIL) ? " !" : "");
    SSD1306_SetCursor(2, 30); SSD1306_WriteString(line);

    if (m->status & REGMAP_STATUS_MQ2_WARMUP) {
        snprintf(line, sizeof line, "Khoi: dang khoi dong");
    } else {
        snprintf(line, sizeof line, "Khoi: %u ppm%s", (unsigned)m->smoke_ppm,
                 (m->status & REGMAP_STATUS_MQ2_RANGE) ? " !" : "");
    }
    SSD1306_SetCursor(2, 40); SSD1306_WriteString(line);

    snprintf(line, sizeof line, "Master: %s",
             (link == LINK_OK) ? "OK" : ((link == LINK_WAITING) ? "dang cho" : "MAT KET NOI"));
    SSD1306_SetCursor(2, 50); SSD1306_WriteString(line);

    snprintf(line, sizeof line, "ID:%u %u 8E1", (unsigned)MODBUS_UNIT_ID, (unsigned)RS485_BAUDRATE);
    SSD1306_SetCursor(2, 57); SSD1306_WriteString(line);
}

/* ------------------------------- main ------------------------------- */
int main(void) {
    const regmap_reset_cause_t resetCause = read_reset_cause();   /* trước mọi thứ khác */

    SystemClock_Config();

    I2C1_Init();
    SSD1306_Init();
    MQ2_Init();
    MQ2_R0 = 20.0f;                      /* TẠM: chưa hiệu chuẩn, ppm chỉ mang tính tương đối */
    DHT_GPIO_Init();
    DHT_TIM_Init();
    BH1750_Init();

    RS485_Init();
    regmap_init();
    regmap_set_reset_cause(resetCause);

    if (!modbus_rtu_init(MODBUS_UNIT_ID)) {
        SSD1306_Clear();
        SSD1306_WriteStringCentered("UNIT ID SAI", 28);
        SSD1306_UpdateScreen();
        for (;;) {}                      /* IWDG chưa chạy: treo có chủ đích để nhìn thấy lỗi */
    }

    float temperature = 0, humidity = 0, lux = 0, smokePPM = 0;
    regmap_measurements_t m = {0};

    uint32_t lastDhtTrigger = 0, lastMeas = 0, lastDiag = 0, lastReqMs = 0;
    uint32_t lastRequests = 0;
    bool masterSeen = false;
    uint8_t oledPage = OLED_PAGES;       /* = không có gì cần đẩy */

    IWDG_Init();

    while (1) {
        modbus_rtu_poll();               /* đầu vòng: độ trễ response tối thiểu */

        /* --- DHT22 --- */
        DHT_CheckTimeout();
        if (msTicks - lastDhtTrigger >= DHT_PERIOD_MS) {
            lastDhtTrigger = msTicks;
            DHT_StartRead();
        }
        float t, h;
        if (DHT_Process(&t, &h)) {
            temperature = t; humidity = h;
            dhtValid = true; lastDhtOk = msTicks;
        }

        /* --- Trạng thái liên kết với master --- */
        const modbus_counters_t *c = modbus_rtu_counters();
        if (c->requests != lastRequests) {
            lastRequests = c->requests;
            lastReqMs = msTicks;
            masterSeen = true;
        }
        link_state_t link = !masterSeen ? LINK_WAITING
                          : ((msTicks - lastReqMs) > MASTER_LOST_MS ? LINK_LOST : LINK_OK);

        /* --- BH1750 + MQ2, publish, bắt đầu vẽ --- */
        if (msTicks - lastMeas >= MEAS_PERIOD_MS) {
            lastMeas = msTicks;

            if (BH1750_ReadLux(&lux)) { luxValid = true; lastLuxOk = msTicks; }
            smokePPM = MQ2_GetSmokePPM();

            build_measurements(&m, temperature, humidity, lux, smokePPM);
            regmap_publish(&m);

            if (oledPage >= OLED_PAGES) {      /* chỉ vẽ lại khi lần đẩy trước đã xong */
                render_display(&m, link);
                oledPage = 0;
            }
        }

        /* --- Đẩy OLED mỗi vòng một page (~13 ms) thay vì 100 ms một lượt --- */
        if (oledPage < OLED_PAGES) {
            SSD1306_UpdatePage(oledPage++);
        }

        /* --- Diagnostics --- */
        if (msTicks - lastDiag >= DIAG_PERIOD_MS) {
            lastDiag = msTicks;
            regmap_set_diagnostics(msTicks / 1000u, c->crc_errors, c->frame_errors);
        }

        IWDG_Feed();                     /* cuối vòng: kẹt ở đâu trong vòng cũng bị reset */
    }
}
