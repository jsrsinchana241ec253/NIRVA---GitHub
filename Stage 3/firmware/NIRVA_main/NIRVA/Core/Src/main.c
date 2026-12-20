/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : NIRVA firmware freeze 1b: MAX30102 + TMP117 + DHT11 + MQ-4/MQ-7/MQ-2
  *                     + N-of-M gas levels + HR/Skin/Wet-Bulb alarms + latching
  *                     alarm with ACK, fault outputs, watchdog, latency stamps,
  *                     OLED (I2C2, 5s NIRVA splash, 3 pages) & 4 buttons
  *
  * PIN MAP
  *   MQ-4 PA0 (IN0)   MQ-7 PA1 (IN1)   MQ-2 PA3 (IN3)   PA2 kept for MQ-135 (future)
  *   Buzzer PB0 (active-LOW)   Alarm LED PB1   PA8 output (as in CubeMX)
  *   I2C1 PB6/PB7: MAX30102 0x57 + TMP117 0x49     DHT11 PB5 (TIM2 = 1 us)
  *   I2C2 PB10/PB11: OLED 0x3C                      UART1 PA9/PA10   SWD PA13/PA14
  *   Buttons (to GND): ACK PB8, PAGE PB9, TEST PA4, ON/OFF PA5
  *   PB12..PB15 kept FREE for LoRa (SPI2)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  DHT_OK = 0,
  DHT_ERR_LINE_LOW,
  DHT_ERR_NO_RESPONSE,
  DHT_ERR_RESP_LOW,
  DHT_ERR_RESP_HIGH,
  DHT_ERR_BIT_LOW,
  DHT_ERR_BIT_HIGH,
  DHT_ERR_CHECKSUM,
  DHT_ERR_RANGE
} dht_status_t;

typedef struct {
  uint8_t  raw[5];
  uint16_t rh_x10;
  int16_t  temp_x10;
  uint8_t  bits_got;
  uint16_t zero_max_us;
  uint16_t one_min_us;
} dht_data_t;

typedef struct {
  const char *name;
  uint32_t    adc_ch;
  uint32_t    div_num;
  uint32_t    div_den;
  uint32_t    base_mv;
  uint32_t    warn_mv;
  uint32_t    alarm_mv;
} mq_cfg_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ==========================================================================
 *  GAS SENSORS + BODY/AMBIENT ALARMS + HARDWARE CHOICES  START
 *  Freezev: normal 15-min warm-up + 1-min auto-baseline capture.
 * ======================================================================== */

#define MQ_N_CH             3
#define MQ_N_AVG            16U
#define MQ_VREFINT_NOM_MV   1200UL
#define MQ_VDD_MIN_MV       3000UL    /* below this the gas readings are not trusted (SUPPLY LOW) */
#define MQ_CSV_EVERY_S      5U
#define MQ_SUM_EVERY_S      60U
#define MQ_FAULT_CONFIRM    3U
#define MQ_RAW_FAULT_LOW    3U

/*BASELINE MODE (0 off / 1 fixed / 2 auto). */
#define MQ_BASELINE_MODE    2U
#define MQ_BASE_CAPTURE_S   60U       /* 1-minute auto-baseline capture length, seconds */
#define MQ_BASE_DRIFT_MV    10U

/*DIVIDER RATIO of each channel = num / den. */
#define MQ4_DIV_NUM         6U
#define MQ4_DIV_DEN         10U
#define MQ7_DIV_NUM         6U
#define MQ7_DIV_DEN         10U
#define MQ2_DIV_NUM         6U
#define MQ2_DIV_DEN         10U

/* FIXED BASELINE (used ONLY when MQ_BASELINE_MODE is 1). */
#define MQ4_BASE_MV         175U
#define MQ7_BASE_MV         1350U
#define MQ2_BASE_MV         190U

/* GAS THRESHOLDS: mV ABOVE session baseline (provisional). */
#define MQ4_WARN_MV         90U
#define MQ4_ALARM_MV        200U
#define MQ7_WARN_MV         450U
#define MQ7_ALARM_MV        900U
#define MQ2_WARN_MV         100U
#define MQ2_ALARM_MV        220U

/* GAS FILTERING & WARM-UP. */
#define MQ_N_ON             3U
#define MQ_M_WIN            5U
#define MQ_HYST_MV          30U
#define MQ_WARMUP_S         900UL     /* 15-minute gas warm-up lockout, seconds */

/*OUTPUTS (PB0 buzzer active-LOW, PB1 LED active-HIGH). */
#define MQ_DRIVE_OUTPUTS    1U
#define ALARM_BEEP_ON_MS    600UL
#define ALARM_BEEP_OFF_MS   300UL
#define WARN_LED_PERIOD_MS  250UL
#define FAULT_LED_PERIOD_MS 1000UL
#define FAULT_CHIRP_EVERY_S 10U
#define SELFTEST_MS         1500UL


#define NIRVA_WRIST_ENABLE  1U
#define NIRVA_GAS_ENABLE    1U
#define FW_NAME             "firmware freeze 1b"
#define BOOT_TRACE          1U      /* 1 = print BOOT: lines so a hang shows where it stopped */
#define BOOT_STEP(x)        do { if (BOOT_TRACE) log_str("BOOT: " x "\r\n"); } while (0)

/*LOGGING AND TEST COMMANDS. */
#define MQ_LOG_CSV          1U
#define MQ_IN_LINE          NIRVA_GAS_ENABLE
#define MQ_TEST_COMMANDS    1U        /* 1U enables keys 0-9, a, s, x -> */

/* WATCHDOG (independent hardware watchdog). */
#define WDG_ENABLE          1U
#define WDG_TIMEOUT_MS      4000UL

/*HARDWARE CHOICES: buttons, OLED on I2C2. */
#define BTN_ACK_PORT        GPIOB
#define BTN_ACK_PIN         GPIO_PIN_8
#define BTN_PAGE_PORT       GPIOB
#define BTN_PAGE_PIN        GPIO_PIN_9
#define BTN_TEST_PORT       GPIOA
#define BTN_TEST_PIN        GPIO_PIN_4
#define BTN_DEBOUNCE_MS     30UL
#define OLED_I2C_ADDR       0x3CU
#define OLED_COL_OFFSET     0U
#define OLED_FLIP           1U
#define OLED_PERIOD_MS      500UL
#define OLED_RETRY_MS       5000UL
#define OLED_SPLASH_MS      5000UL
#define OLED_NUM_PAGES      3U        /* 0 = all readings, 1 = diagnostics, 2 = vitals */

/* ---- Software ON/OFF button on PA5 (active-low to GND, internal pull-up) ---- */
#define PWR_BTN_PORT        GPIOA
#define PWR_BTN_PIN         GPIO_PIN_5
#define PWR_BTN_DEBOUNCE_MS 40UL

/* ---- Body & Ambient alarm thresholds (underground coal mine) ---- */
#define HR_WARN_LOW_BPM     50
#define HR_ALARM_LOW_BPM    45
#define HR_WARN_HIGH_BPM    130
#define HR_ALARM_HIGH_BPM   150
#define SKIN_WARN_MC        36500L    /* 36.50 C wrist skin temperature */
#define SKIN_ALARM_MC       37500L    /* 37.50 C wrist skin temperature */
#define WB_WARN_X10         305       /* 30.5 C wet-bulb (CMR 2017 Reg 153(2)(d)) */
#define WB_ALARM_X10        335       /* 33.5 C wet-bulb (CMR 2017 Reg 153(2)(d)) */
#define BIO_CONFIRM_S       3U        /* consecutive seconds required before triggering */

/* ---- v3 additions ---- */
#define HR_HYST_BPM         2         /* release margins, so alarms do not chatter at a threshold */
#define SKIN_HYST_MC        200L
#define WB_HYST_X10         3
#define SKIN_CONTACT_ON_MC  30500L    /* TMP117 reads ITS OWN temperature: "contact" = it has warmed to skin */
#define SKIN_CONTACT_OFF_MC 29500L
#define SKIN_DROP_MC         200L     /* contact is lost when the reading falls 0.20 C ...                       */
#define SKIN_DROP_WIN        8U       /* ... below the highest of the last 8 readings (about 8 s)                */
#define SKIN_RISE_MC         300L     /* after a release, contact returns when the reading rises 0.30 C from its lowest */
#define SKIN_LINK_FINGER     1U       /* 1 = if MAX30102 and TMP117 are under the same finger, losing the finger ends contact */
#define SKIN_FINGER_LOST_MS  800UL    /* the finger must stay missing this long (the MAX30102 already needs 0.2 s) */
#define SKIN_REQUIRE_FINGER 0U        /* 1 on the real wrist module: skin alarm also needs MAX30102 finger_on */
#define TMP117_RETRY_MS     500UL     /* retry a missing TMP117 every 0.5 s (was 2 s) */
#define TMP117_GRACE_MS     10000UL   /* show STARTING, not FAULT, for this long after boot */
#define PWR_OFF_HOLD_MS     2000UL    /* unused in single-press mode */

#if (MQ_N_ON > MQ_M_WIN) || (MQ_M_WIN > 16)
  #error "MQ_N_ON must be <= MQ_M_WIN and MQ_M_WIN must be <= 16"
#endif
#if WDG_ENABLE && (((WDG_TIMEOUT_MS * 625UL) / 1000UL) > 4095UL)
  #error "WDG_TIMEOUT_MS is too long (max 6500)"
#endif
#if (MQ_BASELINE_MODE > 2U)
  #error "MQ_BASELINE_MODE must be 0, 1 or 2"
#endif
#if (MQ_BASE_CAPTURE_S < 10U) || (MQ_BASE_CAPTURE_S > 600U)
  #error "MQ_BASE_CAPTURE_S must be 10 to 600"
#endif

/* ==========================================================================
 *  GAS SENSORS + BODY/AMBIENT ALARMS + HARDWARE CHOICES  END
 * ======================================================================== */

/* ---- MAX30102 ---- */
#define MAX30102_ADDR      (0x57 << 1)
#define REG_INT_STATUS1    0x00
#define REG_FIFO_WR_PTR    0x04
#define REG_OVF_COUNTER    0x05
#define REG_FIFO_RD_PTR    0x06
#define REG_FIFO_DATA      0x07
#define REG_FIFO_CONFIG    0x08
#define REG_MODE_CONFIG    0x09
#define REG_SPO2_CONFIG    0x0A
#define REG_LED1_PA        0x0C
#define REG_LED2_PA        0x0D
#define REG_PART_ID        0xFF

#define FINGER_IR_THRESH   30000UL
#define BURST_KEEP_MAX     8
#define HOLD_MAX_SEC       3
#define DISPLAY_PERIOD_MS  1000

/* ---- TMP117 skin temperature ---- */
#define TMP117_ADDR_FIRST      0x48
#define TMP117_ADDR_LAST       0x4B
#define TMP117_REG_TEMP        0x00
#define TMP117_REG_CONFIG      0x01
#define TMP117_REG_ID          0x0F
#define TMP117_ID_VALUE        0x0117
#define TMP117_CFG_SOFT_RESET  0x0002
#define TMP117_CFG_RUN         0x0220
#define TMP117_CFG_MASK        0x0FFC
#define TMP117_CFG_DATA_READY  0x2000
#define TMP117_RAW_NOT_READY   0x8000
#define TMP117_POLL_MS         100
#define HIST_LEN               20
#define STABLE_BAND_MC         400

/* ---- fault handling (both I2C sensors) ---- */
#define I2C_TIMEOUT_MS         50
#define RETRY_PERIOD_MS        2000
#define STALE_LIMIT_MS         3000

/* ---- DHT11 ambient temperature and humidity (PB5, TIM2 = 1 us) ---- */
#define DHT_PORT           GPIOB
#define DHT_PIN            GPIO_PIN_5
#define DHT_TIM_PRESCALER  71U
#define DHT_PERIOD_MS      2500U
#define DHT_FIRST_READ_MS  2500U
#define DHT_START_LOW_MS   20U
#define DHT_TIMEOUT_US     150U
#define DHT_ONE_ABOVE_US   45U
#define DHT_FAULT_AFTER    3U
#define DHT_VERBOSE        0U
#define DISPLAY_COMPACT    1U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
static uint32_t fifo_resyncs = 0;

/* heart rate / SpO2 state */
static uint8_t  max_ok = 0;
static uint8_t  finger_on = 0;
static int      last_bpm = 0, last_spo2 = 0, hold_cnt = 0, low_cnt = 0;
static uint32_t last_ir = 0;
static uint32_t max_last_sample_ms = 0;
static uint32_t max_last_retry_ms = 0;

/* skin temperature state */
static uint8_t  tmp117_addr = 0;
static uint8_t  tmp_have = 0;
static int32_t  tmp_mc = 0;
static int32_t  tmp_range_mc = 0;
static int32_t  hist_mc[HIST_LEN];
static uint8_t  hist_index = 0;
static uint8_t  hist_count = 0;
static uint32_t tmp_last_poll_ms = 0;
static uint32_t tmp_last_good_ms = 0;
static uint32_t tmp_last_retry_ms = 0;

/* v3 additions */
static uint8_t  skin_contact = 0;       /* 1 = TMP117 is warm enough to be on skin */
static uint8_t  skin_rel = 0;            /* 1 = contact was just released; wait for a real warm-up before contact again */
static uint8_t  skin_finger_seen = 0;    /* 1 = the MAX30102 saw a finger while the TMP117 was in contact */
static int32_t  skin_rel_min = 0;        /* lowest reading since the release */
static uint32_t skin_finger_gone_ms = 0; /* when the finger signal went missing */
static uint32_t tmp_fail_streak = 0;    /* consecutive failed TMP117 starts */
static uint32_t board_vdd = 0;          /* supply in mV, measured here when the gas code is off */
static uint8_t  bio_inj_hr = 0, bio_inj_skin = 0, bio_inj_wb = 0;   /* FAKE body/ambient values (test keys 7,8,9) */

static uint32_t display_next_ms = 0;

/* ambient temperature and humidity state (DHT11) */
static dht_data_t dht_last_good;
static uint8_t    dht_have_good  = 0;
static uint8_t    dht_fail_count = 0;
static uint8_t    dht_fault      = 0;
static uint32_t   dht_ok_total   = 0;
static uint32_t   dht_fail_total = 0;
static uint32_t   dht_next_ms    = 0;
static uint32_t   dht_good_ms    = 0;
static int16_t    amb_wb_x10     = 0;

/* body & ambient alarm state (0 = OK, 1 = WARN, 2 = ALARM) */
static uint8_t  hr_lvl = 0, skin_lvl = 0, amb_lvl = 0;
static uint8_t  hr_cnt_w = 0, hr_cnt_a = 0;
static uint8_t  skin_cnt_w = 0, skin_cnt_a = 0;
static uint8_t  amb_cnt_w = 0, amb_cnt_a = 0;
static uint32_t bio_next_ms = 0;

/* gas sensors (MQ-4, MQ-7, MQ-2) */
static const mq_cfg_t mq_cfg[MQ_N_CH] = {
  { "MQ4", ADC_CHANNEL_0, MQ4_DIV_NUM, MQ4_DIV_DEN, MQ4_BASE_MV, MQ4_WARN_MV, MQ4_ALARM_MV },
  { "MQ7", ADC_CHANNEL_1, MQ7_DIV_NUM, MQ7_DIV_DEN, MQ7_BASE_MV, MQ7_WARN_MV, MQ7_ALARM_MV },
  { "MQ2", ADC_CHANNEL_3, MQ2_DIV_NUM, MQ2_DIV_DEN, MQ2_BASE_MV, MQ2_WARN_MV, MQ2_ALARM_MV },
};

static uint32_t mq_raw[MQ_N_CH];
static uint32_t mq_ao[MQ_N_CH];
static uint32_t mq_base[MQ_N_CH];
static uint8_t  mq_base_ok;
static uint8_t  mq_cap_active;
static uint8_t  mq_auto_done;
static uint8_t  mq_base_request;
static uint8_t  mq_base_drift;
static uint16_t mq_cap_n;
static uint32_t mq_cap_sum[MQ_N_CH], mq_cap_h1[MQ_N_CH], mq_cap_min[MQ_N_CH], mq_cap_max[MQ_N_CH];
static const char *mq_cap_src = "";
static uint32_t mq_sum[MQ_N_CH];
static uint32_t mq_min[MQ_N_CH];
static uint32_t mq_max[MQ_N_CH];
static uint8_t  mq_lvl[MQ_N_CH];
static uint16_t mq_hr[MQ_N_CH][2];
static uint16_t mq_hh[MQ_N_CH][2];
static uint8_t  mq_act[MQ_N_CH][2];
static uint32_t mq_tcross[MQ_N_CH][2];
static uint32_t mq_cnt;
static uint32_t mq_n;
static uint32_t mq_minutes;
static uint32_t mq_vdd;
static uint32_t mq_next_ms;
static uint8_t  mq_fault;
static uint8_t  mq_fault_cnt;
static uint8_t  gas_chain_fault;
static int32_t  mq_inj[MQ_N_CH];

/* shared alarm latch state (gas + body + ambient) */
static uint8_t  alarm_latched;
static uint8_t  alarm_silenced;
static uint8_t  alarm_acked;
static uint32_t alarm_raised_ms;
static uint8_t  alarm_buz_logged;
static uint32_t mark_ms;
static int32_t  last_latency_ms = -1;
static uint32_t selftest_until_ms;
static uint8_t  boot_iwdg;

/* buttons */
typedef struct { GPIO_TypeDef *port; uint16_t pin; uint8_t raw; uint8_t stable; uint32_t t; } btn_t;
static btn_t btn[3];                 /* 0 = ACK, 1 = PAGE, 2 = TEST */

/* OLED on I2C2 */
static uint8_t  oled_ok;
static uint8_t  oled_page;           /* 0 = readings, 1 = diagnostics, 2 = vitals only */
static uint32_t oled_next_ms;
static uint32_t oled_retry_ms;
static uint8_t  oled_splash_active;
static uint32_t oled_splash_until_ms;
static uint8_t  oled_splash_fb[128 * 8];
static char     oled_line[8][22];
static char     oled_shown[8][22];

/* Software ON/OFF button state (PA5) */
static uint8_t  sys_on = 1U;
static uint8_t  pwr_btn_stable = 1U;
static uint8_t  pwr_btn_last_raw = 1U;
static uint32_t pwr_btn_change_ms = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void log_str(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, strlen(s), 100);
}

static void log_printf(const char *fmt, ...)
{
    char line[320];
    va_list args;
    va_start(args, fmt);
    vsnprintf(line, sizeof line, fmt, args);
    va_end(args);
    log_str(line);
}

static void i2c_scan(void)
{
    char s[48];
    int found = 0;
    log_str("I2C scan...\r\n");
    for (uint8_t a = 1; a < 127; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, a << 1, 1, 10) == HAL_OK) {
            snprintf(s, sizeof s, "  found 0x%02X (HAL 0x%02X)\r\n", a, a << 1);
            log_str(s);
            found++;
        }
    }
    if (!found) log_str("  nothing found\r\n");
}

static void i2c_pause(void) { for (volatile uint32_t k = 0; k < 60U; k++) { __NOP(); } }

/* Full I2C1 bus clear (PB6 = SCL, PB7 = SDA): a sensor interrupted mid-byte (reset, USB unplug)
 * can hold SDA low for ever. Clock SCL up to 9 times, send STOP, reset the peripheral, restart it. */
static void i2c1_bus_clear(void)
{
    GPIO_InitTypeDef g = {0};
    HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    i2c_pause();
    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); i2c_pause();
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   i2c_pause();
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); i2c_pause();   /* STOP: SDA low ... */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   i2c_pause();   /* ... SCL high ...  */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   i2c_pause();   /* ... SDA high      */
    __HAL_RCC_I2C1_FORCE_RESET();
    HAL_Delay(2);
    __HAL_RCC_I2C1_RELEASE_RESET();
    MX_I2C1_Init();                                                      /* pins back to I2C  */
}

/* Clear the bus if it stays "busy" for more than 5 ms, or a device holds SDA low. */
static void i2c_recover_if_stuck(void)
{
    uint32_t t0 = HAL_GetTick();
    while (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET && (HAL_GetTick() - t0) < 5U) { }
    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET &&
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) != GPIO_PIN_RESET) return;
    log_str("I2C bus busy, clearing it\r\n");
    i2c1_bus_clear();
    HAL_Delay(5);
}

/* ===================== MAX30102 driver ===================================== */
static HAL_StatusTypeDef max_write(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, MAX30102_ADDR, reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef max_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, MAX30102_ADDR, reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, I2C_TIMEOUT_MS);
}

static void reg_dump(void)
{
    const uint8_t regs[] = {0x00, 0x04, 0x05, 0x06, 0x08, 0x09, 0x0A, 0x0C, 0x0D};
    uint8_t v;
    char s[40];
    log_str("Register dump:\r\n");
    for (unsigned i = 0; i < sizeof regs; i++) {
        if (max_read(regs[i], &v, 1) == HAL_OK)
            snprintf(s, sizeof s, "  reg 0x%02X = 0x%02X\r\n", regs[i], v);
        else
            snprintf(s, sizeof s, "  reg 0x%02X = READ FAIL\r\n", regs[i]);
        log_str(s);
    }
}

static int max30102_init(void)
{
    uint8_t id = 0, m = 0;
    char s[48];

    if (max_read(REG_PART_ID, &id, 1) != HAL_OK) return -1;
    snprintf(s, sizeof s, "Part ID = 0x%02X (expect 0x15)\r\n", id);
    log_str(s);
    if (id != 0x15) return -2;

    if (max_write(REG_MODE_CONFIG, 0x40) != HAL_OK) return -3;
    for (int i = 0; i < 20; i++) {
        HAL_Delay(10);
        if (max_read(REG_MODE_CONFIG, &m, 1) == HAL_OK && !(m & 0x40)) break;
    }
    if (m & 0x40) return -4;

    max_write(REG_FIFO_WR_PTR, 0);
    max_write(REG_OVF_COUNTER, 0);
    max_write(REG_FIFO_RD_PTR, 0);

    max_write(REG_FIFO_CONFIG, 0x5F);
    max_write(REG_SPO2_CONFIG, 0x27);
    max_write(REG_LED1_PA, 0x24);
    max_write(REG_LED2_PA, 0x24);
    max_write(REG_MODE_CONFIG, 0x03);
    return 0;
}

static int max30102_read_burst(uint32_t *red, uint32_t *ir, int maxn)
{
    uint8_t wr, rd, ovf;
    uint8_t buf[(BURST_KEEP_MAX + 1) * 6];
    int avail, keep, i;

    if (maxn > BURST_KEEP_MAX) maxn = BURST_KEEP_MAX;

    if (max_read(REG_FIFO_WR_PTR, &wr, 1) != HAL_OK) return -1;
    if (max_read(REG_FIFO_RD_PTR, &rd, 1) != HAL_OK) return -1;
    if (max_read(REG_OVF_COUNTER, &ovf, 1) != HAL_OK) return -1;

    if (ovf != 0) {
        max_write(REG_FIFO_RD_PTR, wr);
        max_write(REG_OVF_COUNTER, 0);
        fifo_resyncs++;
        return 0;
    }

    avail = (int)((wr - rd) & 0x1F);
    if (avail < 2) return 0;

    keep = avail - 1;
    if (keep > maxn) keep = maxn;

    if (max_read(REG_FIFO_DATA, buf, (uint16_t)((keep + 1) * 6)) != HAL_OK) return -1;

    for (i = 0; i < keep; i++) {
        const uint8_t *p = &buf[i * 6];
        red[i] = (((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2]) & 0x3FFFF;
        ir[i]  = (((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 8) | p[5]) & 0x3FFFF;
    }

    if (max_write(REG_FIFO_RD_PTR, (uint8_t)((rd + keep) & 0x1F)) != HAL_OK) return -1;
    return keep;
}

/* ===== PPG estimator v4 ==================================================== */
#define PPG_FS_HZ      26.05f
#define PPG_WIN        261
#define PPG_MA         13
#define PPG_WARM       78
#define PPG_BPM_MIN    40
#define PPG_NBINS      141
#define PPG_DC_MIN     30000.0f
#define PPG_OK         1
#define PPG_WARMUP     0
#define PPG_BAD        (-1)

static uint32_t ppg_red[PPG_WIN], ppg_ir[PPG_WIN];
static int      ppg_wr = 0;
static uint32_t ppg_since = 0;
static int16_t  ppg_hann[PPG_WIN];
static int32_t  ppg_coeff[PPG_NBINS];
static float    ppg_hb[5], ppg_hr[5];
static int      ppg_hn = 0, ppg_hix = 0;
static float    ppg_lock = 0.0f;
static int      ppg_have_lock = 0, ppg_miss = 0;

static void ppg_reset(void)
{
    ppg_wr = 0; ppg_since = 0;
    ppg_hn = 0; ppg_hix = 0;
    ppg_have_lock = 0; ppg_miss = 0; ppg_lock = 0.0f;
}

static void ppg_init(void)
{
    for (int n = 0; n < PPG_WIN; n++)
        ppg_hann[n] = (int16_t)(32767.0f * 0.5f *
                      (1.0f - cosf(6.2831853f * (float)n / (float)(PPG_WIN - 1))));
    for (int b = 0; b < PPG_NBINS; b++) {
        float w = 6.2831853f * ((float)(PPG_BPM_MIN + b) / 60.0f) / PPG_FS_HZ;
        ppg_coeff[b] = (int32_t)lroundf(2.0f * cosf(w) * 16384.0f);
    }
    ppg_reset();
}

static void ppg_push(uint32_t red, uint32_t ir)
{
    ppg_red[ppg_wr] = red;
    ppg_ir[ppg_wr]  = ir;
    ppg_wr = (ppg_wr + 1) % PPG_WIN;
    if (ppg_since < 100000UL) ppg_since++;
}

static void ppg_filter(const uint32_t *x, int16_t *y, int n)
{
    static int32_t h[PPG_WIN];
    int32_t sum = 0;
    for (int i = 0; i < n; i++) {
        sum += (int32_t)x[i];
        if (i >= PPG_MA) sum -= (int32_t)x[i - PPG_MA];
        int cnt = (i + 1 < PPG_MA) ? (i + 1) : PPG_MA;
        h[i] = (int32_t)x[i] - sum / cnt;
    }
    for (int i = 0; i < n; i++) {
        int32_t acc = h[i];
        int c = 1;
        if (i >= 1) { acc += h[i - 1]; c++; }
        if (i >= 2) { acc += h[i - 2]; c++; }
        int32_t v = acc / c;
        if (v >  32000) v =  32000;
        if (v < -32000) v = -32000;
        y[i] = (int16_t)v;
    }
}

static float ppg_goertzel(const int32_t *xw, int n, int32_t coeff)
{
    int32_t s1 = 0, s2 = 0;
    for (int i = 0; i < n; i++) {
        int32_t s0 = xw[i] + (int32_t)(((int64_t)coeff * s1) >> 14) - s2;
        s2 = s1;
        s1 = s0;
    }
    int64_t t = (int64_t)s1 * s2;
    int64_t p = (int64_t)s1 * s1 + (int64_t)s2 * s2 - ((t >> 14) * coeff);
    return (float)p;
}

static int ppg_update(int *bpm_out, int *spo2_x10_out)
{
    static uint32_t wr_[PPG_WIN], wi_[PPG_WIN];
    static int16_t  fr[PPG_WIN], fi[PPG_WIN];
    static int32_t  xw[PPG_WIN];
    static float    P[PPG_NBINS];
    const int n = PPG_WIN;

    if (ppg_since < (uint32_t)(PPG_WIN + PPG_MA + PPG_WARM)) return PPG_WARMUP;

    for (int i = 0; i < n; i++) {
        int p = (ppg_wr + i) % n;
        wr_[i] = ppg_red[p];
        wi_[i] = ppg_ir[p];
    }

    uint64_t sr = 0, si = 0, sh1 = 0, sh2 = 0;
    int n1 = n - n / 2;
    for (int i = 0; i < n; i++) {
        sr += wr_[i];
        si += wi_[i];
        if (i < n1) sh1 += wi_[i]; else sh2 += wi_[i];
    }
    float dcr = (float)sr / (float)n, dci = (float)si / (float)n;
    if (dci < PPG_DC_MIN) return PPG_BAD;
    float h1 = (float)sh1 / (float)n1, h2 = (float)sh2 / (float)(n - n1);
    if (fabsf(h2 - h1) / dci > 0.05f) return PPG_BAD;

    ppg_filter(wr_, fr, n);
    ppg_filter(wi_, fi, n);

    int64_t ar = 0, ai = 0;
    for (int i = 0; i < n; i++) { ar += fr[i]; ai += fi[i]; }
    float mr = (float)ar / (float)n, mi = (float)ai / (float)n;
    float vr = 0.0f, vi = 0.0f, cv = 0.0f;
    for (int i = 0; i < n; i++) {
        float a = (float)fr[i] - mr, b = (float)fi[i] - mi;
        vr += a * a; vi += b * b; cv += a * b;
    }
    float std_r = sqrtf(vr / (float)n), std_i = sqrtf(vi / (float)n);
    if (std_i < 20.0f || std_r < 5.0f) return PPG_BAD;
    if (cv / (sqrtf(vr * vi) + 1e-6f) < 0.70f) return PPG_BAD;

    for (int i = 0; i < n; i++) xw[i] = ((int32_t)fi[i] * ppg_hann[i]) >> 15;
    float psum = 0.0f;
    for (int b = 0; b < PPG_NBINS; b++) {
        P[b] = ppg_goertzel(xw, n, ppg_coeff[b]);
        psum += P[b];
    }
    float pmean = psum / (float)PPG_NBINS;

    int k = -1;
    float best = -1.0f;
    for (int b = 0; b < PPG_NBINS; b++) {
        if (ppg_have_lock && fabsf((float)(PPG_BPM_MIN + b) - ppg_lock) > 12.0f) continue;
        if (P[b] > best) { best = P[b]; k = b; }
    }
    if (k < 0) return PPG_BAD;
    float quality = P[k] / (pmean + 1e-9f);
    float need = ppg_have_lock ? 4.0f : 6.0f;
    if (quality < need) {
        if (++ppg_miss >= 8) { ppg_have_lock = 0; ppg_hn = 0; ppg_hix = 0; ppg_miss = 0; }
        return PPG_BAD;
    }
    ppg_miss = 0;

    float d = 0.0f;
    if (k > 0 && k < PPG_NBINS - 1) {
        float den = P[k - 1] - 2.0f * P[k] + P[k + 1];
        if (den < 0.0f) d = 0.5f * (P[k - 1] - P[k + 1]) / den;
        if (d >  0.5f) d =  0.5f;
        if (d < -0.5f) d = -0.5f;
    }
    float bpm = (float)(PPG_BPM_MIN + k) + d;

    for (int i = 0; i < n; i++) xw[i] = ((int32_t)fr[i] * ppg_hann[i]) >> 15;
    float pr = ppg_goertzel(xw, n, ppg_coeff[k]);
    float R = (sqrtf(pr > 0 ? pr : 0) / dcr) / (sqrtf(P[k]) / dci + 1e-9f);

    ppg_hb[ppg_hix] = bpm;
    ppg_hr[ppg_hix] = R;
    ppg_hix = (ppg_hix + 1) % 5;
    if (ppg_hn < 5) ppg_hn++;

    float tmp[5], rs = 0.0f;
    for (int i = 0; i < ppg_hn; i++) { tmp[i] = ppg_hb[i]; rs += ppg_hr[i]; }
    rs /= (float)ppg_hn;
    for (int i = 0; i < ppg_hn - 1; i++)
        for (int j = i + 1; j < ppg_hn; j++)
            if (tmp[j] < tmp[i]) { float t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t; }
    ppg_lock = tmp[ppg_hn / 2];
    ppg_have_lock = 1;

    *bpm_out = (int)(ppg_lock + 0.5f);
    *spo2_x10_out = 0;
    if (rs >= 0.1f && rs <= 1.2f) {
        float sp = -45.060f * rs * rs + 30.354f * rs + 94.845f;
        if (sp > 100.0f) sp = 100.0f;
        if (sp >= 70.0f) *spo2_x10_out = (int)(sp * 10.0f + 0.5f);
    }
    return PPG_OK;
}
/* ===== end PPG estimator v4 ================================================ */

/* ===================== MAX30102 task ======================================= */
static void max_clear_reading(void)
{
    finger_on = 0;
    ppg_reset();
    last_bpm = 0; last_spo2 = 0; hold_cnt = 0; low_cnt = 0;
}

static void max_fault(const char *why)
{
    log_printf("FAULT MAX30102: %s (i2c error=0x%02lX)\r\n",
               why, (unsigned long)HAL_I2C_GetError(&hi2c1));
    max_ok = 0;
    max_clear_reading();
    max_last_retry_ms = HAL_GetTick();
}

static void max_start(void)
{
    int r = max30102_init();
    if (r == 0) {
        max_ok = 1;
        max_clear_reading();
        max_last_sample_ms = HAL_GetTick();
        log_str("MAX30102 OK\r\n");
    } else {
        log_printf("max30102_init = %d\r\n", r);
        max_fault("init failed");
    }
}

static void max_task(void)
{
    uint32_t now = HAL_GetTick();

    if (!max_ok) {
        if (now - max_last_retry_ms >= RETRY_PERIOD_MS) {
            i2c_recover_if_stuck();
            max_start();
        }
        return;
    }

    uint32_t red[BURST_KEEP_MAX], ir[BURST_KEEP_MAX];
    int k = max30102_read_burst(red, ir, BURST_KEEP_MAX);

    if (k < 0) { max_fault("read failed"); return; }
    if (k > 0) {
        max_last_sample_ms = now;
    } else if (now - max_last_sample_ms > STALE_LIMIT_MS) {
        max_fault("no samples for 3 s");
        return;
    }

    for (int j = 0; j < k; j++) {
        last_ir = ir[j];
        if (last_ir < FINGER_IR_THRESH) {
            if (++low_cnt >= 5) {
                finger_on = 0;
                ppg_reset();
                last_bpm = 0; last_spo2 = 0; hold_cnt = 0;
            }
        } else {
            low_cnt = 0;
            finger_on = 1;
            ppg_push(red[j], ir[j]);
        }
    }
}

/* ===================== TMP117 driver and task ============================== */
/* Read 3 bytes (using b[0], b[1]) to bypass the STM32F103 2-byte I2C POS bug. */
static HAL_StatusTypeDef tmp117_read16(uint8_t reg, uint16_t *value)
{
    uint8_t b[3] = {0};
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(tmp117_addr << 1), reg,
                                            I2C_MEMADD_SIZE_8BIT, b, 3, I2C_TIMEOUT_MS);
    if (st == HAL_OK) *value = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    return st;
}

static HAL_StatusTypeDef tmp117_write16(uint8_t reg, uint16_t value)
{
    uint8_t b[2] = { (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(tmp117_addr << 1), reg,
                             I2C_MEMADD_SIZE_8BIT, b, 2, I2C_TIMEOUT_MS);
}

static void tmp117_fault(const char *why)
{
    tmp_fail_streak++;
    if (tmp_fail_streak == 1UL || (tmp_fail_streak % 10UL) == 0UL)      /* do not flood the log */
        log_printf("FAULT TMP117: %s (try %lu, i2c error=0x%02lX)\r\n",
                   why, (unsigned long)tmp_fail_streak, (unsigned long)HAL_I2C_GetError(&hi2c1));
    tmp117_addr = 0;
    tmp_have = 0;
    tmp_last_retry_ms = HAL_GetTick();
}

static void tmp117_start(void)
{
    uint16_t id = 0, cfg = 0;

    for (uint8_t a = TMP117_ADDR_FIRST; a <= TMP117_ADDR_LAST; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 10) != HAL_OK) continue;

        tmp117_addr = a;
        HAL_StatusTypeDef s1 = tmp117_read16(TMP117_REG_ID, &id);
        if (s1 != HAL_OK || (id & 0x0FFF) != TMP117_ID_VALUE) {
            log_printf("TMP117 dbg 0x%02X: ID fail st=%d id=0x%04X\r\n", a, (int)s1, id);
            continue;
        }

        HAL_StatusTypeDef s2 = tmp117_read16(TMP117_REG_CONFIG, &cfg);
        if (s2 != HAL_OK || (cfg & TMP117_CFG_MASK) != TMP117_CFG_RUN) {
            HAL_StatusTypeDef sw = tmp117_write16(TMP117_REG_CONFIG, TMP117_CFG_RUN);
            HAL_Delay(5);
            s2 = tmp117_read16(TMP117_REG_CONFIG, &cfg);
            if (sw != HAL_OK || s2 != HAL_OK || (cfg & TMP117_CFG_MASK) != TMP117_CFG_RUN) {
                log_printf("TMP117 dbg 0x%02X: cfg fail wr=%d rd=%d cfg=0x%04X\r\n",
                           a, (int)sw, (int)s2, cfg);
                break;
            }
        }

        log_printf("TMP117 OK at 0x%02X, ID=0x%04X, config=0x%04X\r\n",
                   a, id, cfg & TMP117_CFG_MASK);
        tmp_have = 0;
        hist_index = 0;
        hist_count = 0;
        tmp_fail_streak = 0;
        skin_contact = 0;
        skin_rel = 0; skin_finger_seen = 0;
        tmp_last_good_ms = HAL_GetTick();
        return;
    }
    tmp117_fault("not found or config failed");
}

static void tmp117_store(uint16_t raw)
{
    tmp_mc = ((int32_t)(int16_t)raw * 125) / 16;
    tmp_have = 1;

    hist_mc[hist_index] = tmp_mc;
    hist_index = (uint8_t)((hist_index + 1) % HIST_LEN);
    if (hist_count < HIST_LEN) hist_count++;

    int32_t lo = hist_mc[0], hi = hist_mc[0];
    for (uint8_t i = 1; i < hist_count; i++) {
        if (hist_mc[i] < lo) lo = hist_mc[i];
        if (hist_mc[i] > hi) hi = hist_mc[i];
    }
    tmp_range_mc = hi - lo;
}

static void tmp117_task(void)
{
    uint32_t now = HAL_GetTick();
    if (now - tmp_last_poll_ms < TMP117_POLL_MS) return;
    tmp_last_poll_ms = now;

    if (tmp117_addr == 0) {
        if (now - tmp_last_retry_ms >= TMP117_RETRY_MS) {
            i2c_recover_if_stuck();
            tmp117_start();
        }
        return;
    }

    uint16_t cfg = 0, raw = 0;
    if (tmp117_read16(TMP117_REG_CONFIG, &cfg) != HAL_OK) {
        tmp117_fault("config read failed");
    } else if (cfg & TMP117_CFG_DATA_READY) {
        if (tmp117_read16(TMP117_REG_TEMP, &raw) != HAL_OK) {
            tmp117_fault("temperature read failed");
        } else if (raw != TMP117_RAW_NOT_READY) {
            tmp_last_good_ms = now;
            tmp117_store(raw);
        }
    } else if (now - tmp_last_good_ms > STALE_LIMIT_MS) {
        tmp117_fault("no new data for 3 s");
    }
}

/* ---- skin contact: when does the TMP117 count as "on skin"?  Called on every main-loop pass. ----
 * ON  : the sensor has warmed to SKIN_CONTACT_ON_MC and is not in the "released" state.
 * OFF : any ONE of three cues, whichever comes first
 *       1. quick   : the reading has fallen SKIN_DROP_MC below the highest of the last SKIN_DROP_WIN readings
 *       2. finger  : the MAX30102 has lost its finger for SKIN_FINGER_LOST_MS (only if both sensors share a finger)
 *       3. slow    : the reading is at or below SKIN_CONTACT_OFF_MC (the old rule, kept as a safety net)
 * After a release the sensor is still warm, so contact only returns when the reading rises again. */
static void skin_contact_task(uint32_t now)
{
    if (!tmp_have || hist_count == 0U) { skin_contact = 0; return; }

    int32_t newest = hist_mc[(uint8_t)((hist_index + HIST_LEN - 1U) % HIST_LEN)];
    int32_t recent_max = newest;
    uint8_t n = (hist_count < SKIN_DROP_WIN) ? hist_count : (uint8_t)SKIN_DROP_WIN;
    for (uint8_t i = 1U; i <= n; i++) {
        int32_t v = hist_mc[(uint8_t)((hist_index + HIST_LEN - i) % HIST_LEN)];
        if (v > recent_max) recent_max = v;
    }

    if (skin_contact) {
        const char *why = 0;
        uint8_t finger_lost = (SKIN_LINK_FINGER && skin_finger_seen && max_ok && !finger_on) ? 1U : 0U;

        if (!finger_lost) skin_finger_gone_ms = 0U;
        if (newest <= SKIN_CONTACT_OFF_MC)                  why = "cooled";
        else if ((recent_max - newest) >= SKIN_DROP_MC)     why = "fast fall";
        else if (finger_lost) {
            if (skin_finger_gone_ms == 0U) skin_finger_gone_ms = (now != 0U) ? now : 1U;
            if ((now - skin_finger_gone_ms) >= SKIN_FINGER_LOST_MS) why = "finger lost";
        }
        if (why) {
            skin_contact = 0;
            skin_rel = 1U;
            skin_rel_min = newest;
            skin_finger_seen = 0U;
            skin_finger_gone_ms = 0U;
            log_printf("SKIN: contact lost (%s), t_ms=%lu, sensor=%ld mC\r\n",
                       why, (unsigned long)now, (long)newest);
        }
    } else {
        if (skin_rel) {
            if (newest < skin_rel_min) skin_rel_min = newest;
            if (newest <= SKIN_CONTACT_OFF_MC)                       skin_rel = 0U;   /* fully cooled: normal rule again */
            else if ((newest - skin_rel_min) >= SKIN_RISE_MC)        skin_rel = 0U;   /* warming again: finger is back   */
        }
        if (!skin_rel && newest >= SKIN_CONTACT_ON_MC) {
            skin_contact = 1;
            skin_finger_seen = 0U;
            skin_finger_gone_ms = 0U;
            log_printf("SKIN: contact, t_ms=%lu, sensor=%ld mC\r\n", (unsigned long)now, (long)newest);
        }
    }
    if (skin_contact && finger_on) skin_finger_seen = 1U;   /* both sensors are under the same finger */
}

/* ===================== DHT11 ambient temperature and humidity ============== */
/* Stull (2011) wet-bulb approximation in tenths of degC (e.g. 305 = 30.5 C) */
static int16_t calc_wetbulb_x10(int16_t temp_x10, uint16_t rh_x10)
{
    float T  = (float)temp_x10 * 0.1f;
    float RH = (float)rh_x10   * 0.1f;
    float tw = T * atanf(0.151977f * sqrtf(RH + 8.313659f))
             + atanf(T + RH)
             - atanf(RH - 1.676331f)
             + 0.00391838f * (RH * sqrtf(RH)) * atanf(0.023101f * RH)
             - 4.686035f;
    return (int16_t)lroundf(tw * 10.0f);
}

static void dht_gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_SET);
    g.Pin   = DHT_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DHT_PORT, &g);
}

static void dht_timer_start(void)
{
    if (htim2.Init.Prescaler != DHT_TIM_PRESCALER || htim2.Init.Period != 65535U) {
        log_printf("WARNING: TIM2 prescaler=%lu period=%lu, forced to %u/65535 for DHT11. "
                   "Fix it in CubeMX.\r\n",
                   (unsigned long)htim2.Init.Prescaler, (unsigned long)htim2.Init.Period,
                   (unsigned)DHT_TIM_PRESCALER);
        htim2.Init.Prescaler = DHT_TIM_PRESCALER;
        htim2.Init.Period    = 65535U;
        __HAL_TIM_SET_PRESCALER(&htim2, DHT_TIM_PRESCALER);
        __HAL_TIM_SET_AUTORELOAD(&htim2, 65535U);
        HAL_TIM_GenerateEvent(&htim2, TIM_EVENTSOURCE_UPDATE);
    }
    HAL_TIM_Base_Start(&htim2);

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    HAL_Delay(10);
    uint32_t n = __HAL_TIM_GET_COUNTER(&htim2);
    log_printf("TIM2 check: %lu counts in HAL_Delay(10), expect 10000-11000 : %s\r\n",
               (unsigned long)n,
               (n >= 9900 && n <= 11200) ? "OK" : "WRONG, fix the timer");
}

static int32_t dht_wait_while(GPIO_PinState level)
{
    uint16_t start = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    uint32_t guard = 100000;

    while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == level)
    {
        uint16_t waited = (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim2) - start);
        if (waited > DHT_TIMEOUT_US || --guard == 0) return -1;
    }
    return (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim2) - start);
}

static dht_status_t dht11_read(dht_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->one_min_us = 999;

    if (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_RESET) return DHT_ERR_LINE_LOW;

    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_RESET);
    HAL_Delay(DHT_START_LOW_MS);
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_SET);

    if (dht_wait_while(GPIO_PIN_RESET) < 0) return DHT_ERR_LINE_LOW;
    if (dht_wait_while(GPIO_PIN_SET)   < 0) return DHT_ERR_NO_RESPONSE;
    if (dht_wait_while(GPIO_PIN_RESET) < 0) return DHT_ERR_RESP_LOW;
    if (dht_wait_while(GPIO_PIN_SET)   < 0) return DHT_ERR_RESP_HIGH;

    for (uint8_t i = 0; i < 40; i++)
    {
        if (dht_wait_while(GPIO_PIN_RESET) < 0) return DHT_ERR_BIT_LOW;
        int32_t high_us = dht_wait_while(GPIO_PIN_SET);
        if (high_us < 0) return DHT_ERR_BIT_HIGH;

        d->raw[i / 8] <<= 1;
        if (high_us > (int32_t)DHT_ONE_ABOVE_US) {
            d->raw[i / 8] |= 1;
            if (high_us < d->one_min_us) d->one_min_us = (uint16_t)high_us;
        } else {
            if (high_us > d->zero_max_us) d->zero_max_us = (uint16_t)high_us;
        }
        d->bits_got = i + 1;
    }

    uint8_t sum = (uint8_t)(d->raw[0] + d->raw[1] + d->raw[2] + d->raw[3]);
    if (sum != d->raw[4]) return DHT_ERR_CHECKSUM;

    d->rh_x10   = (uint16_t)(d->raw[0] * 10 + d->raw[1]);
    d->temp_x10 = (int16_t)(d->raw[2] * 10 + (d->raw[3] & 0x7F));
    if (d->raw[3] & 0x80) d->temp_x10 = -d->temp_x10;

    if (d->rh_x10 < 50 || d->rh_x10 > 1000 || d->temp_x10 < -200 || d->temp_x10 > 600)
        return DHT_ERR_RANGE;

    return DHT_OK;
}

static const char *dht_err_text(dht_status_t s)
{
    switch (s) {
        case DHT_OK:              return "OK";
        case DHT_ERR_LINE_LOW:    return "LINE_LOW";
        case DHT_ERR_NO_RESPONSE: return "NO_RESPONSE";
        case DHT_ERR_RESP_LOW:    return "RESP_LOW";
        case DHT_ERR_RESP_HIGH:   return "RESP_HIGH";
        case DHT_ERR_BIT_LOW:     return "BIT_LOW";
        case DHT_ERR_BIT_HIGH:    return "BIT_HIGH";
        case DHT_ERR_CHECKSUM:    return "CHECKSUM";
        case DHT_ERR_RANGE:       return "RANGE";
        default:                  return "UNKNOWN";
    }
}

static void format_ambient(char *s, size_t n)
{
    if (!dht_have_good) {
        snprintf(s, n, "Ambient: %s", dht_fault ? "SENSOR FAULT" : "WAITING");
        return;
    }

    int t = dht_last_good.temp_x10;
    int a = (t < 0) ? -t : t;
    const char *sign = (t < 0) ? "-" : "";
    unsigned rh = dht_last_good.rh_x10;
    int wb = amb_wb_x10;
    int wba = (wb < 0) ? -wb : wb;
    const char *wbs = (wb < 0) ? "-" : "";

    if (dht_fail_count == 0)
        snprintf(s, n, "Ambient=%s%d.%d C RH=%u.%u%% WB=%s%d.%d C",
                 sign, a / 10, a % 10, rh / 10, rh % 10, wbs, wba / 10, wba % 10);
    else
        snprintf(s, n, "Ambient=%s%d.%d C RH=%u.%u%% %s (%lu s old)",
                 sign, a / 10, a % 10, rh / 10, rh % 10,
                 dht_fault ? "FAULT" : "STALE",
                 (unsigned long)((HAL_GetTick() - dht_good_ms) / 1000UL));
}

static void dht_start(void)
{
    dht_gpio_init();
    dht_timer_start();
    dht_next_ms = HAL_GetTick() + DHT_FIRST_READ_MS;
    log_str("DHT11 ready on PB5, first read in 2.5 s\r\n");
}

static void dht_task(void)
{
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - dht_next_ms) < 0) return;
    dht_next_ms = now + DHT_PERIOD_MS;

    dht_data_t d;
    dht_status_t s = dht11_read(&d);

    if (s == DHT_OK) {
        dht_last_good  = d;
        dht_have_good  = 1;
        dht_good_ms    = now;
        dht_fail_count = 0;
        dht_fault      = 0;
        dht_ok_total++;
        amb_wb_x10     = calc_wetbulb_x10(d.temp_x10, d.rh_x10);
    } else {
        if (dht_fail_count < 255) dht_fail_count++;
        if (dht_fail_count >= DHT_FAULT_AFTER) dht_fault = 1;
        dht_fail_total++;

        log_printf("t=%lu s | DHT11 FAIL %s | bits=%u raw=%02X %02X %02X %02X %02X | "
                   "in_a_row=%u ok=%lu fail=%lu%s\r\n",
                   (unsigned long)(now / 1000), dht_err_text(s), d.bits_got,
                   d.raw[0], d.raw[1], d.raw[2], d.raw[3], d.raw[4],
                   dht_fail_count, (unsigned long)dht_ok_total, (unsigned long)dht_fail_total,
                   dht_fault ? " ** DHT11 FAULT **" : "");
    }
}

/* ===================== MQ gas sensors & shared alarm logic ================= */
static uint32_t mq_adc_once(uint32_t channel)
{
    ADC_ChannelConfTypeDef c = {0};
    c.Channel      = channel;
    c.Rank         = ADC_REGULAR_RANK_1;
    c.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK) return 0;
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }
    uint32_t v = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return v;
}

static uint32_t mq_adc_avg(uint32_t channel, uint32_t n)
{
    uint32_t s = 0;
    (void)mq_adc_once(channel);
    for (uint32_t i = 0; i < n; i++) s += mq_adc_once(channel);
    return s / n;
}

static uint32_t mq_vdd_mv(void)
{
    uint32_t r = mq_adc_avg(ADC_CHANNEL_VREFINT, MQ_N_AVG);
    if (r == 0U) return 0U;
    return (MQ_VREFINT_NOM_MV * 4096UL) / r;
}

static void mq_stat_reset(void)
{
    mq_cnt = 0;
    for (int i = 0; i < MQ_N_CH; i++) {
        mq_sum[i] = 0;
        mq_min[i] = 0xFFFFFFFFUL;
        mq_max[i] = 0;
    }
}

static uint8_t mq_overall_level(void)
{
    uint8_t m = 0;
    for (int i = 0; i < MQ_N_CH; i++) if (mq_lvl[i] > m) m = mq_lvl[i];
    return m;
}

static uint8_t bio_overall_level(void)
{
    uint8_t m = hr_lvl;
    if (skin_lvl > m) m = skin_lvl;
    if (amb_lvl  > m) m = amb_lvl;
    return m;
}

static uint8_t system_overall_level(void)
{
    uint8_t g = mq_overall_level();
    uint8_t b = bio_overall_level();
    return (b > g) ? b : g;
}

static const char *mq_level_text(uint8_t l)
{
    return (l >= 2) ? "ALARM" : (l == 1) ? "WARN" : "OK";
}

static uint32_t mq_warmup_left_s(void)
{
    uint32_t up = HAL_GetTick() / 1000UL;
    return (up >= MQ_WARMUP_S) ? 0UL : (MQ_WARMUP_S - up);
}

static void alarm_release_if_ok(uint32_t now)
{
    if (alarm_latched && alarm_acked && system_overall_level() < 2U) {
        alarm_latched = 0; alarm_silenced = 0; alarm_acked = 0;
        log_printf("LATCH_CLEAR,t_ms=%lu\r\n", (unsigned long)now);
    }
}

static void alarm_logic(uint32_t now)
{
    if (!alarm_latched) {
        if (system_overall_level() >= 2U) {
            alarm_latched = 1; alarm_silenced = 0; alarm_acked = 0;
            alarm_raised_ms = now; alarm_buz_logged = 0;
            log_printf("ALARM_LATCHED,t_ms=%lu\r\n", (unsigned long)now);
        }
    } else {
        alarm_release_if_ok(now);
    }
}

/* 1 Hz check for HR, Skin Temp, and Ambient Wet-Bulb alarms (3 s confirm + hysteresis) */
static void bio_update_ch(const char *tag, uint8_t cond_w, uint8_t cond_a,
                          uint8_t hold_w, uint8_t hold_a,
                          uint8_t *cnt_w, uint8_t *cnt_a, uint8_t *lvl,
                          long val, uint32_t now)
{
    /* hysteresis: a level that is already active stays until its looser "hold" condition ends */
    uint8_t w = (*lvl >= 1U) ? hold_w : cond_w;
    uint8_t a = (*lvl >= 2U) ? hold_a : cond_a;

    if (a) { if (*cnt_a < BIO_CONFIRM_S) (*cnt_a)++; } else { *cnt_a = 0; }
    if (w) { if (*cnt_w < BIO_CONFIRM_S) (*cnt_w)++; } else { *cnt_w = 0; }

    uint8_t nl = (*cnt_a >= BIO_CONFIRM_S) ? 2U : ((*cnt_w >= BIO_CONFIRM_S) ? 1U : 0U);
    if (nl != *lvl) {
        log_printf("EVT,t_ms=%lu,%s,%s->%s,val=%ld%s\r\n",
                   (unsigned long)now, tag, mq_level_text(*lvl), mq_level_text(nl), val,
                   (bio_inj_hr || bio_inj_skin || bio_inj_wb) ? ",FAKE" : "");
        *lvl = nl;
    }
}

static void bio_alarm_task(uint32_t now)
{
    if ((int32_t)(now - bio_next_ms) < 0) return;
    bio_next_ms = now + 1000U;

    /* ---- heart rate ---- */
    int     bpm = last_bpm;
    uint8_t hr_valid = (max_ok && finger_on && last_bpm > 0) ? 1U : 0U;
    if (bio_inj_hr) { bpm = 155; hr_valid = 1U; }
    uint8_t hr_w = 0, hr_a = 0, hr_hw = 0, hr_ha = 0;
    if (hr_valid) {
        hr_a  = (bpm < HR_ALARM_LOW_BPM || bpm > HR_ALARM_HIGH_BPM) ? 1U : 0U;
        hr_w  = (bpm < HR_WARN_LOW_BPM  || bpm > HR_WARN_HIGH_BPM)  ? 1U : 0U;
        hr_ha = (bpm < HR_ALARM_LOW_BPM + HR_HYST_BPM || bpm > HR_ALARM_HIGH_BPM - HR_HYST_BPM) ? 1U : 0U;
        hr_hw = (bpm < HR_WARN_LOW_BPM  + HR_HYST_BPM || bpm > HR_WARN_HIGH_BPM  - HR_HYST_BPM) ? 1U : 0U;
    }
    bio_update_ch("HR", hr_w, hr_a, hr_hw, hr_ha, &hr_cnt_w, &hr_cnt_a, &hr_lvl, (long)bpm, now);

    /* ---- skin temperature: only when the sensor is really on skin ---- */
    long    sk = tmp_mc;
    uint8_t sk_valid = (tmp117_addr != 0 && tmp_have && skin_contact &&
                        (!SKIN_REQUIRE_FINGER || finger_on)) ? 1U : 0U;
    if (bio_inj_skin) { sk = 37800L; sk_valid = 1U; }
    uint8_t sk_w = 0, sk_a = 0, sk_hw = 0, sk_ha = 0;
    if (sk_valid) {
        sk_a  = (sk >= SKIN_ALARM_MC) ? 1U : 0U;
        sk_w  = (sk >= SKIN_WARN_MC)  ? 1U : 0U;
        sk_ha = (sk >= SKIN_ALARM_MC - SKIN_HYST_MC) ? 1U : 0U;
        sk_hw = (sk >= SKIN_WARN_MC  - SKIN_HYST_MC) ? 1U : 0U;
    }
    bio_update_ch("SKIN", sk_w, sk_a, sk_hw, sk_ha, &skin_cnt_w, &skin_cnt_a, &skin_lvl, sk, now);

    /* ---- ambient wet-bulb ---- */
    int     wb = amb_wb_x10;
    uint8_t wb_valid = (dht_have_good && !dht_fault) ? 1U : 0U;
    if (bio_inj_wb) { wb = 340; wb_valid = 1U; }
    uint8_t wb_w = 0, wb_a = 0, wb_hw = 0, wb_ha = 0;
    if (wb_valid) {
        wb_a  = (wb >= WB_ALARM_X10) ? 1U : 0U;
        wb_w  = (wb >= WB_WARN_X10)  ? 1U : 0U;
        wb_ha = (wb >= WB_ALARM_X10 - WB_HYST_X10) ? 1U : 0U;
        wb_hw = (wb >= WB_WARN_X10  - WB_HYST_X10) ? 1U : 0U;
    }
    bio_update_ch("WETBULB", wb_w, wb_a, wb_hw, wb_ha, &amb_cnt_w, &amb_cnt_a, &amb_lvl, (long)wb, now);

    alarm_logic(now);
}

static void ack_press(uint32_t now, const char *src)
{
    if (alarm_latched) {
        alarm_acked = 1; alarm_silenced = 1;
        log_printf("ACK,t_ms=%lu,src=%s,since_alarm_ms=%lu\r\n",
                   (unsigned long)now, src, (unsigned long)(now - alarm_raised_ms));
        alarm_release_if_ok(now);
    } else {
        log_printf("ACK,t_ms=%lu,src=%s,nothing to acknowledge\r\n", (unsigned long)now, src);
    }
}

static void selftest_start(uint32_t now, const char *src)
{
    selftest_until_ms = now + SELFTEST_MS;
    log_printf("SELFTEST,t_ms=%lu,src=%s,vdd=%lu,raw=%lu/%lu/%lu,gasfault=0x%02X,"
               "max=%d,tmp117=%d,dht=%d,oled=%d,latched=%d\r\n",
               (unsigned long)now, src, (unsigned long)mq_vdd,
               (unsigned long)mq_raw[0], (unsigned long)mq_raw[1], (unsigned long)mq_raw[2],
               (unsigned)mq_fault, (int)max_ok, (int)(tmp117_addr != 0),
               (int)(dht_have_good && !dht_fault), (int)oled_ok, (int)alarm_latched);
}

static uint8_t mq_inj_active(void)
{
#if MQ_TEST_COMMANDS
    return (mq_inj[0] != 0 || mq_inj[1] != 0 || mq_inj[2] != 0) ? 1U : 0U;
#else
    return 0U;
#endif
}

#if MQ_TEST_COMMANDS
static void test_inject_key(char c, uint32_t now)
{
    if (c == '0') {
        memset(mq_inj, 0, sizeof mq_inj);
        memset(mq_hr, 0, sizeof mq_hr);
        memset(mq_hh, 0, sizeof mq_hh);
        bio_inj_hr = bio_inj_skin = bio_inj_wb = 0U;
        mq_next_ms   = now;
        bio_next_ms  = now;
        oled_next_ms = now + 20U;
        log_printf("INJECT,t_ms=%lu,all FAKE rises removed\r\n", (unsigned long)now);
        return;
    }
    if (c >= '7' && c <= '9') {                       /* FAKE body / ambient alarm-sized values */
        uint8_t *f = (c == '7') ? &bio_inj_hr : (c == '8') ? &bio_inj_skin : &bio_inj_wb;
        *f = (uint8_t)((*f) ? 0U : 1U);
        if (*f == 0U) {
            bio_next_ms  = now;
            oled_next_ms = now + 20U;
        }
        log_printf("INJECT,t_ms=%lu,%s %s (FAKE, not real)\r\n", (unsigned long)now,
                   (c == '7') ? "HR 155 bpm" : (c == '8') ? "SKIN 37.8 C" : "WETBULB 34.0 C",
                   (*f) ? "ON" : "OFF");
        return;
    }
#if !NIRVA_GAS_ENABLE
    log_str("INJECT_REFUSED,no gas sensors on this board\r\n");
    return;
#else
    if (mq_cap_active) {
        log_str("INJECT_REFUSED,a baseline capture is running\r\n");
        return;
    }
    int ch = (c - '1') % MQ_N_CH;
    int32_t val = (c <= '3')
        ? (int32_t)(mq_cfg[ch].alarm_mv + ((mq_cfg[ch].alarm_mv >= 500U) ? 450U : 200U))
        : (int32_t)((mq_cfg[ch].warn_mv + mq_cfg[ch].alarm_mv) / 2U);
    int32_t prev = mq_inj[ch];
    mq_inj[ch] = (prev == val) ? 0 : val;

    /* Instant < 1 s clear when toggling a fake gas key OFF or stepping ALARM down to WARN */
    if (mq_inj[ch] == 0) {
        mq_hr[ch][0] = 0U; mq_hr[ch][1] = 0U;
        mq_hh[ch][0] = 0U; mq_hh[ch][1] = 0U;
        mq_next_ms   = now;
        oled_next_ms = now + 20U;
    } else if (mq_inj[ch] < prev) {
        mq_hr[ch][1] = 0U;
        mq_hh[ch][1] = 0U;
        mq_next_ms   = now;
        oled_next_ms = now + 20U;
    }

    log_printf("INJECT,t_ms=%lu,%s,%+ld mV (FAKE, not gas)\r\n",
               (unsigned long)now, mq_cfg[ch].name, (long)mq_inj[ch]);
    if (mq_inj[ch] != 0) {
        if (mq_warmup_left_s() > 0UL)
            log_printf("INJECT_NOTE,warmup active (%lu s left) - gas alarm waits until BASELINE_SET\r\n",
                       (unsigned long)mq_warmup_left_s());
        else if (!mq_base_ok)
            log_str("INJECT_NOTE,no baseline yet - wait for BASELINE_SET or press b\r\n");
        if (mq_vdd < MQ_VDD_MIN_MV)
            log_printf("INJECT_NOTE,Vdd=%lu mV below MQ_VDD_MIN_MV (%lu mV) - gas alarm paused\r\n",
                       (unsigned long)mq_vdd, (unsigned long)MQ_VDD_MIN_MV);
        if (gas_chain_fault)
            log_printf("INJECT_NOTE,gas fault 0x%02X active - check MQ wiring/ADC\r\n", (unsigned)mq_fault);
    }
#endif
}
#endif

static void baseline_start(uint32_t now, const char *src_txt)
{
    mq_base_ok = 0U;
    mq_cap_active = 1U;
    mq_cap_n = 0U;
    mq_cap_src = src_txt;
    if (mq_inj_active()) { memset(mq_inj, 0, sizeof mq_inj); log_str("INJECT,all FAKE rises removed for the baseline\r\n"); }
    for (int i = 0; i < MQ_N_CH; i++) {
        mq_cap_sum[i] = 0UL; mq_cap_h1[i] = 0UL;
        mq_cap_min[i] = 0xFFFFFFFFUL; mq_cap_max[i] = 0UL;
    }
    log_printf("BASELINE_START,src=%s,t_ms=%lu,seconds=%u,levels paused\r\n",
               src_txt, (unsigned long)now, (unsigned)MQ_BASE_CAPTURE_S);
}

static void baseline_step(uint32_t now)
{
#if (MQ_BASELINE_MODE == 2U)
    if (mq_base_request) {
        mq_base_request = 0U;
        if (mq_warmup_left_s() > 0UL)
            log_printf("BASELINE_REFUSED,still in warm-up, %lu s left\r\n", (unsigned long)mq_warmup_left_s());
        else if (alarm_latched || mq_overall_level() != 0U)
            log_str("BASELINE_REFUSED,a WARN or ALARM is active (the baseline must be clean air)\r\n");
        else if (mq_cap_active)
            log_str("BASELINE_REFUSED,a capture is already running\r\n");
        else
            baseline_start(now, "key");
    }
    if (!mq_cap_active && !mq_auto_done && mq_warmup_left_s() == 0UL) {
        mq_auto_done = 1U;
        baseline_start(now, "auto");
    }
    if (mq_cap_active && mq_vdd >= MQ_VDD_MIN_MV && mq_fault == 0U) {
        for (int i = 0; i < MQ_N_CH; i++) {
            mq_cap_sum[i] += mq_ao[i];
            if (mq_cap_n < (MQ_BASE_CAPTURE_S / 2U)) mq_cap_h1[i] += mq_ao[i];
            if (mq_ao[i] < mq_cap_min[i]) mq_cap_min[i] = mq_ao[i];
            if (mq_ao[i] > mq_cap_max[i]) mq_cap_max[i] = mq_ao[i];
        }
        mq_cap_n++;
        if (mq_cap_n >= MQ_BASE_CAPTURE_S) {
            const uint32_t half1 = MQ_BASE_CAPTURE_S / 2U;
            const uint32_t half2 = MQ_BASE_CAPTURE_S - half1;
            int32_t d_h[MQ_N_CH];
            mq_base_drift = 0U;
            for (int i = 0; i < MQ_N_CH; i++) {
                mq_base[i] = mq_cap_sum[i] / MQ_BASE_CAPTURE_S;
                d_h[i] = (int32_t)((mq_cap_sum[i] - mq_cap_h1[i]) / half2) - (int32_t)(mq_cap_h1[i] / half1);
                if (d_h[i] >= (int32_t)MQ_BASE_DRIFT_MV || d_h[i] <= -(int32_t)MQ_BASE_DRIFT_MV) mq_base_drift = 1U;
            }
            mq_cap_active = 0U;
            mq_base_ok = 1U;
            log_printf("BASELINE_SET,src=%s,t_ms=%lu,n=%u,MQ4=%lu(%lu-%lu,half2-half1=%+ld),"
                       "MQ7=%lu(%lu-%lu,%+ld),MQ2=%lu(%lu-%lu,%+ld)%s\r\n",
                       mq_cap_src, (unsigned long)now, (unsigned)mq_cap_n,
                       (unsigned long)mq_base[0], (unsigned long)mq_cap_min[0], (unsigned long)mq_cap_max[0], (long)d_h[0],
                       (unsigned long)mq_base[1], (unsigned long)mq_cap_min[1], (unsigned long)mq_cap_max[1], (long)d_h[1],
                       (unsigned long)mq_base[2], (unsigned long)mq_cap_min[2], (unsigned long)mq_cap_max[2], (long)d_h[2],
                       mq_base_drift ? ",DRIFTING (readings still moving, press b again later)" : "");
        }
    }
#else
    if (mq_base_request) {
        mq_base_request = 0U;
        log_str("BASELINE_REFUSED,key b works only in MQ_BASELINE_MODE 2\r\n");
    }
    (void)now;
#endif
}

static void mq_log_event(int i, uint8_t from, uint8_t to, int32_t delta)
{
    log_printf("EVT,t_ms=%lu,%s,%s->%s,ao=%lu,base=%lu,delta=%ld\r\n",
               (unsigned long)HAL_GetTick(), mq_cfg[i].name,
               mq_level_text(from), mq_level_text(to),
               (unsigned long)mq_ao[i], (unsigned long)mq_base[i], (long)delta);
}

static void mq_update_levels(uint32_t now)
{
    if (!mq_base_ok || mq_cap_active || mq_warmup_left_s() > 0UL) {
        for (int i = 0; i < MQ_N_CH; i++) {
            mq_lvl[i] = 0;
            for (int L = 0; L < 2; L++) { mq_hr[i][L] = 0; mq_hh[i][L] = 0; mq_act[i][L] = 0; mq_tcross[i][L] = 0; }
        }
        return;
    }

    const uint16_t mask = (uint16_t)((1UL << MQ_M_WIN) - 1UL);

    for (int i = 0; i < MQ_N_CH; i++) {
        int32_t delta  = (int32_t)mq_ao[i] - (int32_t)mq_base[i];
        int32_t thr[2] = { (int32_t)mq_cfg[i].warn_mv, (int32_t)mq_cfg[i].alarm_mv };

        for (int L = 0; L < 2; L++) {
            uint16_t before = (uint16_t)(mq_hr[i][L] & mask);
            uint16_t bit_r  = (delta >= thr[L]) ? 1U : 0U;
            uint16_t bit_h  = (delta >= thr[L] - (int32_t)MQ_HYST_MV) ? 1U : 0U;

            mq_hr[i][L] = (uint16_t)(((mq_hr[i][L] << 1) | bit_r) & mask);
            mq_hh[i][L] = (uint16_t)(((mq_hh[i][L] << 1) | bit_h) & mask);

            if (bit_r && before == 0U) mq_tcross[i][L] = now;
            if (mq_hr[i][L] == 0U)     mq_tcross[i][L] = 0U;

            if (!mq_act[i][L]) {
                if (__builtin_popcount(mq_hr[i][L]) >= (int)MQ_N_ON) mq_act[i][L] = 1;
            } else if (mq_hh[i][L] == 0U) {
                mq_act[i][L] = 0;
            }
        }

        uint8_t nl = mq_act[i][1] ? 2U : (mq_act[i][0] ? 1U : 0U);
        if (nl != mq_lvl[i]) {
            mq_log_event(i, mq_lvl[i], nl, delta);
            if (nl == 2U) {
                uint32_t tc = mq_tcross[i][1];
                if (tc == 0U) tc = now;
                last_latency_ms = (int32_t)(now - tc);
                log_printf("LATENCY,%s,t_cross_ms=%lu,t_level_ms=%lu,software_ms=%lu,since_mark_ms=%ld,delta_mv=%ld\r\n",
                           mq_cfg[i].name, (unsigned long)tc, (unsigned long)now,
                           (unsigned long)(now - tc),
                           (mark_ms != 0U) ? (long)(now - mark_ms) : -1L, (long)delta);
            }
            mq_lvl[i] = nl;
        }
    }
}

static void outputs_task(uint32_t now)
{
    uint8_t buz = 0, led = 0;
    uint8_t sys_fault = gas_chain_fault;
#if NIRVA_WRIST_ENABLE
    if (now > (TMP117_GRACE_MS + 5000UL) && (!max_ok || tmp117_addr == 0 || dht_fault)) sys_fault = 1U;
#endif

    if ((int32_t)(selftest_until_ms - now) > 0) {
        led = 1;
        buz = ((selftest_until_ms - now) > (SELFTEST_MS - 300UL)) ? 1U : 0U;
    }
#if MQ_DRIVE_OUTPUTS
    else if (alarm_latched) {
        led = 1;
        if (!alarm_silenced)
            buz = ((now % (ALARM_BEEP_ON_MS + ALARM_BEEP_OFF_MS)) < ALARM_BEEP_ON_MS) ? 1U : 0U;
        if (buz && !alarm_buz_logged) {
            alarm_buz_logged = 1;
            log_printf("BUZZER_ON,t_ms=%lu,after_level_ms=%lu\r\n",
                       (unsigned long)now, (unsigned long)(now - alarm_raised_ms));
        }
    } else if (sys_fault) {
        led = ((now % FAULT_LED_PERIOD_MS) < (FAULT_LED_PERIOD_MS / 2UL)) ? 1U : 0U;
        if (FAULT_CHIRP_EVERY_S > 0U)
            buz = (((now / 1000UL) % FAULT_CHIRP_EVERY_S) == 0UL && (now % 1000UL) < 100UL) ? 1U : 0U;
    } else if (system_overall_level() == 1U) {
        led = ((now % WARN_LED_PERIOD_MS) < (WARN_LED_PERIOD_MS / 2UL)) ? 1U : 0U;
    }
#endif
    HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, buz ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(Alarm_GPIO_Port,  Alarm_Pin,  led ? GPIO_PIN_SET   : GPIO_PIN_RESET);
}

static void mq_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &g);

    HAL_ADCEx_Calibration_Start(&hadc1);
    mq_stat_reset();
    mq_n = 0;
    mq_minutes = 0;
    memset(mq_lvl, 0, sizeof mq_lvl);
    memset(mq_hr, 0, sizeof mq_hr);
    memset(mq_hh, 0, sizeof mq_hh);
    memset(mq_act, 0, sizeof mq_act);
    memset(mq_tcross, 0, sizeof mq_tcross);
    mq_next_ms = HAL_GetTick() + 1000U;

    for (int i = 0; i < MQ_N_CH; i++) mq_base[i] = (MQ_BASELINE_MODE == 1U) ? mq_cfg[i].base_mv : 0UL;
    mq_base_ok = (MQ_BASELINE_MODE == 1U) ? 1U : 0U;
    mq_cap_active = 0U; mq_auto_done = 0U; mq_base_request = 0U; mq_base_drift = 0U;

    log_printf("MQ ready: PA0=MQ4 PA1=MQ7 PA3=MQ2, baseline %s, outputs %s, warm-up %lu s, N-of-M %u of %u\r\n",
               (MQ_BASELINE_MODE == 2U) ? "AUTO (captured after warm-up, key b = again)" :
               (MQ_BASELINE_MODE == 1U) ? "FIXED constants" : "OFF (levels off)",
               MQ_DRIVE_OUTPUTS ? "ON" : "OFF", (unsigned long)MQ_WARMUP_S,
               (unsigned)MQ_N_ON, (unsigned)MQ_M_WIN);
#if MQ_LOG_CSV
    log_str("MQ_HDR,t_s,vdd_mv,mq4_raw,mq4_ao_mv,mq7_raw,mq7_ao_mv,mq2_raw,mq2_ao_mv\r\n");
#endif
}

static void mq_task(void)
{
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - mq_next_ms) < 0) return;
    mq_next_ms += 1000U;
    if ((int32_t)(now - mq_next_ms) > 3000) mq_next_ms = now + 1000U;
    mq_n++;

    mq_vdd = mq_vdd_mv();
    for (int i = 0; i < MQ_N_CH; i++) {
        mq_raw[i] = mq_adc_avg(mq_cfg[i].adc_ch, MQ_N_AVG);
        uint32_t pin_mv = (mq_raw[i] * mq_vdd) / 4096U;
        mq_ao[i] = (pin_mv * mq_cfg[i].div_den) / mq_cfg[i].div_num;
#if MQ_TEST_COMMANDS
        mq_ao[i] = (uint32_t)((int32_t)mq_ao[i] + mq_inj[i]);
#endif
        mq_sum[i] += mq_ao[i];
        if (mq_ao[i] < mq_min[i]) mq_min[i] = mq_ao[i];
        if (mq_ao[i] > mq_max[i]) mq_max[i] = mq_ao[i];
    }
    mq_cnt++;

    mq_fault = (mq_vdd == 0U) ? 0x80U : 0U;
    for (int i = 0; i < MQ_N_CH; i++)
        if (mq_raw[i] <= MQ_RAW_FAULT_LOW || mq_raw[i] >= 4090U) mq_fault |= (uint8_t)(1U << i);
    if (mq_fault != 0U || mq_vdd < MQ_VDD_MIN_MV) { if (mq_fault_cnt < 255U) mq_fault_cnt++; }
    else mq_fault_cnt = 0U;
    gas_chain_fault = (mq_fault_cnt >= MQ_FAULT_CONFIRM) ? 1U : 0U;

    now = HAL_GetTick();
    baseline_step(now);
    if (mq_vdd >= MQ_VDD_MIN_MV) mq_update_levels(now);
    alarm_logic(now);

#if MQ_LOG_CSV
    {
        char line[160];
        if ((mq_n % MQ_CSV_EVERY_S) == 0U) {
            snprintf(line, sizeof(line), "MQ,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
                     (unsigned long)(HAL_GetTick() / 1000U), (unsigned long)mq_vdd,
                     (unsigned long)mq_raw[0], (unsigned long)mq_ao[0],
                     (unsigned long)mq_raw[1], (unsigned long)mq_ao[1],
                     (unsigned long)mq_raw[2], (unsigned long)mq_ao[2]);
            log_str(line);
            if (mq_vdd < MQ_VDD_MIN_MV) log_str("WARN,vdd below MQ_VDD_MIN_MV\r\n");
        }

        if (mq_cnt >= MQ_SUM_EVERY_S) {
            mq_minutes++;
            snprintf(line, sizeof(line), "MQ1M,min=%lu,vdd=%lu",
                     (unsigned long)mq_minutes, (unsigned long)mq_vdd);
            log_str(line);
            for (int i = 0; i < MQ_N_CH; i++) {
                snprintf(line, sizeof(line), " | %s mean=%lu min=%lu max=%lu",
                         mq_cfg[i].name,
                         (unsigned long)(mq_sum[i] / mq_cnt),
                         (unsigned long)mq_min[i],
                         (unsigned long)mq_max[i]);
                log_str(line);
            }
            log_str("\r\n");
            mq_stat_reset();
        }
    }
#else
    if (mq_cnt >= MQ_SUM_EVERY_S) mq_stat_reset();
#endif
}

static void format_gas(char *s, size_t n)
{
    if (mq_n == 0U) {
        snprintf(s, n, "Gas: WAITING");
        return;
    }
    if (mq_vdd < MQ_VDD_MIN_MV) {
        snprintf(s, n, "Gas: SUPPLY LOW %lu mV", (unsigned long)mq_vdd);
        return;
    }
    if (gas_chain_fault) {
        snprintf(s, n, "Gas: SENSOR FAULT (code 0x%02X)", (unsigned)mq_fault);
        return;
    }
    if (mq_warmup_left_s() > 0UL) {
        snprintf(s, n, "Gas=WARMUP %lus MQ4=%lu MQ7=%lu MQ2=%lu mV",
                 (unsigned long)mq_warmup_left_s(),
                 (unsigned long)mq_ao[0], (unsigned long)mq_ao[1], (unsigned long)mq_ao[2]);
        return;
    }
    if (mq_cap_active) {
        snprintf(s, n, "Gas=BASELINE %us MQ4=%lu MQ7=%lu MQ2=%lu mV",
                 (unsigned)(MQ_BASE_CAPTURE_S - mq_cap_n),
                 (unsigned long)mq_ao[0], (unsigned long)mq_ao[1], (unsigned long)mq_ao[2]);
        return;
    }
    if (mq_base_ok) {
        snprintf(s, n, "Gas=%s%s MQ4=%lu(%+ld) MQ7=%lu(%+ld) MQ2=%lu(%+ld) mV",
                 mq_level_text(mq_overall_level()),
                 alarm_latched ? (alarm_silenced ? "/LATCH-ACK" : "/LATCHED") : "",
                 (unsigned long)mq_ao[0], (long)((int32_t)mq_ao[0] - (int32_t)mq_base[0]),
                 (unsigned long)mq_ao[1], (long)((int32_t)mq_ao[1] - (int32_t)mq_base[1]),
                 (unsigned long)mq_ao[2], (long)((int32_t)mq_ao[2] - (int32_t)mq_base[2]));
    } else {
        snprintf(s, n, "Gas=NOBASE MQ4=%lu MQ7=%lu MQ2=%lu mV",
                 (unsigned long)mq_ao[0], (unsigned long)mq_ao[1], (unsigned long)mq_ao[2]);
    }
}

/* ===================== push buttons (ACK, PAGE, TEST) ===================== */
static void buttons_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    btn[0].port = BTN_ACK_PORT;  btn[0].pin = BTN_ACK_PIN;
    btn[1].port = BTN_PAGE_PORT; btn[1].pin = BTN_PAGE_PIN;
    btn[2].port = BTN_TEST_PORT; btn[2].pin = BTN_TEST_PIN;

    for (int i = 0; i < 3; i++) {
        g.Pin   = btn[i].pin;
        g.Mode  = GPIO_MODE_INPUT;
        g.Pull  = GPIO_PULLUP;
        g.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(btn[i].port, &g);
        btn[i].raw = btn[i].stable = (uint8_t)HAL_GPIO_ReadPin(btn[i].port, btn[i].pin);
        btn[i].t = HAL_GetTick();
    }
}

static void buttons_task(uint32_t now)
{
    for (int i = 0; i < 3; i++) {
        uint8_t r = (uint8_t)HAL_GPIO_ReadPin(btn[i].port, btn[i].pin);
        if (r != btn[i].raw) {
            btn[i].raw = r;
            btn[i].t = now;
        } else if (r != btn[i].stable && (now - btn[i].t) >= BTN_DEBOUNCE_MS) {
            btn[i].stable = r;
            if (r == GPIO_PIN_RESET) {
                if (i == 0)      ack_press(now, "button");
                else if (i == 1) {
                    oled_splash_active = 0U;
                    oled_page = (uint8_t)((oled_page + 1U) % OLED_NUM_PAGES);
                    memset(oled_shown, 0, sizeof oled_shown);
                }
                else             selftest_start(now, "button");
            }
        }
    }
}

/* ===================== PuTTY keys ========================================== */
static void cmd_task(uint32_t now)
{
    if (!__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE)) return;
    uint8_t c = 0;
    if (HAL_UART_Receive(&huart1, &c, 1, 10) != HAL_OK) return;

    if (c == 'm' || c == 'M') {
        mark_ms = now;
        log_printf("MARK,t_ms=%lu\r\n", (unsigned long)now);
    }
    else if (c == 'b' || c == 'B') {
#if NIRVA_GAS_ENABLE
        mq_base_request = 1U;
#else
        log_str("BASELINE_REFUSED,no gas sensors on this board\r\n");
#endif
    }
#if MQ_TEST_COMMANDS
    else if (c == 'a' || c == 'A') ack_press(now, "uart");
    else if (c == 's' || c == 'S') selftest_start(now, "uart");
    else if (c >= '0' && c <= '9') test_inject_key((char)c, now);
    else if (c == 'x' || c == 'X') {
        log_str("HANG TEST: loop stops now, the watchdog should reset the chip\r\n");
        for (;;) { }
    }
#endif
}

/* ===================== independent watchdog (IWDG) ========================= */
/* Start the watchdog at the very first line of main() with a LONG timeout (about 8 s), so a hang
 * anywhere in start-up also ends in a reset. wdg_start() later shortens it to WDG_TIMEOUT_MS. */
static void wdg_early_start(void)
{
#if WDG_ENABLE
    DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;
    IWDG->KR  = 0xCCCCU;
    IWDG->KR  = 0x5555U;
    IWDG->PR  = 5U;                            /* divide by 128: about 312 Hz */
    IWDG->RLR = 2500U;                         /* about 8 s */
    uint32_t guard = 200000UL;
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U && guard-- > 0U) { }
    IWDG->KR  = 0xAAAAU;
#endif
}

static void wdg_start(void)
{
#if WDG_ENABLE
    DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;
    IWDG->KR  = 0xCCCCU;
    IWDG->KR  = 0x5555U;
    IWDG->PR  = 4U;
    IWDG->RLR = (uint32_t)((WDG_TIMEOUT_MS * 625UL) / 1000UL);
    uint32_t guard = 200000UL;
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U && guard-- > 0U) { }
    IWDG->KR  = 0xAAAAU;
    log_printf("Watchdog ON, timeout about %lu ms\r\n", (unsigned long)WDG_TIMEOUT_MS);
#else
    log_str("Watchdog OFF\r\n");
#endif
}

static void wdg_feed(void)
{
#if WDG_ENABLE
    IWDG->KR = 0xAAAAU;
#endif
}

/* ===================== OLED on I2C2 (PB10 = SCL, PB11 = SDA) ================ */
static I2C_HandleTypeDef hi2c2;

static const uint8_t font5x7[95][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
  {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x56,0x20,0x50},{0x00,0x05,0x03,0x00,0x00},
  {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x08,0x2A,0x1C,0x2A,0x08},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
  {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
  {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
  {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
  {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
  {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
  {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
  {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
  {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
  {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x08,0x14,0x54,0x54,0x3C},
  {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x00,0x7F,0x10,0x28,0x44},
  {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
  {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
  {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
  {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
  {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x10,0x08,0x08,0x10,0x08}
};

static void oled_i2c_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C2_CLK_ENABLE();
    g.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
    g.Mode  = GPIO_MODE_AF_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    hi2c2.Instance             = I2C2;
    hi2c2.Init.ClockSpeed      = 400000;
    hi2c2.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c2.Init.OwnAddress1     = 0;
    hi2c2.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2     = 0;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    (void)HAL_I2C_Init(&hi2c2);
}

static void oled_i2c_recover(void)
{
    HAL_I2C_DeInit(&hi2c2);
    __HAL_RCC_I2C2_FORCE_RESET();
    HAL_Delay(2);
    __HAL_RCC_I2C2_RELEASE_RESET();
    oled_i2c_init();
}

static HAL_StatusTypeDef oled_cmds(const uint8_t *c, uint16_t n)
{
    return HAL_I2C_Mem_Write(&hi2c2, (uint16_t)(OLED_I2C_ADDR << 1), 0x00,
                             I2C_MEMADD_SIZE_8BIT, (uint8_t *)c, n, 30);
}

static HAL_StatusTypeDef oled_write_line(uint8_t page, const char *txt)
{
    uint8_t buf[128];
    memset(buf, 0, sizeof buf);
    for (int k = 0; k < 21 && txt[k] != '\0'; k++) {
        uint8_t ch = (uint8_t)txt[k];
        if (ch < 32U || ch > 126U) ch = '?';
        memcpy(&buf[k * 6], font5x7[ch - 32U], 5);
    }
    uint8_t pos[3] = { (uint8_t)(0xB0U | page),
                       (uint8_t)(OLED_COL_OFFSET & 0x0FU),
                       (uint8_t)(0x10U | (OLED_COL_OFFSET >> 4)) };
    if (oled_cmds(pos, 3) != HAL_OK) return HAL_ERROR;
    return HAL_I2C_Mem_Write(&hi2c2, (uint16_t)(OLED_I2C_ADDR << 1), 0x40,
                             I2C_MEMADD_SIZE_8BIT, buf, sizeof buf, 30);
}

/* ---------- 5-second NIRVA boot splash screen helpers --------------------- */
static void oled_splash_set_px(uint8_t x, uint8_t y)
{
    if (x >= 128U || y >= 64U) return;
    oled_splash_fb[(y >> 3) * 128U + x] |= (uint8_t)(1U << (y & 7U));
}

static void oled_splash_str(uint8_t x, uint8_t page, const char *s)
{
    if (page >= 8U) return;
    while (*s && x <= 122U) {
        uint8_t ch = (uint8_t)*s++;
        if (ch < 32U || ch > 126U) ch = '?';
        memcpy(&oled_splash_fb[page * 128U + x], font5x7[ch - 32U], 5);
        oled_splash_fb[page * 128U + x + 5U] = 0x00U;
        x = (uint8_t)(x + 6U);
    }
}

static void oled_splash_str_scaled(uint8_t x, uint8_t y, const char *s, uint8_t scale)
{
    while (*s) {
        uint8_t ch = (uint8_t)*s++;
        if (ch < 32U || ch > 126U) ch = '?';
        const uint8_t *glyph = font5x7[ch - 32U];
        for (uint8_t col = 0; col < 5U; col++) {
            uint8_t bits = glyph[col];
            for (uint8_t row = 0; row < 7U; row++) {
                if (bits & (1U << row)) {
                    for (uint8_t dx = 0; dx < scale; dx++) {
                        for (uint8_t dy = 0; dy < scale; dy++) {
                            oled_splash_set_px((uint8_t)(x + col * scale + dx),
                                               (uint8_t)(y + row * scale + dy));
                        }
                    }
                }
            }
        }
        x = (uint8_t)(x + 6U * scale);
    }
}

static HAL_StatusTypeDef oled_show_splash(uint32_t now)
{
    memset(oled_splash_fb, 0, sizeof oled_splash_fb);
    oled_splash_str_scaled(20U, 7U, "NIRVA", 3U);
    for (uint8_t x = 12U; x < 116U; x++) oled_splash_set_px(x, 33U);
    oled_splash_str(28U, 5U, "Intelligence");
    oled_splash_str(7U,  6U, "Beneath the Surface");

    for (uint8_t p = 0; p < 8U; p++) {
        uint8_t pos[3] = { (uint8_t)(0xB0U | p),
                           (uint8_t)(OLED_COL_OFFSET & 0x0FU),
                           (uint8_t)(0x10U | (OLED_COL_OFFSET >> 4)) };
        if (oled_cmds(pos, 3) != HAL_OK) return HAL_ERROR;
        if (HAL_I2C_Mem_Write(&hi2c2, (uint16_t)(OLED_I2C_ADDR << 1), 0x40,
                              I2C_MEMADD_SIZE_8BIT, &oled_splash_fb[p * 128U], 128U, 30) != HAL_OK)
            return HAL_ERROR;
    }
    oled_splash_active = 1U;
    oled_splash_until_ms = now + OLED_SPLASH_MS;
    memset(oled_shown, 0, sizeof oled_shown);
    return HAL_OK;
}

static void oled_fail(const char *why)
{
    if (oled_ok) log_printf("OLED lost (%s), will retry every %lu s\r\n", why, (unsigned long)(OLED_RETRY_MS / 1000UL));
    oled_ok = 0;
    oled_splash_active = 0U;
    oled_retry_ms = HAL_GetTick();
    oled_i2c_recover();
}

static uint8_t oled_start(void)
{
    if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(OLED_I2C_ADDR << 1), 1, 10) != HAL_OK) return 0;
    const uint8_t init[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02,
#if OLED_FLIP
        0xA1, 0xC8,
#else
        0xA0, 0xC0,
#endif
        0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40,
        0xA4, 0xA6, 0xAF
    };
    if (oled_cmds(init, sizeof init) != HAL_OK) return 0;
    for (uint8_t p = 0; p < 8; p++)
        if (oled_write_line(p, "") != HAL_OK) return 0;
    memset(oled_shown, 0, sizeof oled_shown);
    return 1;
}

#define OL(n, ...) snprintf(oled_line[n], sizeof oled_line[n], __VA_ARGS__)

static void oled_mark_dirty(void)
{
    for (uint8_t p = 0; p < 8U; p++) {
        oled_shown[p][0] = '\x01';
        oled_shown[p][1] = '\0';
    }
}

static void oled_build(void)
{
    uint32_t now = HAL_GetTick();
    memset(oled_line, 0, sizeof oled_line);

    if (oled_page == 0U) {
        /* ---- Page 1 [1/3]: Pod Unit (Gas & Air) ---- */
#if NIRVA_GAS_ENABLE
        const char *st;
        if (alarm_latched)                 st = alarm_silenced ? "ALARM-ACK" : "ALARM!";
        else if (gas_chain_fault)          st = "FAULT";
        else if (mq_n == 0U)               st = "WAIT";
        else if (mq_warmup_left_s() > 0UL) st = "WARMUP";
        else if (mq_cap_active)            st = "BASELINE";
        else if (!mq_base_ok)              st = "NOBASE";
        else                               st = mq_level_text(mq_overall_level());

        if (mq_inj_active()) OL(0, "NIRVA:*FAKE*    [1/3]");
        else                 OL(0, "NIRVA:%-9s [1/3]", st);

        if (mq_base_ok && mq_warmup_left_s() == 0UL && !mq_cap_active) {
            OL(1, "GAS   mV    dV   %%ALM");
            for (int i = 0; i < MQ_N_CH; i++) {
                long d = (long)((int32_t)mq_ao[i] - (int32_t)mq_base[i]);
                long pct = (d <= 0) ? 0L : (d * 100L) / (long)mq_cfg[i].alarm_mv;
                if (pct > 999L) pct = 999L;
                OL(2 + i, "%s %4lu %+5ld   %3ld%%", mq_cfg[i].name, (unsigned long)mq_ao[i], d, pct);
            }
        } else {
            OL(1, "---------------------");
            for (int i = 0; i < MQ_N_CH; i++) {
                OL(2 + i, "%s : %4lu mV", mq_cfg[i].name, (unsigned long)mq_ao[i]);
            }
        }
#else
        OL(0, "NIRVA:NO GAS    [1/3]");
        OL(1, "---------------------");
        OL(2, "Gas sensors disabled");
        OL(3, "on this build");
#endif

#if NIRVA_WRIST_ENABLE
        if (!dht_have_good) {
            OL(5, "Amb : %s", dht_fault ? "SENSOR FAULT" : "WAITING...");
            OL(6, "WB  : --");
        } else {
            int t = dht_last_good.temp_x10;
            int a = (t < 0) ? -t : t;
            const char *sign = (t < 0) ? "-" : "";
            int wb = amb_wb_x10;
            int wba = (wb < 0) ? -wb : wb;
            const char *wbs = (wb < 0) ? "-" : "";
            OL(5, "Amb : %s%d.%dC RH:%u%%", sign, a / 10, a % 10,
               (unsigned)(dht_last_good.rh_x10 / 10));
            OL(6, "WB  : %s%d.%dC [%s]", wbs, wba / 10, wba % 10,
               dht_fault ? "FAULT" : mq_level_text(amb_lvl));
        }
#else
        OL(5, "Amb : other board");
        OL(6, "WB  : --");
#endif

        if (alarm_latched && !alarm_silenced) {
            if ((hr_lvl >= 2U || skin_lvl >= 2U) && mq_overall_level() < 2U && amb_lvl < 2U)
                OL(7, "!! BIO ALARM (PB8) !!");
            else
                OL(7, ">> PRESS ACK (PB8) <<");
        } else if (alarm_latched) {
            OL(7, "[ACKED: WAIT CLEAR]");
        } else if (mq_overall_level() == 1U) {
            OL(7, "[ GAS WARN ACTIVE ]");
        } else if (amb_lvl >= 1U) {
            OL(7, "[ WET-BULB %s ]", mq_level_text(amb_lvl));
        } else if (hr_lvl >= 1U || skin_lvl >= 1U) {
            OL(7, "[VITALS %s: P2]", mq_level_text(bio_overall_level()));
        } else if (gas_chain_fault) {
            OL(7, "[ GAS SENSOR FAULT ]");
        }
#if NIRVA_WRIST_ENABLE
        else if (dht_fault) {
            OL(7, "[ DHT11 FAULT ]");
        }
#endif
#if NIRVA_GAS_ENABLE
        else if (mq_warmup_left_s() > 0UL) {
            OL(7, "WARMUP: %lu s left", (unsigned long)mq_warmup_left_s());
        } else if (mq_cap_active) {
            OL(7, "BASELINE: %u s left", (unsigned)(MQ_BASE_CAPTURE_S - mq_cap_n));
        }
#endif
        else {
            OL(7, "[ NO ACTIVE ALARMS ]");
        }

    } else if (oled_page == 1U) {
        /* ---- Page 2 [2/3]: Wrist Unit (Vitals) ---- */
        OL(0, "NIRVA Vitals    [2/3]");
        OL(1, "---------------------");

#if NIRVA_WRIST_ENABLE
        if (!max_ok) {
            OL(2, "HR  : SENSOR FAULT");
            OL(3, "SpO2: --");
        } else if (!finger_on) {
            OL(2, "HR  : NO FINGER");
            OL(3, "IR  : %lu", (unsigned long)last_ir);
        } else if (last_bpm <= 0) {
            OL(2, "HR  : MEASURING...");
            OL(3, "SpO2: HOLD STILL");
        } else {
            OL(2, "HR  : %3d bpm [%s]", last_bpm, mq_level_text(hr_lvl));
            if (last_spo2 > 0)
                OL(3, "SpO2: %d.%d%% (cal)", last_spo2 / 10, last_spo2 % 10);
            else
                OL(3, "SpO2: --");
        }

        if (tmp117_addr == 0) {
            if (now < TMP117_GRACE_MS) OL(5, "Skin: STARTING...");
            else                       OL(5, "Skin: SENSOR FAULT");
        } else if (!tmp_have) {
            OL(5, "Skin: WAITING...");
        } else if (!skin_contact) {
            OL(5, "Skin: NO CONTACT");
        } else {
            long t = labs(tmp_mc);
            const char *sign = (tmp_mc < 0) ? "-" : "";
            const char *st = skin_lvl ? mq_level_text(skin_lvl)
                           : ((hist_count < HIST_LEN || tmp_range_mc > STABLE_BAND_MC) ? "SET" : "OK");
            OL(5, "Skin: %s%ld.%02ldC [%s]", sign, t / 1000, (t % 1000) / 10, st);
        }
#else
        OL(2, "Wrist sensors are");
        OL(3, "on the other board");
#endif

        if (alarm_latched && !alarm_silenced) {
            if ((mq_overall_level() >= 2U || amb_lvl >= 2U) && hr_lvl < 2U && skin_lvl < 2U)
                OL(7, "!! GAS/WB ALM (PB8)!");
            else
                OL(7, ">> PRESS ACK (PB8) <<");
        } else if (alarm_latched) {
            OL(7, "[ACKED: WAIT CLEAR]");
        } else if (hr_lvl >= 1U || skin_lvl >= 1U) {
            OL(7, "[VITALS %s:%s%s]",
               mq_level_text((hr_lvl > skin_lvl) ? hr_lvl : skin_lvl),
               hr_lvl ? " HR" : "", skin_lvl ? " SK" : "");
        }
#if NIRVA_WRIST_ENABLE
        else if (!max_ok || (tmp117_addr == 0 && now >= TMP117_GRACE_MS)) {
            OL(7, "[FAULT:%s%s]", !max_ok ? " HR" : "",
               (tmp117_addr == 0 && now >= TMP117_GRACE_MS) ? " SKIN" : "");
        }
#endif
        else {
            OL(7, "[ WRIST VITALS OK ]");
        }

    } else {
        /* ---- Page 3 [3/3]: System Diagnostics ---- */
        uint32_t vv = NIRVA_GAS_ENABLE ? mq_vdd : board_vdd;
#if NIRVA_GAS_ENABLE
        const char *gst = gas_chain_fault ? "FLT"
                        : (mq_warmup_left_s() > 0UL) ? "WUP"
                        : (mq_cap_active ? "CAP" : "OK");
#else
        const char *gst = "OFF";
#endif
#if NIRVA_WRIST_ENABLE
        const char *mst = max_ok ? "OK" : "FLT";
        const char *tst = (tmp117_addr != 0) ? "OK" : ((now < TMP117_GRACE_MS) ? "STRT" : "FLT");
        const char *dst = dht_fault ? "FLT" : (dht_have_good ? "OK" : "WAIT");
#else
        const char *mst = "OFF";
        const char *tst = "OFF";
        const char *dst = "OFF";
#endif
        const char *bst = mq_cap_active ? "CAP"
                        : !mq_base_ok ? "NONE"
                        : (MQ_BASELINE_MODE == 1U) ? "FIX"
                        : mq_base_drift ? "DRFT" : "AUTO";

        OL(0, "NIRVA System    [3/3]");
        OL(1, "---------------------");
        if (vv != 0U && vv < MQ_VDD_MIN_MV)
            OL(2, "Vdd:%lu LOW Up:%lus", (unsigned long)vv, (unsigned long)(now / 1000UL));
        else
            OL(2, "Vdd:%lumV  Up:%lus", (unsigned long)vv, (unsigned long)(now / 1000UL));
        OL(3, "GAS:%-4s    MAX:%-4s", gst, mst);
        OL(4, "TMP:%-4s    DHT:%-4s", tst, dst);
        OL(5, "Base:%-4s   W:%lus", bst, (unsigned long)mq_warmup_left_s());
        OL(6, "B:%lu/%lu/%lu mV", (unsigned long)mq_base[0],
           (unsigned long)mq_base[1], (unsigned long)mq_base[2]);

        if (alarm_latched && !alarm_silenced)
            OL(7, ">> PRESS ACK (PB8) <<");
        else if (last_latency_ms >= 0)
            OL(7, "Lat:%ldms Boot:%s", (long)last_latency_ms, boot_iwdg ? "WDG!" : "OK");
        else
            OL(7, "Lat:--     Boot:%s", boot_iwdg ? "WDG!" : "OK");
    }
}

static void oled_task(uint32_t now)
{
    static uint8_t oled_last_page = 0xFFU;
    static uint8_t alarm_jumped = 0U;

    if (!oled_ok) {
        if (now - oled_retry_ms >= OLED_RETRY_MS) {
            oled_retry_ms = now;
            if (oled_start()) {
                oled_ok = 1;
                oled_last_page = 0xFFU;
                oled_mark_dirty();
                log_str("OLED OK again\r\n");
            } else {
                oled_i2c_recover();
            }
        }
        return;
    }

    /* Emergency auto-jump once per new unacknowledged alarm */
    if (alarm_latched && !alarm_silenced) {
        if (!alarm_jumped) {
            alarm_jumped = 1U;
            oled_splash_active = 0U;
            if (mq_overall_level() >= 2U || amb_lvl >= 2U) oled_page = 0U;
            else if (hr_lvl >= 2U || skin_lvl >= 2U)       oled_page = 1U;
            oled_mark_dirty();
            oled_next_ms = now;
        }
    } else {
        alarm_jumped = 0U;
    }

    if (oled_splash_active) {
        if (alarm_latched || (int32_t)(now - oled_splash_until_ms) >= 0) {
            oled_splash_active = 0U;
            oled_last_page = 0xFFU;
            oled_mark_dirty();
            oled_next_ms = now;
        } else {
            return;
        }
    }

    /* Force full redraw immediately on any page switch (prevents blank-line ghosting) */
    if (oled_page != oled_last_page) {
        oled_last_page = oled_page;
        oled_mark_dirty();
        oled_next_ms = now;
    }

    if ((int32_t)(now - oled_next_ms) < 0) return;
    oled_next_ms = now + OLED_PERIOD_MS;

    oled_build();
    for (uint8_t p = 0; p < 8; p++) {
        if (strcmp(oled_line[p], oled_shown[p]) != 0) {
            if (oled_write_line(p, oled_line[p]) != HAL_OK) { oled_fail("write failed"); return; }
            memcpy(oled_shown[p], oled_line[p], sizeof oled_shown[p]);
        }
    }
}

/* ===================== Software ON/OFF button (PA5) ======================== */
static void pwr_btn_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin   = PWR_BTN_PIN;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PWR_BTN_PORT, &g);
    pwr_btn_last_raw = pwr_btn_stable = (HAL_GPIO_ReadPin(PWR_BTN_PORT, PWR_BTN_PIN) == GPIO_PIN_SET) ? 1U : 0U;
    pwr_btn_change_ms = HAL_GetTick();
}

static void pwr_set_state(uint8_t on)
{
    uint32_t now = HAL_GetTick();
    sys_on = on;

    if (sys_on) {
        log_str("POWER: ON\r\n");
        alarm_latched = 0U; alarm_silenced = 0U; alarm_acked = 0U; selftest_until_ms = 0U;
        max_clear_reading();
        hr_lvl = skin_lvl = amb_lvl = 0;
        hr_cnt_w = hr_cnt_a = skin_cnt_w = skin_cnt_a = amb_cnt_w = amb_cnt_a = 0;
        max_last_sample_ms = now;
        tmp_last_good_ms   = now;
        dht_next_ms        = now + 500U;
        mq_next_ms         = now + 1000U;
        bio_next_ms        = now + 1000U;
        display_next_ms    = now + DISPLAY_PERIOD_MS;
        oled_next_ms       = now + OLED_PERIOD_MS;

        if (oled_ok) {
            uint8_t cmd_on = 0xAFU;
            (void)oled_cmds(&cmd_on, 1);
            (void)oled_show_splash(now);
        }
    } else {
        log_str("POWER: OFF (standby)\r\n");
        max_clear_reading();
        if (oled_ok) {
            for (uint8_t p = 0; p < 8U; p++) (void)oled_write_line(p, "");
            uint8_t cmd_off = 0xAEU;
            (void)oled_cmds(&cmd_off, 1);
        }
        oled_splash_active = 0U;
        HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(Alarm_GPIO_Port,  Alarm_Pin,  GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    }
}

static void pwr_btn_task(uint32_t now)
{
    uint8_t raw = (HAL_GPIO_ReadPin(PWR_BTN_PORT, PWR_BTN_PIN) == GPIO_PIN_SET) ? 1U : 0U;

    if (raw != pwr_btn_last_raw) {
        pwr_btn_last_raw = raw;
        pwr_btn_change_ms = now;
    }
    if ((now - pwr_btn_change_ms) >= PWR_BTN_DEBOUNCE_MS && raw != pwr_btn_stable) {
        pwr_btn_stable = raw;
        if (pwr_btn_stable == 0U) {    /* single press toggles ON / OFF */
            pwr_set_state(sys_on ? 0U : 1U);
        }
    }
}

static void ui_init(void)
{
    buttons_init();
    pwr_btn_init();
    oled_i2c_init();
    oled_retry_ms = HAL_GetTick();
    if (oled_start()) {
        oled_ok = 1;
        if (sys_on) {
            (void)oled_show_splash(HAL_GetTick());
        } else {
            uint8_t cmd_off = 0xAEU;
            (void)oled_cmds(&cmd_off, 1);
        }
        log_printf("OLED OK at 0x%02X on I2C2 (PB10 SCL, PB11 SDA)\r\n", (unsigned)OLED_I2C_ADDR);
    } else {
        oled_ok = 0;
        log_printf("OLED not found at 0x%02X on I2C2 (PB10/PB11). Carrying on without it.\r\n",
                   (unsigned)OLED_I2C_ADDR);
    }
    log_str("Buttons: ACK=PB8 PAGE=PB9 TEST=PA4 ON/OFF=PA5 (to GND, pressed = LOW)\r\n");
}

/* ===================== combined display ==================================== */
static void format_heart(char *s, size_t n)
{
    if (!max_ok) {
        snprintf(s, n, "HR: SENSOR FAULT");
        return;
    }
    if (!finger_on) {
        snprintf(s, n, "HR: NO FINGER IR=%lu", (unsigned long)last_ir);
        return;
    }

    int bpm = 0, spo2 = 0;
    int st = ppg_update(&bpm, &spo2);

    if (st == PPG_WARMUP) {
        snprintf(s, n, "HR: MEASURING IR=%lu", (unsigned long)last_ir);
        return;
    }
    if (st == PPG_OK) {
        last_bpm = bpm; last_spo2 = spo2; hold_cnt = 0;
    } else if (last_bpm > 0 && hold_cnt < HOLD_MAX_SEC) {
        hold_cnt++;
    } else {
        snprintf(s, n, "HR: HOLD STILL IR=%lu", (unsigned long)last_ir);
        return;
    }

#if DISPLAY_COMPACT
    if (last_spo2 > 0)
        snprintf(s, n, "HR=%d bpm SpO2(cal)=%d.%d%%",
                 last_bpm, last_spo2 / 10, last_spo2 % 10);
    else
        snprintf(s, n, "HR=%d bpm SpO2=--", last_bpm);
#else
    if (last_spo2 > 0)
        snprintf(s, n, "HR=%d bpm SpO2(cal)=%d.%d%% IR=%lu",
                 last_bpm, last_spo2 / 10, last_spo2 % 10, (unsigned long)last_ir);
    else
        snprintf(s, n, "HR=%d bpm SpO2=-- IR=%lu", last_bpm, (unsigned long)last_ir);
#endif
}

static void format_temp(char *s, size_t n)
{
    if (tmp117_addr == 0) {
        if (HAL_GetTick() < TMP117_GRACE_MS) snprintf(s, n, "Skin: STARTING");
        else                                 snprintf(s, n, "Skin: SENSOR FAULT");
        return;
    }
    if (!tmp_have) {
        snprintf(s, n, "Skin: WAITING");
        return;
    }

    long t = labs(tmp_mc);
    const char *sign = (tmp_mc < 0) ? "-" : "";
    if (!skin_contact) {
        snprintf(s, n, "Skin: NO CONTACT", sign, t / 1000, (t % 1000) / 10);
        return;
    }

#if DISPLAY_COMPACT
    snprintf(s, n, "Skin=%s%ld.%02ld C %s",
             sign, t / 1000, (t % 1000) / 10,
             (hist_count < HIST_LEN || tmp_range_mc > STABLE_BAND_MC) ? "SETTLING" : "STABLE");
#else
    if (hist_count < HIST_LEN)
        snprintf(s, n, "Skin=%s%ld.%02ld C SETTLING range20s=n/a",
                 sign, t / 1000, (t % 1000) / 10);
    else
        snprintf(s, n, "Skin=%s%ld.%02ld C %s range20s=%ld.%02ld",
                 sign, t / 1000, (t % 1000) / 10,
                 (tmp_range_mc <= STABLE_BAND_MC) ? "STABLE" : "SETTLING",
                 (long)(tmp_range_mc / 1000), (long)((tmp_range_mc % 1000) / 10));
#endif
}

static void display_task(void)
{
    if ((int32_t)(HAL_GetTick() - display_next_ms) < 0) return;
    display_next_ms += DISPLAY_PERIOD_MS;

#if !NIRVA_GAS_ENABLE
    board_vdd = mq_vdd_mv();
#endif
    uint32_t vv = NIRVA_GAS_ENABLE ? mq_vdd : board_vdd;
    (void)vv;

#if !NIRVA_WRIST_ENABLE
    {   /* gas board: no wrist sensors, the line carries the gas block only */
        char gasline[130];
        format_gas(gasline, sizeof gasline);
        if (mq_inj_active()) strncat(gasline, " [FAKE]", sizeof gasline - strlen(gasline) - 1);
        log_printf("t=%lu s | wrist: other board | %s\r\n", (unsigned long)(HAL_GetTick() / 1000), gasline);
        return;
    }
#endif
    char heart[80], temp[64], amb[76];
    format_heart(heart, sizeof heart);
    format_temp(temp, sizeof temp);
    format_ambient(amb, sizeof amb);

#if MQ_IN_LINE
    char gas[130];
    format_gas(gas, sizeof gas);
    if (mq_inj_active()) strncat(gas, " [FAKE]", sizeof gas - strlen(gas) - 1);
    log_printf("t=%lu s | %s | %s | %s | %s\r\n",
               (unsigned long)(HAL_GetTick() / 1000), heart, temp, amb, gas);
#else
    log_printf("t=%lu s | %s | %s | %s | Vdd=%lu mV%s\r\n",
               (unsigned long)(HAL_GetTick() / 1000), heart, temp, amb,
               (unsigned long)vv, (vv != 0U && vv < 3000U) ? " LOW" : "");
#endif
}
/* USER CODE END 0 */

int main(void)
{
  /* USER CODE BEGIN 1 */
  wdg_early_start();             /* covers hangs during start-up too */
  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  log_str("\r\n--- NIRVA " FW_NAME ": MAX30102 + TMP117 + DHT11 + MQ-4/MQ-7/MQ-2 + Bio/WB Alarms ---\r\n");
  boot_iwdg = (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0) ? 1U : 0U;
  if (boot_iwdg) log_str("*** THIS RESET WAS CAUSED BY THE WATCHDOG ***\r\n");
  log_printf("Reset flags: POR=%d PIN=%d SW=%d IWDG=%d WWDG=%d\r\n",
             __HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != 0,
             __HAL_RCC_GET_FLAG(RCC_FLAG_PINRST) != 0,
             __HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != 0,
             __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0,
             __HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != 0);
  __HAL_RCC_CLEAR_RESET_FLAGS();
  log_printf("Build: WRIST=%u GAS=%u (this board)\r\n", (unsigned)NIRVA_WRIST_ENABLE, (unsigned)NIRVA_GAS_ENABLE);
  wdg_feed();
  HAL_Delay(100);                /* sensor power-up time (was 10 ms) */
#if NIRVA_WRIST_ENABLE
  BOOT_STEP("i2c bus clear + scan");
  i2c1_bus_clear();
  i2c_scan();
  wdg_feed();
  BOOT_STEP("ppg init");
  ppg_init();
  BOOT_STEP("tmp117");
  for (uint8_t tries = 0; tries < 3U && tmp117_addr == 0U; tries++) {
      if (tries > 0U) { i2c1_bus_clear(); HAL_Delay(100); }
      tmp117_start();
      wdg_feed();
  }
  BOOT_STEP("max30102");
  max_start();
  wdg_feed();
  reg_dump();
  BOOT_STEP("dht11");
  dht_start();
  wdg_feed();
#endif
#if NIRVA_GAS_ENABLE
  BOOT_STEP("gas");
  mq_init();
#else
  HAL_ADCEx_Calibration_Start(&hadc1);   /* ADC only measures Vdd on this board */
#endif
  wdg_feed();
  BOOT_STEP("buttons + oled");
  ui_init();
  wdg_feed();
  log_str("Entering main loop. Keys: m = mark, b = baseline, a = ack, s = self-test, x = watchdog test, 1-6 = FAKE gas, 7 = FAKE HR, 8 = FAKE skin, 9 = FAKE wet-bulb, 0 = clear\r\n");
  bio_next_ms     = HAL_GetTick() + 1000U;
  display_next_ms = HAL_GetTick() + DISPLAY_PERIOD_MS;
  selftest_start(HAL_GetTick(), "boot");   /* LED + beep at power-up proves the outputs (delete if you do not want it) */
  wdg_start();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    wdg_feed();
    pwr_btn_task(now);
    if (sys_on) {
#if NIRVA_WRIST_ENABLE
        max_task();
        tmp117_task();
        skin_contact_task(now);
#endif
#if NIRVA_GAS_ENABLE
        mq_task();
#endif
        bio_alarm_task(now);
        buttons_task(now);
        cmd_task(now);
        display_task();
        outputs_task(now);
        oled_task(now);
#if NIRVA_WRIST_ENABLE
        dht_task();
#endif
    }
    HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void)
{
  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */
}

static void MX_I2C1_Init(void)
{
  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */
}

static void MX_TIM2_Init(void)
{
  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
}

static void MX_USART1_UART_Init(void)
{
  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(Alarm_GPIO_Port, Alarm_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = Buzzer_Pin|Alarm_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIOC->CRH = (GPIOC->CRH & ~(0xFUL << 20)) | (0x2UL << 20);
  GPIOC->BSRR = (1UL << (13 + 16));
  for (volatile uint32_t i = 0; i < 1000000UL; i++) { __NOP(); }
  NVIC_SystemReset();
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint8_t *line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
