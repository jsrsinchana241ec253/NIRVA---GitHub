/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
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
  DHT_ERR_LINE_LOW,     /* line is low when it should be high          */
  DHT_ERR_NO_RESPONSE,  /* sensor never pulled the line low            */
  DHT_ERR_RESP_LOW,     /* sensor's "ready" low pulse never ended      */
  DHT_ERR_RESP_HIGH,    /* sensor's "ready" high pulse never ended     */
  DHT_ERR_BIT_LOW,      /* low part of a data bit never ended          */
  DHT_ERR_BIT_HIGH,     /* high part of a data bit never ended         */
  DHT_ERR_CHECKSUM,     /* 40 bits arrived but the sum is wrong        */
  DHT_ERR_RANGE         /* sum is right but the values are impossible  */
} dht_status_t;

typedef struct {
  uint8_t  raw[5];       /* the 40 bits, as 5 bytes                    */
  uint16_t rh_x10;       /* humidity in tenths of %RH   (580 = 58.0)   */
  int16_t  temp_x10;     /* temperature in tenths of C  (273 = 27.3)   */
  uint8_t  bits_got;     /* bits received before stopping              */
  uint16_t zero_max_us;  /* longest high pulse that was decoded as 0   */
  uint16_t one_min_us;   /* shortest high pulse that was decoded as 1  */
} dht_data_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- Gas sensor config block (disabled until integration) ---- */
//#define GAS_SENSOR_NAME   "MQ-2"
//#define GAS_ADC_CHANNEL   ADC_CHANNEL_0   /* PA0 */
//#define DIV_NUM           6U              /* divider ratio 0.6 = 6/10 */
//#define DIV_DEN           10U
//#define N_AVG             16U
//#define VREFINT_NOM_MV    1200UL          /* typical internal reference, datasheet 1.16-1.24 V */
//#define GAS_ON_MV         400             /* alarm ON  when AO >= this (first guess, 324 mV baseline) */
//#define GAS_OFF_MV        365             /* alarm OFF when AO <= this (hysteresis) */

/* ---- MAX30102 ---- */
#define MAX30102_ADDR      (0x57 << 1)   /* 8-bit HAL form = 0xAE */

#define REG_INT_STATUS1    0x00
#define REG_FIFO_WR_PTR    0x04
#define REG_OVF_COUNTER    0x05
#define REG_FIFO_RD_PTR    0x06
#define REG_FIFO_DATA      0x07
#define REG_FIFO_CONFIG    0x08
#define REG_MODE_CONFIG    0x09
#define REG_SPO2_CONFIG    0x0A
#define REG_LED1_PA        0x0C          /* red */
#define REG_LED2_PA        0x0D          /* IR  */
#define REG_PART_ID        0xFF

#define FINGER_IR_THRESH   30000UL       /* threshold to detect finger presence */
#define BURST_KEEP_MAX     8             /* most samples kept per read */

/* ---- display behaviour ---- */
#define HOLD_MAX_SEC       3             /* hold last good reading for 3 s through a rejected window */
#define DISPLAY_PERIOD_MS  1000

/* ---- TMP117 skin temperature ---- */
#define TMP117_ADDR_FIRST      0x48      /* 7-bit; this board answers at 0x49 */
#define TMP117_ADDR_LAST       0x4B
#define TMP117_REG_TEMP        0x00
#define TMP117_REG_CONFIG      0x01
#define TMP117_REG_ID          0x0F
#define TMP117_ID_VALUE        0x0117
#define TMP117_CFG_SOFT_RESET  0x0002
#define TMP117_CFG_RUN         0x0220    /* continuous, 8 averages, 1 s */
#define TMP117_CFG_MASK        0x0FFC
#define TMP117_CFG_DATA_READY  0x2000
#define TMP117_RAW_NOT_READY   0x8000
#define TMP117_POLL_MS         100
#define HIST_LEN               20        /* about 20 s of readings */
#define STABLE_BAND_MC         400       /* 400 milli-C = 0.40 C */

/* ---- fault handling (both I2C sensors) ---- */
#define I2C_TIMEOUT_MS         50
#define RETRY_PERIOD_MS        2000
#define STALE_LIMIT_MS         3000

/* ---- DHT11 ambient temperature and humidity (data on PB5, TIM2 = 1 us) ---- */
#define DHT_PORT           GPIOB
#define DHT_PIN            GPIO_PIN_5
#define DHT_TIM_PRESCALER  71U       /* 72 MHz / (71 + 1) = 1 MHz, one count = 1 us */
#define DHT_PERIOD_MS      2500U     /* datasheet: more than 2 s between reads      */
#define DHT_FIRST_READ_MS  2500U     /* wait after start-up before the first read   */
#define DHT_START_LOW_MS   20U       /* start signal, must be at least 18 ms        */
#define DHT_TIMEOUT_US     150U      /* longest legal pulse is about 90 us          */
#define DHT_ONE_ABOVE_US   45U       /* high ~24 us = bit 0, high ~71 us = bit 1    */
#define DHT_FAULT_AFTER    3U        /* failed reads in a row before FAULT          */
#define DHT_VERBOSE        0U        /* 1 = also print one detail line per good read
                                        (raw bytes, pulse widths, ok/fail counts)   */
#define DISPLAY_COMPACT    1U        /* 1 = short one-second line (fits a normal PuTTY
                                        window, good for the video)
                                        0 = long line with IR, range20s and resync  */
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
//static uint8_t alarm_on = 0;     /* for the gas code, uncomment at integration */
static uint32_t fifo_resyncs = 0;   /* how many times we fell behind and resynchronised */

/* heart rate / SpO2 state */
static uint8_t  max_ok = 0;
static uint8_t  finger_on = 0;
static int      last_bpm = 0, last_spo2 = 0, hold_cnt = 0, low_cnt = 0;
static uint32_t last_ir = 0;
static uint32_t max_last_sample_ms = 0;
static uint32_t max_last_retry_ms = 0;

/* skin temperature state */
static uint8_t  tmp117_addr = 0;     /* 0 means "not working" */
static uint8_t  tmp_have = 0;        /* at least one reading since start */
static int32_t  tmp_mc = 0;          /* latest temperature, milli-C */
static int32_t  tmp_range_mc = 0;
static int32_t  hist_mc[HIST_LEN];
static uint8_t  hist_index = 0;
static uint8_t  hist_count = 0;
static uint32_t tmp_last_poll_ms = 0;
static uint32_t tmp_last_good_ms = 0;
static uint32_t tmp_last_retry_ms = 0;

static uint32_t display_next_ms = 0;

/* ambient temperature and humidity state (DHT11) */
static dht_data_t dht_last_good;           /* last reading that passed every check */
static uint8_t    dht_have_good  = 0;
static uint8_t    dht_fail_count = 0;      /* failed reads in a row                */
static uint8_t    dht_fault      = 0;      /* 1 = sensor declared faulty           */
static uint32_t   dht_ok_total   = 0;
static uint32_t   dht_fail_total = 0;
static uint32_t   dht_next_ms    = 0;      /* when the next read is due            */
static uint32_t   dht_good_ms    = 0;      /* when the last good read happened     */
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
    char line[192];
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

/* Reset I2C1 only if the bus is stuck "busy". Both sensors share it. */
static void i2c_recover_if_stuck(void)
{
    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET) return;
    log_str("I2C bus busy, resetting I2C1\r\n");
    HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_I2C1_FORCE_RESET();
    HAL_Delay(2);
    __HAL_RCC_I2C1_RELEASE_RESET();
    MX_I2C1_Init();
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

/* returns 0 = OK, negative = error */
static int max30102_init(void)
{
    uint8_t id = 0, m = 0;
    char s[48];

    if (max_read(REG_PART_ID, &id, 1) != HAL_OK) return -1;
    snprintf(s, sizeof s, "Part ID = 0x%02X (expect 0x15)\r\n", id);
    log_str(s);
    if (id != 0x15) return -2;

    /* soft reset, wait until the reset bit clears */
    if (max_write(REG_MODE_CONFIG, 0x40) != HAL_OK) return -3;
    for (int i = 0; i < 20; i++) {
        HAL_Delay(10);
        if (max_read(REG_MODE_CONFIG, &m, 1) == HAL_OK && !(m & 0x40)) break;
    }
    if (m & 0x40) return -4;

    /* clear FIFO pointers */
    max_write(REG_FIFO_WR_PTR, 0);
    max_write(REG_OVF_COUNTER, 0);
    max_write(REG_FIFO_RD_PTR, 0);

    max_write(REG_FIFO_CONFIG, 0x5F);   /* average 4 samples, FIFO rollover ON, almost-full 15 */
    max_write(REG_SPO2_CONFIG, 0x27);   /* ADC 4096 nA, 100 sps, 411 us (18-bit) */
    max_write(REG_LED1_PA, 0x24);       /* red about 7 mA */
    max_write(REG_LED2_PA, 0x24);       /* IR  about 7 mA */
    max_write(REG_MODE_CONFIG, 0x03);   /* SpO2 mode: red + IR */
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

    if (ovf != 0) {                         /* we fell behind: resynchronise */
        max_write(REG_FIFO_RD_PTR, wr);
        max_write(REG_OVF_COUNTER, 0);
        fifo_resyncs++;
        return 0;
    }

    avail = (int)((wr - rd) & 0x1F);
    if (avail < 2) return 0;                /* need one to keep + one to sacrifice */

    keep = avail - 1;
    if (keep > maxn) keep = maxn;

    if (max_read(REG_FIFO_DATA, buf, (uint16_t)((keep + 1) * 6)) != HAL_OK) return -1;

    for (i = 0; i < keep; i++) {
        const uint8_t *p = &buf[i * 6];
        red[i] = (((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2]) & 0x3FFFF;
        ir[i]  = (((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 8) | p[5]) & 0x3FFFF;
    }

    /* chip moved RD by keep+1; move it back by one so the sacrificed sample is re-read */
    if (max_write(REG_FIFO_RD_PTR, (uint8_t)((rd + keep) & 0x1F)) != HAL_OK) return -1;
    return keep;
}

/* ===== PPG estimator v4 =====================================================
 * 10 s window, simple moving-average filters, Goertzel scan 45..150 bpm on a
 * 1 bpm grid (integer maths), lock-and-track, R taken from the red and IR
 * strength AT the heart-rate frequency.
 * HR is indicative. SpO2 is an UNCALIBRATED formula output, not a measurement.
 * ========================================================================== */
#define PPG_FS_HZ      26.05f        /* measured against stopwatch, see bench log */
#define PPG_WIN        261           /* 10 s at 26.05 Hz */
#define PPG_MA         13            /* 0.5 s moving average = high-pass */
#define PPG_WARM       78            /* ignore the first 3 s after finger-on */
#define PPG_NBINS      106           /* 45..150 bpm */
#define PPG_BPM_MIN    45
#define PPG_DC_MIN     30000.0f
#define PPG_OK         1
#define PPG_WARMUP     0
#define PPG_BAD        (-1)

static uint32_t ppg_red[PPG_WIN], ppg_ir[PPG_WIN];   /* ring of raw samples */
static int      ppg_wr = 0;
static uint32_t ppg_since = 0;                        /* samples since finger-on */
static int16_t  ppg_hann[PPG_WIN];
static int32_t  ppg_coeff[PPG_NBINS];
static float    ppg_hb[5], ppg_hr[5];                 /* last accepted bpm and R */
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

/* y = 3-sample average of ( x - 13-sample moving average of x ) */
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

/* power of the windowed signal at one frequency (generalised Goertzel) */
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

/* call about once per second while a finger is on.
 * returns PPG_OK (bpm_out set, spo2_x10_out = 0 if the R value is not usable),
 * PPG_WARMUP (not enough data yet) or PPG_BAD (this window was rejected). */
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

    /* DC levels and DC stability (first half vs second half) */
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

    /* signal strength and red-IR correlation */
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

    /* scan IR over 45..150 bpm */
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

    /* red strength at the same frequency -> R */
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

/* Call as often as possible: empties the sensor FIFO. */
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
            if (++low_cnt >= 5) {            /* about 0.2 s without a finger, not one dip */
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
static HAL_StatusTypeDef tmp117_read16(uint8_t reg, uint16_t *value)
{
    uint8_t b[2];
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(tmp117_addr << 1), reg,
                                            I2C_MEMADD_SIZE_8BIT, b, 2, I2C_TIMEOUT_MS);
    if (st == HAL_OK) *value = (uint16_t)((b[0] << 8) | b[1]);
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
    log_printf("FAULT TMP117: %s (i2c error=0x%02lX)\r\n",
               why, (unsigned long)HAL_I2C_GetError(&hi2c1));
    tmp117_addr = 0;
    tmp_have = 0;
    tmp_last_retry_ms = HAL_GetTick();
}

/* Find the sensor, check its ID, reset it, configure it. */
static void tmp117_start(void)
{
    uint16_t id = 0, cfg = 0;

    for (uint8_t a = TMP117_ADDR_FIRST; a <= TMP117_ADDR_LAST; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 10) != HAL_OK) continue;

        tmp117_addr = a;
        if (tmp117_read16(TMP117_REG_ID, &id) != HAL_OK ||
            (id & 0x0FFF) != TMP117_ID_VALUE) continue;

        if (tmp117_write16(TMP117_REG_CONFIG, TMP117_CFG_SOFT_RESET) != HAL_OK) break;
        HAL_Delay(5);
        if (tmp117_write16(TMP117_REG_CONFIG, TMP117_CFG_RUN) != HAL_OK ||
            tmp117_read16(TMP117_REG_CONFIG, &cfg) != HAL_OK ||
            (cfg & TMP117_CFG_MASK) != TMP117_CFG_RUN) break;

        log_printf("TMP117 OK at 0x%02X, ID=0x%04X, config=0x%04X\r\n",
                   a, id, cfg & TMP117_CFG_MASK);
        tmp_have = 0;
        hist_index = 0;
        hist_count = 0;
        tmp_last_good_ms = HAL_GetTick();
        return;
    }
    tmp117_fault("not found or config failed");
}

static void tmp117_store(uint16_t raw)
{
    tmp_mc = ((int32_t)(int16_t)raw * 125) / 16;     /* raw / 128 C, in milli-C */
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
        if (now - tmp_last_retry_ms >= RETRY_PERIOD_MS) {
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

/* ===================== DHT11 ambient temperature and humidity ============== */
/* Single-wire protocol on PB5, timed with TIM2 at 1 MHz (1 us per count).      */
/* These are AMBIENT values near the pod. They are not skin temperature.        */

/* PB5 as open-drain output, released (high). Done here as well, so it is right
 * whatever CubeMX generated for the pin. */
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

/* TIM2 must count microseconds. If CubeMX still has another prescaler, correct
 * it here and warn, then prove the result with a 10 ms check. */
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
        HAL_TIM_GenerateEvent(&htim2, TIM_EVENTSOURCE_UPDATE);   /* load the new values now */
    }
    HAL_TIM_Base_Start(&htim2);

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    HAL_Delay(10);
    uint32_t n = __HAL_TIM_GET_COUNTER(&htim2);
    log_printf("TIM2 check: %lu counts in HAL_Delay(10), expect 10000-11000 : %s\r\n",
               (unsigned long)n,
               (n >= 9900 && n <= 11200) ? "OK" : "WRONG, fix the timer");
}

/* Waits as long as the pin stays at 'level'.
 * Returns the time it stayed there in us, or -1 if it took too long. */
static int32_t dht_wait_while(GPIO_PinState level)
{
    uint16_t start = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    uint32_t guard = 100000;   /* backup exit if the timer is not running */

    while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == level)
    {
        uint16_t waited = (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim2) - start);
        if (waited > DHT_TIMEOUT_US || --guard == 0)
        {
            return -1;
        }
    }
    return (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim2) - start);
}

static dht_status_t dht11_read(dht_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->one_min_us = 999;

    /* 0. Idle line must be high (pull-up on the module) */
    if (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_RESET) return DHT_ERR_LINE_LOW;

    /* 1. Start signal: STM32 pulls low for 20 ms, then lets go */
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_RESET);
    HAL_Delay(DHT_START_LOW_MS);
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_SET);

    /* 2. Line rises, sensor waits 20-40 us, then pulls it low */
    if (dht_wait_while(GPIO_PIN_RESET) < 0) return DHT_ERR_LINE_LOW;
    if (dht_wait_while(GPIO_PIN_SET)   < 0) return DHT_ERR_NO_RESPONSE;

    /* 3. Sensor says "ready": about 80 us low, then about 80 us high */
    if (dht_wait_while(GPIO_PIN_RESET) < 0) return DHT_ERR_RESP_LOW;
    if (dht_wait_while(GPIO_PIN_SET)   < 0) return DHT_ERR_RESP_HIGH;

    /* 4. 40 data bits, most significant bit first */
    for (uint8_t i = 0; i < 40; i++)
    {
        if (dht_wait_while(GPIO_PIN_RESET) < 0) return DHT_ERR_BIT_LOW;

        int32_t high_us = dht_wait_while(GPIO_PIN_SET);
        if (high_us < 0) return DHT_ERR_BIT_HIGH;

        d->raw[i / 8] <<= 1;
        if (high_us > (int32_t)DHT_ONE_ABOVE_US)
        {
            d->raw[i / 8] |= 1;
            if (high_us < d->one_min_us) d->one_min_us = (uint16_t)high_us;
        }
        else
        {
            if (high_us > d->zero_max_us) d->zero_max_us = (uint16_t)high_us;
        }
        d->bits_got = i + 1;
    }

    /* 5. Checksum: byte 4 = low 8 bits of (byte0 + byte1 + byte2 + byte3) */
    uint8_t sum = (uint8_t)(d->raw[0] + d->raw[1] + d->raw[2] + d->raw[3]);
    if (sum != d->raw[4]) return DHT_ERR_CHECKSUM;

    /* 6. Convert (integers only, so no %f is needed) */
    d->rh_x10   = (uint16_t)(d->raw[0] * 10 + d->raw[1]);
    d->temp_x10 = (int16_t)(d->raw[2] * 10 + (d->raw[3] & 0x7F));
    if (d->raw[3] & 0x80) d->temp_x10 = -d->temp_x10;

    /* 7. Sanity: reject values the sensor cannot really produce */
    if (d->rh_x10 < 50 || d->rh_x10 > 1000 || d->temp_x10 < -200 || d->temp_x10 > 600)
        return DHT_ERR_RANGE;

    return DHT_OK;
}

static const char *dht_err_text(dht_status_t s)
{
    switch (s)
    {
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

/* One text piece for the combined display line (used by display_task).
 * Shows the last good reading; STALE / FAULT is added if reads are failing. */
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

    if (dht_fail_count == 0)
        snprintf(s, n, "Ambient=%s%d.%d C RH=%u.%u %%",
                 sign, a / 10, a % 10, rh / 10, rh % 10);
    else
        snprintf(s, n, "Ambient=%s%d.%d C RH=%u.%u %% %s (%lu s old)",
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

/* Call as often as you like. It only reads once every DHT_PERIOD_MS.
 * A read blocks the CPU for about 25 ms (20 ms start signal + 4 ms of data). */
static void dht_task(void)
{
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - dht_next_ms) < 0) return;
    dht_next_ms = now + DHT_PERIOD_MS;

    dht_data_t d;
    dht_status_t s = dht11_read(&d);

    if (s == DHT_OK)
    {
        dht_last_good  = d;
        dht_have_good  = 1;
        dht_good_ms    = now;
        dht_fail_count = 0;
        dht_fault      = 0;
        dht_ok_total++;

#if DHT_VERBOSE
        {
            char amb[72];
            format_ambient(amb, sizeof amb);
            log_printf("t=%lu s | DHT11 | %s | raw=%02X %02X %02X %02X %02X | "
                       "pulse0<=%uus pulse1>=%uus | ok=%lu fail=%lu\r\n",
                       (unsigned long)(now / 1000), amb,
                       d.raw[0], d.raw[1], d.raw[2], d.raw[3], d.raw[4],
                       d.zero_max_us, d.one_min_us,
                       (unsigned long)dht_ok_total, (unsigned long)dht_fail_total);
        }
#endif
    }
    else
    {
        if (dht_fail_count < 255) dht_fail_count++;
        if (dht_fail_count >= DHT_FAULT_AFTER) dht_fault = 1;
        dht_fail_total++;

        log_printf("t=%lu s | DHT11 FAIL %s | bits=%u raw=%02X %02X %02X %02X %02X | "
                   "in_a_row=%u ok=%lu fail=%lu%s\r\n",
                   (unsigned long)(now / 1000), dht_err_text(s), d.bits_got,
                   d.raw[0], d.raw[1], d.raw[2], d.raw[3], d.raw[4],
                   dht_fail_count, (unsigned long)dht_ok_total, (unsigned long)dht_fail_total,
                   dht_fault ? " ** DHT11 FAULT **" : "");
        /* the combined line below shows the STALE / FAULT state every second */
    }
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
        snprintf(s, n, "HR=%d bpm SpO2(uncal)=%d.%d%%",
                 last_bpm, last_spo2 / 10, last_spo2 % 10);
    else
        snprintf(s, n, "HR=%d bpm SpO2=--", last_bpm);
#else
    if (last_spo2 > 0)
        snprintf(s, n, "HR=%d bpm SpO2(uncal)=%d.%d%% IR=%lu",
                 last_bpm, last_spo2 / 10, last_spo2 % 10, (unsigned long)last_ir);
    else
        snprintf(s, n, "HR=%d bpm SpO2=-- IR=%lu", last_bpm, (unsigned long)last_ir);
#endif
}

static void format_temp(char *s, size_t n)
{
    if (tmp117_addr == 0) {
        snprintf(s, n, "Skin: SENSOR FAULT");
        return;
    }
    if (!tmp_have) {
        snprintf(s, n, "Skin: WAITING");
        return;
    }

    long t = labs(tmp_mc);
    const char *sign = (tmp_mc < 0) ? "-" : "";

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

    char heart[80], temp[64], amb[72];
    format_heart(heart, sizeof heart);
    format_temp(temp, sizeof temp);
    format_ambient(amb, sizeof amb);

#if DISPLAY_COMPACT
    log_printf("t=%lu s | %s | %s | %s\r\n",
               (unsigned long)(HAL_GetTick() / 1000), heart, temp, amb);
#else
    log_printf("t=%lu s | %s | %s | %s | resync=%lu\r\n",
               (unsigned long)(HAL_GetTick() / 1000), heart, temp, amb,
               (unsigned long)fifo_resyncs);
#endif

    /* PC13: blinking = both sensors OK, solid ON = a sensor fault */
}

/* ---- gas-sensor helpers, disabled for now ---- */
//static uint16_t adc_read_once(uint32_t channel)
//{
//    ADC_ChannelConfTypeDef s = {0};
//    s.Channel      = channel;
//    s.Rank         = ADC_REGULAR_RANK_1;
//    s.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
//    HAL_ADC_ConfigChannel(&hadc1, &s);
//    HAL_ADC_Start(&hadc1);
//    HAL_ADC_PollForConversion(&hadc1, 10);
//    uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
//    HAL_ADC_Stop(&hadc1);
//    return v;
//}
//
//static uint16_t adc_read_avg(uint32_t channel, uint8_t n)
//{
//    uint32_t sum = 0;
//    for (uint8_t i = 0; i < n; i++) sum += adc_read_once(channel);
//    return (uint16_t)(sum / n);
//}
//
//static uint32_t read_vdd_mv(void)
//{
//    uint16_t v = adc_read_avg(ADC_CHANNEL_VREFINT, N_AVG);
//    if (v == 0) return 0;
//    return (VREFINT_NOM_MV * 4096UL) / v;
//}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  log_str("\r\n--- NIRVA: MAX30102 + TMP117 + DHT11 ---\r\n");
  log_printf("Reset flags: POR=%d PIN=%d SW=%d IWDG=%d WWDG=%d\r\n",
             __HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != 0,
             __HAL_RCC_GET_FLAG(RCC_FLAG_PINRST) != 0,
             __HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != 0,
             __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0,
             __HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != 0);
  __HAL_RCC_CLEAR_RESET_FLAGS();
  HAL_Delay(10);                 /* sensor power-up time */
  i2c_scan();
  ppg_init();
  tmp117_start();
  max_start();
  reg_dump();
  dht_start();
  log_str("Entering main loop\r\n");
  display_next_ms = HAL_GetTick() + DISPLAY_PERIOD_MS;
//  HAL_ADCEx_Calibration_Start(&hadc1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    max_task();
    tmp117_task();
    display_task();
    dht_task();
    HAL_Delay(10);

    /* ---- old MQ-2 loop, disabled for now (comes back at integration) ----
//	  {
//	      char buf[110];
//	      uint32_t vdd    = read_vdd_mv();
//	      uint16_t raw    = adc_read_avg(GAS_ADC_CHANNEL, N_AVG);
//	      uint32_t pin_mv = ((uint32_t)raw * vdd) / 4096UL;
//	      uint32_t ao_mv  = (pin_mv * DIV_DEN) / DIV_NUM;
//
//	      if (!alarm_on && ao_mv >= GAS_ON_MV)       alarm_on = 1;
//	      else if (alarm_on && ao_mv <= GAS_OFF_MV)  alarm_on = 0;
//
//	      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, alarm_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
//	      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, alarm_on ? GPIO_PIN_SET   : GPIO_PIN_RESET);
//
//	      snprintf(buf, sizeof(buf),
//	               "%s t=%lu ms vdd=%lu mV raw=%u ao=%lu mV alarm=%u\r\n",
//	               GAS_SENSOR_NAME, (unsigned long)HAL_GetTick(),
//	               (unsigned long)vdd, raw, (unsigned long)ao_mv, alarm_on);
//	      HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
//
//	      HAL_Delay(500);
//	  }
    ---- end of old MQ-2 loop ---- */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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

  /** Initializes the CPU, AHB and APB buses clocks
  */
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

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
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

  /** Configure Regular Channel
  */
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

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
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

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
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

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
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

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Alarm_GPIO_Port, Alarm_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pins : Buzzer_Pin Alarm_Pin */
  GPIO_InitStruct.Pin = Buzzer_Pin|Alarm_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* PC13 on-board LED (active-low), set up here so the .ioc needs no change */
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

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
