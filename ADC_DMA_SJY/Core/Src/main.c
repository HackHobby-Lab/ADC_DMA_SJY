/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : ADS-B SDR — MAX1195 + ADF4351 + SI5351 + USB CDC
  ******************************************************************************
  * Signal chain:
  *   Antenna → SAW → LNA (TQL9092) → Mixer (ADE-11X+) → MAX1195 ADC → STM32
  *                                        ↑ LO
  *                                   ADF4351 PLL (1090 MHz)
  *                                        ↑ REFIN
  *                                   SI5351A (25 MHz ref clock)
  *
  * MAX1195 pin mapping:
  *   Channel B: D0B-D7B → PD0-PD7  (straight)
  *   Channel A: D0A-D7A → PD15-PD8 (bit-reversed)
  *   ADC_CLK:   PA0 (TIM2_CH1 PWM, 8 MHz)
  *
  * !! VERIFY PIN ASSIGNMENTS BELOW AGAINST YOUR SCHEMATIC !!
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "adsb_1090.h"
#include "uat_978.h"
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DMA_BUF_SIZE     8192U
#define HALF_BUF_SIZE    (DMA_BUF_SIZE / 2U)

/* ========================================================================== */
/*  PIN ASSIGNMENTS — VERIFY THESE AGAINST YOUR SCHEMATIC!                    */
/*  If a pin is wrong, just change the PORT/PIN define here.                  */
/* ========================================================================== */

/* ADF4351 #1 SPI (bit-bang) */
#define ADF1_CE_PORT    GPIOB
#define ADF1_CE_PIN     GPIO_PIN_3
#define ADF1_CSN_PORT   GPIOA
#define ADF1_CSN_PIN    GPIO_PIN_1    /* active-low latch cenable (LE) */
#define ADF1_SCK_PORT   GPIOA
#define ADF1_SCK_PIN    GPIO_PIN_2
#define ADF1_MOSI_PORT  GPIOA
#define ADF1_MOSI_PIN   GPIO_PIN_3

/* ADF4351 #2 SPI (bit-bang) */
#define ADF2_CE_PORT    GPIOB
#define ADF2_CE_PIN     GPIO_PIN_4
#define ADF2_CSN_PORT   GPIOA
#define ADF2_CSN_PIN    GPIO_PIN_5
#define ADF2_SCK_PORT   GPIOA
#define ADF2_SCK_PIN    GPIO_PIN_6
#define ADF2_MOSI_PORT  GPIOA
#define ADF2_MOSI_PIN   GPIO_PIN_7

/* SI5351A I2C (bit-bang) */
#define SI_SCL_PORT     GPIOB
#define SI_SCL_PIN      GPIO_PIN_6
#define SI_SDA_PORT     GPIOB
#define SI_SDA_PIN      GPIO_PIN_7

#define SI5351_ADDR     0x60          /* 7-bit I2C address */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define PIN_HIGH(port, pin)  ((port)->BSRR = (pin))
#define PIN_LOW(port, pin)   ((port)->BSRR = (uint32_t)(pin) << 16U)
#define PIN_READ(port, pin)  (((port)->IDR & (pin)) ? 1 : 0)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
TIM_HandleTypeDef  htim2;
DMA_HandleTypeDef  hdma_tim2_up;

/* Circular DMA buffer in D2 SRAM — DMA-accessible on H7 */
__attribute__((section(".dma_buffer"), aligned(4)))
static volatile uint32_t dma_buf[DMA_BUF_SIZE];

/* DMA processing flags (set in ISR, cleared in main loop) */
static volatile uint8_t dma_process_flags;

/* Channel sample buffers (extracted from GPIOD IDR in main loop) */
static uint8_t ch_a_buf[HALF_BUF_SIZE];  /* 1090 MHz channel (PD15:8 bit-reversed) */
static uint8_t ch_b_buf[HALF_BUF_SIZE];  /* 978 MHz channel  (PD7:0 straight)      */

/* ADF4351 #1 register values — 1090 MHz LO
 * VCO = 2180 MHz (÷2 → 1090 MHz), PFD = 25 MHz
 * INT=87, FRAC=1, MOD=5 → 25 × (87 + 1/5) / 2 = 1090 MHz */
static const uint32_t adf4351_1090_regs[6] = {
  /* R5 */ 0x00580005,
  /* R4 */ 0x0095003C,   /* feedback=fundamental, div=2, RF_EN, +5dBm */
  /* R3 */ 0x000004B3,
  /* R2 */ 0x18004E42,   /* low noise, MUXOUT=LD, R=1, CP=2.5mA, PD_POL=pos */
  /* R1 */ 0x08028009,   /* 8/9 prescaler, MOD=5, phase=1 */
  /* R0 */ 0x002B8008,   /* INT=87, FRAC=1 */
};

/* ADF4351 #2 register values — 976 MHz LO (2 MHz IF offset for UAT FM demod)
 * VCO = 3904 MHz (÷4 → 976 MHz), PFD = 25 MHz
 * INT=156, FRAC=4, MOD=25 → 25 × (156 + 4/25) / 4 = 976 MHz
 * IF = 978 - 976 = 2 MHz (needed for real-only FM discriminator) */
static const uint32_t adf4351_976_regs[6] = {
  /* R5 */ 0x00580005,
  /* R4 */ 0x00A5003C,   /* feedback=fundamental, div=4, RF_EN, +5dBm */
  /* R3 */ 0x000004B3,
  /* R2 */ 0x18004E42,   /* low noise, MUXOUT=LD, R=1, CP=2.5mA, PD_POL=pos */
  /* R1 */ 0x080080C9,   /* 8/9 prescaler, MOD=25, phase=1 */
  /* R0 */ 0x004E0020,   /* INT=156, FRAC=4 */
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */
static void MX_TIM2_Init(void);
static void MX_DMA_Init(void);
static void RF_GPIO_Init(void);
static void SI5351_Init(void);
static void ADF4351_Init(int which, const uint32_t *regs);
static void DMA_HalfCplt(DMA_HandleTypeDef *hdma);
static void DMA_CpltCallback(DMA_HandleTypeDef *hdma);
static void process_half_buffer(const volatile uint32_t *src, uint32_t count);
static void output_adsb_msg(const adsb_msg_t *m);
static void output_uat_msg(const uat_msg_t *m);

static inline uint8_t bit_reverse_8(uint8_t b)
{
  return (uint8_t)(__RBIT((uint32_t)b) >> 24);
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ========================================================================== */
/*  Bit-bang I2C for SI5351                                                   */
/* ========================================================================== */

static void i2c_delay(void)
{
  /* ~5 µs at 240 MHz — well within I2C standard mode (100 kHz) */
  for (volatile int i = 0; i < 200; i++) __NOP();
}

static void sda_high(void) { PIN_HIGH(SI_SDA_PORT, SI_SDA_PIN); }
static void sda_low(void)  { PIN_LOW(SI_SDA_PORT, SI_SDA_PIN); }
static void scl_high(void) { PIN_HIGH(SI_SCL_PORT, SI_SCL_PIN); }
static void scl_low(void)  { PIN_LOW(SI_SCL_PORT, SI_SCL_PIN); }

static void i2c_start(void)
{
  sda_high(); i2c_delay();
  scl_high(); i2c_delay();
  sda_low();  i2c_delay();
  scl_low();  i2c_delay();
}

static void i2c_stop(void)
{
  sda_low();  i2c_delay();
  scl_high(); i2c_delay();
  sda_high(); i2c_delay();
}

static uint8_t i2c_write_byte(uint8_t data)
{
  for (int i = 7; i >= 0; i--)
  {
    if (data & (1 << i)) sda_high(); else sda_low();
    i2c_delay();
    scl_high(); i2c_delay();
    scl_low();  i2c_delay();
  }
  /* Read ACK */
  sda_high(); i2c_delay();
  scl_high(); i2c_delay();
  uint8_t ack = PIN_READ(SI_SDA_PORT, SI_SDA_PIN) ? 1 : 0; /* 0 = ACK */
  scl_low();  i2c_delay();
  return ack;
}

static void si5351_write(uint8_t reg, uint8_t val)
{
  i2c_start();
  i2c_write_byte(SI5351_ADDR << 1);  /* address + write */
  i2c_write_byte(reg);
  i2c_write_byte(val);
  i2c_stop();
}

/* ========================================================================== */
/*  Bit-bang SPI for ADF4351                                                  */
/* ========================================================================== */

static void spi_delay(void)
{
  for (volatile int i = 0; i < 10; i++) __NOP();
}

static void adf4351_write_reg(int which, uint32_t val)
{
  GPIO_TypeDef *csn_port  = (which == 1) ? ADF1_CSN_PORT  : ADF2_CSN_PORT;
  uint16_t      csn_pin   = (which == 1) ? ADF1_CSN_PIN   : ADF2_CSN_PIN;
  GPIO_TypeDef *sck_port  = (which == 1) ? ADF1_SCK_PORT  : ADF2_SCK_PORT;
  uint16_t      sck_pin   = (which == 1) ? ADF1_SCK_PIN   : ADF2_SCK_PIN;
  GPIO_TypeDef *mosi_port = (which == 1) ? ADF1_MOSI_PORT : ADF2_MOSI_PORT;
  uint16_t      mosi_pin  = (which == 1) ? ADF1_MOSI_PIN  : ADF2_MOSI_PIN;

  PIN_LOW(csn_port, csn_pin);   /* LE low — start transfer */
  spi_delay();

  /* Shift out 32 bits MSB first */
  for (int i = 31; i >= 0; i--)
  {
    if (val & (1UL << i))
      PIN_HIGH(mosi_port, mosi_pin);
    else
      PIN_LOW(mosi_port, mosi_pin);

    spi_delay();
    PIN_HIGH(sck_port, sck_pin);  /* rising edge — data latched */
    spi_delay();
    PIN_LOW(sck_port, sck_pin);
  }

  spi_delay();
  PIN_HIGH(csn_port, csn_pin);  /* LE high — latch register */
  spi_delay();
}

/* ========================================================================== */
/*  SI5351A Init                                                              */
/*    CLK0 = 25 MHz → ADF4351 #1 REFIN (1090 MHz PLL)                       */
/*    CLK1 = 25 MHz → ADF4351 #2 REFIN (976 MHz PLL)                        */
/*    CLK2 =  8 MHz → MAX1195 ADC_CLK  (8 MSPS sampling)                    */
/*                                                                            */
/*  PLL A: 25 MHz × 32 = 800 MHz (integer multiply, all dividers integer)    */
/*    MS0: 800 / 32  = 25 MHz                                                */
/*    MS1: 800 / 32  = 25 MHz                                                */
/*    MS2: 800 / 100 =  8 MHz                                                */
/* ========================================================================== */

static void SI5351_Init(void)
{
  /* Disable all outputs during config */
  si5351_write(3, 0xFF);

  /* Power down all CLK outputs */
  for (uint8_t i = 16; i <= 23; i++)
    si5351_write(i, 0x80);

  /* PLL A: 25 MHz × 32 = 800 MHz
   * a=32, b=0, c=1 → P1 = 128×32 − 512 = 3584 = 0x0E00, P2=0, P3=1 */
  si5351_write(26, 0x00); /* MSNA_P3[15:8] */
  si5351_write(27, 0x01); /* MSNA_P3[7:0]  */
  si5351_write(28, 0x00); /* MSNA_P1[17:16] */
  si5351_write(29, 0x0E); /* MSNA_P1[15:8] = 0x0E */
  si5351_write(30, 0x00); /* MSNA_P1[7:0]  */
  si5351_write(31, 0x00); /* MSNA_P3[19:16] | MSNA_P2[19:16] */
  si5351_write(32, 0x00); /* MSNA_P2[15:8] */
  si5351_write(33, 0x00); /* MSNA_P2[7:0]  */

  /* Multisynth 0: 800 / 32 = 25 MHz
   * a=32, P1 = 128×32 − 512 = 3584 = 0x0E00 */
  si5351_write(42, 0x00); /* MS0_P3[15:8] */
  si5351_write(43, 0x01); /* MS0_P3[7:0]  */
  si5351_write(44, 0x00); /* R0_DIV=0, MS0_P1[17:16] */
  si5351_write(45, 0x0E); /* MS0_P1[15:8] */
  si5351_write(46, 0x00); /* MS0_P1[7:0]  */
  si5351_write(47, 0x00);
  si5351_write(48, 0x00);
  si5351_write(49, 0x00);

  /* Multisynth 1: 800 / 32 = 25 MHz (same as MS0) */
  si5351_write(50, 0x00);
  si5351_write(51, 0x01);
  si5351_write(52, 0x00);
  si5351_write(53, 0x0E);
  si5351_write(54, 0x00);
  si5351_write(55, 0x00);
  si5351_write(56, 0x00);
  si5351_write(57, 0x00);

  /* Multisynth 2: 800 / 100 = 8 MHz
   * a=100, P1 = 128×100 − 512 = 12288 = 0x3000 */
  si5351_write(58, 0x00); /* MS2_P3[15:8] */
  si5351_write(59, 0x01); /* MS2_P3[7:0]  */
  si5351_write(60, 0x00); /* R2_DIV=0, MS2_P1[17:16] */
  si5351_write(61, 0x30); /* MS2_P1[15:8] */
  si5351_write(62, 0x00); /* MS2_P1[7:0]  */
  si5351_write(63, 0x00);
  si5351_write(64, 0x00);
  si5351_write(65, 0x00);

  /* CLK0 control: PLLA, MS0 source, 8 mA drive, powered on */
  si5351_write(16, 0x0F);
  /* CLK1 control: PLLA, MS1 source, 8 mA drive, powered on */
  si5351_write(17, 0x0F);
  /* CLK2 control: PLLA, MS2 source, 8 mA drive, powered on */
  si5351_write(18, 0x0F);

  /* Reset PLLs */
  si5351_write(177, 0xA0);

  /* Enable CLK0, CLK1, and CLK2 (mask = 0xF8 → bits 0,1,2 enabled) */
  si5351_write(3, 0xF8);

  HAL_Delay(10);
}

/* ========================================================================== */
/*  ADF4351 Init — program the specified PLL with the given register set      */
/* ========================================================================== */

static void ADF4351_Init(int which, const uint32_t *regs)
{
  /* Assert CE high to enable the chip */
  if (which == 1)
    PIN_HIGH(ADF1_CE_PORT, ADF1_CE_PIN);
  else
    PIN_HIGH(ADF2_CE_PORT, ADF2_CE_PIN);

  HAL_Delay(10);

  /* Write registers R5→R4→R3→R2→R1→R0 (must be in this order) */
  for (int i = 0; i < 6; i++)
    adf4351_write_reg(which, regs[i]);

  HAL_Delay(5);
}

/* ========================================================================== */
/*  RF front-end GPIO init (SPI + I2C bit-bang pins)                          */
/* ========================================================================== */

static void RF_GPIO_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* --- ADF4351 #1 SPI pins (push-pull output) --- */
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;

  g.Pin = ADF1_CSN_PIN;
  HAL_GPIO_Init(ADF1_CSN_PORT, &g);
  PIN_HIGH(ADF1_CSN_PORT, ADF1_CSN_PIN);  /* LE idle high */

  g.Pin = ADF1_SCK_PIN;
  HAL_GPIO_Init(ADF1_SCK_PORT, &g);
  PIN_LOW(ADF1_SCK_PORT, ADF1_SCK_PIN);

  g.Pin = ADF1_MOSI_PIN;
  HAL_GPIO_Init(ADF1_MOSI_PORT, &g);

  g.Pin = ADF1_CE_PIN;
  HAL_GPIO_Init(ADF1_CE_PORT, &g);
  PIN_LOW(ADF1_CE_PORT, ADF1_CE_PIN);     /* CE low initially */

  /* --- ADF4351 #2 SPI pins --- */
  g.Pin = ADF2_CSN_PIN;
  HAL_GPIO_Init(ADF2_CSN_PORT, &g);
  PIN_HIGH(ADF2_CSN_PORT, ADF2_CSN_PIN);

  g.Pin = ADF2_SCK_PIN;
  HAL_GPIO_Init(ADF2_SCK_PORT, &g);
  PIN_LOW(ADF2_SCK_PORT, ADF2_SCK_PIN);

  g.Pin = ADF2_MOSI_PIN;
  HAL_GPIO_Init(ADF2_MOSI_PORT, &g);

  g.Pin = ADF2_CE_PIN;
  HAL_GPIO_Init(ADF2_CE_PORT, &g);
  PIN_LOW(ADF2_CE_PORT, ADF2_CE_PIN);

  /* --- SI5351 I2C pins (open-drain with pull-up) --- */
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;

  g.Pin = SI_SCL_PIN;
  HAL_GPIO_Init(SI_SCL_PORT, &g);
  PIN_HIGH(SI_SCL_PORT, SI_SCL_PIN);

  g.Pin = SI_SDA_PIN;
  HAL_GPIO_Init(SI_SDA_PORT, &g);
  PIN_HIGH(SI_SDA_PORT, SI_SDA_PIN);
}

/* ========================================================================== */
/*  DMA callbacks — minimal ISR work, just set flags                          */
/* ========================================================================== */

static void DMA_HalfCplt(DMA_HandleTypeDef *hdma)
{
  (void)hdma;
  dma_process_flags |= 0x01U;
}

static void DMA_CpltCallback(DMA_HandleTypeDef *hdma)
{
  (void)hdma;
  dma_process_flags |= 0x02U;
}

/* ========================================================================== */
/*  Dual-channel extraction + decoder dispatch (called from main loop)        */
/* ========================================================================== */

static void process_half_buffer(const volatile uint32_t *src, uint32_t count)
{
  /* Split the 32-bit GPIOD IDR words into two 8-bit sample streams:
   *   Channel A (1090 MHz): PD15..PD8 → bit-reversed to get correct ADC value
   *   Channel B (978 MHz):  PD7..PD0  → straight mapping                    */
  for (uint32_t i = 0; i < count; i++) {
    uint32_t raw = src[i];
    ch_b_buf[i] = (uint8_t)(raw & 0xFFU);
    ch_a_buf[i] = bit_reverse_8((uint8_t)((raw >> 8) & 0xFFU));
  }

  /* Feed each channel to its decoder */
  adsb1090_process(ch_a_buf, count);
  uat978_process(ch_b_buf, count);
}

/* ========================================================================== */
/*  USB CDC output formatting                                                 */
/* ========================================================================== */

static const char hex_lut[] = "0123456789ABCDEF";

static void output_adsb_msg(const adsb_msg_t *m)
{
  /* Format: AVR hex line for raw compatibility, then decoded fields.
   * Example: *8D4840D6202CC371C32CE0576098;\r\n
   *          [1090] DF17 ICAO:4840D6 TC:4 CS:KLM1234\r\n */
  static char line[256];
  int pos = 0;

  /* ---- Raw AVR hex line ---- */
  line[pos++] = '*';
  for (int i = 0; i < m->len; i++) {
    line[pos++] = hex_lut[m->bytes[i] >> 4];
    line[pos++] = hex_lut[m->bytes[i] & 0x0F];
  }
  line[pos++] = ';';
  line[pos++] = '\r';
  line[pos++] = '\n';

  /* ---- Decoded summary line ---- */
  if (m->fields_valid) {
    pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                    "[1090] DF%u", m->df);

    if (m->fields_valid & ADSB_VALID_ICAO)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " ICAO:%06lX", (unsigned long)m->icao);

    if (m->fields_valid & ADSB_VALID_CALLSIGN)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " CS:%s", m->callsign);

    if (m->fields_valid & ADSB_VALID_ALTITUDE)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " ALT:%ld", (long)m->altitude_ft);

    if (m->fields_valid & ADSB_VALID_POSITION)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " CPR:%lu/%lu(%c)",
                      (unsigned long)m->cpr_lat,
                      (unsigned long)m->cpr_lon,
                      m->cpr_odd ? 'O' : 'E');

    if (m->fields_valid & ADSB_VALID_VELOCITY)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " SPD:%d HDG:%d VR:%d",
                      m->groundspeed_kt, m->heading_deg, m->vert_rate_fpm);

    line[pos++] = '\r';
    line[pos++] = '\n';
  }

  CDC_Transmit_FS((uint8_t *)line, (uint16_t)pos);
}

static void output_uat_msg(const uat_msg_t *m)
{
  static char line[256];
  int pos = 0;

  /* Raw hex */
  line[pos++] = '@';  /* '@' prefix distinguishes UAT from 1090 */
  for (int i = 0; i < m->raw_len; i++) {
    line[pos++] = hex_lut[m->raw[i] >> 4];
    line[pos++] = hex_lut[m->raw[i] & 0x0F];
  }
  line[pos++] = ';';
  line[pos++] = '\r';
  line[pos++] = '\n';

  /* Decoded summary */
  if (m->fields_valid) {
    pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                    "[978] UAT");

    if (m->fields_valid & UAT_VALID_ICAO)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " ICAO:%06lX", (unsigned long)m->icao);

    if (m->fields_valid & UAT_VALID_ALTITUDE)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " ALT:%ld", (long)m->altitude_ft);

    if (m->fields_valid & UAT_VALID_POSITION)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " LAT:%ld LON:%ld",
                      (long)m->lat_raw, (long)m->lon_raw);

    if (m->fields_valid & UAT_VALID_VELOCITY)
      pos += snprintf(&line[pos], sizeof(line) - (uint32_t)pos,
                      " SPD:%u HDG:%u",
                      m->groundspeed_kt, m->heading_deg);

    line[pos++] = '\r';
    line[pos++] = '\n';
  }

  CDC_Transmit_FS((uint8_t *)line, (uint16_t)pos);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */

  /* DMA + Timer for ADC capture */
  MX_DMA_Init();
  MX_TIM2_Init();

  HAL_DMA_RegisterCallback(&hdma_tim2_up, HAL_DMA_XFER_HALFCPLT_CB_ID, DMA_HalfCplt);
  HAL_DMA_RegisterCallback(&hdma_tim2_up, HAL_DMA_XFER_CPLT_CB_ID,     DMA_CpltCallback);

  HAL_DMA_Start_IT(&hdma_tim2_up,
                    (uint32_t)&GPIOD->IDR,
                    (uint32_t)dma_buf,
                    DMA_BUF_SIZE);

  __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_UPDATE);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);  /* 8 MHz clock on PA0 → MAX1195 ADC_CLK */

  /* RF front-end init */
  RF_GPIO_Init();
  SI5351_Init();                          /* 25 MHz refs + 8 MHz ADC clock      */
  ADF4351_Init(1, adf4351_1090_regs);    /* PLL #1 → 1090 MHz LO (1090ES)      */
  ADF4351_Init(2, adf4351_976_regs);     /* PLL #2 → 976 MHz LO (978 UAT, 2MHz IF) */

  /* Initialise decoders */
  adsb1090_init();
  uat978_init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  static uint32_t dbg_tick      = 0;
  static uint32_t msg_count_1090 = 0;
  static uint32_t msg_count_978  = 0;
  static uint32_t dma_overrun   = 0;  /* counts missed half-buffers */
  static uint32_t loop_count    = 0;

  /* One-shot startup banner */
  {
    const char *banner =
      "\r\n===== ADS-B SDR v1.0 =====\r\n"
      "  Ch A: 1090 MHz (Mode-S / ADS-B)\r\n"
      "  Ch B:  978 MHz (UAT, 2 MHz IF)\r\n"
      "  ADC:   8 MSPS  DMA buf: 8192\r\n"
      "  Waiting for messages...\r\n\r\n";
    CDC_Transmit_FS((uint8_t *)banner, (uint16_t)strlen(banner));
    HAL_Delay(100);  /* let USB settle */
  }

  while (1)
  {
    loop_count++;

    /* ---- Process DMA half-buffers (deferred from ISR) ---- */
    if (dma_process_flags & 0x01U) {
      /* Check if we missed the previous flag (overrun) */
      if (dma_process_flags & 0x02U)
        dma_overrun++;
      process_half_buffer(&dma_buf[0], HALF_BUF_SIZE);
      dma_process_flags &= (uint8_t)~0x01U;
    }
    if (dma_process_flags & 0x02U) {
      process_half_buffer(&dma_buf[HALF_BUF_SIZE], HALF_BUF_SIZE);
      dma_process_flags &= (uint8_t)~0x02U;
    }

    /* ---- Output decoded 1090ES messages via USB CDC ---- */
    {
      adsb_msg_t am;
      while (adsb1090_get_msg(&am)) {
        output_adsb_msg(&am);
        msg_count_1090++;
      }
    }

    /* ---- Output decoded 978 UAT messages via USB CDC ---- */
    {
      uat_msg_t um;
      while (uat978_get_msg(&um)) {
        output_uat_msg(&um);
        msg_count_978++;
      }
    }

    /* ---- Debug status line — once per second ---- */
    if (HAL_GetTick() - dbg_tick >= 1000U) {
      dbg_tick = HAL_GetTick();

      /* Compute min/max over a slice to show signal variation */
      uint8_t a_min = 255, a_max = 0, b_min = 255, b_max = 0;
      for (uint32_t k = 0; k < 512 && k < HALF_BUF_SIZE; k++) {
        if (ch_a_buf[k] < a_min) a_min = ch_a_buf[k];
        if (ch_a_buf[k] > a_max) a_max = ch_a_buf[k];
        if (ch_b_buf[k] < b_min) b_min = ch_b_buf[k];
        if (ch_b_buf[k] > b_max) b_max = ch_b_buf[k];
      }

      static char dbg[512];
      int n = snprintf(dbg, sizeof(dbg),
        "[DBG] t=%lus  loops=%lu  overrun=%lu\r\n"
        "  ChA(1090): DC=%3u  range=[%3u..%3u]\r\n"
        "  ChB(978):  DC=%3u  range=[%3u..%3u]\r\n"
        "  Msgs: 1090=%lu  978=%lu\r\n\r\n",
        (unsigned long)(dbg_tick / 1000U),
        (unsigned long)loop_count,
        (unsigned long)dma_overrun,
        ch_a_buf[0], a_min, a_max,
        ch_b_buf[0], b_min, b_max,
        (unsigned long)msg_count_1090,
        (unsigned long)msg_count_978);

      CDC_Transmit_FS((uint8_t *)dbg, (uint16_t)n);

      /* Toggle LED1 as heartbeat */
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_7);
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 6;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
    Error_Handler();
}

/* USER CODE BEGIN 4 */

/**
  * @brief DMA1 Stream0 init — DMAMUX routed to TIM2_UP
  */
static void MX_DMA_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();

  hdma_tim2_up.Instance                 = DMA1_Stream0;
  hdma_tim2_up.Init.Request             = DMA_REQUEST_TIM2_UP;
  hdma_tim2_up.Init.Direction           = DMA_PERIPH_TO_MEMORY;
  hdma_tim2_up.Init.PeriphInc           = DMA_PINC_DISABLE;
  hdma_tim2_up.Init.MemInc              = DMA_MINC_ENABLE;
  hdma_tim2_up.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
  hdma_tim2_up.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
  hdma_tim2_up.Init.Mode                = DMA_CIRCULAR;
  hdma_tim2_up.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
  hdma_tim2_up.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

  if (HAL_DMA_Init(&hdma_tim2_up) != HAL_OK)
    Error_Handler();

  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
}

/**
  * @brief TIM2 — 8 MHz PWM on CH1 (PA0), TRGO on Update → DMA trigger
  */
static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef  sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig      = {0};
  TIM_OC_InitTypeDef      sConfigOC          = {0};
  GPIO_InitTypeDef        g                  = {0};

  __HAL_RCC_TIM2_CLK_ENABLE();

  g.Pin       = GPIO_PIN_0;
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_NOPULL;
  g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &g);

  htim2.Instance               = TIM2;
  htim2.Init.Prescaler         = 0;
  htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim2.Init.Period            = 29;        /* 240 MHz / 30 = 8 MHz */
  htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
    Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig);

  sMasterConfig.MasterOutputTrigger  = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode      = TIM_MASTERSLAVEMODE_DISABLE;
  HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig);

  sConfigOC.OCMode     = TIM_OCMODE_PWM1;
  sConfigOC.Pulse      = 15;           /* 50% duty cycle (15/30) */
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
    Error_Handler();
}

/* USER CODE END 4 */

/**
  * @brief GPIO Initialization Function
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);

  /* PC7 — LED */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* PD0-PD15 — MAX1195 data bus (input) */
  GPIO_InitStruct.Pin   = GPIO_PIN_0  | GPIO_PIN_1  | GPIO_PIN_2  | GPIO_PIN_3
                        | GPIO_PIN_4  | GPIO_PIN_5  | GPIO_PIN_6  | GPIO_PIN_7
                        | GPIO_PIN_8  | GPIO_PIN_9  | GPIO_PIN_10 | GPIO_PIN_11
                        | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  HAL_MPU_Disable();

  /* Region 0: 4GB background — deny unprivileged */
  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress      = 0x0;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* Region 1: D2 SRAM (0x30000000) — non-cacheable for DMA */
  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER1;
  MPU_InitStruct.BaseAddress      = 0x30000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_512KB;
  MPU_InitStruct.SubRegionDisable = 0x00;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL1;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1) {}
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file; (void)line;
}
#endif
