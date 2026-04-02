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
  *   ADC_CLK:   PA0 (TIM2_CH1 PWM, 2 MHz)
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
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DMA_BUF_SIZE     1024U
#define HALF_BUF_SIZE    (DMA_BUF_SIZE / 2U)

/* ========================================================================== */
/*  PIN ASSIGNMENTS — VERIFY THESE AGAINST YOUR SCHEMATIC!                    */
/*  If a pin is wrong, just change the PORT/PIN define here.                  */
/* ========================================================================== */

/* ADF4351 #1 SPI (bit-bang) */
#define ADF1_CE_PORT    GPIOB
#define ADF1_CE_PIN     GPIO_PIN_3
#define ADF1_CSN_PORT   GPIOA
#define ADF1_CSN_PIN    GPIO_PIN_1    /* active-low latch enable (LE) */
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

/* Ping-pong output buffers (interleaved chA,chB pairs) */
static uint8_t out_buf[2][HALF_BUF_SIZE * 2];
static volatile uint8_t out_ready;

/* ADF4351 register values for 1090 MHz output
 * VCO = 2180 MHz (÷2 → 1090 MHz), PFD = 25 MHz
 * INT=87, FRAC=1, MOD=5 → 25 × (87 + 1/5) × ½ = 1090 MHz */
static const uint32_t adf4351_regs[6] = {
  /* R5 */ 0x00580005,
  /* R4 */ 0x0095003C,   /* feedback=fundamental, div=2, RF_EN, +5dBm */
  /* R3 */ 0x000004B3,
  /* R2 */ 0x18004E42,   /* low noise, MUXOUT=LD, R=1, CP=2.5mA, PD_POL=pos */
  /* R1 */ 0x08028009,   /* 8/9 prescaler, MOD=5, phase=1 */
  /* R0 */ 0x002B8008,   /* INT=87, FRAC=1 */
};

/* 64-point sine wave for DAC test signal */
static const uint16_t sine_lut[64] = {
  2048,2249,2447,2642,2831,3013,3185,3346,
  3495,3630,3750,3853,3939,4007,4056,4085,
  4095,4085,4056,4007,3939,3853,3750,3630,
  3495,3346,3185,3013,2831,2642,2447,2249,
  2048,1847,1649,1454,1265,1083, 911, 750,
   601, 466, 346, 243, 157,  89,  40,  11,
     0,  11,  40,  89, 157, 243, 346, 466,
   601, 750, 911,1083,1265,1454,1649,1847
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */
static void MX_TIM2_Init(void);
static void MX_DMA_Init(void);
static void DAC1_Init_Direct(void);
static void RF_GPIO_Init(void);
static void SI5351_Init(void);
static void ADF4351_Init(int which);
static void DMA_HalfCplt(DMA_HandleTypeDef *hdma);
static void DMA_CpltCallback(DMA_HandleTypeDef *hdma);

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
/*  SI5351A Init — output 25 MHz on CLK0 and CLK1 for ADF4351 REFIN          */
/* ========================================================================== */

static void SI5351_Init(void)
{
  /* Disable all outputs during config */
  si5351_write(3, 0xFF);

  /* Power down all CLK outputs */
  for (uint8_t i = 16; i <= 23; i++)
    si5351_write(i, 0x80);

  /* PLL A: 25 MHz × 36 = 900 MHz
   * a=36, b=0, c=1 → P1=128×36−512=4096, P2=0, P3=1 */
  si5351_write(26, 0x00); /* MSNA_P3[15:8] */
  si5351_write(27, 0x01); /* MSNA_P3[7:0]  */
  si5351_write(28, 0x00); /* MSNA_P1[17:16] */
  si5351_write(29, 0x10); /* MSNA_P1[15:8] = 0x10 (4096 >> 8) */
  si5351_write(30, 0x00); /* MSNA_P1[7:0]  */
  si5351_write(31, 0x00); /* MSNA_P3[19:16] | MSNA_P2[19:16] */
  si5351_write(32, 0x00); /* MSNA_P2[15:8] */
  si5351_write(33, 0x00); /* MSNA_P2[7:0]  */

  /* Multisynth 0: 900 MHz / 36 = 25 MHz (same divider as PLL) */
  si5351_write(42, 0x00); /* MS0_P3[15:8] */
  si5351_write(43, 0x01); /* MS0_P3[7:0]  */
  si5351_write(44, 0x00); /* R0_DIV=0, MS0_P1[17:16] */
  si5351_write(45, 0x10); /* MS0_P1[15:8] */
  si5351_write(46, 0x00); /* MS0_P1[7:0]  */
  si5351_write(47, 0x00);
  si5351_write(48, 0x00);
  si5351_write(49, 0x00);

  /* Multisynth 1: same as MS0 → 25 MHz on CLK1 */
  si5351_write(50, 0x00);
  si5351_write(51, 0x01);
  si5351_write(52, 0x00);
  si5351_write(53, 0x10);
  si5351_write(54, 0x00);
  si5351_write(55, 0x00);
  si5351_write(56, 0x00);
  si5351_write(57, 0x00);

  /* CLK0 control: PLLA, MS0 source, 8 mA drive, powered on */
  si5351_write(16, 0x0F);
  /* CLK1 control: PLLA, MS1 source, 8 mA drive, powered on */
  si5351_write(17, 0x0F);

  /* Reset PLLs */
  si5351_write(177, 0xA0);

  /* Enable CLK0 and CLK1 only */
  si5351_write(3, 0xFC);

  HAL_Delay(10);
}

/* ========================================================================== */
/*  ADF4351 Init — program for 1090 MHz output                               */
/* ========================================================================== */

static void ADF4351_Init(int which)
{
  /* Assert CE high to enable the chip */
  if (which == 1)
    PIN_HIGH(ADF1_CE_PORT, ADF1_CE_PIN);
  else
    PIN_HIGH(ADF2_CE_PORT, ADF2_CE_PIN);

  HAL_Delay(10);

  /* Write registers R5→R4→R3→R2→R1→R0 (must be in this order) */
  for (int i = 0; i < 6; i++)
    adf4351_write_reg(which, adf4351_regs[i]);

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
/*  DMA + channel extraction                                                  */
/* ========================================================================== */

static void extract_channels(const volatile uint32_t *src, uint8_t *dst, uint32_t count)
{
  for (uint32_t i = 0; i < count; i++)
  {
    uint32_t raw = src[i];
    uint8_t chB  = (uint8_t)(raw & 0xFFU);
    uint8_t chA  = bit_reverse_8((uint8_t)((raw >> 8) & 0xFFU));
    dst[i * 2]     = chA;
    dst[i * 2 + 1] = chB;
  }
}

static void DMA_HalfCplt(DMA_HandleTypeDef *hdma)
{
  (void)hdma;
  extract_channels(&dma_buf[0], out_buf[0], HALF_BUF_SIZE);
  out_ready |= 0x01U;
}

static void DMA_CpltCallback(DMA_HandleTypeDef *hdma)
{
  (void)hdma;
  extract_channels(&dma_buf[HALF_BUF_SIZE], out_buf[1], HALF_BUF_SIZE);
  out_ready |= 0x02U;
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
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);  /* 2 MHz clock on PA0 */

  /* DAC test signal on PA4 — wire to MAX1195 INA+ to test without RF */
  DAC1_Init_Direct();

  /* RF front-end init */
  RF_GPIO_Init();
  SI5351_Init();          /* 25 MHz reference clocks → ADF4351 REFIN */
  ADF4351_Init(1);        /* PLL #1 → 1090 MHz LO for mixer #1 */
  ADF4351_Init(2);        /* PLL #2 → 1090 MHz LO for mixer #2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  static char tx_str[256];
  static uint8_t sine_idx = 0;
  while (1)
  {
    /* Step DAC sine wave test signal */
    DAC1->DHR12R1 = sine_lut[sine_idx];
    sine_idx = (sine_idx + 1) & 63;

    uint32_t idr_now  = GPIOD->IDR;
    uint32_t dma_word = dma_buf[0];
    uint32_t tim_cnt  = TIM2->CNT;

    int len = snprintf(tx_str, sizeof(tx_str),
      "IDR=0x%04lX  DMA=0x%04lX  TIM2=%3lu  DAC=%4u | "
      "A:%3u %3u %3u %3u  B:%3u %3u %3u %3u\r\n",
      (unsigned long)(idr_now & 0xFFFF),
      (unsigned long)(dma_word & 0xFFFF),
      (unsigned long)tim_cnt,
      (unsigned)sine_lut[sine_idx],
      out_buf[0][0], out_buf[0][2], out_buf[0][4], out_buf[0][6],
      out_buf[0][1], out_buf[0][3], out_buf[0][5], out_buf[0][7]);

    CDC_Transmit_FS((uint8_t *)tx_str, (uint16_t)len);

    HAL_Delay(200);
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
  * @brief DAC1 CH1 on PA4 — test signal (direct register access)
  */
static void DAC1_Init_Direct(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_DAC12_CLK_ENABLE();

  g.Pin  = GPIO_PIN_4;
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &g);

  DAC1->CR = DAC_CR_EN1;
  DAC1->DHR12R1 = 2048;
}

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
  * @brief TIM2 — 2 MHz PWM on CH1 (PA0), TRGO on Update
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
  htim2.Init.Period            = 119;       /* 240 MHz / 120 = 2 MHz */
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
  sConfigOC.Pulse      = 60;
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
