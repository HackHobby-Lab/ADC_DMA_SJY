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

/* ---------- SI5351A I2C (bit-bang) ---------- */
#define SI_SCL_PORT  GPIOB
#define SI_SCL_PIN   GPIO_PIN_10
#define SI_SDA_PORT  GPIOB
#define SI_SDA_PIN   GPIO_PIN_11
#define SI5351_ADDR  0x60  /* 7-bit */

/* ---------- ADF4351 #1 SPI (bit-bang) ---------- */
#define ADF1_LE_PORT   GPIOA
#define ADF1_LE_PIN    GPIO_PIN_4
#define ADF1_CLK_PORT  GPIOA
#define ADF1_CLK_PIN   GPIO_PIN_5
#define ADF1_DAT_PORT  GPIOA
#define ADF1_DAT_PIN   GPIO_PIN_7
#define ADF1_CE_PORT   GPIOC
#define ADF1_CE_PIN    GPIO_PIN_4

/* ---------- ADF4351 #2 SPI (bit-bang) ---------- */
#define ADF2_LE_PORT   GPIOB
#define ADF2_LE_PIN    GPIO_PIN_12
#define ADF2_CLK_PORT  GPIOB
#define ADF2_CLK_PIN   GPIO_PIN_13
#define ADF2_DAT_PORT  GPIOB
#define ADF2_DAT_PIN   GPIO_PIN_15
#define ADF2_CE_PORT   GPIOE
#define ADF2_CE_PIN    GPIO_PIN_14

/* ---------- DMA / ADC capture ---------- */
#define DMA_BUF_SIZE  1024

/* ---------- DAC sine LUT ---------- */
#define SINE_LUT_SIZE  64

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* DMA buffer in D2 SRAM so DMA1 can write it reliably */
__attribute__((section(".dma_buffer")))
static volatile uint16_t dma_buf[DMA_BUF_SIZE];

/* DMA handle */
DMA_HandleTypeDef hdma_tim2_up;

/* Extracted channel samples (latest half-buffer) */
static volatile uint8_t chanA[DMA_BUF_SIZE / 2];
static volatile uint8_t chanB[DMA_BUF_SIZE / 2];

/* DAC index */
static volatile uint8_t dac_idx = 0;

/* 64-point 12-bit sine wave look-up table */
static const uint16_t sine_lut[SINE_LUT_SIZE] = {
  2048, 2249, 2447, 2642, 2831, 3013, 3185, 3347,
  3496, 3631, 3750, 3854, 3940, 4007, 4056, 4086,
  4095, 4086, 4056, 4007, 3940, 3854, 3750, 3631,
  3496, 3347, 3185, 3013, 2831, 2642, 2447, 2249,
  2048, 1847, 1649, 1454, 1265, 1083,  911,  750,
   601,  466,  346,  243,  157,   89,   40,   10,
     1,   10,   40,   89,  157,  243,  346,  466,
   601,  750,  911, 1083, 1265, 1454, 1649, 1847
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */

/* ---- tiny bit-bang helpers ---- */
static inline void bb_delay(void)
{
  for (volatile int i = 0; i < 10; i++) __NOP();
}

/* ---- SI5351A bit-bang I2C ---- */
static void si_sda_high(void) { SI_SDA_PORT->BSRR = SI_SDA_PIN; }
static void si_sda_low(void)  { SI_SDA_PORT->BSRR = (uint32_t)SI_SDA_PIN << 16; }
static void si_scl_high(void) { SI_SCL_PORT->BSRR = SI_SCL_PIN; }
static void si_scl_low(void)  { SI_SCL_PORT->BSRR = (uint32_t)SI_SCL_PIN << 16; }

static void si_i2c_start(void)
{
  si_sda_high(); bb_delay();
  si_scl_high(); bb_delay();
  si_sda_low();  bb_delay();
  si_scl_low();  bb_delay();
}

static void si_i2c_stop(void)
{
  si_sda_low();  bb_delay();
  si_scl_high(); bb_delay();
  si_sda_high(); bb_delay();
}

static void si_i2c_write_byte(uint8_t d)
{
  for (int i = 7; i >= 0; i--) {
    if (d & (1 << i)) si_sda_high(); else si_sda_low();
    bb_delay();
    si_scl_high(); bb_delay();
    si_scl_low();  bb_delay();
  }
  /* ACK clock (ignore ACK) */
  si_sda_high(); bb_delay();
  si_scl_high(); bb_delay();
  si_scl_low();  bb_delay();
}

static void si_write_reg(uint8_t reg, uint8_t val)
{
  si_i2c_start();
  si_i2c_write_byte(SI5351_ADDR << 1);  /* addr + W */
  si_i2c_write_byte(reg);
  si_i2c_write_byte(val);
  si_i2c_stop();
}

static void SI5351_Init(void);
static void ADF4351_WriteReg(GPIO_TypeDef *le_port, uint16_t le_pin,
                             GPIO_TypeDef *clk_port, uint16_t clk_pin,
                             GPIO_TypeDef *dat_port, uint16_t dat_pin,
                             uint32_t val);
static void ADF4351_Init(void);
static void TIM2_DMA_Init(void);
static void DAC1_Init(void);

static uint8_t reverse_bits(uint8_t b);
static void extract_channels(volatile uint16_t *src, uint32_t count);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ================================================================
 *  SI5351A  —  25 MHz crystal, output 25 MHz on CLK1 & CLK2,
 *              CLK0 disabled (TIM2 drives ADC clock net).
 *  PLL A = 900 MHz  (25 MHz × 36)
 *  MS1 = MS2 = divide-by-36 → 25 MHz
 * ================================================================ */
static void SI5351_Init(void)
{
  /* Disable all outputs */
  si_write_reg(3, 0xFF);

  /* Power down all clocks */
  si_write_reg(16, 0x80);   /* CLK0 power down */
  si_write_reg(17, 0x80);   /* CLK1 power down */
  si_write_reg(18, 0x80);   /* CLK2 power down */

  /* --- PLL A: feedback multisynth a=36, b=0, c=1 ---
   * P1 = 128*36 - 512 = 4096 = 0x1000
   * P2 = 0,  P3 = 1                                   */
  si_write_reg(26, 0x00);   /* MSNA_P3[15:8] */
  si_write_reg(27, 0x01);   /* MSNA_P3[7:0]  */
  si_write_reg(28, 0x00);   /* MSNA_P1[17:16] */
  si_write_reg(29, 0x10);   /* MSNA_P1[15:8]  */
  si_write_reg(30, 0x00);   /* MSNA_P1[7:0]   */
  si_write_reg(31, 0x00);   /* MSNA_P3[19:16] | MSNA_P2[19:16] */
  si_write_reg(32, 0x00);   /* MSNA_P2[15:8]  */
  si_write_reg(33, 0x00);   /* MSNA_P2[7:0]   */

  /* --- Multisynth 1 (CLK1): a=36 same params --- */
  si_write_reg(50, 0x00);
  si_write_reg(51, 0x01);
  si_write_reg(52, 0x00);
  si_write_reg(53, 0x10);
  si_write_reg(54, 0x00);
  si_write_reg(55, 0x00);
  si_write_reg(56, 0x00);
  si_write_reg(57, 0x00);

  /* --- Multisynth 2 (CLK2): a=36 same params --- */
  si_write_reg(58, 0x00);
  si_write_reg(59, 0x01);
  si_write_reg(60, 0x00);
  si_write_reg(61, 0x10);
  si_write_reg(62, 0x00);
  si_write_reg(63, 0x00);
  si_write_reg(64, 0x00);
  si_write_reg(65, 0x00);

  /* CLK1 control: PLLA, 8 mA, MS1 as source, powered on */
  si_write_reg(17, 0x0F);
  /* CLK2 control: PLLA, 8 mA, MS2 as source, powered on */
  si_write_reg(18, 0x0F);
  /* CLK0 stays powered down (0x80 already written) */

  /* Reset PLL A */
  si_write_reg(177, 0x20);

  /* Enable CLK1 & CLK2 only (bits 1,2 = 0 means enabled) */
  si_write_reg(3, 0xF9);
}

/* ================================================================
 *  ADF4351  —  1090 MHz from 25 MHz reference
 *  VCO = 4360 MHz (RF divider = 4 → 4360/4 = 1090 MHz)
 *  INT = 174, FRAC = 2, MOD = 5
 * ================================================================ */
static void ADF4351_WriteReg(GPIO_TypeDef *le_port, uint16_t le_pin,
                             GPIO_TypeDef *clk_port, uint16_t clk_pin,
                             GPIO_TypeDef *dat_port, uint16_t dat_pin,
                             uint32_t val)
{
  /* LE low */
  le_port->BSRR = (uint32_t)le_pin << 16;
  bb_delay();

  /* Clock out 32 bits MSB first */
  for (int i = 31; i >= 0; i--) {
    if (val & (1UL << i))
      dat_port->BSRR = dat_pin;
    else
      dat_port->BSRR = (uint32_t)dat_pin << 16;
    bb_delay();
    clk_port->BSRR = clk_pin;          /* CLK high */
    bb_delay();
    clk_port->BSRR = (uint32_t)clk_pin << 16;  /* CLK low */
    bb_delay();
  }

  /* LE high → latch */
  le_port->BSRR = le_pin;
  bb_delay();
  le_port->BSRR = (uint32_t)le_pin << 16;
}

static void ADF4351_Program(GPIO_TypeDef *le_port, uint16_t le_pin,
                            GPIO_TypeDef *clk_port, uint16_t clk_pin,
                            GPIO_TypeDef *dat_port, uint16_t dat_pin,
                            GPIO_TypeDef *ce_port,  uint16_t ce_pin)
{
  /* CE high — enable chip */
  ce_port->BSRR = ce_pin;
  HAL_Delay(5);

  /*  Registers for 1090 MHz (25 MHz ref, RF div=4, INT=174, FRAC=2, MOD=5)
   *  Written R5 → R0 per datasheet requirement.
   *
   *  R5 = 0x00580005   LD pin = digital lock detect
   *  R4 = 0x002C803C   RF div=4, band sel=200, RF out enable, +5 dBm
   *  R3 = 0x000004B3   clock divider = 150
   *  R2 = 0x18004E42   mux=digi-LD, CP=2.5mA, PD pol+, R=1
   *  R1 = 0x10008029   prescaler 8/9, phase=1, MOD=5
   *  R0 = 0x00570010   INT=174, FRAC=2
   */
  ADF4351_WriteReg(le_port, le_pin, clk_port, clk_pin, dat_port, dat_pin, 0x00580005);
  ADF4351_WriteReg(le_port, le_pin, clk_port, clk_pin, dat_port, dat_pin, 0x002C803C);
  ADF4351_WriteReg(le_port, le_pin, clk_port, clk_pin, dat_port, dat_pin, 0x000004B3);
  ADF4351_WriteReg(le_port, le_pin, clk_port, clk_pin, dat_port, dat_pin, 0x18004E42);
  ADF4351_WriteReg(le_port, le_pin, clk_port, clk_pin, dat_port, dat_pin, 0x10008029);
  ADF4351_WriteReg(le_port, le_pin, clk_port, clk_pin, dat_port, dat_pin, 0x00570010);
}

static void ADF4351_Init(void)
{
  /* Program ADF4351 #1 */
  ADF4351_Program(ADF1_LE_PORT, ADF1_LE_PIN,
                  ADF1_CLK_PORT, ADF1_CLK_PIN,
                  ADF1_DAT_PORT, ADF1_DAT_PIN,
                  ADF1_CE_PORT,  ADF1_CE_PIN);

  /* Program ADF4351 #2 */
  ADF4351_Program(ADF2_LE_PORT, ADF2_LE_PIN,
                  ADF2_CLK_PORT, ADF2_CLK_PIN,
                  ADF2_DAT_PORT, ADF2_DAT_PIN,
                  ADF2_CE_PORT,  ADF2_CE_PIN);
}

/* ================================================================
 *  TIM2 + DMA1  —  2 MHz PWM on PA0 (ADC clock),
 *                   DMA reads GPIOD->IDR into circular buffer.
 *
 *  Timer clock = 2 × APB1 = 240 MHz  (APB1 prescaler > 1)
 *  ARR = 119  →  240 MHz / 120 = 2 MHz
 * ================================================================ */
static void TIM2_DMA_Init(void)
{
  /* ---- Enable clocks ---- */
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* ---- Configure DMA1 Stream 0 ---- */
  hdma_tim2_up.Instance                 = DMA1_Stream0;
  hdma_tim2_up.Init.Request             = DMA_REQUEST_TIM2_UP;  /* 22 */
  hdma_tim2_up.Init.Direction           = DMA_PERIPH_TO_MEMORY;
  hdma_tim2_up.Init.PeriphInc           = DMA_PINC_DISABLE;
  hdma_tim2_up.Init.MemInc              = DMA_MINC_ENABLE;
  hdma_tim2_up.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma_tim2_up.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
  hdma_tim2_up.Init.Mode                = DMA_CIRCULAR;
  hdma_tim2_up.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
  hdma_tim2_up.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
  HAL_DMA_Init(&hdma_tim2_up);

  /* Register DMA callbacks before starting */
  HAL_DMA_RegisterCallback(&hdma_tim2_up, HAL_DMA_XFER_HALFCPLT_CB_ID, DMA_XferHalfCplt);
  HAL_DMA_RegisterCallback(&hdma_tim2_up, HAL_DMA_XFER_CPLT_CB_ID,     DMA_XferCplt);

  /* Enable DMA half-transfer and transfer-complete interrupts */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);

  /* Start DMA: GPIOD->IDR → dma_buf, circular */
  HAL_DMA_Start_IT(&hdma_tim2_up,
                   (uint32_t)&GPIOD->IDR,
                   (uint32_t)dma_buf,
                   DMA_BUF_SIZE);

  /* ---- Configure TIM2 (direct registers) ---- */
  TIM2->PSC   = 0;
  TIM2->ARR   = 119;                         /* 240 MHz / 120 = 2 MHz */
  TIM2->CCR1  = 60;                          /* 50 % duty */
  TIM2->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos)  /* PWM mode 1 */
              |  TIM_CCMR1_OC1PE;            /* preload enable */
  TIM2->CCER  = TIM_CCER_CC1E;              /* enable CH1 output */
  TIM2->DIER  = TIM_DIER_UDE;               /* DMA on update */
  TIM2->CR1   = TIM_CR1_ARPE;               /* auto-reload preload */
  TIM2->EGR   = TIM_EGR_UG;                 /* force update event */
  TIM2->CR1  |= TIM_CR1_CEN;                /* start timer */
}

/* ================================================================
 *  DAC1 channel 1  —  PA4 (analogue), 12-bit, direct register
 *  PA4 was used for ADF1_LE during init; now repurposed for DAC.
 * ================================================================ */
static void DAC1_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* Reconfigure PA4 as analogue (DAC output) */
  gpio.Pin  = GPIO_PIN_4;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &gpio);

  /* Enable DAC clock and start channel 1 */
  __HAL_RCC_DAC12_CLK_ENABLE();
  DAC1->CR     = DAC_CR_EN1;
  DAC1->DHR12R1 = sine_lut[0];
}

/* ---- Reverse bits in a byte (Channel A wiring is reversed) ---- */
static uint8_t reverse_bits(uint8_t b)
{
  b = (uint8_t)(((b & 0xF0) >> 4) | ((b & 0x0F) << 4));
  b = (uint8_t)(((b & 0xCC) >> 2) | ((b & 0x33) << 2));
  b = (uint8_t)(((b & 0xAA) >> 1) | ((b & 0x55) << 1));
  return b;
}

/* Extract channel A (upper byte, bit-reversed) and B (lower byte) */
static void extract_channels(volatile uint16_t *src, uint32_t count)
{
  for (uint32_t i = 0; i < count; i++) {
    uint16_t raw = src[i];
    chanB[i] = (uint8_t)(raw & 0xFF);
    chanA[i] = reverse_bits((uint8_t)(raw >> 8));
  }
}

/* ---- DMA callbacks ---- */
void DMA_XferHalfCplt(DMA_HandleTypeDef *hdma)
{
  (void)hdma;
  extract_channels(&dma_buf[0], DMA_BUF_SIZE / 2);
}

void DMA_XferCplt(DMA_HandleTypeDef *hdma)
{
  (void)hdma;
  extract_channels(&dma_buf[DMA_BUF_SIZE / 2], DMA_BUF_SIZE / 2);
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

  /* 1. Configure SI5351A — 25 MHz ref clocks for ADF4351s */
  SI5351_Init();
  HAL_Delay(10);

  /* 2. Program both ADF4351 PLLs for 1090 MHz */
  ADF4351_Init();
  HAL_Delay(10);

  /* 3. Reconfigure PA4 as DAC output (was ADF1_LE during programming) */
  DAC1_Init();

  /* 4. Start TIM2 (2 MHz ADC clock on PA0) + DMA capture from GPIOD */
  TIM2_DMA_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_7);

    /* Step DAC through sine LUT */
    DAC1->DHR12R1 = sine_lut[dac_idx];
    uint16_t dac_val = sine_lut[dac_idx];
    dac_idx = (dac_idx + 1) % SINE_LUT_SIZE;

    /* Snapshot current state */
    uint16_t idr_val = (uint16_t)(GPIOD->IDR & 0xFFFF);
    uint16_t dma_val = dma_buf[0];
    uint32_t tim_val = TIM2->CNT;

    /* Format debug string */
    char msg[160];
    int len = snprintf(msg, sizeof(msg),
        "IDR=0x%04X  DMA=0x%04X  TIM2=%3lu  DAC=%4d"
        " | A: %3d %3d %3d %3d  B: %3d %3d %3d %3d\r\n",
        idr_val, dma_val, (unsigned long)tim_val, dac_val,
        chanA[0], chanA[1], chanA[2], chanA[3],
        chanB[0], chanB[1], chanB[2], chanB[3]);

    CDC_Transmit_FS((uint8_t *)msg, (uint16_t)len);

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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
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
  {
    Error_Handler();
  }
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /* ---- PC7 — LED ---- */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin   = GPIO_PIN_7;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* ---- PA0 — TIM2_CH1 (2 MHz ADC clock output), AF1 ---- */
  GPIO_InitStruct.Pin       = GPIO_PIN_0;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull      = GPIO_NOPULL;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* ---- ADF4351 #1 SPI pins (PA4=LE, PA5=CLK, PA7=DATA) ---- */
  HAL_GPIO_WritePin(ADF1_LE_PORT,  ADF1_LE_PIN,  GPIO_PIN_SET);   /* LE idle high */
  HAL_GPIO_WritePin(ADF1_CLK_PORT, ADF1_CLK_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ADF1_DAT_PORT, ADF1_DAT_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin   = ADF1_LE_PIN | ADF1_CLK_PIN | ADF1_DAT_PIN;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* ---- ADF4351 #1 CE (PC4) ---- */
  HAL_GPIO_WritePin(ADF1_CE_PORT, ADF1_CE_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin   = ADF1_CE_PIN;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ADF1_CE_PORT, &GPIO_InitStruct);

  /* ---- ADF4351 #2 SPI pins (PB12=LE, PB13=CLK, PB15=DATA) ---- */
  HAL_GPIO_WritePin(ADF2_LE_PORT,  ADF2_LE_PIN,  GPIO_PIN_SET);
  HAL_GPIO_WritePin(ADF2_CLK_PORT, ADF2_CLK_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ADF2_DAT_PORT, ADF2_DAT_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin   = ADF2_LE_PIN | ADF2_CLK_PIN | ADF2_DAT_PIN;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* ---- ADF4351 #2 CE (PE14) ---- */
  HAL_GPIO_WritePin(ADF2_CE_PORT, ADF2_CE_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin   = ADF2_CE_PIN;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ADF2_CE_PORT, &GPIO_InitStruct);

  /* ---- SI5351A I2C (PB10=SCL, PB11=SDA) open-drain ---- */
  HAL_GPIO_WritePin(SI_SCL_PORT, SI_SCL_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(SI_SDA_PORT, SI_SDA_PIN, GPIO_PIN_SET);
  GPIO_InitStruct.Pin   = SI_SCL_PIN | SI_SDA_PIN;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;          /* external 4.7k pull-ups */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* ---- GPIOD 0-15 — MAX1195 ADC parallel data bus (input) ---- */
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

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
