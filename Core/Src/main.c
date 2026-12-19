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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */
typedef struct __attribute__((packed)) {
    uint16_t sync;       // 2 bajty (Vzdy 0xABCD)
    uint16_t status;     // 2 bajty
    uint32_t timestamp;  // 4 bajty
    float sensor1;       // 4 bajty (Tenzometr 1 - Modul ADS1256 #1)
    float sensor2;       // 4 bajty (Tenzometr 2 - Modul ADS1256 #2)
    float voltage;       // 4 bajty (INA226 napeti [V])
    float current;       // 4 bajty (INA226 proud [A])
    uint32_t erpm;       // 4 bajty (Bidirectional DSHOT eRPM)
} SensorMessage;

volatile SensorMessage txData;


/* USER CODE END PTD */



/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Casovani Bidirectional DSHOT300 pri 168 MHz: 1 bit = 3.33 us = 560 tiku (ARR = 559) */
#define DSHOT300_BIT_0            210U    /* 37.5 % z 560 tiku = 1.25 us */
#define DSHOT300_BIT_1            420U    /* 75.0 % z 560 tiku = 2.50 us */
#define DSHOT_FRAME_BITS          16U
#define DSHOT_DMA_BUFFER_LEN      17U     /* 16 bitu + 1 nula (vrati linku do HIGH) */

#define DSHOT_THROTTLE_MIN        48U     /* Minimalni nenulovy plyn dle Betaflight API */
#define DSHOT_THROTTLE_MAX        2047U   /* Maximalni 11bitovy plyn */

#define DSHOT_RX_DMA_LEN          24U     /* Max. 21 hran v GCR ramci + rezerva */
#define DSHOT_RX_BIT_TICKS        448U    /* 375 kbit/s pri 168 MHz = 448 tiku na bit */
#define DSHOT_RX_WAIT_TICKS       19320U  /* 115 us pri 168 MHz (30 us pauza + 56 us RX) */

/* Konstantni plyn motoru:
   19661U / 65535 = 30.0 % -> DShot_MapThrottle16(19661U) = DSHOT 647 (29.96 % z 48..2047).
   Pro statickou kalibraci tenzometru docasne nastav 0U (nebo odpoj baterii ESC). */
#define CONST_THROTTLE            19661U

/* UART CSV vystup:
   1U = zahrne i surove hodnoty raw1,raw2 (vhodne pro kalibraci; pri 921600 Bd bezpecne < 1 ms)
   0U = kratsi CSV jen s prepoctenymi hodnotami sensor1,sensor2 */
#define UART_CSV_INCLUDE_RAW      1U

/* Prikazy ADS1256 */
#define ADS_CMD_RESET             0xFE
#define ADS_CMD_WAKEUP            0x00
#define ADS_CMD_RDATA             0x01
#define ADS_CMD_RREG              0x10
#define ADS_CMD_WREG              0x50
#define ADS_CMD_SELFCAL           0xF0
#define ADS_CMD_SYNC              0xFC
#define ADS_CMD_STANDBY           0xFD

/* Adresy registru ADS1256 */
#define ADS_REG_STATUS            0x00U
#define ADS_REG_MUX               0x01U
#define ADS_REG_ADCON             0x02U
#define ADS_REG_DRATE             0x03U

/* Konfigurace ADS1256 (napasovano na aktualni prohozene MUX vstupy):
   STATUS = 0x02U -> ORDER=0 (MSB first), ACAL=0 (rucni SELFCAL az po zapisu registru), BUFEN=1
                     (POZOR: pouzij 0x02U jen pri VREFP <= 3.0 V a AVDD >= 4.75 V; jinak zmen na 0x00U)
   MUX_1  = 0x23U -> diferencialni vstup AIN2+ / AIN3- (opacna polarita: 0x32U)
   MUX_2  = 0x01U -> diferencialni vstup AIN0+ / AIN1- (opacna polarita: 0x10U)
   ADCON  = 0x07U -> CLK=00 (vypnuto), SDCS=00 (vypnuto), PGA=111 (64x)
   DRATE  = 0xC0U -> 3750 SPS (-3 dB pasmo 1615 Hz, nizsi sum i aliasing, bezpecne pod 1 ms) */
#define ADS_CFG_STATUS            0x02U
#define ADS_CFG_MUX_1             0x23U
#define ADS_CFG_MUX_2             0x01U
#define ADS_CFG_ADCON             0x07U
#define ADS_CFG_DRATE             0xC0U

/* Diagnosticke bity v txData.status (mimo bezny kod 100 / 200) */
#define STATUS_FLAG_ADS_CAL_ERR   0x4000U
#define STATUS_FLAG_ADS2_TIMEOUT  0x8000U

/* Kalibracni konstanty tenzometru */
#define LOADCELL_OFFSET_1         3525.45f
#define LOADCELL_SCALE_1          0.002365271f
#define LOADCELL_OFFSET_2         (-23428.11f)
#define LOADCELL_SCALE_2          (-0.002292651f)


/* Vychozi rezim prenosu 1 kHz dat pri startu:
   COMM_MODE_SPI  = binarni 28B ramec po SPI1 DMA + handshake RPI_DRDY (PC7)
   COMM_MODE_UART = CSV text po USART2 DMA (921600 Bd) */
#define COMM_MODE_DEFAULT         COMM_MODE_SPI

/* Jednorazove startovaci diagnosticke hlasky (# ADS1..., # ADS2..., # COMM=...)
   po USART2 ST-Link VCP. Nezasahuji do 1 kHz smycky ani do SPI1. */
#define UART_BOOT_DIAG_ENABLE     1U

/* Pokud RPi 5 nevyzvedne nabity ramec nebo se prerusi prenos a NSS je HIGH,
   po tolika ms se SPI1 bezpecne resetuje a nabije cerstvymi daty */
#define SPI_STALE_TIMEOUT_MS      5U

/* Hardwarovy NSS pin SPI1 (podle pinoutu PA4) */
#define RPI_SPI_NSS_GPIO_Port     GPIOA
#define RPI_SPI_NSS_Pin           GPIO_PIN_4

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi1_tx;
DMA_HandleTypeDef hdma_spi1_rx;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim6;
DMA_HandleTypeDef hdma_tim2_up;
DMA_HandleTypeDef hdma_tim2_ch1;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */
uint16_t current_status = 100;
volatile uint32_t master_time_ms = 0;

volatile int32_t raw_adc_1 = 0;
volatile int32_t raw_adc_2 = 0;
volatile uint8_t system_ready = 0;

volatile uint8_t tick_1ms_flag = 0;
volatile uint8_t ads_ready_flag = 0;
volatile uint8_t ina226_is_ready = 0;
volatile uint8_t ads_cal_ok = 1U;
volatile uint32_t ads2_timeout_cnt = 0U;

float latest_voltage = 0.0f;
float latest_current = 0.0f;
float alphaFilter = 1.0f;

/* Bidirectional DSHOT300 buffery v SRAM1 */
static uint32_t dshot_dma_buffer[DSHOT_DMA_BUFFER_LEN];
static uint32_t dshot_rx_edges[DSHOT_RX_DMA_LEN];
static uint8_t last_edge_count = 0U;
volatile uint32_t current_erpm = 0U;

volatile uint16_t dshot_throttle = CONST_THROTTLE;

/* Diagnosticke citace UART DMA vystupu (pro kontrolu v Live Watch) */
volatile uint32_t uart_tx_cnt = 0U;
volatile uint32_t uart_drop_cnt = 0U;

/* Dekodovaci tabulka 5-bit GCR -> 4-bit nibble dle Betaflight DSHOT API */
static const uint8_t gcr_decode_table[32] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
  0xFF, 0x09, 0x0A, 0x0B, 0xFF, 0x0D, 0x0E, 0x0F,
  0xFF, 0xFF, 0x02, 0x03, 0xFF, 0x05, 0x06, 0x07,
  0xFF, 0x00, 0x08, 0x01, 0xFF, 0x04, 0x0C, 0xFF
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM6_Init(void);
static void MX_I2C2_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */
static void ADS_DWT_Init(void);
static void ADS_Delay_us(uint32_t us);
static void ADS_SelectBoth(GPIO_PinState state);
static uint8_t ADS_WaitDRDY(GPIO_TypeDef *drdy_port, uint16_t drdy_pin, uint32_t timeout_ms);
static void ADS_WriteReg(GPIO_TypeDef *cs_port, uint16_t cs_pin, uint8_t reg, uint8_t val);
static void ADS_ReadRegs(GPIO_TypeDef *cs_port, uint16_t cs_pin, uint8_t start_reg, uint8_t *buf, uint8_t count);
static int32_t ADS_ReadSample(GPIO_TypeDef *cs_port, uint16_t cs_pin);
static void ADS_SendCmdSeq(uint8_t cmd);
static void Format_Fixed(char *out, size_t out_size, float val, uint8_t decimals);
static uint8_t DShot_DecodeGcrFrame(uint8_t edge_count, uint32_t *erpm_out);
static uint16_t DShot_MapThrottle16(uint16_t throttle_16bit);
static uint16_t DShot_PrepareFrame(uint16_t throttle, uint8_t telemetry);
static void DShot_SendThrottle(uint16_t throttle_16bit);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void ADS_DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void ADS_Delay_us(uint32_t us)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U)
    {
        uint32_t start = DWT->CYCCNT;
        uint32_t ticks = us * (SystemCoreClock / 1000000U);
        while ((uint32_t)(DWT->CYCCNT - start) < ticks)
        {
        }
    }
    else
    {
        uint32_t cycles = us * (SystemCoreClock / 1000000U / 4U);
        while (cycles--)
        {
            __NOP();
        }
    }
}

static void ADS_SendCmdSeq(uint8_t cmd)
{
    HAL_GPIO_WritePin(ADS1_CS_GPIO_Port, ADS1_CS_Pin, GPIO_PIN_RESET);
    ADS_Delay_us(1);
    HAL_SPI_Transmit(&hspi2, &cmd, 1, 10);
    ADS_Delay_us(2); /* rezerva nad t10 >= 1.04 us pri 7.68 MHz */
    HAL_GPIO_WritePin(ADS1_CS_GPIO_Port, ADS1_CS_Pin, GPIO_PIN_SET);
    ADS_Delay_us(2);

    HAL_GPIO_WritePin(ADS2_CS_GPIO_Port, ADS2_CS_Pin, GPIO_PIN_RESET);
    ADS_Delay_us(1);
    HAL_SPI_Transmit(&hspi2, &cmd, 1, 10);
    ADS_Delay_us(2); /* rezerva nad t10 >= 1.04 us pri 7.68 MHz */
    HAL_GPIO_WritePin(ADS2_CS_GPIO_Port, ADS2_CS_Pin, GPIO_PIN_SET);
    ADS_Delay_us(2);
}

static void ADS_SelectBoth(GPIO_PinState state)
{
    HAL_GPIO_WritePin(ADS1_CS_GPIO_Port, ADS1_CS_Pin, state);
    HAL_GPIO_WritePin(ADS2_CS_GPIO_Port, ADS2_CS_Pin, state);
}

static uint8_t ADS_WaitDRDY(GPIO_TypeDef *drdy_port, uint16_t drdy_pin, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(drdy_port, drdy_pin) == GPIO_PIN_SET)
    {
        if ((HAL_GetTick() - t0) >= timeout_ms)
        {
            return 0U;
        }
    }
    return 1U;
}

static void ADS_WriteReg(GPIO_TypeDef *cs_port, uint16_t cs_pin, uint8_t reg, uint8_t val)
{
    uint8_t tx[3] = { (uint8_t)(ADS_CMD_WREG | (reg & 0x0FU)), 0x00U, val };

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);
    ADS_Delay_us(2);
    HAL_SPI_Transmit(&hspi2, tx, 3, 10);
    ADS_Delay_us(2);
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    ADS_Delay_us(10);
}

static void ADS_ReadRegs(GPIO_TypeDef *cs_port, uint16_t cs_pin, uint8_t start_reg, uint8_t *buf, uint8_t count)
{
    if (count == 0U || count > 16U)
    {
        return;
    }

    uint8_t cmd[2] = { (uint8_t)(ADS_CMD_RREG | (start_reg & 0x0FU)), (uint8_t)(count - 1U) };

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);
    ADS_Delay_us(2);
    HAL_SPI_Transmit(&hspi2, cmd, 2, 10);
    ADS_Delay_us(10); /* bezpecna rezerva nad t6 = 6.51 us pri 7.68 MHz */
    HAL_SPI_Receive(&hspi2, buf, count, 10);
    ADS_Delay_us(2);  /* bezpecna rezerva nad t10 = 1.04 us pri 7.68 MHz */
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    ADS_Delay_us(2);
}

static int32_t ADS_ReadSample(GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    uint8_t cmd_rdata = ADS_CMD_RDATA;
    uint8_t rx_buf[3] = {0};

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);
    ADS_Delay_us(2);
    HAL_SPI_Transmit(&hspi2, &cmd_rdata, 1, 10);
    ADS_Delay_us(10); /* bezpecna rezerva nad t6 >= 50 * tau_CLKIN (~6.51 us pri 7.68 MHz) */
    HAL_SPI_Receive(&hspi2, rx_buf, 3, 10);
    ADS_Delay_us(2);  /* bezpecna rezerva nad t10 >= 8 * tau_CLKIN (~1.04 us pri 7.68 MHz) */
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    ADS_Delay_us(2);

    uint32_t raw_u = ((uint32_t)rx_buf[0] << 16) | ((uint32_t)rx_buf[1] << 8) | (uint32_t)rx_buf[2];
    if (raw_u & 0x800000U)
    {
        raw_u |= 0xFF000000U;
    }
    return (int32_t)raw_u;
}

/* Prevod float na desetinny retezec bez nutnosti povolovat -u _printf_float v newlib-nano */
static void Format_Fixed(char *out, size_t out_size, float val, uint8_t decimals)
{
    if (out_size == 0U)
    {
        return;
    }

    if (val != val)
    {
        (void)snprintf(out, out_size, "nan");
        return;
    }

    uint32_t scale = (decimals == 3U) ? 1000U : 100U;
    float max_abs  = (decimals == 3U) ? 1000000.0f : 10000000.0f;

    if (val > max_abs)
    {
        val = max_abs;
    }
    else if (val < -max_abs)
    {
        val = -max_abs;
    }

    int32_t scaled = (int32_t)((val >= 0.0f) ? (val * (float)scale + 0.5f)
                                             : (val * (float)scale - 0.5f));
    uint8_t is_neg = (scaled < 0) ? 1U : 0U;
    uint32_t mag   = is_neg ? (uint32_t)(-(int64_t)scaled) : (uint32_t)scaled;
    uint32_t whole = mag / scale;
    uint32_t frac  = mag % scale;

    if (decimals == 3U)
    {
        (void)snprintf(out, out_size, "%s%lu.%03lu",
                       is_neg ? "-" : "", (unsigned long)whole, (unsigned long)frac);
    }
    else
    {
        (void)snprintf(out, out_size, "%s%lu.%02lu",
                       is_neg ? "-" : "", (unsigned long)whole, (unsigned long)frac);
    }
}

static uint8_t DShot_DecodeGcrFrame(uint8_t edge_count, uint32_t *erpm_out)
{
  if (edge_count < 2U || edge_count > DSHOT_RX_DMA_LEN)
  {
    return 0U;
  }

  uint32_t raw21 = 0U;
  uint8_t total_bits = 0U;
  uint8_t level = 0U;

  for (uint8_t i = 0U; i < (edge_count - 1U); i++)
  {
    uint32_t dt = dshot_rx_edges[i + 1U] - dshot_rx_edges[i];
    uint8_t bits = (uint8_t)((dt + (DSHOT_RX_BIT_TICKS / 2U)) / DSHOT_RX_BIT_TICKS);

    if (bits == 0U || bits > 4U || (total_bits + bits) > 21U)
    {
      return 0U;
    }

    for (uint8_t b = 0U; b < bits; b++)
    {
      raw21 = (raw21 << 1) | level;
    }
    total_bits += bits;
    level ^= 1U;
  }

  while (total_bits < 21U)
  {
    raw21 = (raw21 << 1) | 1U;
    total_bits++;
  }

  uint32_t gcr20 = (raw21 ^ (raw21 >> 1)) & 0xFFFFFU;
  uint8_t n0 = gcr_decode_table[(gcr20 >> 15) & 0x1FU];
  uint8_t n1 = gcr_decode_table[(gcr20 >> 10) & 0x1FU];
  uint8_t n2 = gcr_decode_table[(gcr20 >> 5)  & 0x1FU];
  uint8_t n3 = gcr_decode_table[gcr20 & 0x1FU];

  if ((n0 | n1 | n2 | n3) & 0x80U)
  {
    return 0U;
  }

  uint16_t decoded16 = (uint16_t)((n0 << 12) | (n1 << 8) | (n2 << 4) | n3);
  uint16_t data12 = decoded16 >> 4;
  uint8_t rx_crc = (uint8_t)(decoded16 & 0x0FU);
  uint8_t calc_crc = (uint8_t)((~(data12 ^ (data12 >> 4) ^ (data12 >> 8))) & 0x0FU);

  if (rx_crc != calc_crc)
  {
    return 0U;
  }

  if (data12 == 0x0FFFU)
  {
    *erpm_out = 0U;
    return 1U;
  }

  uint32_t exp = (data12 >> 9) & 0x07U;
  uint32_t mantissa = data12 & 0x01FFU;
  uint32_t period_us = mantissa << exp;

  *erpm_out = (period_us > 0U) ? (60000000U / period_us) : 0U;
  return 1U;
}

static uint16_t DShot_MapThrottle16(uint16_t throttle_16bit)
{
  if (throttle_16bit == 0U)
  {
    return 0U;
  }

  uint32_t scaled = ((uint32_t)throttle_16bit * (DSHOT_THROTTLE_MAX - DSHOT_THROTTLE_MIN)) / 65535U;
  return (uint16_t)(DSHOT_THROTTLE_MIN + scaled);
}

static uint16_t DShot_PrepareFrame(uint16_t throttle, uint8_t telemetry)
{
  if (throttle > DSHOT_THROTTLE_MAX)
  {
    throttle = DSHOT_THROTTLE_MAX;
  }

  uint16_t packet = (uint16_t)((throttle << 1) | (telemetry ? 1U : 0U));
  uint8_t csum = (uint8_t)((~(packet ^ (packet >> 4) ^ (packet >> 8))) & 0x0FU);

  return (uint16_t)((packet << 4) | csum);
}

static void DShot_SendThrottle(uint16_t throttle_16bit)
{
  uint16_t dshot_val = DShot_MapThrottle16(throttle_16bit);
  uint16_t frame = DShot_PrepareFrame(dshot_val, 0U);

  for (uint8_t i = 0U; i < DSHOT_FRAME_BITS; i++)
  {
    dshot_dma_buffer[i] = (frame & 0x8000U) ? DSHOT300_BIT_1 : DSHOT300_BIT_0;
    frame <<= 1;
  }
  dshot_dma_buffer[16] = 0U;

  /* 1. FAZE TX: DMA1_Channel7 (TIM2_UP -> TIM2->CCR1) */
  DMA1_Channel7->CCR &= ~DMA_CCR_EN;
  DMA1->IFCR = DMA_IFCR_CGIF7;

  TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P;

  DMA1_Channel7->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PSIZE_1 | DMA_CCR_MSIZE_1
                     | DMA_CCR_PL_1 | DMA_CCR_PL_0;
  DMA1_Channel7->CPAR = (uint32_t)&(TIM2->CCR1);
  DMA1_Channel7->CMAR = (uint32_t)dshot_dma_buffer;
  DMA1_Channel7->CNDTR = DSHOT_DMA_BUFFER_LEN;

  TIM2->DIER |= TIM_DIER_UDE;
  DMA1_Channel7->CCR |= DMA_CCR_EN;

  uint32_t timeout = 40000U;
  while (((DMA1->ISR & DMA_ISR_TCIF7) == 0U) && (--timeout > 0U)) {}
  TIM2->SR = ~TIM_SR_UIF;
  timeout = 40000U;
  while (((TIM2->SR & TIM_SR_UIF) == 0U) && (--timeout > 0U)) {}
  DMA1_Channel7->CCR &= ~DMA_CCR_EN;

  /* 2. FAZE RX: Prepnuti na Input Capture + DMA1_Channel8 */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  TIM2->CR1 = 0U;
  TIM2->DIER = 0U;
  TIM2->CCER = 0U;
  TIM2->ARR = 0xFFFFFFFFU;
  TIM2->CNT = 0U;
  TIM2->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_IC1F_1 | TIM_CCMR1_IC1F_0;
  TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0U;

  DMA1_Channel8->CCR = 0U;
  DMA1->IFCR = DMA_IFCR_CGIF8;
  DMA1_Channel8->CPAR = (uint32_t)&(TIM2->CCR1);
  DMA1_Channel8->CMAR = (uint32_t)dshot_rx_edges;
  DMA1_Channel8->CNDTR = DSHOT_RX_DMA_LEN;
  DMA1_Channel8->CCR = DMA_CCR_MINC | DMA_CCR_PSIZE_1 | DMA_CCR_MSIZE_1
                     | DMA_CCR_PL_1 | DMA_CCR_PL_0;

  TIM2->DIER = TIM_DIER_CC1DE;
  DMA1_Channel8->CCR |= DMA_CCR_EN;
  TIM2->CR1 = TIM_CR1_CEN;

  __set_PRIMASK(primask);

  while (TIM2->CNT < DSHOT_RX_WAIT_TICKS) {}

  last_edge_count = (uint8_t)(DSHOT_RX_DMA_LEN - DMA1_Channel8->CNDTR);

  uint32_t decoded_erpm = 0U;
  if (DShot_DecodeGcrFrame(last_edge_count, &decoded_erpm))
  {
    current_erpm = decoded_erpm;
  }

  DMA1_Channel8->CCR = 0U;

  /* 3. NAVRAT DO TX: Obnoveni PWM Active Low (ARR = 559, CCR1 = 0) */
  TIM2->CR1 = 0U;
  TIM2->DIER = 0U;
  TIM2->CCER = 0U;
  TIM2->ARR = 559U;
  TIM2->CCR1 = 0U;
  TIM2->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
  TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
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
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_TIM6_Init();
  MX_I2C2_Init();
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
    ADS_DWT_Init();

    txData.sync = 0xABCD;
    txData.status = 200;
    txData.timestamp = 0;
    txData.sensor1 = 0.0f;
    txData.sensor2 = 0.0f;
    txData.voltage = 0.0f;
    txData.current = 0.0f;
    txData.erpm = 0U;

    /* 1. Start PWM na TIM2 (klidova uroven HIGH = 3.3 V + pull-up pro Bidirectional DSHOT300) */
    TIM2->PSC = 0U;
    TIM2->ARR = 559U;
    TIM2->CCR1 = 0U;
    TIM2->CR1 |= TIM_CR1_ARPE;
    TIM2->CCMR1 |= TIM_CCMR1_OC1PE;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~GPIO_PUPDR_PUPDR0) | GPIO_PUPDR_PUPDR0_0;
    TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P;
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);

    /* 2. Inicializace INA226 (rozsviti LD2 pri uspechu) */
    uint8_t cfg_data[3] = {0x00, 0x00, 0x97};
    if (HAL_I2C_Master_Transmit(&hi2c2, 0x80, cfg_data, 3, 100) == HAL_OK)
    {
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
        ina226_is_ready = 1;
    }

    /* 3. Inicializace obou modulu ADS1256:
          ADS1 = AIN2+/AIN3- (MUX 0x23), ADS2 = AIN0+/AIN1- (MUX 0x01),
          ACAL = 0 pri zapisu, BUFEN = 1 (dle ADS_CFG_STATUS), PGA = 64x, 3750 SPS */
    ADS_SelectBoth(GPIO_PIN_SET);
    HAL_GPIO_WritePin(ADS_SYNC_GPIO_Port, ADS_SYNC_Pin, GPIO_PIN_SET);
    HAL_Delay(100);

    /* Softwarovy RESET obou modulu */
    ADS_SendCmdSeq(ADS_CMD_RESET);
    HAL_Delay(100);
    (void)ADS_WaitDRDY(ADS1_DRDY_GPIO_Port, ADS1_DRDY_Pin, 20U);
    (void)ADS_WaitDRDY(ADS2_DRDY_GPIO_Port, ADS2_DRDY_Pin, 20U);

    /* Zapis registru Modulu #1 */
    ADS_WriteReg(ADS1_CS_GPIO_Port, ADS1_CS_Pin, ADS_REG_STATUS, ADS_CFG_STATUS);
    ADS_WriteReg(ADS1_CS_GPIO_Port, ADS1_CS_Pin, ADS_REG_MUX,    ADS_CFG_MUX_1);
    ADS_WriteReg(ADS1_CS_GPIO_Port, ADS1_CS_Pin, ADS_REG_ADCON,  ADS_CFG_ADCON);
    ADS_WriteReg(ADS1_CS_GPIO_Port, ADS1_CS_Pin, ADS_REG_DRATE,  ADS_CFG_DRATE);

    /* Zapis registru Modulu #2 */
    ADS_WriteReg(ADS2_CS_GPIO_Port, ADS2_CS_Pin, ADS_REG_STATUS, ADS_CFG_STATUS);
    ADS_WriteReg(ADS2_CS_GPIO_Port, ADS2_CS_Pin, ADS_REG_MUX,    ADS_CFG_MUX_2);
    ADS_WriteReg(ADS2_CS_GPIO_Port, ADS2_CS_Pin, ADS_REG_ADCON,  ADS_CFG_ADCON);
    ADS_WriteReg(ADS2_CS_GPIO_Port, ADS2_CS_Pin, ADS_REG_DRATE,  ADS_CFG_DRATE);

    /* Jedna cista SELFCAL pro oba moduly a cekani na realne dokonceni pres DRDY */
    ADS_SendCmdSeq(ADS_CMD_SELFCAL);
    ADS_Delay_us(50); /* pojistka, nez oba cipy zvednou DRDY do HIGH */
    uint8_t cal1_ok = ADS_WaitDRDY(ADS1_DRDY_GPIO_Port, ADS1_DRDY_Pin, 50U);
    uint8_t cal2_ok = ADS_WaitDRDY(ADS2_DRDY_GPIO_Port, ADS2_DRDY_Pin, 50U);

    /* Hromadne vycteni registru 0x00..0x0A (11 bajtu v jednom prenosu na modul) */
    uint8_t regs1[11] = {0};
    uint8_t regs2[11] = {0};
    ADS_ReadRegs(ADS1_CS_GPIO_Port, ADS1_CS_Pin, ADS_REG_STATUS, regs1, 11U);
    ADS_ReadRegs(ADS2_CS_GPIO_Port, ADS2_CS_Pin, ADS_REG_STATUS, regs2, 11U);

    uint8_t cfg1_ok = (uint8_t)(
        ((regs1[0] & 0x0EU) == (ADS_CFG_STATUS & 0x0EU)) &&
        (regs1[1] == ADS_CFG_MUX_1) &&
        ((regs1[2] & 0x7FU) == (ADS_CFG_ADCON & 0x7FU)) &&
        (regs1[3] == ADS_CFG_DRATE));
    uint8_t cfg2_ok = (uint8_t)(
        ((regs2[0] & 0x0EU) == (ADS_CFG_STATUS & 0x0EU)) &&
        (regs2[1] == ADS_CFG_MUX_2) &&
        ((regs2[2] & 0x7FU) == (ADS_CFG_ADCON & 0x7FU)) &&
        (regs2[3] == ADS_CFG_DRATE));
    ads_cal_ok = (uint8_t)(cal1_ok && cal2_ok && cfg1_ok && cfg2_ok);

    /* OFC0..2 (index 5..7, 24bit doplnkovy kod LSB first) a FSC0..2 (index 8..10, unsigned LSB first) */
    uint32_t ofc1_u = ((uint32_t)regs1[5]) | ((uint32_t)regs1[6] << 8) | ((uint32_t)regs1[7] << 16);
    int32_t  ofc1   = (ofc1_u & 0x800000U) ? (int32_t)(ofc1_u | 0xFF000000U) : (int32_t)ofc1_u;
    uint32_t fsc1   = ((uint32_t)regs1[8]) | ((uint32_t)regs1[9] << 8) | ((uint32_t)regs1[10] << 16);

    uint32_t ofc2_u = ((uint32_t)regs2[5]) | ((uint32_t)regs2[6] << 8) | ((uint32_t)regs2[7] << 16);
    int32_t  ofc2   = (ofc2_u & 0x800000U) ? (int32_t)(ofc2_u | 0xFF000000U) : (int32_t)ofc2_u;
    uint32_t fsc2   = ((uint32_t)regs2[8]) | ((uint32_t)regs2[9] << 8) | ((uint32_t)regs2[10] << 16);

    char cal_msg[128];
    int cal_len = snprintf(cal_msg, sizeof(cal_msg),
        "# ADS1 ok=%u ST=0x%02X MUX=0x%02X ADCON=0x%02X DR=0x%02X OFC=%ld FSC=0x%06lX\r\n",
        (unsigned int)(cal1_ok && cfg1_ok),
        (unsigned int)regs1[0], (unsigned int)regs1[1],
        (unsigned int)regs1[2], (unsigned int)regs1[3],
        (long)ofc1, (unsigned long)fsc1);
    if (cal_len > 0)
    {
        uint16_t tx_len = (cal_len < (int)sizeof(cal_msg)) ? (uint16_t)cal_len : (uint16_t)(sizeof(cal_msg) - 1U);
        HAL_UART_Transmit(&huart2, (uint8_t*)cal_msg, tx_len, 50U);
    }

    cal_len = snprintf(cal_msg, sizeof(cal_msg),
        "# ADS2 ok=%u ST=0x%02X MUX=0x%02X ADCON=0x%02X DR=0x%02X OFC=%ld FSC=0x%06lX\r\n",
        (unsigned int)(cal2_ok && cfg2_ok),
        (unsigned int)regs2[0], (unsigned int)regs2[1],
        (unsigned int)regs2[2], (unsigned int)regs2[3],
        (long)ofc2, (unsigned long)fsc2);
    if (cal_len > 0)
    {
        uint16_t tx_len = (cal_len < (int)sizeof(cal_msg)) ? (uint16_t)cal_len : (uint16_t)(sizeof(cal_msg) - 1U);
        HAL_UART_Transmit(&huart2, (uint8_t*)cal_msg, tx_len, 50U);
    }

    /* Synchronni start prevodniku po kalibraci */
    ADS_SendCmdSeq(ADS_CMD_SYNC);
    ADS_Delay_us(10);
    ADS_SendCmdSeq(ADS_CMD_WAKEUP);
    (void)ADS_WaitDRDY(ADS1_DRDY_GPIO_Port, ADS1_DRDY_Pin, 10U);
    (void)ADS_WaitDRDY(ADS2_DRDY_GPIO_Port, ADS2_DRDY_Pin, 10U);

    /* 4. Armovani ESC (3 s) + plynula rampa na konstantni plyn (~30 %) */
    for (uint16_t i = 0U; i < 3000U; i++)
    {
        DShot_SendThrottle(0U);
        HAL_Delay(1);
    }

    if (CONST_THROTTLE > 0U)
    {
        for (uint32_t throttle_16 = 1U; throttle_16 <= CONST_THROTTLE; throttle_16 += 32U)
        {
            DShot_SendThrottle((uint16_t)throttle_16);
            HAL_Delay(2);
        }
    }

    dshot_throttle = CONST_THROTTLE;

    /* 5. Uvodni vycteni a uspani obou ADS1256 pred spustenim 1 kHz smycky */
    (void)ADS_ReadSample(ADS1_CS_GPIO_Port, ADS1_CS_Pin);
    (void)ADS_ReadSample(ADS2_CS_GPIO_Port, ADS2_CS_Pin);

    ADS_SendCmdSeq(ADS_CMD_STANDBY);

    /* 6. Startovaci zprava a CSV hlavicka jeste pred startem preruseni TIM6 */
    const char *boot_msg = "# UART_OK - START 1kHz (CONST THROTTLE ~30%)\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t*)boot_msg, (uint16_t)strlen(boot_msg), 20U);

#if UART_CSV_INCLUDE_RAW
    const char *csv_header = "ts_ms,raw1,raw2,sensor1,sensor2,voltage,current,erpm,status\r\n";
#else
    const char *csv_header = "ts_ms,sensor1,sensor2,voltage,current,erpm,status\r\n";
#endif
    HAL_UART_Transmit(&huart2, (uint8_t*)csv_header, (uint16_t)strlen(csv_header), 20U);

    __HAL_GPIO_EXTI_CLEAR_IT(ADS1_DRDY_Pin);
    system_ready = 1;
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim6);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    static char uart_buf[128];

    while (1)
    {
        /* 1. Faze (t = 0..0.39 ms): DSHOT300 (konstantni ~30 %) + INA226 paralelne s prevodem ADS1256 */
        if (tick_1ms_flag)
        {
            tick_1ms_flag = 0;

            /* Ziva indikace 1 kHz smycky (blikani LD2 frekvenci 2 Hz) */
            static uint16_t led_cnt = 0U;
            if (++led_cnt >= 250U)
            {
                led_cnt = 0U;
                HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            }

            /* Udrzovani konstantniho plynu a cteni Bidirectional DSHOT300 eRPM (~172 us) */
            dshot_throttle = CONST_THROTTLE;
            DShot_SendThrottle(dshot_throttle);

            /* Vycteni INA226 po I2C2 (~200 us) */
            uint8_t rx_buf[2];
            if (ina226_is_ready == 1)
            {
                if (HAL_I2C_Mem_Read(&hi2c2, 0x80, 0x02, I2C_MEMADD_SIZE_8BIT, rx_buf, 2, 10) == HAL_OK)
                {
                    int16_t raw_vbus = (int16_t)((rx_buf[0] << 8) | rx_buf[1]);
                    latest_voltage = (float)raw_vbus * 0.00125f;
                }
                if (HAL_I2C_Mem_Read(&hi2c2, 0x80, 0x01, I2C_MEMADD_SIZE_8BIT, rx_buf, 2, 10) == HAL_OK)
                {
                    int16_t raw_vshunt = (int16_t)((rx_buf[0] << 8) | rx_buf[1]);
                    latest_current = (float)raw_vshunt * 0.00025f;
                }
            }
        }

        /* 2. Faze (t ~ 0.59 ms pri 3750 SPS): Oba ADS1256 vycteny -> odeslani CSV po UART2 DMA */
        if (ads_ready_flag)
        {
            ads_ready_flag = 0;

            SensorMessage snapshot;
#if UART_CSV_INCLUDE_RAW
            int32_t raw1_snap;
            int32_t raw2_snap;
#endif

            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            snapshot.status    = txData.status;
            snapshot.timestamp = txData.timestamp;
            snapshot.sensor1   = txData.sensor1;
            snapshot.sensor2   = txData.sensor2;
#if UART_CSV_INCLUDE_RAW
            raw1_snap          = raw_adc_1;
            raw2_snap          = raw_adc_2;
#endif
            __set_PRIMASK(primask);

            snapshot.voltage   = latest_voltage;
            snapshot.current   = latest_current;
            snapshot.erpm      = current_erpm;

            if (huart2.gState == HAL_UART_STATE_READY)
            {
                char s1_str[16];
                char s2_str[16];
                char v_str[16];
                char i_str[16];

                Format_Fixed(s1_str, sizeof(s1_str), snapshot.sensor1, 3U);
                Format_Fixed(s2_str, sizeof(s2_str), snapshot.sensor2, 3U);
                Format_Fixed(v_str,  sizeof(v_str),  snapshot.voltage, 3U);
                Format_Fixed(i_str,  sizeof(i_str),  snapshot.current, 3U);

#if UART_CSV_INCLUDE_RAW
                int len = snprintf(uart_buf, sizeof(uart_buf),
                                   "%lu,%ld,%ld,%s,%s,%s,%s,%lu,%u\r\n",
                                   (unsigned long)snapshot.timestamp,
                                   (long)raw1_snap,
                                   (long)raw2_snap,
                                   s1_str, s2_str, v_str, i_str,
                                   (unsigned long)snapshot.erpm,
                                   (unsigned int)snapshot.status);
#else
                int len = snprintf(uart_buf, sizeof(uart_buf),
                                   "%lu,%s,%s,%s,%s,%lu,%u\r\n",
                                   (unsigned long)snapshot.timestamp,
                                   s1_str, s2_str, v_str, i_str,
                                   (unsigned long)snapshot.erpm,
                                   (unsigned int)snapshot.status);
#endif
                if (len > 0)
                {
                    uint16_t tx_len = (len < (int)sizeof(uart_buf))
                                    ? (uint16_t)len
                                    : (uint16_t)(sizeof(uart_buf) - 1U);
                    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t*)uart_buf, tx_len) != HAL_OK)
                    {
                        uart_drop_cnt++;
                    }
                }
            }
            else
            {
                uart_drop_cnt++;
            }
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x20B21E5A;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_SLAVE;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_HARD_INPUT;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 559;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_LOW;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 167;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 921600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);
  /* DMA1_Channel7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);
  /* DMA1_Channel8_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel8_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel8_IRQn);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, ADS2_CS_Pin|ADS1_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RPI_DRDY_GPIO_Port, RPI_DRDY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ADS_SYNC_GPIO_Port, ADS_SYNC_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : BTN_Pin */
  GPIO_InitStruct.Pin = BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BTN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ADS2_DRDY_Pin */
  GPIO_InitStruct.Pin = ADS2_DRDY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ADS2_DRDY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ADS2_CS_Pin ADS1_CS_Pin */
  GPIO_InitStruct.Pin = ADS2_CS_Pin|ADS1_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : ADS1_DRDY_Pin */
  GPIO_InitStruct.Pin = ADS1_DRDY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ADS1_DRDY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RPI_DRDY_Pin */
  GPIO_InitStruct.Pin = RPI_DRDY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(RPI_DRDY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ADS_SYNC_Pin */
  GPIO_InitStruct.Pin = ADS_SYNC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ADS_SYNC_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
      master_time_ms++;
      tick_1ms_flag = 1;

      /* Soucasne probuzeni obou modulu ADS1256 -> oba zahaji prevod v identicky okamzik */
      ADS_SendCmdSeq(ADS_CMD_WAKEUP);
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ADS1_DRDY_Pin && system_ready == 1)
    {
        static float filtered_val_1 = 0.0f;
        static float filtered_val_2 = 0.0f;
        static uint8_t first_meas_1 = 1U;
        static uint8_t first_meas_2 = 1U;

        /* 1. Vycteni 1. modulu ADS1256 */
        int32_t raw_in_1 = ADS_ReadSample(ADS1_CS_GPIO_Port, ADS1_CS_Pin);

        /* Cekani na 2. modul s deterministickym timeoutem 100 us */
        uint8_t ads2_ok = 1U;
        if ((ADS2_DRDY_GPIO_Port->IDR & ADS2_DRDY_Pin) != 0U)
        {
            if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U)
            {
                uint32_t t_start = DWT->CYCCNT;
                uint32_t t_max = 100U * (SystemCoreClock / 1000000U);
                while ((ADS2_DRDY_GPIO_Port->IDR & ADS2_DRDY_Pin) != 0U)
                {
                    if ((uint32_t)(DWT->CYCCNT - t_start) >= t_max)
                    {
                        ads2_ok = 0U;
                        break;
                    }
                }
            }
            else
            {
                uint32_t drdy2_timeout = 2000U;
                while (((ADS2_DRDY_GPIO_Port->IDR & ADS2_DRDY_Pin) != 0U) && (--drdy2_timeout > 0U)) {}
                if (drdy2_timeout == 0U)
                {
                    ads2_ok = 0U;
                }
            }
        }

        /* 2. Vycteni 2. modulu ADS1256 */
        int32_t raw_in_2 = ADS_ReadSample(ADS2_CS_GPIO_Port, ADS2_CS_Pin);

        /* 3. Sekvencni uspani obou modulu do STANDBY */
        ADS_SendCmdSeq(ADS_CMD_STANDBY);

        /* 4. Ulozeni cistych surovych hodnot, odecet offsetu pred EMA filtrem a prevod na jednotky */
        raw_adc_1 = raw_in_1;
        raw_adc_2 = raw_in_2;

        float centered_1 = (float)raw_in_1 - LOADCELL_OFFSET_1;
        if (first_meas_1)
        {
            filtered_val_1 = centered_1;
            first_meas_1 = 0U;
        }
        else
        {
            filtered_val_1 = (alphaFilter * centered_1) + ((1.0f - alphaFilter) * filtered_val_1);
        }

        float centered_2 = (float)raw_in_2 - LOADCELL_OFFSET_2;
        if (first_meas_2)
        {
            filtered_val_2 = centered_2;
            first_meas_2 = 0U;
        }
        else
        {
            filtered_val_2 = (alphaFilter * centered_2) + ((1.0f - alphaFilter) * filtered_val_2);
        }

        uint16_t sample_status = current_status;
        if (!ads_cal_ok)
        {
            sample_status |= STATUS_FLAG_ADS_CAL_ERR;
        }
        if (!ads2_ok)
        {
            ads2_timeout_cnt++;
            sample_status |= STATUS_FLAG_ADS2_TIMEOUT;
        }

        txData.timestamp = master_time_ms;
        txData.status = sample_status;
        txData.sensor1 = filtered_val_1 * LOADCELL_SCALE_1;
        txData.sensor2 = filtered_val_2 * LOADCELL_SCALE_2;

        ads_ready_flag = 1;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uart_tx_cnt++;
    }
}
/* USER CODE END 4 */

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
