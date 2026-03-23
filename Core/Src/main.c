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
#include <string.h>
#include <stdio.h>
#include <strings.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
    STATE_NORMAL,
    STATE_ESC,
    STATE_BRACKET
} UART_State_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MRAM_RDID           0x9F
#define MRAM_READ           0x03
#define MRAM_WREN           0x06
#define MRAM_WRITE          0x02

#define ADC_GET_ID          0x10

#define ADS_MAN_CH0         0xC000
#define ADS_MAN_CH1         0xC400
#define ADS_MAN_CH2         0xC800
#define ADS_MAN_CH3         0xCC00
#define ADS_NOP             0x0000

#define HIST_MAX            15
#define HIST_LEN            64

#define CMD_BUF_LEN         64
#define RX_RING_SIZE        256

#define UART_TIMEOUT_MS     100U
#define SPI_TIMEOUT_SHORT   20U
#define SPI_TIMEOUT_LONG    100U
#define ADC_TIMEOUT_MS      20U

#define ADC_RESET_DELAY_MS  5U
#define ADC_VREF            3.3f
#define ADC_FULL_SCALE      4095.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

CRC_HandleTypeDef hcrc;

DAC_HandleTypeDef hdac1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
char cmd_history[HIST_MAX][HIST_LEN];
int hist_w = 0;
int hist_r = -1;
int hist_n = 0;

char cmd_buf[CMD_BUF_LEN];
char tab_orig[CMD_BUF_LEN];
int cmd_idx = 0;
int cursor_pos = 0;
int tab_cycle = -1;

uint8_t packet[133];
uint32_t calc_crc_receive = 0;
uint32_t calc_crc_readback = 0;

uint8_t rx_ring_buf[RX_RING_SIZE];
volatile uint16_t rx_head = 0;
volatile uint16_t rx_tail = 0;
uint8_t rx_temp = 0;

UART_State_t uart_state = STATE_NORMAL;

const char *main_cmds[]   = {"spi", "xmodem", "read", "reset", "help", "clear", NULL};
const char *spi_sub[]     = {"read", NULL};
const char *spi_targets[] = {"mram", "adc", NULL};
const char *spi_ops[]     = {"id", "0x", NULL};
const char *read_sub[]    = {"stm32_adc", "ads8694", NULL};
const char *s_sub[]       = {"s", NULL};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_ICACHE_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CRC_Init(void);
static void MX_DAC1_Init(void);
static void MX_ADC1_Init(void);

/* USER CODE BEGIN PFP */
void MRAM_CS_Select(void);
void MRAM_CS_Deselect(void);
void ADC_CS_Select(void);
void ADC_CS_Deselect(void);

void UART_Print(const char *s);
void UART_Printf(const char *fmt, ...);
void Report_HAL_Status(const char *tag, HAL_StatusTypeDef st);

void SPI_AbortAndRecover(void);
void ADC_ResetPulse(void);

HAL_StatusTypeDef MRAM_ReadID(uint8_t *id_buf);
HAL_StatusTypeDef ADC_ReadID(uint8_t *id_buf);
HAL_StatusTypeDef MRAM_ReadData(uint32_t addr, uint8_t *pData, uint16_t size);

void Run_XMODEM(void);
void Print_Help(void);
void Refresh_Line(void);
void Handle_Tab_Smart(void);

void Read_STM32_All(float *out_v);
void Read_ADS8694_All(float *out_v);
void Run_MultiADC_Monitor(const char *device, uint32_t interval_ms, uint8_t continuous);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void UART_Print(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), UART_TIMEOUT_MS);
}

void UART_Printf(const char *fmt, ...)
{
    char buf[192];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    UART_Print(buf);
}

void Report_HAL_Status(const char *tag, HAL_StatusTypeDef st)
{
    const char *name = "UNKNOWN";

    switch (st)
    {
    case HAL_OK:
        name = "OK";
        break;
    case HAL_ERROR:
        name = "ERROR";
        break;
    case HAL_BUSY:
        name = "BUSY";
        break;
    case HAL_TIMEOUT:
        name = "TIMEOUT";
        break;
    default:
        break;
    }

    UART_Printf("%s -> %s\r\n", tag, name);
}

void SPI_AbortAndRecover(void)
{
    (void)HAL_SPI_Abort(&hspi1);

    __HAL_SPI_DISABLE(&hspi1);
    __HAL_SPI_ENABLE(&hspi1);

    MRAM_CS_Deselect();
    ADC_CS_Deselect();
}

void ADC_ResetPulse(void)
{
    HAL_GPIO_WritePin(ADC_reset_GPIO_Port, ADC_reset_Pin, GPIO_PIN_RESET);
    HAL_Delay(ADC_RESET_DELAY_MS);
    HAL_GPIO_WritePin(ADC_reset_GPIO_Port, ADC_reset_Pin, GPIO_PIN_SET);
    HAL_Delay(ADC_RESET_DELAY_MS);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint16_t next_head = (uint16_t)((rx_head + 1U) % RX_RING_SIZE);

        if (next_head != rx_tail)
        {
            rx_ring_buf[rx_head] = rx_temp;
            rx_head = next_head;
        }

        HAL_UART_Receive_IT(&huart1, &rx_temp, 1);
    }
}

void Handle_Tab_Smart(void)
{
    cmd_buf[cmd_idx] = '\0';

    if (tab_cycle == -1)
    {
        strcpy(tab_orig, cmd_buf);
        tab_cycle = 0;
    }
    else
    {
        tab_cycle++;
    }

    const char **pool = main_cmds;
    char *last_sp = strrchr(tab_orig, ' ');
    const char *prefix = (last_sp != NULL) ? (last_sp + 1) : tab_orig;

    int sp_cnt = 0;
    for (int i = 0; tab_orig[i] != '\0'; i++)
    {
        if (tab_orig[i] == ' ')
        {
            sp_cnt++;
        }
    }

    if (strncasecmp(tab_orig, "spi read ", 9) == 0)
    {
        if ((sp_cnt == 2) && (cmd_idx > 0) && (tab_orig[cmd_idx - 1] == ' '))
        {
            pool = spi_targets;
        }
        else if ((sp_cnt == 3) && (cmd_idx > 0) && (tab_orig[cmd_idx - 1] == ' '))
        {
            pool = spi_ops;
        }
        else
        {
            pool = spi_targets;
        }
    }
    else if (strncasecmp(tab_orig, "read ", 5) == 0)
    {
        if ((sp_cnt == 1) && (cmd_idx > 0) && (tab_orig[cmd_idx - 1] == ' '))
        {
            pool = read_sub;
        }
        else if ((sp_cnt == 2) && (cmd_idx > 0) && (tab_orig[cmd_idx - 1] == ' '))
        {
            pool = s_sub;
        }
        else
        {
            pool = read_sub;
        }
    }
    else if (strncasecmp(tab_orig, "spi ", 4) == 0)
    {
        pool = spi_sub;
    }

    const char *matches[10];
    int count = 0;

    for (int i = 0; pool[i] != NULL; i++)
    {
        if (strncasecmp(pool[i], prefix, strlen(prefix)) == 0)
        {
            matches[count++] = pool[i];
        }
    }

    if (count > 0)
    {
        const char *res = matches[tab_cycle % count];

        if (last_sp != NULL)
        {
            int base = (int)(last_sp - tab_orig) + 1;
            strncpy(cmd_buf, tab_orig, (size_t)base);
            cmd_buf[base] = '\0';
            strcat(cmd_buf, res);
        }
        else
        {
            strcpy(cmd_buf, res);
        }

        cmd_idx = (int)strlen(cmd_buf);
        cursor_pos = cmd_idx;
        Refresh_Line();
    }
}

void Refresh_Line(void)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)"\r>                                         \r> ", 47, UART_TIMEOUT_MS);
    HAL_UART_Transmit(&huart1, (uint8_t *)cmd_buf, (uint16_t)cmd_idx, UART_TIMEOUT_MS);

    for (int i = 0; i < (cmd_idx - cursor_pos); i++)
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)"\b", 1, 10);
    }
}

HAL_StatusTypeDef MRAM_ReadID(uint8_t *id_buf)
{
    uint8_t tx[4] = {MRAM_RDID, 0x00, 0x00, 0x00};
    uint8_t rx[4] = {0};

    ADC_CS_Deselect();
    MRAM_CS_Select();

    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(tx), SPI_TIMEOUT_SHORT);

    MRAM_CS_Deselect();

    if (st != HAL_OK)
    {
        SPI_AbortAndRecover();
        return st;
    }

    id_buf[0] = rx[1];
    id_buf[1] = rx[2];
    id_buf[2] = rx[3];

    return HAL_OK;
}

HAL_StatusTypeDef ADC_ReadID(uint8_t *id_buf)
{
    uint8_t tx[2] = {ADC_GET_ID, 0x00};
    uint8_t rx[2] = {0};

    MRAM_CS_Deselect();
    ADC_CS_Select();

    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(tx), SPI_TIMEOUT_SHORT);

    ADC_CS_Deselect();

    if (st != HAL_OK)
    {
        SPI_AbortAndRecover();
        return st;
    }

    id_buf[0] = rx[1];

    return HAL_OK;
}

HAL_StatusTypeDef MRAM_ReadData(uint32_t addr, uint8_t *pData, uint16_t size)
{
    uint8_t cmd[4] =
    {
        MRAM_READ,
        (uint8_t)((addr >> 16) & 0xFF),
        (uint8_t)((addr >> 8) & 0xFF),
        (uint8_t)(addr & 0xFF)
    };

    ADC_CS_Deselect();
    MRAM_CS_Select();

    HAL_StatusTypeDef st = HAL_SPI_Transmit(&hspi1, cmd, sizeof(cmd), SPI_TIMEOUT_SHORT);
    if (st == HAL_OK)
    {
        st = HAL_SPI_Receive(&hspi1, pData, size, SPI_TIMEOUT_LONG);
    }

    MRAM_CS_Deselect();

    if (st != HAL_OK)
    {
        SPI_AbortAndRecover();
    }

    return st;
}

void MRAM_WriteData(uint32_t addr, uint8_t *pData, uint16_t size)
{
    uint8_t wren = MRAM_WREN;
    uint8_t cmd[4] =
    {
        MRAM_WRITE,
        (uint8_t)((addr >> 16) & 0xFF),
        (uint8_t)((addr >> 8) & 0xFF),
        (uint8_t)(addr & 0xFF)
    };

    ADC_CS_Deselect();

    MRAM_CS_Select();
    HAL_SPI_Transmit(&hspi1, &wren, 1, SPI_TIMEOUT_SHORT);
    MRAM_CS_Deselect();

    MRAM_CS_Select();
    HAL_SPI_Transmit(&hspi1, cmd, 4, SPI_TIMEOUT_SHORT);
    HAL_SPI_Transmit(&hspi1, pData, size, SPI_TIMEOUT_LONG);
    MRAM_CS_Deselect();
}

uint32_t MRAM_Verify_CRC(uint32_t length)
{
    uint8_t rb[128];
    uint32_t addr = 0;
    uint32_t f_crc = 0;

    __HAL_CRC_DR_RESET(&hcrc);

    for (uint32_t i = 0; i < length; i += 128)
    {
        if (MRAM_ReadData(addr, rb, 128) != HAL_OK)
        {
            break;
        }

        f_crc = HAL_CRC_Accumulate(&hcrc, (uint32_t *)rb, 32);
        addr += 128;
    }

    return f_crc;
}

void Run_XMODEM(void)
{
    HAL_UART_AbortReceive(&huart1);
    UART_Print("Waiting...\r\n");

    uint32_t s_tick = HAL_GetTick();
    uint8_t sc = 'C';
    uint8_t fs = 0;
    uint8_t exp = 1;
    uint32_t cur_a = 0;
    uint32_t rx_s = 0;

    calc_crc_receive = 0;
    __HAL_CRC_DR_RESET(&hcrc);

    while ((HAL_GetTick() - s_tick) < 30000U)
    {
        HAL_UART_Transmit(&huart1, &sc, 1, UART_TIMEOUT_MS);

        if ((HAL_UART_Receive(&huart1, &packet[0], 1, 1000) == HAL_OK) && (packet[0] == 0x01))
        {
            fs = 1;
            break;
        }
    }

    if (fs != 0U)
    {
        while (1)
        {
            if (packet[0] == 0x01)
            {
                if ((HAL_UART_Receive(&huart1, &packet[1], 132, 1000) == HAL_OK) && (packet[1] == exp))
                {
                    MRAM_WriteData(cur_a, &packet[3], 128);
                    calc_crc_receive = HAL_CRC_Accumulate(&hcrc, (uint32_t *)&packet[3], 32);

                    cur_a += 128;
                    rx_s += 128;
                    exp++;

                    {
                        uint8_t ack = 0x06;
                        HAL_UART_Transmit(&huart1, &ack, 1, UART_TIMEOUT_MS);
                    }
                }
            }
            else if (packet[0] == 0x04)
            {
                uint8_t ack = 0x06;
                HAL_UART_Transmit(&huart1, &ack, 1, UART_TIMEOUT_MS);

                calc_crc_readback = MRAM_Verify_CRC(rx_s);

                UART_Printf(
                    "\r\nReceive CRC  : 0x%08X\r\nMRAM Read CRC: 0x%08X\r\n",
                    (unsigned int)calc_crc_receive,
                    (unsigned int)calc_crc_readback);

                if (calc_crc_receive == calc_crc_readback)
                {
                    UART_Print("RESULT: MATCHED!\r\n");
                }
                else
                {
                    UART_Print("RESULT: MISMATCH!\r\n");
                }

                break;
            }

            if (HAL_UART_Receive(&huart1, &packet[0], 1, 5000) != HAL_OK)
            {
                break;
            }
        }
    }

    HAL_UART_Receive_IT(&huart1, &rx_temp, 1);
}

void Read_STM32_All(float *out_v)
{
    for (int i = 0; i < 4; i++)
    {
        out_v[i] = 0.0f;
    }

    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
        Report_HAL_Status("HAL_ADC_Start", HAL_ERROR);
        return;
    }

    for (int i = 0; i < 4; i++)
    {
        HAL_StatusTypeDef st = HAL_ADC_PollForConversion(&hadc1, ADC_TIMEOUT_MS);
        if (st != HAL_OK)
        {
            Report_HAL_Status("HAL_ADC_PollForConversion", st);
            break;
        }

        out_v[i] = ((float)HAL_ADC_GetValue(&hadc1) * ADC_VREF) / ADC_FULL_SCALE;
    }

    if (HAL_ADC_Stop(&hadc1) != HAL_OK)
    {
        Report_HAL_Status("HAL_ADC_Stop", HAL_ERROR);
    }
}

void Read_ADS8694_All(float *out_v)
{
    uint16_t c[5] = {ADS_MAN_CH0, ADS_MAN_CH1, ADS_MAN_CH2, ADS_MAN_CH3, ADS_NOP};
    uint8_t tx[4];
    uint8_t rx[4];

    for (int i = 0; i < 4; i++)
    {
        out_v[i] = 0.0f;
    }

    MRAM_CS_Deselect();

    for (int i = 0; i < 5; i++)
    {
        memset(tx, 0, sizeof(tx));
        memset(rx, 0, sizeof(rx));

        tx[0] = (uint8_t)((c[i] >> 8) & 0xFF);
        tx[1] = (uint8_t)(c[i] & 0xFF);

        ADC_CS_Select();
        HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 4, SPI_TIMEOUT_SHORT);
        ADC_CS_Deselect();

        if (st != HAL_OK)
        {
            SPI_AbortAndRecover();
            Report_HAL_Status("ADS8694 SPI", st);
            return;
        }

        if (i > 0)
        {
            uint32_t r = ((uint32_t)rx[0] << 24) |
                         ((uint32_t)rx[1] << 16) |
                         ((uint32_t)rx[2] << 8)  |
                         ((uint32_t)rx[3]);

            out_v[i - 1] = ((float)(r >> 14) * 20.48f / 262143.0f) - 10.24f;
        }
    }
}

void Run_MultiADC_Monitor(const char *dev, uint32_t ms, uint8_t cont)
{
    char m[128];
    float v[4];

    if (cont != 0U)
    {
        UART_Print("Monitoring (Ctrl+C to stop)...\r\n");
    }

    do
    {
        if (strcasecmp(dev, "stm32_adc") == 0)
        {
            Read_STM32_All(v);
            sprintf(m, "\rOA:%.3fV OB:%.3fV OC:%.3fV OD:%.3fV   ", v[0], v[1], v[2], v[3]);
        }
        else if (strcasecmp(dev, "ads8694") == 0)
        {
            Read_ADS8694_All(v);
            sprintf(m, "\rOUTA:%.3fV OUTB:%.3fV OUTC:%.3fV OUTD:%.3fV   ", v[0], v[1], v[2], v[3]);
        }
        else
        {
            UART_Print("Unknown read target. Use stm32_adc or ads8694.\r\n");
            return;
        }

        UART_Print(m);

        if (cont == 0U)
        {
            UART_Print("\r\n");
            break;
        }

        uint32_t t = HAL_GetTick();
        while ((HAL_GetTick() - t) < ms)
        {
            if (rx_head != rx_tail)
            {
                if (rx_ring_buf[rx_tail] == 0x03)
                {
                    rx_tail = (uint16_t)((rx_tail + 1U) % RX_RING_SIZE);
                    UART_Print("\r\nStop monitor.\r\n");
                    return;
                }

                rx_tail = (uint16_t)((rx_tail + 1U) % RX_RING_SIZE);
            }
        }
    } while (cont != 0U);
}

void Print_Help(void)
{
    char *h =
        "\r\n--- Command List ---\r\n"
        "  read [stm32_adc|ads8694] [s] [ms] : Monitor ADC Voltage\r\n"
        "  spi read [mram|adc] [id|0x...] [len]: Read ID or Data\r\n"
        "  xmodem | reset | help | clear\r\n";

    UART_Print(h);
}

void MRAM_CS_Select(void)
{
    HAL_GPIO_WritePin(MRAM_CS_GPIO_Port, MRAM_CS_Pin, GPIO_PIN_RESET);
}

void MRAM_CS_Deselect(void)
{
    HAL_GPIO_WritePin(MRAM_CS_GPIO_Port, MRAM_CS_Pin, GPIO_PIN_SET);
}

void ADC_CS_Select(void)
{
    HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_RESET);
}

void ADC_CS_Deselect(void)
{
    HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_SET);
}
/* USER CODE END 4 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  MPU_Config();
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_ICACHE_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_CRC_Init();
  MX_DAC1_Init();
  MX_ADC1_Init();

  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(MRAM_CS_GPIO_Port, MRAM_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_SET);
  ADC_ResetPulse();

  HAL_UART_Receive_IT(&huart1, &rx_temp, 1);

  UART_Print("\r\n========================================\r\n");
  UART_Print(" STM32H503KB ADC/SPI MONITOR BUILD V4.2 \r\n");
  UART_Print("========================================\r\n");
  UART_Print("Type ? for help.\r\n> ");

  while (1)
  {
      if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE))
      {
          __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF);
      }

      if (rx_head != rx_tail)
      {
          uint8_t byte = rx_ring_buf[rx_tail];
          rx_tail = (uint16_t)((rx_tail + 1U) % RX_RING_SIZE);

          if (byte == 0x09)
          {
              Handle_Tab_Smart();
              continue;
          }

          if (byte != 0x09)
          {
              tab_cycle = -1;
          }

          if (byte == 0x1B)
          {
              uart_state = STATE_ESC;
              continue;
          }

          if ((uart_state == STATE_ESC) && (byte == '['))
          {
              uart_state = STATE_BRACKET;
              continue;
          }

          if (uart_state == STATE_BRACKET)
          {
              if ((byte == 'A') && (hist_n > 0))
              {
                  if (hist_r == -1)
                  {
                      hist_r = (hist_w + HIST_MAX - 1) % HIST_MAX;
                  }
                  else if (hist_r != (hist_w - hist_n + HIST_MAX) % HIST_MAX)
                  {
                      hist_r = (hist_r + HIST_MAX - 1) % HIST_MAX;
                  }

                  strcpy(cmd_buf, cmd_history[hist_r]);
                  cmd_idx = (int)strlen(cmd_buf);
                  cursor_pos = cmd_idx;
                  Refresh_Line();
              }
              else if ((byte == 'D') && (cursor_pos > 0))
              {
                  cursor_pos--;
                  HAL_UART_Transmit(&huart1, (uint8_t *)"\b", 1, 10);
              }
              else if ((byte == 'C') && (cursor_pos < cmd_idx))
              {
                  HAL_UART_Transmit(&huart1, (uint8_t *)&cmd_buf[cursor_pos], 1, 10);
                  cursor_pos++;
              }

              uart_state = STATE_NORMAL;
              continue;
          }

          uart_state = STATE_NORMAL;

          if ((byte == '\r') || (byte == '\n'))
          {
              HAL_UART_Transmit(&huart1, (uint8_t *)"\r\n", 2, 10);
              cmd_buf[cmd_idx] = '\0';

              if (cmd_idx > 0)
              {
                  int prev = (hist_w + HIST_MAX - 1) % HIST_MAX;

                  if ((hist_n == 0) || (strcmp(cmd_buf, cmd_history[prev]) != 0))
                  {
                      strcpy(cmd_history[hist_w], cmd_buf);
                      hist_w = (hist_w + 1) % HIST_MAX;

                      if (hist_n < HIST_MAX)
                      {
                          hist_n++;
                      }
                  }

                  hist_r = -1;

                  if (strncasecmp(cmd_buf, "read ", 5) == 0)
                  {
                      char d[20] = {0};
                      char s_p[5] = {0};
                      uint32_t ms = 0;
                      int args = sscanf(cmd_buf + 5, "%19s %4s %lu", d, s_p, &ms);

                      if ((args == 3) && (strcasecmp(s_p, "s") == 0))
                      {
                          Run_MultiADC_Monitor(d, ms, 1);
                      }
                      else if (args >= 1)
                      {
                          Run_MultiADC_Monitor(d, 0, 0);
                      }
                  }
                  else if (strncasecmp(cmd_buf, "spi read ", 9) == 0)
                  {
                      char tar[10] = {0};
                      char op[20] = {0};
                      uint32_t addr = 0;
                      uint32_t len = 0;
                      int args = sscanf(cmd_buf + 9, "%9s %19s %lu", tar, op, &len);

                      if (args >= 2)
                      {
                          if (strcasecmp(op, "id") == 0)
                          {
                              if (strcasecmp(tar, "mram") == 0)
                              {
                                  uint8_t id[3] = {0};
                                  HAL_StatusTypeDef st = MRAM_ReadID(id);

                                  if (st == HAL_OK)
                                  {
                                      UART_Printf("MRAM ID: 0x%02X 0x%02X 0x%02X\r\n", id[0], id[1], id[2]);
                                  }
                                  else
                                  {
                                      Report_HAL_Status("MRAM_ReadID", st);
                                  }
                              }
                              else if (strcasecmp(tar, "adc") == 0)
                              {
                                  uint8_t id[1] = {0};
                                  HAL_StatusTypeDef st = ADC_ReadID(id);

                                  if (st == HAL_OK)
                                  {
                                      UART_Printf("ADC ID: 0x%02X\r\n", id[0]);
                                  }
                                  else
                                  {
                                      Report_HAL_Status("ADC_ReadID", st);
                                  }
                              }
                              else
                              {
                                  UART_Print("Unknown spi target. Use mram or adc.\r\n");
                              }
                          }
                          else if ((strcasecmp(tar, "mram") == 0) &&
                                   ((sscanf(op, "0x%lx", &addr) == 1) || (sscanf(op, "%lx", &addr) == 1)))
                          {
                              if (len == 0)
                              {
                                  len = 8;
                              }

                              if (len > 128)
                              {
                                  len = 128;
                              }

                              {
                                  uint8_t rb[128] = {0};
                                  HAL_StatusTypeDef st = MRAM_ReadData(addr, rb, (uint16_t)len);

                                  if (st == HAL_OK)
                                  {
                                      for (uint32_t i = 0; i < len; i++)
                                      {
                                          UART_Printf("%02X ", rb[i]);
                                      }
                                      UART_Print("\r\n");
                                  }
                                  else
                                  {
                                      Report_HAL_Status("MRAM_ReadData", st);
                                  }
                              }
                          }
                          else
                          {
                              UART_Print("Usage: spi read [mram|adc] [id|0xaddr] [len]\r\n");
                          }
                      }
                  }
                  else if (strcasecmp(cmd_buf, "xmodem") == 0)
                  {
                      Run_XMODEM();
                  }
                  else if ((strcasecmp(cmd_buf, "help") == 0) || (strcmp(cmd_buf, "?") == 0))
                  {
                      Print_Help();
                  }
                  else if (strcasecmp(cmd_buf, "reset") == 0)
                  {
                      NVIC_SystemReset();
                  }
                  else if (strcasecmp(cmd_buf, "clear") == 0)
                  {
                      UART_Print("\033[2J\033[H");
                  }
                  else
                  {
                      UART_Print("Unknown command. Type ? for help.\r\n");
                  }
              }

              cmd_idx = 0;
              cursor_pos = 0;
              HAL_UART_Transmit(&huart1, (uint8_t *)"> ", 2, UART_TIMEOUT_MS);
          }
          else if ((byte == 0x08) || (byte == 0x7F))
          {
              if (cursor_pos > 0)
              {
                  for (int i = cursor_pos - 1; i < cmd_idx - 1; i++)
                  {
                      cmd_buf[i] = cmd_buf[i + 1];
                  }

                  cmd_idx--;
                  cursor_pos--;
                  Refresh_Line();
              }
          }
          else if ((byte >= 32) && (byte <= 126))
          {
              if (cmd_idx < (CMD_BUF_LEN - 1))
              {
                  for (int i = cmd_idx; i > cursor_pos; i--)
                  {
                      cmd_buf[i] = cmd_buf[i - 1];
                  }

                  cmd_buf[cursor_pos] = (char)byte;
                  cmd_idx++;
                  cursor_pos++;
                  Refresh_Line();
              }
          }
      }
  }
  /* USER CODE END 2 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
  {
  }

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI |
                                     RCC_OSCILLATORTYPE_LSI |
                                     RCC_OSCILLATORTYPE_CSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV2;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.CSIState = RCC_CSI_ON;
  RCC_OscInitStruct.CSICalibrationValue = RCC_CSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_CSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 32;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 |
                                RCC_CLOCKTYPE_PCLK2 |
                                RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }

  __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_0);
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 4;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;

  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_14;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{
  hcrc.Instance = CRC;
  hcrc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_ENABLE;
  hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_ENABLE;
  hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_NONE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
  hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;

  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{
  DAC_ChannelConfTypeDef sConfig = {0};

  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_DISABLE;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_BOTH;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;

  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ICACHE Initialization Function
  * @param None
  * @retval None
  */
static void MX_ICACHE_Init(void)
{
  if (HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_ICACHE_Enable() != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x7;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  hspi1.Init.ReadyMasterManagement = SPI_RDY_MASTER_MANAGEMENT_INTERNALLY;
  hspi1.Init.ReadyPolarity = SPI_RDY_POLARITY_HIGH;

  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_UARTEx_EnableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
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

  if (HAL_UARTEx_EnableFifoMode(&huart2) != HAL_OK)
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

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(MRAM_CS_GPIO_Port, MRAM_CS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ADC_reset_GPIO_Port, ADC_reset_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = MRAM_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MRAM_CS_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = ADC_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ADC_CS_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = ADC_reset_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ADC_reset_GPIO_Port, &GPIO_InitStruct);
}

/* MPU Configuration */
void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  MPU_Attributes_InitTypeDef MPU_AttributesInit = {0};

  HAL_MPU_Disable();

  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x08FFF000;
  MPU_InitStruct.LimitAddress = 0x08FFFFFF;
  MPU_InitStruct.AttributesIndex = MPU_ATTRIBUTES_NUMBER0;
  MPU_InitStruct.AccessPermission = MPU_REGION_ALL_RO;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  MPU_AttributesInit.Number = MPU_ATTRIBUTES_NUMBER0;
  MPU_AttributesInit.Attributes = INNER_OUTER(MPU_NOT_CACHEABLE);

  HAL_MPU_ConfigMemoryAttributes(&MPU_AttributesInit);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */
