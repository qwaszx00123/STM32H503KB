/*
 * TRACE VERSION
 * Purpose:
 * 1. Keep original command flow as much as possible
 * 2. Add breadcrumb prints before/after critical calls
 * 3. Avoid float formatting
 * 4. Help identify exact hang point
 */

#include "main.h"
#include <string.h>
#include <stdio.h>
#include <strings.h>

ADC_HandleTypeDef hadc1;
CRC_HandleTypeDef hcrc;
DAC_HandleTypeDef hdac1;
SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

typedef enum { STATE_NORMAL, STATE_ESC, STATE_BRACKET } UART_State_t;

#define MRAM_RDID   0x9F
#define ADC_GET_ID  0x10
#define ADS_MAN_CH0 0xC000
#define ADS_MAN_CH1 0xC400
#define ADS_MAN_CH2 0xC800
#define ADS_MAN_CH3 0xCC00
#define ADS_NOP     0x0000

#define HIST_MAX 15
#define HIST_LEN 64
#define RX_RING_SIZE 256

char cmd_history[HIST_MAX][HIST_LEN];
int hist_w = 0, hist_r = -1, hist_n = 0;
char cmd_buf[64], tab_orig[64];
int cmd_idx = 0, cursor_pos = 0, tab_cycle = -1;
uint8_t rx_ring_buf[RX_RING_SIZE];
volatile uint16_t rx_head = 0, rx_tail = 0;
uint8_t rx_temp;
UART_State_t uart_state = STATE_NORMAL;

const char* main_cmds[] = {"spi", "xmodem", "read", "reset", "help", "clear", NULL};
const char* spi_sub[] = {"read", NULL};
const char* spi_targets[] = {"mram", "adc", NULL};
const char* spi_ops[] = {"id", "0x", NULL};
const char* read_sub[] = {"stm32_adc", "ads8694", NULL};
const char* s_sub[] = {"s", NULL};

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

static void U(const char *s) { HAL_UART_Transmit(&huart1, (uint8_t*)s, strlen(s), 100); }
static void MRAM_CS_Select(void)   { HAL_GPIO_WritePin(MRAM_CS_GPIO_Port, MRAM_CS_Pin, GPIO_PIN_RESET); }
static void MRAM_CS_Deselect(void) { HAL_GPIO_WritePin(MRAM_CS_GPIO_Port, MRAM_CS_Pin, GPIO_PIN_SET); }
static void ADC_CS_Select(void)    { HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_RESET); }
static void ADC_CS_Deselect(void)  { HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_SET); }

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        uint16_t n_head = (uint16_t)((rx_head + 1) % RX_RING_SIZE);
        if (n_head != rx_tail) { rx_ring_buf[rx_head] = rx_temp; rx_head = n_head; }
        HAL_UART_Receive_IT(&huart1, &rx_temp, 1);
    }
}

void Refresh_Line(void) {
    HAL_UART_Transmit(&huart1, (uint8_t*)"\r>                                         \r> ", 47, 100);
    HAL_UART_Transmit(&huart1, (uint8_t*)cmd_buf, cmd_idx, 100);
    for (int i = 0; i < (cmd_idx - cursor_pos); i++) HAL_UART_Transmit(&huart1, (uint8_t*)"\b", 1, 10);
}

void Handle_Tab_Smart(void) {
    cmd_buf[cmd_idx] = '\0';
    if (tab_cycle == -1) { strcpy(tab_orig, cmd_buf); tab_cycle = 0; }
    else tab_cycle++;
    const char** pool = main_cmds;
    char *last_sp = strrchr(tab_orig, ' ');
    const char* prefix = (last_sp) ? last_sp + 1 : tab_orig;
    int sp_cnt = 0; for(int i = 0; tab_orig[i]; i++) if(tab_orig[i] == ' ') sp_cnt++;

    if (strncasecmp(tab_orig, "spi read ", 9) == 0) {
        if (sp_cnt == 2 && cmd_idx > 0 && tab_orig[cmd_idx - 1] == ' ') pool = spi_targets;
        else if (sp_cnt == 3 && cmd_idx > 0 && tab_orig[cmd_idx - 1] == ' ') pool = spi_ops;
        else pool = spi_targets;
    } else if (strncasecmp(tab_orig, "read ", 5) == 0) {
        if (sp_cnt == 1 && cmd_idx > 0 && tab_orig[cmd_idx - 1] == ' ') pool = read_sub;
        else if (sp_cnt == 2 && cmd_idx > 0 && tab_orig[cmd_idx - 1] == ' ') pool = s_sub;
        else pool = read_sub;
    } else if (strncasecmp(tab_orig, "spi ", 4) == 0) {
        pool = spi_sub;
    }

    const char* matches[10]; int count = 0;
    for (int i = 0; pool[i] != NULL; i++) if (strncasecmp(pool[i], prefix, strlen(prefix)) == 0) matches[count++] = pool[i];
    if (count > 0) {
        const char* res = matches[tab_cycle % count];
        if (last_sp) {
            int base = last_sp - tab_orig + 1;
            strncpy(cmd_buf, tab_orig, base);
            cmd_buf[base] = '\0';
            strcat(cmd_buf, res);
        } else strcpy(cmd_buf, res);
        cmd_idx = cursor_pos = strlen(cmd_buf);
        Refresh_Line();
    }
}

static HAL_StatusTypeDef Trace_MRAM_ReadID(uint8_t *id_buf) {
    uint8_t cmd = MRAM_RDID;
    U("[T] MRAM id enter\r\n");
    ADC_CS_Deselect();
    MRAM_CS_Select();
    U("[T] MRAM cs low\r\n");
    HAL_StatusTypeDef st = HAL_SPI_Transmit(&hspi1, &cmd, 1, 10);
    U("[T] MRAM tx ret\r\n");
    if (st == HAL_OK) {
        st = HAL_SPI_Receive(&hspi1, id_buf, 3, 10);
        U("[T] MRAM rx ret\r\n");
    }
    MRAM_CS_Deselect();
    U("[T] MRAM cs high\r\n");
    return st;
}

static HAL_StatusTypeDef Trace_STM32_ADC(uint32_t *raw) {
    U("[T] ADC enter\r\n");
    HAL_StatusTypeDef st = HAL_ADC_Start(&hadc1);
    U("[T] ADC start ret\r\n");
    if (st != HAL_OK) return st;
    for (int i = 0; i < 4; i++) {
        st = HAL_ADC_PollForConversion(&hadc1, 20);
        U("[T] ADC poll ret\r\n");
        if (st != HAL_OK) break;
        raw[i] = HAL_ADC_GetValue(&hadc1);
        U("[T] ADC get ret\r\n");
    }
    HAL_ADC_Stop(&hadc1);
    U("[T] ADC stop ret\r\n");
    return st;
}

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

  HAL_GPIO_WritePin(MRAM_CS_GPIO_Port, MRAM_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_SET);
  HAL_UART_Receive_IT(&huart1, &rx_temp, 1);

  U("\r\n========================================\r\n");
  U(" STM32H503KB TRACE BUILD V13_50_00      \r\n");
  U("========================================\r\n");
  U("Type ? for help.\r\n> ");

  while (1) {
      if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE)) __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_OREF);
      if (rx_head != rx_tail) {
          uint8_t byte = rx_ring_buf[rx_tail];
          rx_tail = (uint16_t)((rx_tail + 1) % RX_RING_SIZE);
          if (byte == 0x09) { Handle_Tab_Smart(); continue; }
          if (byte != 0x09) tab_cycle = -1;
          if (byte == 0x1B) { uart_state = STATE_ESC; continue; }
          if (uart_state == STATE_ESC && byte == '[') { uart_state = STATE_BRACKET; continue; }
          if (uart_state == STATE_BRACKET) {
              if (byte == 'A' && hist_n > 0) {
                  if (hist_r == -1) hist_r = (hist_w + HIST_MAX - 1) % HIST_MAX;
                  else if (hist_r != (hist_w - hist_n + HIST_MAX) % HIST_MAX) hist_r = (hist_r + HIST_MAX - 1) % HIST_MAX;
                  strcpy(cmd_buf, cmd_history[hist_r]); cmd_idx = cursor_pos = strlen(cmd_buf); Refresh_Line();
              } else if (byte == 'D' && cursor_pos > 0) {
                  cursor_pos--; HAL_UART_Transmit(&huart1, (uint8_t*)"\b", 1, 10);
              } else if (byte == 'C' && cursor_pos < cmd_idx) {
                  HAL_UART_Transmit(&huart1, (uint8_t*)&cmd_buf[cursor_pos], 1, 10); cursor_pos++;
              }
              uart_state = STATE_NORMAL; continue;
          }
          uart_state = STATE_NORMAL;

          if (byte == '\r' || byte == '\n') {
              HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 10);
              cmd_buf[cmd_idx] = '\0';
              if (cmd_idx > 0) {
                  int prev = (hist_w + HIST_MAX - 1) % HIST_MAX;
                  if (hist_n == 0 || strcmp(cmd_buf, cmd_history[prev]) != 0) {
                      strcpy(cmd_history[hist_w], cmd_buf); hist_w = (hist_w + 1) % HIST_MAX; if (hist_n < HIST_MAX) hist_n++;
                  }
                  hist_r = -1;

                  if (strcasecmp(cmd_buf, "spi read mram id") == 0) {
                      uint8_t id[3] = {0};
                      char msg[64];
                      U("[T] CMD spi read mram id\r\n");
                      HAL_StatusTypeDef st = Trace_MRAM_ReadID(id);
                      if (st == HAL_OK) {
                          sprintf(msg, "MRAM ID: 0x%02X 0x%02X 0x%02X\r\n", id[0], id[1], id[2]);
                          U(msg);
                      } else {
                          U("[T] MRAM status fail\r\n");
                      }
                  } else if (strcasecmp(cmd_buf, "read stm32_adc") == 0) {
                      uint32_t raw[4] = {0};
                      char msg[96];
                      U("[T] CMD read stm32_adc\r\n");
                      HAL_StatusTypeDef st = Trace_STM32_ADC(raw);
                      if (st == HAL_OK) {
                          sprintf(msg, "OA:%lu OB:%lu OC:%lu OD:%lu\r\n",
                                  (unsigned long)raw[0], (unsigned long)raw[1],
                                  (unsigned long)raw[2], (unsigned long)raw[3]);
                          U(msg);
                      } else {
                          U("[T] ADC status fail\r\n");
                      }
                  } else if (strcasecmp(cmd_buf, "help") == 0 || strcmp(cmd_buf, "?") == 0) {
                      U("trace build: only focused on spi read mram id / read stm32_adc\r\n");
                  } else if (strcasecmp(cmd_buf, "reset") == 0) {
                      NVIC_SystemReset();
                  } else if (strcasecmp(cmd_buf, "clear") == 0) {
                      U("\033[2J\033[H");
                  } else {
                      U("Unknown command in trace build\r\n");
                  }
              }
              cmd_idx = cursor_pos = 0;
              U("> ");
          } else if (byte == 0x08 || byte == 0x7F) {
              if (cursor_pos > 0) {
                  for (int i = cursor_pos - 1; i < cmd_idx - 1; i++) cmd_buf[i] = cmd_buf[i+1];
                  cmd_idx--; cursor_pos--; Refresh_Line();
              }
          } else if (byte >= 32 && byte <= 126) {
              if (cmd_idx < 63) {
                  for (int i = cmd_idx; i > cursor_pos; i--) cmd_buf[i] = cmd_buf[i-1];
                  cmd_buf[cursor_pos] = byte; cmd_idx++; cursor_pos++; Refresh_Line();
              }
          }
      }
  }
}

/* --- Cube generated init functions kept same style --- */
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
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
  sConfig.Channel = ADC_CHANNEL_1; sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
  sConfig.Channel = ADC_CHANNEL_14; sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
  sConfig.Channel = ADC_CHANNEL_15; sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) Error_Handler();
}

static void MX_CRC_Init(void)
{
  hcrc.Instance = CRC;
  hcrc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_ENABLE;
  hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_ENABLE;
  hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_NONE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
  hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;
  if (HAL_CRC_Init(&hcrc) != HAL_OK) Error_Handler();
}

static void MX_DAC1_Init(void)
{
  DAC_ChannelConfTypeDef sConfig = {0};
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK) Error_Handler();
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_DISABLE;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_BOTH;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK) Error_Handler();
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_2) != HAL_OK) Error_Handler();
}

static void MX_ICACHE_Init(void)
{
  if (HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY) != HAL_OK) Error_Handler();
  if (HAL_ICACHE_Enable() != HAL_OK) Error_Handler();
}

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
  if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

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
  if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) Error_Handler();
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) Error_Handler();
  if (HAL_UARTEx_EnableFifoMode(&huart1) != HAL_OK) Error_Handler();
}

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
  if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK) Error_Handler();
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK) Error_Handler();
  if (HAL_UARTEx_EnableFifoMode(&huart2) != HAL_OK) Error_Handler();
}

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

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}

void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
