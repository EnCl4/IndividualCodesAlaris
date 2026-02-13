/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
 /* USER CODE END Header */

#include "main.h"
#include <string.h>
#include <stdio.h>

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* ===== RAW DMA BUFFER (must be here) ===== */


/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);

/* USER CODE BEGIN 0 */

/* ===== Start DMA reception ===== */
#define GPS_RX_BUF_SIZE 256

uint8_t gps_rx_dma[GPS_RX_BUF_SIZE];

/* ===================== UBX NAV-PVT STRUCT ===================== */
typedef struct __attribute__((packed))
{
    uint32_t iTOW;
    uint16_t year;
    uint8_t  month, day, hour, min, sec;
    uint8_t  valid;
    uint32_t tAcc;
    int32_t  nano;
    uint8_t  fixType;
    uint8_t  flags;
    uint8_t  flags2;
    uint8_t  numSV;
    int32_t  lon;
    int32_t  lat;
    int32_t  height;
    int32_t  hMSL;
    uint32_t hAcc;
    uint32_t vAcc;
    int32_t  velN;
    int32_t  velE;
    int32_t  velD;
    int32_t  gSpeed;
    int32_t  headMot;
    uint32_t sAcc;
    uint32_t headAcc;
    uint16_t pDOP;
    uint16_t flags3;
    int32_t  headVeh;
    int16_t  magDec;
    uint16_t magAcc;
} ubx_nav_pvt_t;

ubx_nav_pvt_t nav_pvt;
volatile uint8_t nav_pvt_valid = 0;

/* ===================== UBX PARSER ===================== */
typedef enum {
    UBX_SYNC1,
    UBX_SYNC2,
    UBX_CLASS,
    UBX_ID,
    UBX_LEN1,
    UBX_LEN2,
    UBX_PAYLOAD,
    UBX_CK_A,
    UBX_CK_B
} ubx_state_t;

ubx_state_t ubx_state = UBX_SYNC1;
uint8_t ubx_class, ubx_id;
uint16_t ubx_len, ubx_cnt;
uint8_t ubx_ck_a, ubx_ck_b;
uint8_t ubx_payload[128];

void UBX_ParseByte(uint8_t b)
{
    switch (ubx_state)
    {
        case UBX_SYNC1:
            if (b == 0xB5) ubx_state = UBX_SYNC2;
            break;

        case UBX_SYNC2:
            if (b == 0x62) {
                ubx_state = UBX_CLASS;
                ubx_ck_a = ubx_ck_b = 0;
            } else ubx_state = UBX_SYNC1;
            break;

        case UBX_CLASS:
            ubx_class = b;
            ubx_ck_a += b; ubx_ck_b += ubx_ck_a;
            ubx_state = UBX_ID;
            break;

        case UBX_ID:
            ubx_id = b;
            ubx_ck_a += b; ubx_ck_b += ubx_ck_a;
            ubx_state = UBX_LEN1;
            break;

        case UBX_LEN1:
            ubx_len = b;
            ubx_ck_a += b; ubx_ck_b += ubx_ck_a;
            ubx_state = UBX_LEN2;
            break;

        case UBX_LEN2:
            ubx_len |= (b << 8);
            ubx_ck_a += b; ubx_ck_b += ubx_ck_a;
            ubx_cnt = 0;
            ubx_state = UBX_PAYLOAD;
            break;

        case UBX_PAYLOAD:
            ubx_payload[ubx_cnt++] = b;
            ubx_ck_a += b; ubx_ck_b += ubx_ck_a;
            if (ubx_cnt >= ubx_len)
                ubx_state = UBX_CK_A;
            break;

        case UBX_CK_A:
            if (b == ubx_ck_a) ubx_state = UBX_CK_B;
            else ubx_state = UBX_SYNC1;
            break;

        case UBX_CK_B:
            if (b == ubx_ck_b)
            {
                printf("\r\nUBX MSG: CLASS=%02X ID=%02X LEN=%d\r\n",
                       ubx_class, ubx_id, ubx_len);

                if (ubx_class == 0x01 &&
                    ubx_id    == 0x07 &&
                    ubx_len   == sizeof(ubx_nav_pvt_t))
                {
                    memcpy(&nav_pvt, ubx_payload, sizeof(nav_pvt));
                    nav_pvt_valid = 1;
                }
            }
            ubx_state = UBX_SYNC1;
            break;
    }
}

/* ===================== DMA PROCESS ===================== */
static inline uint16_t GPS_DMA_Head(void)
{
    return GPS_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx);
}

void GPS_Process(void)
{
    static uint16_t tail = 0;
    uint16_t head = GPS_DMA_Head();

    while (tail != head)
    {
        uint8_t b = gps_rx_dma[tail];
        tail = (tail + 1) % GPS_RX_BUF_SIZE;

        /* TEMP DEBUG: print every byte */
        printf("%02X ", b);

        UBX_ParseByte(b);
    }
}
/* ===================== PRINTF REDIRECT ===================== */
int _write(int fd, char *buf, int len)
{
    if (fd == 1)
        HAL_UART_Transmit(&huart1, (uint8_t*)buf, len, HAL_MAX_DELAY);
    return len;
}

/* ===================== MAIN ===================== */
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();

    /* Start GPS DMA */
    HAL_UART_Receive_DMA(&huart2, gps_rx_dma, GPS_RX_BUF_SIZE);

    printf("GPS UBX NAV-PVT parser started\r\n");

    while (1)
    {
        GPS_Process();

        if (nav_pvt_valid)
        {
            nav_pvt_valid = 0;

            float lat = nav_pvt.lat / 1e7f;
            float lon = nav_pvt.lon / 1e7f;
            float alt = nav_pvt.hMSL / 1000.0f;
            float spd = nav_pvt.gSpeed / 1000.0f;

            /* PLOT FRIENDLY OUTPUT */
            printf("LAT:%f,LON:%f,ALT:%f,SPD:%f,FIX:%d,SV:%d\r\n",
                   lat, lon, alt, spd,
                   nav_pvt.fixType,
                   nav_pvt.numSV);
        }
        printf("\n");
    }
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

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
