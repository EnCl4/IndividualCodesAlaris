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
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#define RX_BUFFER_SIZE 128

volatile uint8_t uart_rx_flag;


//uint8_t tx_buffer[] = "\r\nRunning Code\r\n";
uint8_t rx_buffer[RX_BUFFER_SIZE];
uint16_t rx_old_pos = 0;

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

//static const uint8_t configUBX[]={0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00, 0x00, 0xC2, 0x01, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0xBA, 0x52};
//
//static const uint8_t configUBXBaud[]={0xB5, 0x62, 0x06, 0x00, 0x01, 0x00, 0x01, 0x08, 0x22};
//
//static const uint8_t setRateTo5hz[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00, 0xDE, 0x6A};
//
//static const uint8_t configUBXSave[]={0xB5, 0x62, 0x06, 0x09, 0x0D, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x1D, 0xAB};
//
//static const uint8_t setNMEA410[]={0xB5,0x62,0x06,0x17,0x14,0x00,0x00,0x41,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x75,0x57};
//
//static const uint8_t disable_GNGLL[] = {
//    0xB5, 0x62,
//    0x06, 0x01,     // CFG-MSG
//    0x03, 0x00,     // payload length
//    0xF0, 0x01,     // NMEA-GLL
//    0x00,           // rate = 0
//    0xFB, 0x11
//};
//
//static const uint8_t disable_GLGSV[] = {
//    0xB5, 0x62,
//    0x06, 0x01,     // CFG-MSG
//    0x03, 0x00,     // payload length
//    0xF0, 0x03,     // NMEA-GSV
//    0x00,           // rate = 0 (disable)
//    0xFD, 0x15      // checksum
//};
//
//static const uint8_t disable_GNRMC[] = {
//    0xB5, 0x62,
//    0x06, 0x01,     // CFG-MSG
//    0x03, 0x00,
//    0xF0, 0x04,     // NMEA-RMC
//    0x00,
//    0xFE, 0x17
//};

//static const uint8_t enable_UBX_NAV_PVT[] = {
//    0xB5,0x62,
//    0x06,0x01,
//    0x03,0x00,
//    0x01,0x07,   // NAV-PVT
//    0x01,        // rate = 1
//    0x13,0x51
//};


void print_ubx_hex(uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        printf("%02X ", buf[i]);
    }
    printf("\r\n ");
}

static const uint8_t enable_GxGGA[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x28};
static const uint8_t disable_GxGGA[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x23};
static const uint8_t enable_GxGLL[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x2F};
static const uint8_t disable_GxGLL[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2A};
static const uint8_t enable_GxGSA[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x02, 0x36};
static const uint8_t disable_GxGSA[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x31};
static const uint8_t enable_GxGSV[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x03, 0x3D};
static const uint8_t disable_GxGSV[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x38};
static const uint8_t enable_GxRMC[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x04, 0x44};
static const uint8_t disable_GxRMC[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x3F};
static const uint8_t enable_GxVTG[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x05, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x05, 0x4B};
static const uint8_t disable_GxVTG[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x46};
static const uint8_t enable_Nav_PTV[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x01, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x18, 0xE1};
static const uint8_t disable_Nav_PTV[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x01, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x17, 0xDC};
static const uint8_t save_CFG[] = {0xB5, 0x62, 0x06, 0x09, 0x0D, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x17, 0x31, 0xBF};
static const uint8_t Hz5_rate[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00, 0xDE, 0x6A};
static const uint8_t full_power[] = {0xB5, 0x62, 0x06, 0x86, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x94, 0x5A};
static const uint8_t NAV5_pedestrian[] = {0xB5, 0x62, 0x06, 0x24, 0x24, 0x00, 0xFF, 0xFF, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00, 0x05, 0x00, 0xFA, 0x00, 0xFA, 0x00, 0x64, 0x00, 0x5E, 0x01, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x81, 0xA2};
static const uint8_t rateUCT_10Hz[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0x64, 0x00, 0x01, 0x00, 0x00, 0x00, 0x79, 0x10};
static const uint8_t rateGPS_10Hz[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0x64, 0x00, 0x01, 0x00, 0x01, 0x00, 0x7A, 0x12};
static const uint8_t rateGLO_10Hz[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0x64, 0x00, 0x01, 0x00, 0x02, 0x00, 0x7B, 0x14};
static const uint8_t rateGAL_10Hz[] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0x64, 0x00, 0x01, 0x00, 0x04, 0x00, 0x7D, 0x18};
static const uint8_t GNSS_config[] = {0xB5, 0x62, 0x06, 0x3E, 0x3C, 0x00, 0x00, 0x00, 0x20, 0x07, 0x00, 0x08, 0x10, 0x00, 0x01, 0x00, 0x01, 0x01, 0x01, 0x01, 0x03, 0x00, 0x01, 0x00, 0x01, 0x01, 0x02, 0x04, 0x08, 0x00, 0x01, 0x00, 0x01, 0x01, 0x03, 0x04, 0x10, 0x00, 0x00, 0x00, 0x01, 0x01, 0x04, 0x00, 0x08, 0x00, 0x01, 0x00, 0x01, 0x01, 0x05, 0x00, 0x03, 0x00, 0x01, 0x00, 0x01, 0x01, 0x06, 0x08, 0x0E, 0x00, 0x01, 0x00, 0x01, 0x01, 0x2D, 0x45};
//static const uint8_t boutrate9600[] = {};
void configNEOM8N(const uint8_t *comando, uint16_t tamanho)
{
    for (int i = 0; i < 3; i++)
    {
        HAL_UART_Transmit(&huart2, (uint8_t *)comando, tamanho, HAL_MAX_DELAY);
        HAL_Delay(3);
    }
}

static void configurarGPS(void){
	configNEOM8N(disable_GxGGA, sizeof(disable_GxGGA));
	configNEOM8N(disable_GxGLL, sizeof(disable_GxGLL));
	configNEOM8N(disable_GxGSA, sizeof(disable_GxGSA));
	configNEOM8N(disable_GxGSV, sizeof(disable_GxGSV));
	configNEOM8N(disable_GxRMC, sizeof(disable_GxRMC));
	configNEOM8N(disable_GxVTG, sizeof(disable_GxVTG));
	configNEOM8N(enable_Nav_PTV, sizeof(enable_Nav_PTV));
	configNEOM8N(full_power, sizeof(full_power));
	configNEOM8N(NAV5_pedestrian, sizeof(NAV5_pedestrian));
	configNEOM8N(rateUCT_10Hz, sizeof(rateUCT_10Hz));
	configNEOM8N(rateGPS_10Hz, sizeof(rateGPS_10Hz));
	configNEOM8N(rateGLO_10Hz, sizeof(rateGLO_10Hz));
	configNEOM8N(rateGAL_10Hz, sizeof(rateGAL_10Hz));
	configNEOM8N(GNSS_config, sizeof(GNSS_config));

	//AINDA TA FALTANDO TROCAR O BOUTRATE

	configNEOM8N(save_CFG, sizeof(save_CFG));
}

typedef struct {
	unsigned short int	year;
	unsigned char   month;
	unsigned char   day;
	unsigned char   hour;
	unsigned char 	min;
	unsigned char 	sec;
	unsigned char   valid; 	 	/* Validity flags */
	unsigned long 	tAcc;		/* GPS time of week of the navigation epoch. */
	signed   long  	nano;		/* Fraction of second, range -1e9 .. 1e9 (UTC) */
	unsigned char   fixType;		/* GNSSfix Type: 0: no fix ; 1: dead reckoning only 2: 2D-fix
												 3: 3D-fix   4: GNSS + dead reckoning combined
												 5: time only fix */
	unsigned char 	flags;		/* Fix status flags (see graphic below) */
	unsigned char	flags2;		/* Additional flags (see graphic below) */
	unsigned char	numSV;		/* Number of satellites used in Nav Solution */
	signed long		lon;			/* Longitude */
	signed long		lat;			/* Latitude (deg) */
	signed long		height;		/* Height above ellipsoid */
	signed long		hMSL;		/* Height above mean sea level */
	signed long		hAcc;		/* Horizontal accuracy estimate */
	unsigned long	vAcc;		/* Vertical accuracy estimate */
	signed long		velN;		/* NED north velocity */
	signed long		velE;		/* NED east velocity */
	signed long		velD;	 	/* NED down velocity */
	signed long 		gSpeed;		/* Ground Speed (2-D) */
	signed long		headMot;		/* Heading of motion (2-D) */
	unsigned long	sAcc;		/* Speed accuracy estimate */
	unsigned long 	headAcc;		/* Heading accuracy estimate (both motion and vehicle) */
	unsigned short	pDOP;		/* Position DOP */
/*  unsigned char	reserved;*/ /* Byte offset 78 is reserved, this is only here to indicate it */
	signed long		headVeh;		/* Heading of vehicle (2-D) */
	signed short		magDec;		/* Magnetic declination */
	unsigned short	magAcc;		/* Magnetic declination accuracy */

}gpsData;

bool parsePTV(uint8_t *buffer, uint16_t len, gpsData * data){

	if (len != 100)
	    {
	        return false;
	    }
//	if (buffer[0] != 0xB5 || buffer[1] != 0x62)
//	        return false;
	unsigned short int offset = 4; // B5 62 (HEADER) 01 (Class) 07 (ID)
	data->year = ((uint16_t)buffer[9] << 8 ) | ((uint16_t)buffer[8]) ;
	data->month = (uint16_t)buffer[6 + offset];
	data->day = (uint16_t)buffer[7 + offset];
	data->hour	 =  (uint16_t)buffer[8 + offset] ;
	data->min	 =  (uint16_t)buffer[9 + offset] ;
	data->sec	 =  (uint16_t)buffer[10 + offset];
	return true;
};

//static const uint8_t getPVTData[] =       {0xB5,0x62,0x01,0x07,0x00,0x00,0x08,0x19};

gpsData gps;

uint16_t dma_last_pos = 0;

void UART_ProcessDMA(void)
{
    uint16_t dma_pos = RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx);

    while (dma_last_pos != dma_pos)
    {
        uint8_t byte = rx_buffer[dma_last_pos];
        dma_last_pos = (dma_last_pos + 1) % RX_BUFFER_SIZE;

        UBX_ParseByte(byte);
    }
}

typedef enum {
    UBX_SYNC1,
    UBX_SYNC2,
    UBX_CLASS,
    UBX_ID,
    UBX_LEN1,
    UBX_LEN2,
    UBX_PAYLOAD,
    UBX_CKA,
    UBX_CKB
} UBX_State;

UBX_State ubx_state = UBX_SYNC1;

uint8_t  ubx_class, ubx_id;
uint16_t ubx_len, ubx_count;
uint8_t  ubx_payload[100];
uint8_t  ck_a, ck_b;

void ubx_checksum(uint8_t b)
{
    ck_a += b;
    ck_b += ck_a;
}

void UBX_ParseByte(uint8_t b)
{
    switch (ubx_state)
    {
    case UBX_SYNC1:
        if (b == 0xB5) ubx_state = UBX_SYNC2;
        break;

    case UBX_SYNC2:
        if (b == 0x62) ubx_state = UBX_CLASS;
        else ubx_state = UBX_SYNC1;
        break;

    case UBX_CLASS:
        ubx_class = b;
        ck_a = ck_b = 0;
        ubx_checksum(b);
        ubx_state = UBX_ID;
        break;

    case UBX_ID:
        ubx_id = b;
        ubx_checksum(b);
        ubx_state = UBX_LEN1;
        break;

    case UBX_LEN1:
        ubx_len = b;
        ubx_checksum(b);
        ubx_state = UBX_LEN2;
        break;

    case UBX_LEN2:
        ubx_len |= (uint16_t)b << 8;
        ubx_checksum(b);

        if (ubx_len > sizeof(ubx_payload))
        {
            ubx_state = UBX_SYNC1;
        }
        else
        {
            ubx_count = 0;
            ubx_state = UBX_PAYLOAD;
        }
        break;

    case UBX_PAYLOAD:
        ubx_payload[ubx_count++] = b;
        ubx_checksum(b);

        if (ubx_count >= ubx_len)
            ubx_state = UBX_CKA;
        break;

    case UBX_CKA:
        if (b == ck_a) ubx_state = UBX_CKB;
        else ubx_state = UBX_SYNC1;
        break;

    case UBX_CKB:
        if (b == ck_b)
        {
            UBX_HandleMessage(ubx_class, ubx_id, ubx_payload, ubx_len);
        }
        ubx_state = UBX_SYNC1;
        break;
    }
}
bool printar = 0;
void UBX_HandleMessage(uint8_t cls, uint8_t id,
                       uint8_t *payload, uint16_t len)
{
    if (cls == 0x01 && id == 0x07 && len >= 12)
    {
        gps.year  = payload[4] | (payload[5] << 8);
        gps.month = payload[6];
        gps.day   = payload[7];
        gps.hour = payload[8];
        gps.min = payload[9];
        gps.sec = payload[10];

//        gps.validDate 		=  payload[11] 	    & 0b00000001;
//        gps.validTime 		= (payload[11] >> 1) & 0b00000001;
//        gps.fullyResolved	= (payload[11] >> 2) & 0b00000001;
//        gps.validMag		= (payload[11] >> 3) & 0b00000001;

        gps.tAcc    = (payload[15] << 24) | (payload[14] << 16) | (payload [13] << 8) | payload[12] ;
        gps.nano	  = (payload[19] << 24) | (payload[18] << 16) | (payload [17] << 8) | payload[16] ;
        gps.fixType =  payload[20] ;

            /* Handle the 'flags' in byte 21 */
//        gps.gnssFixOK		=  payload[21] 	    & 0b00000001;
//        gps.diffSoln		= (payload[21] >> 1) & 0b00000001;
//        gps.psmState		= (payload[21] >> 2) & 0b00000111;
//        gps.headVehValid  = (payload[21] >> 5) & 0b00000001;
//        gps.carrSoln		= (payload[21] >> 6) & 0b00000011;
//
//            /* Handle the 'flags' in byte 22 */
//        gps.confirmedAvai = (payload[22] >> 5) & 0b00000001;
//        gps.confirmedDate = (payload[22] >> 6) & 0b00000001;
//        gps.confirmedTime = (payload[22] >> 7) & 0b00000001;

        gps.numSV 	  =  payload[23];

        gps.lon	  = (payload[27] << 24) | (payload[26] << 16) | (payload [25] << 8) | payload[24] ;
        gps.lat	  = (payload[31] << 24) | (payload[30] << 16) | (payload [29] << 8) | payload[28] ;
        gps.height  = (payload[35] << 24) | (payload[34] << 16) | (payload [33] << 8) | payload[32] ;
        gps.hMSL    = (payload[39] << 24) | (payload[38] << 16) | (payload [37] << 8) | payload[36] ;
        gps.hAcc    = (payload[43] << 24) | (payload[42] << 16) | (payload [41] << 8) | payload[40] ;
        gps.vAcc    = (payload[47] << 24) | (payload[46] << 16) | (payload [45] << 8) | payload[44] ;
        gps.velN    = (payload[51] << 24) | (payload[50] << 16) | (payload [49] << 8) | payload[48] ;
        gps.velE    = (payload[55] << 24) | (payload[54] << 16) | (payload [53] << 8) | payload[52] ;
        gps.velD    = (payload[59] << 24) | (payload[58] << 16) | (payload [57] << 8) | payload[56] ;
        gps.gSpeed  = (payload[63] << 24) | (payload[62] << 16) | (payload [61] << 8) | payload[60] ;
        gps.headMot = (payload[67] << 24) | (payload[66] << 16) | (payload [65] << 8) | payload[64] ;
        gps.sAcc    = (payload[71] << 24) | (payload[70] << 16) | (payload [69] << 8) | payload[68] ;
        gps.headAcc = (payload[75] << 24) | (payload[74] << 16) | (payload [73] << 8) | payload[72] ;
        printar = 1;
    }
    else printar = 0;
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(1000);

  int loops = 0;


  configurarGPS();
//  HAL_UART_Transmit(&huart2, configUBX, sizeof(configUBX), HAL_MAX_DELAY);
//  		  HAL_Delay(2);
//  		  HAL_UART_Transmit(&huart2, disable_GNGLL, sizeof(disable_GNGLL), HAL_MAX_DELAY);
//  		  HAL_Delay(2);
//  		  HAL_UART_Transmit(&huart2, disable_GNRMC, sizeof(disable_GNRMC), HAL_MAX_DELAY);
//  		  HAL_Delay(2);
//  		  HAL_UART_Transmit(&huart2, disable_GLGSV, sizeof(disable_GLGSV), HAL_MAX_DELAY);
//  		  HAL_Delay(2);
//  		  HAL_UART_Transmit(&huart2, setRateTo5hz, sizeof(setRateTo5hz), HAL_MAX_DELAY);
//  		  HAL_Delay(2);
//  		  //HAL_UART_Transmit(&huart2, setNMEA410, sizeof(setNMEA410), HAL_MAX_DELAY);
//  		  HAL_Delay(2);
//  		  HAL_UART_Transmit(&huart2, enable_GPGGA, sizeof(enable_GPGGA), HAL_MAX_DELAY);
//  		  HAL_Delay(2);
//  		  HAL_UART_Transmit(&huart2, configUBXSave, sizeof(configUBXSave), HAL_MAX_DELAY);
//  	  	  HAL_UART_Transmit(&huart2, disable_GPGGA, sizeof(disable_GPGGA), HAL_MAX_DELAY);
  HAL_Delay(2);
  HAL_UART_Receive_DMA(&huart2, rx_buffer, sizeof(rx_buffer));
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

//	  if (loops == 30){
//		  configNEOM8N(enable_GxGGA, sizeof(enable_GxGGA));
//		  configNEOM8N(enable_GxGSV, sizeof(enable_GxGSV));
//	  }

//	  if (loops == 50){
//		  configNEOM8N(disable_GxGGA, sizeof(disable_GxGGA));
//		  configNEOM8N(disable_GxGSV, sizeof(disable_GxGSV));
//	  }

	  //printf("loops %i \n", loops);
//	  printf("%s \n", rx_buffer);
//	  printf("\n");
	  //uint8_t value = rx_buffer[0];
	  //HAL_UART_Transmit(&huart1, rx_buffer, sizeof(rx_buffer), HAL_MAX_DELAY);

	  //bool valido = parsePTV(rx_buffer, sizeof(rx_buffer), &gps);
	  //printf("Valido: %u Year: %u, Month: %u, Day: %u, Hour: %u, Min: %u, Second: %u\r\n", valido, gps.year, gps.month, gps.day, gps.hour, gps.min, gps.sec);
//	  HAL_Delay(250);
	  //HAL_UART_Transmit(&huart2, getPVTData, sizeof(getPVTData), HAL_MAX_DELAY);
	  //print_ubx_hex(rx_buffer, 100);
	  uint32_t t_start = HAL_GetTick();
for (int i = 0; i< 10000; i++){
	  UART_ProcessDMA();
}
	  uint32_t t_end = HAL_GetTick();
	  uint32_t tempo_ms = t_end - t_start;

	  //printf("%lu \n", (unsigned long)__HAL_DMA_GET_COUNTER(huart2.hdmarx));
	  if (printar == 1){
		  printf("%u,%u,%u,%u,%u,%u\r\n", gps.year, gps.month, gps.day, gps.hour, gps.min, gps.sec);
		  printf("%.7f, %.7f \r \n", (float)(gps.lat)/1e7, (float)(gps.lon)/1e7);
	  }
	  printf("DeltaTime: %lu \n", tempo_ms);
	  HAL_Delay(100);
	  loops++;
	  //printf("Received %d bytes\r\n", data_len);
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
