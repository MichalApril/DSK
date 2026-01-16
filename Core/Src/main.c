/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "dfsdm.h"
#include "dma.h"
#include "lcd.h"
#include "quadspi.h"
#include "sai.h"
#include "spi.h"
#include "usart.h"
#include "usb_host.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include "stm32l476g_discovery_glass_lcd.h"
#include "arm_math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FFT_LEN 512
#define SAMPLE_RATE 44100

#define TEMPLATE_LEN 12
#define RECORDING_LEN 22
#define MATCH_THRESHOLD 25000
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

int32_t RecBuff[2048];
volatile uint32_t DmaRecHalfBuffCplt = 0;
volatile uint32_t DmaRecBuffCplt = 0;
float recorded_word[RECORDING_LEN][8];
arm_rfft_fast_instance_f32 fft_handler;
float fft_in[FFT_LEN];
float fft_out[FFT_LEN];
float fft_mag[FFT_LEN / 2];
char msg[100];
char raw_buf[150];
float current_bands[8];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
void Calculate_8_Bands(float* fft_mag, float* bands_out);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_LCD_Init();
  MX_QUADSPI_Init();
  MX_SAI1_Init();
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  MX_USB_HOST_Init();
  MX_DFSDM1_Init();
  /* USER CODE BEGIN 2 */
  	BSP_LCD_GLASS_Init();
    BSP_LCD_GLASS_Clear();
    BSP_LCD_GLASS_DisplayString((uint8_t*)"READY");
    arm_rfft_fast_init_f32(&fft_handler, FFT_LEN);

    if(HAL_OK != HAL_DFSDM_FilterRegularStart_DMA(&hdfsdm1_filter0, RecBuff, 2048))
    {
      Error_Handler();
    }
    /* USER CODE END 2 */
      /* USER CODE BEGIN WHILE */
      while (1)
      {
        /* USER CODE BEGIN 3 */
    	  if (DmaRecHalfBuffCplt == 1 || DmaRecBuffCplt == 1)
    	        {
    	            int32_t* src_ptr = (DmaRecHalfBuffCplt == 1) ? &RecBuff[0] : &RecBuff[1024];
    	            if(DmaRecHalfBuffCplt) DmaRecHalfBuffCplt = 0;
    	            else DmaRecBuffCplt = 0;

    	            for (int i = 0; i < FFT_LEN; i++) fft_in[i] = (float)(src_ptr[i] >> 8);
    	            arm_rfft_fast_f32(&fft_handler, fft_in, fft_out, 0);
    	            arm_cmplx_mag_f32(fft_out, fft_mag, FFT_LEN / 2);
    	            fft_mag[0] = 0;

    	            Calculate_8_Bands(fft_mag, current_bands);

    	            float total_energy = 0;
    	            for(int k=0; k<8; k++) total_energy += current_bands[k];

    	            if (total_energy > 1500000.0f)
    	            {
    	                 BSP_LCD_GLASS_Clear();
    	                 BSP_LCD_GLASS_DisplayString((uint8_t*)"REC");

    	                 for(int k=0; k<8; k++) recorded_word[0][k] = current_bands[k];

    	                 for(int frame=1; frame < RECORDING_LEN; frame++)
    	                 {
    	                     while(DmaRecHalfBuffCplt == 0 && DmaRecBuffCplt == 0) {}
    	                     int32_t* rec_ptr = (DmaRecHalfBuffCplt == 1) ? &RecBuff[0] : &RecBuff[1024];
    	                     if(DmaRecHalfBuffCplt) DmaRecHalfBuffCplt = 0;
    	                     else DmaRecBuffCplt = 0;

    	                     for (int i = 0; i < FFT_LEN; i++) fft_in[i] = (float)(rec_ptr[i] >> 8);
    	                     arm_rfft_fast_f32(&fft_handler, fft_in, fft_out, 0);
    	                     arm_cmplx_mag_f32(fft_out, fft_mag, FFT_LEN / 2);
    	                     fft_mag[0] = 0;

    	                     Calculate_8_Bands(fft_mag, recorded_word[frame]);
    	                 }

    	                 sprintf(msg, "\r\n{\r\n");
    	                 HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

    	                 for(int r=0; r<TEMPLATE_LEN; r++)
    	                 {
    	                     sprintf(raw_buf, "  { %4d, %4d, %4d, %4d, %4d, %4d, %4d, %4d },\r\n",
    	                             (int)recorded_word[r][0], (int)recorded_word[r][1],
    	                             (int)recorded_word[r][2], (int)recorded_word[r][3],
    	                             (int)recorded_word[r][4], (int)recorded_word[r][5],
    	                             (int)recorded_word[r][6], (int)recorded_word[r][7]);
    	                     HAL_UART_Transmit(&huart2, (uint8_t*)raw_buf, strlen(raw_buf), 100);
    	                 }
    	                 sprintf(msg, "},\r\n");
    	                 HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

    	                 BSP_LCD_GLASS_Clear();
    	                 BSP_LCD_GLASS_DisplayString((uint8_t*)"DONE");
    	                 HAL_Delay(500);

    	                 BSP_LCD_GLASS_Clear();
    	                 BSP_LCD_GLASS_DisplayString((uint8_t*)"READY");
    	                 DmaRecHalfBuffCplt = 0; DmaRecBuffCplt = 0;
    	            }
    	        }

        /* USER CODE END 3 */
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_LSE
                              |RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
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
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2; // Zwróć uwagę na ten preskaler
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_SAI1|RCC_PERIPHCLK_USB;
  PeriphClkInit.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLLSAI1;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLLSAI1;
  PeriphClkInit.PLLSAI1.PLLSAI1Source = RCC_PLLSOURCE_MSI;
  PeriphClkInit.PLLSAI1.PLLSAI1M = 1;
  PeriphClkInit.PLLSAI1.PLLSAI1N = 48;
  PeriphClkInit.PLLSAI1.PLLSAI1P = RCC_PLLP_DIV17;
  PeriphClkInit.PLLSAI1.PLLSAI1Q = RCC_PLLQ_DIV4;
  PeriphClkInit.PLLSAI1.PLLSAI1R = RCC_PLLR_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_SAI1CLK|RCC_PLLSAI1_48M2CLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void Calculate_8_Bands(float* fft_mag, float* bands_out)
{
    for(int i=0; i<8; i++) bands_out[i] = 0;
    for(int i=1; i<4; i++)   bands_out[0] += fft_mag[i];
    for(int i=4; i<8; i++)   bands_out[1] += fft_mag[i];
    for(int i=8; i<16; i++)  bands_out[2] += fft_mag[i];
    for(int i=16; i<32; i++) bands_out[3] += fft_mag[i];
    for(int i=32; i<64; i++) bands_out[4] += fft_mag[i];
    for(int i=64; i<128;i++) bands_out[5] += fft_mag[i];
    for(int i=128;i<192;i++) bands_out[6] += fft_mag[i];
    for(int i=192;i<255;i++) bands_out[7] += fft_mag[i];
}

void HAL_DFSDM_FilterRegConvHalfCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  DmaRecHalfBuffCplt = 1;
}
void HAL_DFSDM_FilterRegConvCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  DmaRecBuffCplt = 1;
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
  * where the assert_param error has occurred.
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
