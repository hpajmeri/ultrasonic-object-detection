/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2022 STMicroelectronics.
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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* cmd to us100 to begin distance sensing*/
uint8_t cmd_dist = { 0x55 };

volatile uint8_t us100_Rx_flag = 0;

/* Two bytes to store distance values received from US100 */
volatile uint8_t us100_buffer[2] = { 0 };

uint8_t degreeBuffer[200] = { 0 };

uint8_t widthBuffer[200] = { 0 };

uint8_t msg_buffer[64] = { 0 }; // array for messages to Host Computer

volatile uint16_t distance = 0; // 16 bit distance variable for reporting

int minDistance = 99999;
int tickCounter = 0;
int startOfObject = 0;
int endOfObject = 0;
int widthOfObject = 99999;
int currDegrees = 0;
int beginObjectPWM = 0;
int endObjectPWM = 0;
int minPWM = 0;

int objCounter = 0;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
static void ADC_Select_CH(int CH);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void ADC_Select_CH(int CH) {
	ADC_ChannelConfTypeDef sConfig = { 0 };
	switch (CH) {
	case 0:
		sConfig.Channel = ADC_CHANNEL_0;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 1:
		sConfig.Channel = ADC_CHANNEL_1;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 2:
		sConfig.Channel = ADC_CHANNEL_2;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 3:
		sConfig.Channel = ADC_CHANNEL_3;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 4:
		sConfig.Channel = ADC_CHANNEL_4;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 5:
		sConfig.Channel = ADC_CHANNEL_5;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 6:
		sConfig.Channel = ADC_CHANNEL_6;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 7:
		sConfig.Channel = ADC_CHANNEL_7;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 8:
		sConfig.Channel = ADC_CHANNEL_8;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 9:
		sConfig.Channel = ADC_CHANNEL_9;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 10:
		sConfig.Channel = ADC_CHANNEL_10;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 11:
		sConfig.Channel = ADC_CHANNEL_11;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 12:
		sConfig.Channel = ADC_CHANNEL_12;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 13:
		sConfig.Channel = ADC_CHANNEL_13;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 14:
		sConfig.Channel = ADC_CHANNEL_14;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	case 15:
		sConfig.Channel = ADC_CHANNEL_15;
		sConfig.Rank = 1;
		if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
			Error_Handler();
		}
		break;
	}
}
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {
	/* USER CODE BEGIN 1 */
	int isAuto = 1;
	int ledColour = 0;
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
	MX_USART2_UART_Init();
	MX_TIM2_Init();
	MX_USART1_UART_Init();
	MX_USART6_UART_Init();
	MX_ADC1_Init();
	/* USER CODE BEGIN 2 */
	int TIM2_Ch1_DCVAL = 1500;
	int TIM2_Ch2_DCVAL = 500;
	TIM2->CCR1 = TIM2_Ch1_DCVAL;
	TIM2->CCR2 = TIM2_Ch2_DCVAL;

	HAL_TIM_Base_Start(&htim2);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

	TIM2->PSC = 16 - 1;
	TIM2->ARR = 20000 - 1;

	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	isAuto = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);

	HAL_GPIO_WritePin(GPIOA, BLUE_Pin | GREEN_Pin | RED_Pin | LED_2_Pin,
			GPIO_PIN_RESET);
	HAL_Delay(200);
	HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_RESET);

	while (isAuto == 0) {
		TIM2_Ch1_DCVAL = 1500;
		TIM2_Ch2_DCVAL = 1500;
		TIM2->CCR1 = TIM2_Ch1_DCVAL;
		TIM2->CCR2 = TIM2_Ch2_DCVAL;

		while (1) {
			HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_SET);
			switch (ledColour) {
			case 0:
				HAL_GPIO_WritePin(GPIOA, BLUE_Pin | GREEN_Pin | RED_Pin,
						GPIO_PIN_RESET);
				HAL_GPIO_WritePin(GPIOA, BLUE_Pin, GPIO_PIN_SET);
				ledColour = 1;
				break;
			case 1:
				HAL_GPIO_WritePin(GPIOA, BLUE_Pin | GREEN_Pin | RED_Pin,
						GPIO_PIN_RESET);
				HAL_GPIO_WritePin(GPIOA, GREEN_Pin, GPIO_PIN_SET);
				ledColour = 2;
				break;
			case 2:
				HAL_GPIO_WritePin(GPIOA, BLUE_Pin | GREEN_Pin | RED_Pin,
						GPIO_PIN_RESET);
				HAL_GPIO_WritePin(GPIOA, RED_Pin, GPIO_PIN_SET);
				ledColour = 0;
				break;
			default:
				break;
			}
			HAL_Delay(75);

			ADC_Select_CH(9);
			HAL_ADC_Start(&hadc1);
			HAL_ADC_PollForConversion(&hadc1, 1000);
			uint8_t ADC_CH9 = HAL_ADC_GetValue(&hadc1);
			HAL_ADC_Stop(&hadc1);

			ADC_Select_CH(14);
			HAL_ADC_Start(&hadc1);
			HAL_ADC_PollForConversion(&hadc1, 1000);
			uint8_t ADC_CH14 = HAL_ADC_GetValue(&hadc1);
			HAL_ADC_Stop(&hadc1);

			while (TIM2_Ch1_DCVAL >= 1000 && TIM2_Ch1_DCVAL <= 2000) {
				if (ADC_CH9 >= 120 && ADC_CH9 <= 130) {
					break;
				} else if (ADC_CH9 >= 131 && ADC_CH9 <= 180) {

					if (TIM2_Ch1_DCVAL + 20 >= 2000) {
						TIM2_Ch1_DCVAL += (2000 - TIM2_Ch1_DCVAL);
					} else {
						TIM2_Ch1_DCVAL += (20);
					}

				} else if (ADC_CH9 >= 181 && ADC_CH9 <= 255) {
					if (TIM2_Ch1_DCVAL + 40 >= 2000) {
						TIM2_Ch1_DCVAL += (2000 - TIM2_Ch1_DCVAL);
					} else {
						TIM2_Ch1_DCVAL += (40);
					}

				} else if (ADC_CH9 >= 69 && ADC_CH9 <= 119) {
					if (TIM2_Ch1_DCVAL - 20 <= 1000) {
						TIM2_Ch1_DCVAL -= (TIM2_Ch1_DCVAL - 1000);
					} else {
						TIM2_Ch1_DCVAL -= (20);
					}

				} else if (ADC_CH9 >= 0 && ADC_CH9 <= 68) {
					if (TIM2_Ch1_DCVAL - 40 <= 1000) {
						TIM2_Ch1_DCVAL -= (TIM2_Ch1_DCVAL - 1000);
					} else {
						TIM2_Ch1_DCVAL -= (40);
					}

				}
				break;
			}

			while (TIM2_Ch2_DCVAL <= 2500 && TIM2_Ch2_DCVAL >= 500) {
				if (ADC_CH14 >= 120 && ADC_CH14 <= 149) {
					break;
				} else if (ADC_CH14 >= 150 && ADC_CH14 <= 149) {
					if (TIM2_Ch2_DCVAL + 20 >= 2500) {
						TIM2_Ch2_DCVAL += (2500 - TIM2_Ch2_DCVAL);
					} else {
						TIM2_Ch2_DCVAL += (20);
					}

				} else if (ADC_CH14 >= 181 && ADC_CH14 <= 255) {
					if (TIM2_Ch2_DCVAL + 40 >= 2500) {
						TIM2_Ch2_DCVAL += (2500 - TIM2_Ch2_DCVAL);
					} else {
						TIM2_Ch2_DCVAL += (40);
					}

				} else if (ADC_CH14 >= 69 && ADC_CH14 <= 119) {
					if (TIM2_Ch2_DCVAL - 20 <= 500) {
						TIM2_Ch2_DCVAL -= (TIM2_Ch2_DCVAL - 500);
					} else {
						TIM2_Ch2_DCVAL -= (20);
					}

				} else if (ADC_CH14 >= 0 && ADC_CH14 <= 68) {
					if (TIM2_Ch2_DCVAL - 40 <= 500) {
						TIM2_Ch2_DCVAL -= (TIM2_Ch2_DCVAL - 500);
					} else {
						TIM2_Ch2_DCVAL -= (40);
					}
				}
				break;
			}

			TIM2->CCR1 = TIM2_Ch1_DCVAL;
			TIM2->CCR2 = TIM2_Ch2_DCVAL;

			HAL_UART_Receive_IT(&huart1, &us100_buffer, 2); // get the UART Receiver ready to receive data and then generate an interrupt
			HAL_UART_Transmit(&huart1, &cmd_dist, 1, 500);

			distance = (us100_buffer[0] << 8) + us100_buffer[1]; // convert the two indivual byts into a single 16 bit quantity
			distance += 50;
			sprintf((char*) msg_buffer, "\r\n Distance Sensed (mm)= %d",
					distance); 	// set up the report content

			HAL_UART_Transmit(&huart6, msg_buffer, strlen((char*) msg_buffer),
					500); // send out the report

			sprintf((char*) degreeBuffer, "\r\nPAN Bearing (degrees)= %d",
					(int) (0.09 * (TIM2_Ch2_DCVAL - 1500)));
			HAL_UART_Transmit(&huart6, degreeBuffer,
					strlen((char*) degreeBuffer), 500); // send out the report
			us100_Rx_flag = 00;								// clear the flag
		}
	}

	HAL_UART_Receive_IT(&huart1, &us100_buffer, 2); // get the UART Receiver ready to receive data and then generate an interrupt
	HAL_UART_Transmit(&huart1, &cmd_dist, 1, 500);

	distance = (us100_buffer[0] << 8) + us100_buffer[1]; // convert the two indivual byts into a single 16 bit quantity
	distance += 50;
	us100_Rx_flag = 00;
	HAL_UART_Receive_IT(&huart1, &us100_buffer, 2); // get the UART Receiver ready to receive data and then generate an interrupt
	HAL_UART_Transmit(&huart1, &cmd_dist, 1, 500);

	distance = (us100_buffer[0] << 8) + us100_buffer[1]; // convert the two indivual byts into a single 16 bit quantity
	distance += 50;
	us100_Rx_flag = 00;
	HAL_Delay(200);
	HAL_GPIO_WritePin(GPIOA, LED_2_Pin, GPIO_PIN_SET);

	sprintf((char*) widthBuffer, "\r\nLS005Team03, 509, 10");
	HAL_UART_Transmit(&huart6, widthBuffer, strlen((char*) widthBuffer), 500); // send out the report

	sprintf((char*) widthBuffer,
			"\r\nObject: (n), Bearing to Object CENTER: (degrees), DISTANCE: to Object (mm), Object Angular Width: (degrees)");
	HAL_UART_Transmit(&huart6, widthBuffer, strlen((char*) widthBuffer), 500); // send out the report

	while (1) {
		HAL_Delay(200);
		while (TIM2_Ch2_DCVAL <= 2500) {
			HAL_GPIO_WritePin(GPIOA, BLUE_Pin | GREEN_Pin | RED_Pin,
					GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOA, GREEN_Pin, GPIO_PIN_SET);

			HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_RESET);

			if (TIM2_Ch2_DCVAL + 20 >= 2500) {
				TIM2_Ch2_DCVAL += (2500 - TIM2_Ch1_DCVAL);
			} else {
				TIM2_Ch2_DCVAL += (20);
			}
			HAL_Delay(250);
			TIM2->CCR2 = TIM2_Ch2_DCVAL;

			HAL_UART_Receive_IT(&huart1, &us100_buffer, 2); // get the UART Receiver ready to receive data and then generate an interrupt
			HAL_UART_Transmit(&huart1, &cmd_dist, 1, 500);

			distance = (us100_buffer[0] << 8) + us100_buffer[1]; // convert the two indivual byts into a single 16 bit quantity
			distance += 50;
			us100_Rx_flag = 00;

			if (distance <= 1000) {
				startOfObject = 1;
				beginObjectPWM = TIM2_Ch2_DCVAL;
				HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_SET);
			}

			while (startOfObject == 1) {
				objCounter++;
				HAL_GPIO_WritePin(GPIOA, BLUE_Pin | GREEN_Pin | RED_Pin,
						GPIO_PIN_RESET);
				HAL_GPIO_WritePin(GPIOA, RED_Pin, GPIO_PIN_SET);
				currDegrees = (TIM2_Ch2_DCVAL - 500) * 0.09;

				if (distance < minDistance) {
					minDistance = distance;
					minPWM = TIM2_Ch2_DCVAL;
				}


				HAL_UART_Receive_IT(&huart1, &us100_buffer, 2); // get the UART Receiver ready to receive data and then generate an interrupt
				HAL_UART_Transmit(&huart1, &cmd_dist, 1, 500);
				distance = (us100_buffer[0] << 8) + us100_buffer[1]; // convert the two indivual byts into a single 16 bit quantity
				distance += 50;

				if (TIM2_Ch2_DCVAL + 20 >= 2500) {
					TIM2_Ch2_DCVAL += (2500 - TIM2_Ch1_DCVAL);
				} else {
					TIM2_Ch2_DCVAL += (20);
				}
				HAL_Delay(250);
				TIM2->CCR2 = TIM2_Ch2_DCVAL;

				us100_Rx_flag = 00;						// clear the flag

				tickCounter++;

				endObjectPWM = TIM2_Ch2_DCVAL;
				if (distance >= 1000) {
					endOfObject = 1;
					startOfObject = 0;

				}
			}

			if (endOfObject == 1) {

				HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_RESET);

				int center = (endObjectPWM + beginObjectPWM) / 2;
				center += 10;

				sprintf((char*) widthBuffer, "\r\n		%d, %d, %d, %d", objCounter,
						(int) ((center - 1500) * 0.09), minDistance,
						(int) (1.8 * tickCounter));
				HAL_UART_Transmit(&huart6, widthBuffer,
						strlen((char*) widthBuffer), 500); // send out the report

				TIM2->CCR2 = center;
				TIM2_Ch2_DCVAL += 20;
				HAL_Delay(500);
				HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_SET);
				HAL_Delay(500);
				HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_RESET);
				HAL_Delay(500);
				HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_SET);
				HAL_Delay(500);
				HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_RESET);
				HAL_Delay(500);
				HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_SET);
				HAL_Delay(500);
				HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_RESET);
				HAL_Delay(500);

				minDistance = 99999;
				endOfObject = 0;
				tickCounter = 0;
				beginObjectPWM = 0;

			}
			HAL_GPIO_WritePin(GPIOA, BLUE_Pin | GREEN_Pin | RED_Pin,
					GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOA, GREEN_Pin, GPIO_PIN_SET);

			if (TIM2_Ch2_DCVAL >= 2500) {
				break;
			}
		}
		HAL_GPIO_WritePin(GPIOA, BLUE_Pin | GREEN_Pin | RED_Pin,
				GPIO_PIN_RESET);
		HAL_GPIO_WritePin(GPIOA, BLUE_Pin, GPIO_PIN_SET);

	}

	/* USER CODE END WHILE */

	/* USER CODE BEGIN 3 */

	/*
	 /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	/** Configure the main internal regulator output voltage
	 */
	__HAL_RCC_PWR_CLK_ENABLE();
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
	RCC_OscInitStruct.HSIState = RCC_HSI_ON;
	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK) {
		Error_Handler();
	}
}

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void) {

	/* USER CODE BEGIN ADC1_Init 0 */

	/* USER CODE END ADC1_Init 0 */

	ADC_ChannelConfTypeDef sConfig = { 0 };

	/* USER CODE BEGIN ADC1_Init 1 */

	/* USER CODE END ADC1_Init 1 */

	/** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
	 */
	hadc1.Instance = ADC1;
	hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
	hadc1.Init.Resolution = ADC_RESOLUTION_8B;
	hadc1.Init.ScanConvMode = ENABLE;
	hadc1.Init.ContinuousConvMode = DISABLE;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
	hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.NbrOfConversion = 1;
	hadc1.Init.DMAContinuousRequests = DISABLE;
	hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
	if (HAL_ADC_Init(&hadc1) != HAL_OK) {
		Error_Handler();
	}

	/** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	 */
	sConfig.Channel = ADC_CHANNEL_9;
	sConfig.Rank = 1;
	sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN ADC1_Init 2 */

	/* USER CODE END ADC1_Init 2 */

}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void) {

	/* USER CODE BEGIN TIM2_Init 0 */

	/* USER CODE END TIM2_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = { 0 };
	TIM_MasterConfigTypeDef sMasterConfig = { 0 };
	TIM_OC_InitTypeDef sConfigOC = { 0 };

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 16 - 1;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 20000 - 1;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.Pulse = 2500 - 1;
	if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2)
			!= HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM2_Init 2 */

	/* USER CODE END TIM2_Init 2 */
	HAL_TIM_MspPostInit(&htim2);

}

/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART1_UART_Init(void) {

	/* USER CODE BEGIN USART1_Init 0 */

	/* USER CODE END USART1_Init 0 */

	/* USER CODE BEGIN USART1_Init 1 */

	/* USER CODE END USART1_Init 1 */
	huart1.Instance = USART1;
	huart1.Init.BaudRate = 9600;
	huart1.Init.WordLength = UART_WORDLENGTH_8B;
	huart1.Init.StopBits = UART_STOPBITS_1;
	huart1.Init.Parity = UART_PARITY_NONE;
	huart1.Init.Mode = UART_MODE_TX_RX;
	huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart1.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart1) != HAL_OK) {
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
static void MX_USART2_UART_Init(void) {

	/* USER CODE BEGIN USART2_Init 0 */

	/* USER CODE END USART2_Init 0 */

	/* USER CODE BEGIN USART2_Init 1 */

	/* USER CODE END USART2_Init 1 */
	huart2.Instance = USART2;
	huart2.Init.BaudRate = 115200;
	huart2.Init.WordLength = UART_WORDLENGTH_8B;
	huart2.Init.StopBits = UART_STOPBITS_1;
	huart2.Init.Parity = UART_PARITY_NONE;
	huart2.Init.Mode = UART_MODE_TX_RX;
	huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart2.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart2) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART2_Init 2 */

	/* USER CODE END USART2_Init 2 */

}

/**
 * @brief USART6 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART6_UART_Init(void) {

	/* USER CODE BEGIN USART6_Init 0 */

	/* USER CODE END USART6_Init 0 */

	/* USER CODE BEGIN USART6_Init 1 */

	/* USER CODE END USART6_Init 1 */
	huart6.Instance = USART6;
	huart6.Init.BaudRate = 9600;
	huart6.Init.WordLength = UART_WORDLENGTH_8B;
	huart6.Init.StopBits = UART_STOPBITS_1;
	huart6.Init.Parity = UART_PARITY_NONE;
	huart6.Init.Mode = UART_MODE_TX;
	huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart6.Init.OverSampling = UART_OVERSAMPLING_16;
	if (HAL_UART_Init(&huart6) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART6_Init 2 */

	/* USER CODE END USART6_Init 2 */

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
	GPIO_InitTypeDef GPIO_InitStruct = { 0 };

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOH_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOA, LED_2_Pin | BLUE_Pin | GREEN_Pin | RED_Pin,
			GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(LASERn_GPIO_Port, LASERn_Pin, GPIO_PIN_SET);

	/*Configure GPIO pin : PC13 */
	GPIO_InitStruct.Pin = GPIO_PIN_13;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/*Configure GPIO pins : LED_2_Pin BLUE_Pin GREEN_Pin RED_Pin */
	GPIO_InitStruct.Pin = LED_2_Pin | BLUE_Pin | GREEN_Pin | RED_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pin : LASERn_Pin */
	GPIO_InitStruct.Pin = LASERn_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(LASERn_GPIO_Port, &GPIO_InitStruct);

}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
	}
	/* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
