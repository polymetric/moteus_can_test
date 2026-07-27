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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "Moteus.h"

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

FDCAN_HandleTypeDef hfdcan1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

static const uint32_t LOOP_INTERVAL_MS = 1;
static const uint32_t DEBUG_PRINT_INTERVAL_MS = 1000;

char pbuf[256];
size_t offset = 0;

Moteus moteus1(hfdcan1, huart2, htim2, []() {
	Moteus::Options options;
	options.id = 1;
	options.disable_brs = false;
	return options;
}());

Moteus moteus2(hfdcan1, huart2, htim2, []() {
	Moteus::Options options;
	options.id = 2;
	options.disable_brs = false;
	return options;
}());

uint32_t last_send = 0;
uint32_t last_debug_print = 0;

static const uint8_t AS5600_ADDR = 0x36 << 1;
static const uint8_t AS5600_REG_ANGLE_H = 0x0E;
static const uint8_t AS5600_REG_ANGLE_L = 0x0F;
static const double AS5600_PPR = 4096.0;

uint8_t i2c_buf[16];

uint16_t pan_raw = 0;
double pan_float = 0;
double pan_last = 0;
double pan_unscaled = 0;
double pan_unscaled_last = 0;
int32_t pan_revs = 0;
double pan_target = 0;

uint16_t tilt_raw = 0;
double tilt_float = 0;
double tilt_unwrapped = 0;
double tilt_unwrapped_last = 0;
double tilt_last = 0;
int32_t tilt_revs = 0;
double tilt_target = 0;

double pan_ratio = 0;
double tilt_ratio = 0;

static const double PAN_SPEED_RATIO_1 = 19;
static const double PAN_SPEED_RATIO_2 = 35.5;
static const double PAN_SPEED_RATIO_3 = 65;

static const double TILT_SPEED_RATIO_1 = 19;
static const double TILT_SPEED_RATIO_2 = 35.5;
static const double TILT_SPEED_RATIO_3 = 65;

static const double PAN_HOME = 0.274517;
static const double TILT_HOME = 0.419395;

bool motor_power = false;
bool estop = true;
bool sw_motor_power = false;
bool sw_estop = false;

bool first_loop = true;

int err = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void home() {
	pan_float = 0;
	pan_unscaled = 0;
	pan_revs = 0;
	pan_target = 0;

	tilt_float = 0;
	tilt_unwrapped = 0;
	tilt_revs = 0;
	tilt_target = 0;

	sprintf(pbuf, "homed\n");
	DebugPrint();
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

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
	MX_FDCAN1_Init();
	MX_USART2_UART_Init();
	MX_TIM2_Init();
	MX_I2C1_Init();
	MX_I2C3_Init();
	/* USER CODE BEGIN 2 */

	// timer for moteus
	HAL_TIM_Base_Start(&htim2);

	HAL_FDCAN_Start(&hfdcan1);

	DebugPrint("polyhead firmware v0.1.0!!!\n\n");

	// ensure motors are disabled
	moteus1.SetStop();
	moteus2.SetStop();

	/* USER CODE END 2 */

	/* Initialize led */
	BSP_LED_Init(LED_GREEN);

	/* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
	BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		const auto now = HAL_GetTick();
		if (now - last_send >= LOOP_INTERVAL_MS) {
//		sprintf(pbuf, "last loop time: %lu\n", now-last_send);
//		HAL_UART_Transmit(&huart2, (uint8_t*) pbuf, strlen(pbuf), 10);

// handle control panel inputs /////////////////////////////////////////////////////////////////////////////////////////////////////

// estop & motor power switch
			sw_motor_power = HAL_GPIO_ReadPin(SW_MOTOR_POWER_GPIO_Port,
			SW_MOTOR_POWER_Pin);
			// inverted since we're using just the NC terminal for now
			sw_estop = !HAL_GPIO_ReadPin(SW_ESTOP_GPIO_Port, SW_ESTOP_Pin);
			if (sw_estop) {
				estop = true;
			}
			if (!sw_estop && !sw_motor_power) {
				estop = false;
			}
			motor_power = !estop && sw_motor_power;


			// EMERGENCY STOP
			if (estop) {
				HAL_GPIO_WritePin(LED_FAULT_GPIO_Port, LED_FAULT_Pin,
						GPIO_PIN_SET);
			} else {
				HAL_GPIO_WritePin(LED_FAULT_GPIO_Port, LED_FAULT_Pin,
						GPIO_PIN_RESET);
			}



			// display debug
			if (loop_count % 300 == 0) {
				HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
				offset = 0;
				offset += sprintf(pbuf + offset, "\n\n\n");
				offset += sprintf(pbuf + offset, "sw_estop: %d\n", sw_estop);
				offset += sprintf(pbuf + offset, "estop state: %d\n", estop);
				offset += sprintf(pbuf + offset, "sw_mtr pwr: %d\n",
						sw_motor_power);
				offset += sprintf(pbuf + offset, "mtr pw onr: %d\n",
						motor_power);
				offset += sprintf(pbuf + offset, "pan_speed: %f\n", pan_ratio);
				offset += sprintf(pbuf + offset, "tilt_speed: %f\n\n",
						tilt_ratio);
				HAL_UART_Transmit(&huart2, (uint8_t*) pbuf, strlen(pbuf), 10);
				offset = 0;
				offset += sprintf(pbuf + offset, "pan_target: %f\n",
						pan_target);
				offset += sprintf(pbuf + offset, "tilt_target: %f\n",
						tilt_target);
				HAL_UART_Transmit(&huart2, (uint8_t*) pbuf, strlen(pbuf), 10);
				offset = 0;
			}



			if (!estop) {
				// home button
				if (HAL_GPIO_ReadPin(BTN_HOME_GPIO_Port, BTN_HOME_Pin)
						== GPIO_PIN_SET) {
					HAL_GPIO_WritePin(BTN_HOME_LED_GPIO_Port, BTN_HOME_LED_Pin,
							GPIO_PIN_SET);
					home();
				} else {
					HAL_GPIO_WritePin(BTN_HOME_LED_GPIO_Port, BTN_HOME_LED_Pin,
							GPIO_PIN_RESET);
				}
			}



			// pan speed
			if (HAL_GPIO_ReadPin(PAN_SPEED_1_GPIO_Port, PAN_SPEED_1_Pin)) {
				pan_ratio = PAN_SPEED_RATIO_1;
			}
			if (HAL_GPIO_ReadPin(PAN_SPEED_2_GPIO_Port, PAN_SPEED_2_Pin)) {
				pan_ratio = PAN_SPEED_RATIO_2;
			}
			if (HAL_GPIO_ReadPin(PAN_SPEED_3_GPIO_Port, PAN_SPEED_3_Pin)) {
				pan_ratio = PAN_SPEED_RATIO_3;
			}



			// tilt speed
			if (HAL_GPIO_ReadPin(TILT_SPEED_1_GPIO_Port, TILT_SPEED_1_Pin)) {
				tilt_ratio = TILT_SPEED_RATIO_1;
			}
			if (HAL_GPIO_ReadPin(TILT_SPEED_2_GPIO_Port, TILT_SPEED_2_Pin)) {
				tilt_ratio = TILT_SPEED_RATIO_2;
			}
			if (HAL_GPIO_ReadPin(TILT_SPEED_3_GPIO_Port, TILT_SPEED_3_Pin)) {
				tilt_ratio = TILT_SPEED_RATIO_3;
			}








			// get sensor data /////////////////////////////////////////////////////////////////////////////////////////////////////
			// PAN

			memset(i2c_buf, 0, 16); // clear i2c buffer

			// prep request for angle value
			i2c_buf[0] = AS5600_REG_ANGLE_H;

			// send request
			err = HAL_I2C_Master_Transmit(&hi2c3, AS5600_ADDR, i2c_buf, 1, 10);
			if (err) {
				sprintf(pbuf, "pan transmit error: %lu\n",
						HAL_I2C_GetError(&hi2c3));
				DebugPrint();

				ResetI2C();
			}

			// receive raw angle value
			memset(i2c_buf, 0, 16);
			err = HAL_I2C_Master_Receive(&hi2c3, AS5600_ADDR, i2c_buf, 2, 10);
			if (err) {
				DebugPrint("pan receive error");

				ResetI2C();
			}

			// calculate float angle value from raw
			pan_raw = (i2c_buf[0] << 8) | (i2c_buf[1]);
			pan_float = pan_raw / AS5600_PPR;

			// wrap around logic
			if (pan_float > 0.75 && pan_last < 0.25) {
				pan_revs--;
			}
			if (pan_float < 0.25 && pan_last > 0.75) {
				pan_revs++;
			}

			pan_last = pan_float;

			pan_unscaled = pan_revs + pan_float;
			pan_target += (pan_unscaled - pan_unscaled_last) / pan_ratio;
			pan_unscaled_last = pan_unscaled;

			sprintf(pbuf, "pan_target: %f\n", pan_target);
			DebugPrint();







			// TILT

			memset(i2c_buf, 0, 16);  // clear i2c buffer

			// prep request for angle value
			i2c_buf[0] = AS5600_REG_ANGLE_H;

			// send request
			HAL_I2C_Master_Transmit(&hi2c1, AS5600_ADDR, i2c_buf, 1, 10);
			if (err) {
				DebugPrint("tilt transmit error\n");

				ResetI2C();
			}

			memset(i2c_buf, 0, 16);  // clear i2c buffer

			// receive angle value
			HAL_I2C_Master_Receive(&hi2c1, AS5600_ADDR, i2c_buf, 2, 10);
			if (err) {
				DebugPrint("tilt receive error\n");

				ResetI2C();
			}

			// reconstruct raw angle value
			tilt_raw = (i2c_buf[0] << 8) | (i2c_buf[1]);

			// calculate float angle value from raw
			tilt_float = tilt_raw / AS5600_PPR;

			// wraparound logic
			if (tilt_float > 0.75 && tilt_last < 0.25) {
				tilt_revs--;
			}
			if (tilt_float < 0.25 && tilt_last > 0.75) {
				tilt_revs++;
			}


			tilt_last = tilt_float;
			tilt_unwrapped = tilt_revs + tilt_float;
			tilt_target += (tilt_unwrapped - tilt_unwrapped_last) / tilt_ratio;
			tilt_unwrapped_last = tilt_unwrapped;

//		sprintf(pbuf, "tilt_target: %f	\n", tilt_target);
//		HAL_UART_Transmit(&huart2, (uint8_t*) pbuf, strlen(pbuf), 10);

			// send motor commands /////////////////////////////////////////////////////////////////////////////////////////////////////

//		if (moteus1.last_result().values.mode != mjbots::moteus::Mode::kPosition) {
//			  moteus1.SetStop();
//		}
//
//		if (moteus2.last_result().values.mode != mjbots::moteus::Mode::kPosition) {
//			  moteus2.SetStop();
//		}

			// MOTOR POWER SWITCH
			if (motor_power) {
				// enable motor power LED
				HAL_GPIO_WritePin(SW_MOTOR_POWER_LED_GPIO_Port,
				SW_MOTOR_POWER_LED_Pin, GPIO_PIN_SET);

				// construct moteus command to enable motors,
				// rotate to home position and hold
				Moteus::PositionMode::Command cmd;
				cmd.velocity = 0.0f;
				//		cmd.velocity_limit = 0.1f;
				cmd.accel_limit = 1.0f; // TODO make configurable

				// PAN
				cmd.position = -pan_target + PAN_HOME;
				moteus1.SetPosition(cmd);

				// TILT
				cmd.position = -tilt_target + TILT_HOME;
				moteus2.SetPosition(cmd);
			} else {
				// disable motor power completely
				moteus1.SetStop();
				moteus2.SetStop();

				// disable motor power LED
				HAL_GPIO_WritePin(SW_MOTOR_POWER_LED_GPIO_Port,
				SW_MOTOR_POWER_LED_Pin, GPIO_PIN_RESET);
			}

			// get and check CAN FD bus status
			FDCAN_ProtocolStatusTypeDef protocol_status;
			HAL_FDCAN_GetProtocolStatus(&hfdcan1, &protocol_status);
			// If we have gotten into a BusOff state, recover.
			if (protocol_status.BusOff) {
				hfdcan1.Instance->CCCR &= ~FDCAN_CCCR_INIT;
			}

			////////////////////// DEBUG ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
			if (loop_count % 50 == 0) {
				// MOTEUS DEBUG
				auto print_moteus = [](const Moteus::Query::Result &query) {
//			    offset += sprintf(pbuf+offset, "\n\nmode: %d\n", static_cast<int>(query.mode));
//			    offset += sprintf(pbuf+offset, "position: %f\n", query.position);
//			    offset += sprintf(pbuf+offset, "velocity: %f\n", query.velocity);
//				HAL_UART_Transmit(&huart2, (uint8_t*) pbuf, strlen(pbuf), 1);
				};

				print_moteus(moteus1.last_result().values);
				//		  offset += sprintf(pbuf, " / ");
				//		  print_moteus(moteus2.last_result().values);
//			  sprintf(pbuf, "requested position: %f\nrequested velocity: %f\nrequested accel limit: %f\n", cmd.position, cmd.velocity, cmd.accel_limit);
//				HAL_UART_Transmit(&huart2, (uint8_t*) pbuf, strlen(pbuf), 10);

				// CAN DEBUG
				if (protocol_status.LastErrorCode
						!= FDCAN_PROTOCOL_ERROR_NO_CHANGE
						|| protocol_status.BusOff) {
					sprintf(pbuf,
							"\nlast error code: %lu\ndata last error code: %lu\nactivity: %lu\nbus off: %lu\ndelay comp: %lu\n\n",
							protocol_status.LastErrorCode,
							protocol_status.DataLastErrorCode,
							protocol_status.Activity, protocol_status.BusOff,
							protocol_status.TDCvalue);
					DebugPrint();
				}

//			auto fdcan_state = HAL_FDCAN_GetState(&hfdcan1);
//			sprintf(pbuf, "fdcan_state: %d\n", fdcan_state);
//			HAL_UART_Transmit(&huart2, (uint8_t*) pbuf, strlen(pbuf), 10);
			}

			loop_count += 1;
			last_send = now;
			first_loop = false;
		}

		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
	}
	/* USER CODE END 3 */
}

void ResetPrintBuffer() {
	memset(pbuf, 0, PRINT_BUFFER_LENGTH);
}

void DebugPrint() {
	HAL_UART_Transmit(&huart2, (uint8_t*) pbuf, strlen(pbuf), 1);
	ResetPrintBuffer();
}

void DebugPrint(char *str) {
	ResetPrintBuffer();
	sprintf(pbuf, str);
	DebugPrint();
}

void ResetI2C() {
	DebugPrint("resetting I2C");

	MX_I2C1_Init();
	MX_I2C3_Init();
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
	RCC_OscInitStruct.PLL.PLLN = 85;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
	RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
		Error_Handler();
	}
}

/**
 * @brief FDCAN1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_FDCAN1_Init(void) {

	/* USER CODE BEGIN FDCAN1_Init 0 */

	/* USER CODE END FDCAN1_Init 0 */

	/* USER CODE BEGIN FDCAN1_Init 1 */

	/* USER CODE END FDCAN1_Init 1 */
	hfdcan1.Instance = FDCAN1;
	hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
	hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
	hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
	hfdcan1.Init.AutoRetransmission = ENABLE;
	hfdcan1.Init.TransmitPause = ENABLE;
	hfdcan1.Init.ProtocolException = DISABLE;
	hfdcan1.Init.NominalPrescaler = 1;
	hfdcan1.Init.NominalSyncJumpWidth = 16;
	hfdcan1.Init.NominalTimeSeg1 = 56;
	hfdcan1.Init.NominalTimeSeg2 = 28;
	hfdcan1.Init.DataPrescaler = 1;
	hfdcan1.Init.DataSyncJumpWidth = 5;
	hfdcan1.Init.DataTimeSeg1 = 11;
	hfdcan1.Init.DataTimeSeg2 = 5;
	hfdcan1.Init.StdFiltersNbr = 0;
	hfdcan1.Init.ExtFiltersNbr = 0;
	hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
	if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN FDCAN1_Init 2 */

	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
	FDCAN_ACCEPT_IN_RX_FIFO0,
	FDCAN_ACCEPT_IN_RX_FIFO0,
	FDCAN_FILTER_REMOTE,
	FDCAN_FILTER_REMOTE) != HAL_OK) {
		Error_Handler();
	}

	HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1);
	HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, 10, 0);

	/* USER CODE END FDCAN1_Init 2 */

}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C1_Init(void) {

	/* USER CODE BEGIN I2C1_Init 0 */

	/* USER CODE END I2C1_Init 0 */

	/* USER CODE BEGIN I2C1_Init 1 */

	/* USER CODE END I2C1_Init 1 */
	hi2c1.Instance = I2C1;
	hi2c1.Init.Timing = 0x00C20F27;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
		Error_Handler();
	}

	/** Configure Analogue filter
	 */
	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE)
			!= HAL_OK) {
		Error_Handler();
	}

	/** Configure Digital filter
	 */
	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) {
		Error_Handler();
	}

	/** I2C Fast mode Plus enable
	 */
	HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C1);
	/* USER CODE BEGIN I2C1_Init 2 */

	/* USER CODE END I2C1_Init 2 */

}

/**
 * @brief I2C3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C3_Init(void) {

	/* USER CODE BEGIN I2C3_Init 0 */

	/* USER CODE END I2C3_Init 0 */

	/* USER CODE BEGIN I2C3_Init 1 */

	/* USER CODE END I2C3_Init 1 */
	hi2c3.Instance = I2C3;
	hi2c3.Init.Timing = 0x00C20F27;
	hi2c3.Init.OwnAddress1 = 0;
	hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c3.Init.OwnAddress2 = 0;
	hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
	hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c3) != HAL_OK) {
		Error_Handler();
	}

	/** Configure Analogue filter
	 */
	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE)
			!= HAL_OK) {
		Error_Handler();
	}

	/** Configure Digital filter
	 */
	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK) {
		Error_Handler();
	}

	/** I2C Fast mode Plus enable
	 */
	HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C3);
	/* USER CODE BEGIN I2C3_Init 2 */

	/* USER CODE END I2C3_Init 2 */

}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void) {

	/* USER CODE BEGIN TIM2_Init 0 */

	/* USER CODE END TIM2_Init 0 */

	TIM_MasterConfigTypeDef sMasterConfig = { 0 };
	TIM_OC_InitTypeDef sConfigOC = { 0 };

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 170 - 1;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 4294967295;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_OC_Init(&htim2) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig)
			!= HAL_OK) {
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_TIMING;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_OC_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM2_Init 2 */

	/* USER CODE END TIM2_Init 2 */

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
	huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
	huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	if (HAL_UART_Init(&huart2) != HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8)
			!= HAL_OK) {
		Error_Handler();
	}
	if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART2_Init 2 */

	/* USER CODE END USART2_Init 2 */

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
	GPIO_InitTypeDef GPIO_InitStruct = { 0 };
	/* USER CODE BEGIN MX_GPIO_Init_1 */

	/* USER CODE END MX_GPIO_Init_1 */

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOF_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOA, LED_FAULT_Pin | SW_MOTOR_POWER_LED_Pin,
			GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(BTN_HOME_LED_GPIO_Port, BTN_HOME_LED_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pins : LED_FAULT_Pin SW_MOTOR_POWER_LED_Pin */
	GPIO_InitStruct.Pin = LED_FAULT_Pin | SW_MOTOR_POWER_LED_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pins : SW_ESTOP_Pin SW_MOTOR_POWER_Pin PAN_SPEED_3_Pin */
	GPIO_InitStruct.Pin = SW_ESTOP_Pin | SW_MOTOR_POWER_Pin | PAN_SPEED_3_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pins : PAN_SPEED_2_Pin PAN_SPEED_1_Pin */
	GPIO_InitStruct.Pin = PAN_SPEED_2_Pin | PAN_SPEED_1_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	/*Configure GPIO pins : TILT_SPEED_3_Pin TILT_SPEED_2_Pin TILT_SPEED_1_Pin BTN_HOME_Pin */
	GPIO_InitStruct.Pin = TILT_SPEED_3_Pin | TILT_SPEED_2_Pin | TILT_SPEED_1_Pin
			| BTN_HOME_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/*Configure GPIO pin : BTN_HOME_LED_Pin */
	GPIO_InitStruct.Pin = BTN_HOME_LED_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(BTN_HOME_LED_GPIO_Port, &GPIO_InitStruct);

	/* USER CODE BEGIN MX_GPIO_Init_2 */

	/* USER CODE END MX_GPIO_Init_2 */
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
