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

#include <math.h>
#include <stdio.h>

#include "bmp180.h"
#include "bmp180_port_stm32f4.h"
#include "qmc5883p.h"
#include "qmc5883p_port_stm32f4.h"
#include "mpu6050.h"
#include "mpu6050_port_stm32f4.h"
#include "madgwick_ahrs.h"
#include "mahony_ahrs.h"
#include "mag_calibration.h"
#include "telemetry.h"
#include "mag_cal_storage.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define GYRO_CAL_SAMPLES        200
#define GYRO_CAL_SAMPLE_MS      10
#define GYRO_CAL_MAX_SPREAD     100   /* ~6 deg/s */
#define GYRO_CAL_MAX_ATTEMPTS   3

#define BTN_LONG_PRESS_MS       1000
#define MAG_CAL_MIN_DURATION_MS 10000
#define MAG_CAL_MAX_DURATION_MS 60000
#define MAG_CAL_CHECK_MS        2000
#define MAG_CAL_SAMPLE_MS       100
#define MAG_CAL_LED_STEP_MS     250

#define AXIS_DEBUG_OUTPUT       0

#define LOOP_PERIOD_US          10000
#define TELEMETRY_PERIOD_MS     15

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

MPU6050_Handle_t mpu6050_handle;
MPU6050_Inertial_t inertial_data;

QMC5883P_Handle_t qmc5883p_handle;
QMC5883P_MAGNETOMETER_t magnetic_data;

BMP180_Handle_t bmp180_handle;
BMP180_Data_t barometer_data;

Madgwick_t madgwick_data;
EulerAngles_t madgwick_euler;

float ax, ay, az;
float gx, gy, gz;
float mx, my, mz;

float heading;

float gyro_bias_x = 0.0f, gyro_bias_y = 0.0f, gyro_bias_z = 0.0f; // ham LSB

MagCal_t mag_cal;

// Debugger'da izlemek icin
volatile int8_t mag_cal_last_result = MAG_CAL_OK;
volatile uint32_t mpu6050_recover_count = 0;
volatile uint32_t qmc5883p_recover_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static int8_t Gyro_Calibrate_Bias(void);
static uint8_t Button_Long_Pressed(void);
static int8_t Mag_Calibration_Run(void);
static void LED_Show_Result(uint16_t pin);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
	MX_I2C1_Init();
	MX_TIM2_Init();
	MX_USART2_UART_Init();

	/* USER CODE BEGIN 2 */

	///INIT SENSORS
	while (1) {
		int8_t err1 = MPU6050_Port_STM32_Init(&mpu6050_handle, &hi2c1);
		int8_t err2 = QMC5883P_Port_STM32_Init(&qmc5883p_handle, &hi2c1);
		int8_t err3 = BMP180_Port_STM32_Init(&bmp180_handle, &hi2c1);

		if (err1 == 0 && err2 == 0 && err3 == 0)
			break;
		HAL_Delay(100);
	}

	///LOAD MAGNETOMETER CALIBRATION
	// Flash'ta kayit yoksa varsayilan kalibrasyonu kullan
	if (MagCalStorage_Load(&mag_cal) != MAGCAL_STORAGE_OK) {
		MagCal_Set_Manual(&mag_cal, 3232.4f, 837.0f, 2553.0f, // Hard-Iron Offset (X, Y, Z)
				1.1809f, 0.0124f, 0.1332f,  // Soft-Iron Row 1
				0.0124f, 0.9834f, -0.0188f, // Soft-Iron Row 2
				0.1332f, -0.0188f, 0.8767f  // Soft-Iron Row 3
				);
	}

	///GYRO BIAS CALIBRATION
	if (Gyro_Calibrate_Bias() != 0) {
		// Bias'siz devam, kirmizi LED yanik kalir
		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
	}

	///INIT MADGWICK
	Madgwick_Init(&madgwick_data, 0.1f);

	///INIT TELEMETRY
	Telemetry_Init(&huart2, TELEMETRY_PERIOD_MS);

	///START TIMER

	HAL_TIM_Base_Start(&htim2);
	uint32_t last_micros = __HAL_TIM_GET_COUNTER(&htim2);
	uint32_t next_loop_us = last_micros; // Sonraki turun baslangici (us)

	/////////////////

	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */

		///SABIT DONGU HIZI (100 Hz)
		// (int32_t) fark, sayac tasmasinda da dogru calisir
		while ((int32_t) (__HAL_TIM_GET_COUNTER(&htim2) - next_loop_us) < 0) {
		}
		next_loop_us += LOOP_PERIOD_US;
		// Cok geride kaldiysak kacan turlari atla
		if ((int32_t) (__HAL_TIM_GET_COUNTER(&htim2) - next_loop_us) > 0) {
			next_loop_us = __HAL_TIM_GET_COUNTER(&htim2) + LOOP_PERIOD_US;
		}

		///MAGNETOMETER CALIBRATION (mavi tus 1 sn)
		if (Button_Long_Pressed()) {
			if (Mag_Calibration_Run() == 0) {
				LED_Show_Result(GPIO_PIN_12); // Yesil: basarili
			} else {
				LED_Show_Result(GPIO_PIN_14); // Kirmizi: basarisiz
			}

			// Filtreyi sifirla, kalibrasyon suresi dt'ye girmesin
			Madgwick_Init(&madgwick_data, 0.1f);
			last_micros = __HAL_TIM_GET_COUNTER(&htim2);
			continue;
		}

		//POLL
		BMP180_Poll(&bmp180_handle);

		///UPDATE SENSOR DATA
		int8_t mpu_status = MPU6050_Get_Inertial_Data(&mpu6050_handle,
				&inertial_data);
		int8_t qmc_status = QMC5883P_Get_Magnetic_Data(&qmc5883p_handle,
				&magnetic_data);
		BMP180_Get_Data(&bmp180_handle, &barometer_data);

		///MPU6050 SAGLIK KONTROLU
		// Hata ya da 0,0,0 ivme: sensor resetlenip uykuya dustu. Yeniden ayarla, turu atla.
		if (mpu_status != MPU6050_OK
				|| (inertial_data.accel.accel_x == 0
						&& inertial_data.accel.accel_y == 0
						&& inertial_data.accel.accel_z == 0)) {
			MPU6050_Set_Mode_Default(&mpu6050_handle);
			mpu6050_recover_count++;
			last_micros = __HAL_TIM_GET_COUNTER(&htim2); // dt atlanan sureyi kapsamasin
			continue;
		}

		///QMC5883P SAGLIK KONTROLU
		// Hata ya da 0,0,0: yeniden ayarla, bu tur 6DOF devam et
		uint8_t mag_valid = 1;
		if (qmc_status != QMC5883P_OK
				|| (magnetic_data.x_mag == 0 && magnetic_data.y_mag == 0
						&& magnetic_data.z_mag == 0)) {
			QMC5883P_Set_Mode_Default(&qmc5883p_handle);
			qmc5883p_recover_count++;
			mag_valid = 0;
		}

		///UPDATE DELTATIME
		uint32_t current_micros = __HAL_TIM_GET_COUNTER(&htim2);
		uint32_t delta_micros = current_micros - last_micros;
		last_micros = current_micros;
		float dt = (float) delta_micros / 1000000.0f;

		//ALIGN ORIENTATIONS FOR THIS BOARD
		ax = (float) inertial_data.accel.accel_y;
		ay = -(float) inertial_data.accel.accel_x;
		az = (float) inertial_data.accel.accel_z;

		// Bias ham sensor eksenlerinde cikarilir
		gx = (float) inertial_data.gyro.gyro_y - gyro_bias_y;
		gy = -((float) inertial_data.gyro.gyro_x - gyro_bias_x);
		gz = (float) inertial_data.gyro.gyro_z - gyro_bias_z;

		///MAGNETOMETER UYGULAMASI (3x3 Matrisli kalibrasyon)
		float cal_mx, cal_my, cal_mz;
		MagCal_Apply(&mag_cal, magnetic_data.x_mag, magnetic_data.y_mag,
				magnetic_data.z_mag, &cal_mx, &cal_my, &cal_mz);

		// Manyetometre eksenlerini ivme/gyro eksenlerine esle (olcumle bulundu)
		mx = -cal_my;
		my = cal_mx;
		mz = cal_mz;

		if (!mag_valid) {
			mx = my = mz = 0.0f; // Madgwick 6DOF'a duser
		}

		/// LIVE EXPRESSIONS TESTİ İÇİN BASİT 2D HESAP
		heading = atan2f(my, mx) * (180.0f / M_PI);
		if (heading < 0.0f) {
			heading += 360.0f;
		}

		///UPDATE QUATERNION & EULER
		if (dt > 0.0f && dt < 0.5f) {

			Madgwick_Process_Raw_Data(&madgwick_data, gx, gy, gz, ax, ay, az,
					mx, my, mz, dt);

			madgwick_euler = QuaternionToEulerAngle(madgwick_data.q);

			// +x kuyruga bakiyor; +180 ile yaw = 0 burun kuzeyde olur
			madgwick_euler.yaw += 180.0f;
			if (madgwick_euler.yaw >= 360.0f) {
				madgwick_euler.yaw -= 360.0f;
			}
		}

		///UPDATE TELEMETRY
#if AXIS_DEBUG_OUTPUT
		{
			static uint32_t last_dbg = 0;
			static char dbg_buf[128];
			if (HAL_GetTick() - last_dbg >= 15) { // ~50 Hz
				last_dbg = HAL_GetTick();
				int len = snprintf(dbg_buf, sizeof(dbg_buf),
						"%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
						(unsigned long) last_dbg, (int) ax, (int) ay, (int) az,
						(int) gx, (int) gy, (int) gz, (int) magnetic_data.x_mag,
						(int) magnetic_data.y_mag, (int) magnetic_data.z_mag);
				if (len > 0 && len < (int) sizeof(dbg_buf)) {
					HAL_UART_Transmit(&huart2, (uint8_t*) dbg_buf, (uint16_t) len, 20);
				}
			}
		}
#else
		Telemetry_Update(madgwick_euler.roll, madgwick_euler.pitch,
				madgwick_euler.yaw, barometer_data.altitude_m);
#endif
	}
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
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
	RCC_OscInitStruct.HSEState = RCC_HSE_ON;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	RCC_OscInitStruct.PLL.PLLM = 4;
	RCC_OscInitStruct.PLL.PLLN = 168;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = 4;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
		Error_Handler();
	}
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
	hi2c1.Init.ClockSpeed = 100000;
	hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN I2C1_Init 2 */

	/* USER CODE END I2C1_Init 2 */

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

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 83;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 4294967295;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig)
			!= HAL_OK) {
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
	if (HAL_UART_Init(&huart2) != HAL_OK) {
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
	__HAL_RCC_GPIOH_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOD,
	GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);

	/*Configure GPIO pin : USER_BTN_Pin */
	GPIO_InitStruct.Pin = USER_BTN_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	HAL_GPIO_Init(USER_BTN_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : PD12 PD13 PD14 PD15 */
	GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

	/* USER CODE BEGIN MX_GPIO_Init_2 */
	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief  Kart dururken gyro ortalamasini bias olarak olcer.
 *         Olcum boyunca turuncu LED yanar. Kart oynarsa kirmizi LED yanip soner, tekrar denenir.
 * @retval 0: basarili, -1: basarisiz (bias 0 kalir)
 */
static int8_t Gyro_Calibrate_Bias(void) {
	for (uint8_t attempt = 0; attempt < GYRO_CAL_MAX_ATTEMPTS; attempt++) {
		int32_t sum_x = 0, sum_y = 0, sum_z = 0;
		int16_t min_x = INT16_MAX, min_y = INT16_MAX, min_z = INT16_MAX;
		int16_t max_x = INT16_MIN, max_y = INT16_MIN, max_z = INT16_MIN;
		uint16_t count = 0;

		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET);

		// Sensor yeni uyandi, oturmasini bekle
		HAL_Delay(100);

		for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; i++) {
			MPU6050_Inertial_t sample;
			if (MPU6050_Get_Inertial_Data(&mpu6050_handle, &sample) == 0) {
				int16_t x = sample.gyro.gyro_x;
				int16_t y = sample.gyro.gyro_y;
				int16_t z = sample.gyro.gyro_z;

				sum_x += x;
				sum_y += y;
				sum_z += z;
				if (x < min_x) min_x = x;
				if (x > max_x) max_x = x;
				if (y < min_y) min_y = y;
				if (y > max_y) max_y = y;
				if (z < min_z) min_z = z;
				if (z > max_z) max_z = z;
				count++;
			}
			HAL_Delay(GYRO_CAL_SAMPLE_MS);
		}

		HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);

		uint8_t enough_samples = (count >= GYRO_CAL_SAMPLES / 2);
		uint8_t was_still = ((max_x - min_x) <= GYRO_CAL_MAX_SPREAD)
				&& ((max_y - min_y) <= GYRO_CAL_MAX_SPREAD)
				&& ((max_z - min_z) <= GYRO_CAL_MAX_SPREAD);

		if (enough_samples && was_still) {
			gyro_bias_x = (float) sum_x / (float) count;
			gyro_bias_y = (float) sum_y / (float) count;
			gyro_bias_z = (float) sum_z / (float) count;
			return 0;
		}

		// Kirmizi LED 3 kez yanip soner
		for (uint8_t k = 0; k < 6; k++) {
			HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_14);
			HAL_Delay(150);
		}
	}
	return -1;
}

/**
 * @brief  Mavi tus BTN_LONG_PRESS_MS basili tutulunca bir kez 1 doner.
 *         Tekrar tetiklemek icin tus birakilmali. Uzun basma bounce'u zaten eler.
 */
static uint8_t Button_Long_Pressed(void) {
	static uint32_t press_start = 0;
	static uint8_t is_pressed = 0;
	static uint8_t already_fired = 0;

	if (HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin) == GPIO_PIN_SET) {
		if (!is_pressed) {
			is_pressed = 1;
			press_start = HAL_GetTick();
		}
		if (!already_fired && (HAL_GetTick() - press_start) >= BTN_LONG_PRESS_MS) {
			already_fired = 1;
			return 1;
		}
	} else {
		is_pressed = 0;
		already_fired = 0;
	}
	return 0;
}

/**
 * @brief  Manyetometre kalibrasyonu (10-60 sn), basariliysa Flash'a kaydeder.
 *         Kart her yone yavasca cevrilmeli, LED'ler sirayla yanar.
 * @retval 0: basarili, -1: kalite kontrolu gecmedi (eski kalibrasyon kalir),
 *         -2: Flash'a yazilamadi (sadece RAM'de)
 */
static int8_t Mag_Calibration_Run(void) {
	HAL_GPIO_WritePin(GPIOD,
	GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);

	MagCal_Start(&mag_cal);

	// Yesil -> turuncu -> kirmizi -> mavi
	static const uint16_t led_sequence[4] = { GPIO_PIN_12, GPIO_PIN_13,
			GPIO_PIN_14, GPIO_PIN_15 };
	uint8_t current_led = 0xFF;

	uint32_t start_time = HAL_GetTick();
	uint32_t last_sample_time = start_time - MAG_CAL_SAMPLE_MS;

	uint32_t last_check_time = start_time;
	uint8_t finished_early = 0;
	uint8_t buffer_full = 0;

	while ((HAL_GetTick() - start_time) < MAG_CAL_MAX_DURATION_MS) {
		uint32_t now = HAL_GetTick();

		uint8_t led = ((now - start_time) / MAG_CAL_LED_STEP_MS) % 4;
		if (led != current_led) {
			if (current_led != 0xFF) {
				HAL_GPIO_WritePin(GPIOD, led_sequence[current_led], GPIO_PIN_RESET);
			}
			HAL_GPIO_WritePin(GPIOD, led_sequence[led], GPIO_PIN_SET);
			current_led = led;
		}

		if ((now - last_sample_time) >= MAG_CAL_SAMPLE_MS) {
			last_sample_time = now;
			if (QMC5883P_Get_Magnetic_Data(&qmc5883p_handle, &magnetic_data) == 0
					&& !(magnetic_data.x_mag == 0 && magnetic_data.y_mag == 0
							&& magnetic_data.z_mag == 0)) {
				buffer_full = MagCal_Update(&mag_cal, magnetic_data.x_mag,
						magnetic_data.y_mag, magnetic_data.z_mag);
			}
		}

		// Erken bitis kontrolu
		if ((now - start_time) >= MAG_CAL_MIN_DURATION_MS
				&& (now - last_check_time) >= MAG_CAL_CHECK_MS) {
			last_check_time = now;
			if (MagCal_Try_Early_Finish(&mag_cal) == MAG_CAL_OK) {
				finished_early = 1;
				break;
			}
		}

		// Havuz doldu
		if (buffer_full) {
			break;
		}

		HAL_Delay(5);
	}

	HAL_GPIO_WritePin(GPIOD,
	GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);

	if (finished_early) {
		mag_cal_last_result = MAG_CAL_OK;
	} else {
		mag_cal_last_result = MagCal_Finish(&mag_cal);
	}
	if (mag_cal_last_result != MAG_CAL_OK) {
		return -1;
	}

	if (MagCalStorage_Save(&mag_cal) != MAGCAL_STORAGE_OK) {
		return -2;
	}
	return 0;
}

/**
 * @brief  LED'i 1 sn yakar (kalibrasyon sonucu).
 */
static void LED_Show_Result(uint16_t pin) {
	HAL_GPIO_WritePin(GPIOD, pin, GPIO_PIN_SET);
	HAL_Delay(1000);
	HAL_GPIO_WritePin(GPIOD, pin, GPIO_PIN_RESET);
}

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
