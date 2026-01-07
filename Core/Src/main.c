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
#include <math.h>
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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi2;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */

int __io_putchar(int ch) {
	HAL_UART_Transmit(&huart2, (uint8_t*) &ch, 1, 10);
	return ch;
}

#define 			ADDR		0X3F
#define 			CTRL		0X04
#define 			WHOAMI		0X01
#define 			STATUS		0X05
#define 			TEMPL_OUT	0X06
#define 			TEMPH_OUT	0X07

typedef enum {
	MODE_LOW_ODR,
	MODE_ONE_SHOT_MODE,
	MODE_25HZ,
	MODE_50HZ,
	MODE_100HZ,
	MODE_200HZ
} STTS22H_Mode;

typedef enum {
	STTS22H_OK, STTS22H_ERROR
} STTS22H_Status;

int16_t az_raw;

int16_t ay_raw;

int16_t ax_raw;

float az_g = 0.0f;

float ay_g = 0.0f;

float ax_g = 0.0f;

int32_t az_bias = 0;

int32_t ay_bias = 0;

int32_t ax_bias = 0;

// Gyroscope variables
int16_t gx_raw;

int16_t gy_raw;

int16_t gz_raw;

float gx_dps = 0.0f;

float gy_dps = 0.0f;

float gz_dps = 0.0f;

static float gyro_bias_x = 0.0f;

static float gyro_bias_y = 0.0f;

static float gyro_bias_z = 0.0f;

float angle_x = 0.0f;

float angle_y = 0.0f;

float angle_z = 0.0f;

bool possible_fall = false;
bool fall_confirmed = false;
bool human_present = false;


bool reset_requested = false;

#define 		SPI_READ_BIT			0X80
#define			SPI_WRITE_BIT			0X7F

#define 		IMU_CS_LOW()			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET)
#define 		IMU_CS_HIGH()			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET)

#define			CTRL1					0X10
#define 		CTRL2					0X11
#define 		CTRL3					0X12
#define 		CTRL6					0X15

#define			CTRL8					0X17
#define 		TEMP_L					0x20
#define 		TEMP_H					0x21

#define 		GYRO_SAMPLES			500
#define 		ACCEL_SAMPLES			200
#define 		FIFO_CTRL4				0x0A

#define 		ACC_THRESHOLD			2.0f
#define 		ANGLE_THRESHOLD			45.0f
//#define 		DT						0.03

#define 		BODY_TEMP_L				29.0f
#define			BODY_TEMP_H				40.0f

uint32_t fall_timestamp = 0;

void I2C_Ready(void) {

	for (uint8_t addr = 1; addr < 127; addr++) {
		if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 1, HAL_MAX_DELAY)
				== HAL_OK) {

			char msg[64];

			int len = snprintf(msg, sizeof(msg),
					"\nDevice address is : 0x%02X\n\r", addr);

			HAL_UART_Transmit(&huart2, (uint8_t*) msg, len, HAL_MAX_DELAY);
		}

	}

}

uint8_t I2C_ReadRegister(uint8_t addr, uint8_t reg) {

	uint8_t data;

	if (HAL_I2C_Mem_Read(&hi2c1, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &data, 1,
	HAL_MAX_DELAY) == HAL_OK) {
		char msg1[64];

		int len1 = snprintf(msg1, sizeof(msg1),
				"The register default value is: 0x%02X\n\r", data);

		HAL_UART_Transmit(&huart2, (uint8_t*) msg1, len1, HAL_MAX_DELAY);
	}

	return data;
}

void WriteRegister(uint8_t addr, uint8_t reg, uint8_t value) {

	if (HAL_I2C_Mem_Write(&hi2c1, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &value,
			1, HAL_MAX_DELAY) == HAL_OK) {

		char msg2[64];

		int len2 = snprintf(msg2, sizeof(msg2), "The register value is 0x%02X",
				value);

		HAL_UART_Transmit(&huart2, (uint8_t*) msg2, len2, HAL_MAX_DELAY);
	}
}

void BusyWait() {
	while (I2C_ReadRegister(ADDR, STATUS) & 0X01) {
//		Busy wait
	}
}

int16_t I2C_ReadTemperature() {

	uint8_t temp_l = I2C_ReadRegister(ADDR, TEMPL_OUT); //Always recall that when you are reading the register values, that you mut\st always use uint8_t
	uint8_t temp_h = I2C_ReadRegister(ADDR, TEMPH_OUT);

	return (int16_t) (temp_h << 8 | temp_l);
}

uint8_t I2C_SetMode(STTS22H_Mode mode) {
//	Always recall,that every time before you change the mode of the i2c device, that you ,must
//	change put the free run mode and the low_odr modes to low

	uint8_t reg_ctrl = 0;

	HAL_I2C_Mem_Read(&hi2c1, ADDR << 1, CTRL, I2C_MEMADD_SIZE_8BIT, &reg_ctrl,
			1, HAL_MAX_DELAY);

	reg_ctrl &= ~(1 << 2);
	reg_ctrl &= ~(1 << 7);

	if (mode == MODE_LOW_ODR) {
		reg_ctrl |= (1 << 7);
	} else {
		reg_ctrl &= ~(1 << 7);
	}

	if (mode == MODE_ONE_SHOT_MODE) {
		reg_ctrl |= (1 << 0);
	}

	else {
		reg_ctrl &= ~(1 << 0);
	}

	if (mode == MODE_25HZ || mode == MODE_50HZ || mode == MODE_100HZ
			|| mode == MODE_200HZ) {
		reg_ctrl |= (1 << 2);

		switch (mode) {

		case MODE_25HZ:
			reg_ctrl &= ~(3 << 4);
			break;

		case MODE_50HZ:
			reg_ctrl &= ~(3 << 4);
			reg_ctrl |= (1 << 4);
			break;

		case MODE_100HZ:
			reg_ctrl &= ~(3 << 4);
			reg_ctrl |= (2 << 4);
			break;

		case MODE_200HZ:
			reg_ctrl &= ~(3 << 4);
			reg_ctrl |= (3 << 4);
			break;

		default:
//			return STTS22H_ERROR;
			printf("Enter the correct operating mode\n\r");

		}
	}

	char msg5[64];

	int len5 = snprintf(msg5, sizeof(msg5),
			"Value in control register is : 0x%02X", reg_ctrl);

	HAL_UART_Transmit(&huart2, (uint8_t*) msg5, len5, HAL_MAX_DELAY);

	return reg_ctrl;

}

float STTS22H_ConvertedTemperature() {
	int16_t raw = I2C_ReadTemperature();
	return raw / 100.0f;
}

void I2C_LOW_ODR(STTS22H_Mode mode) {
	uint8_t low_odr = I2C_SetMode(mode);

	HAL_I2C_Mem_Write(&hi2c1, ADDR << 1, CTRL, I2C_MEMADD_SIZE_8BIT, &low_odr,
			1, HAL_MAX_DELAY);

	BusyWait();

	float temp = STTS22H_ConvertedTemperature();

	char txt[64];

	int wid = snprintf(txt, sizeof(txt), "The temperature(l) is : %.2f C",
			temp);

	HAL_UART_Transmit(&huart2, (uint8_t*) txt, wid, HAL_MAX_DELAY);

}

float I2C_Free_Run(STTS22H_Mode mode) {

	uint8_t free_run = I2C_SetMode(mode);

	HAL_I2C_Mem_Write(&hi2c1, ADDR << 1, CTRL, I2C_MEMADD_SIZE_8BIT, &free_run,
			1, HAL_MAX_DELAY);

	float temp = STTS22H_ConvertedTemperature();

	char msg6[64];

	int wid1 = snprintf(msg6, sizeof(msg6), "The temperature(f) is : %.2f C",
			temp);

	HAL_UART_Transmit(&huart2, (uint8_t*) msg6, wid1, HAL_MAX_DELAY);

	return temp;
}

void I2C_One_Shot() {
	uint8_t one_shot = I2C_SetMode(MODE_ONE_SHOT_MODE);

	HAL_I2C_Mem_Write(&hi2c1, ADDR << 1, CTRL, I2C_MEMADD_SIZE_8BIT, &one_shot,
			1, HAL_MAX_DELAY);

	float temp = STTS22H_ConvertedTemperature();

	char msg7[64];

	int wid2 = snprintf(msg7, sizeof(msg7), "The temperature(o) is %0.2f C\n\r",
			temp);

	HAL_UART_Transmit(&huart2, (uint8_t*) msg7, wid2, HAL_MAX_DELAY);
}

uint8_t SPI_Read(uint8_t reg, char *name) {
	uint8_t read_tx[2];

	uint8_t read_rx[2];

	read_tx[0] = reg | SPI_READ_BIT;
	read_tx[1] = 0x00;

	IMU_CS_LOW();

	HAL_SPI_TransmitReceive(&hspi2, read_tx, read_rx, 2, HAL_MAX_DELAY);

	IMU_CS_HIGH();

	char msg[64];

	int len = snprintf(msg, sizeof(msg),
			"\nValue in the %s register is: 0x%02X\n\r", name, read_rx[1]);

	HAL_UART_Transmit(&huart2, (uint8_t*) msg, len, HAL_MAX_DELAY);

	return read_rx[1];

}

void SPI_Write(uint8_t reg, uint8_t value) {
	uint8_t write_tx[2];

	write_tx[0] = reg & SPI_WRITE_BIT;
	write_tx[1] = value;

	IMU_CS_LOW();

	HAL_SPI_Transmit(&hspi2, write_tx, 2, HAL_MAX_DELAY);

	IMU_CS_HIGH();
}

void IMU_Accel_Read(int16_t *az_raw, int16_t *ay_raw, int16_t *ax_raw) {
	uint8_t accel_read_tx[7];
	uint8_t accel_read_rx[7];

	accel_read_tx[0] = 0x28 | SPI_READ_BIT;
	accel_read_tx[1] = 0x00;

	IMU_CS_LOW();

	HAL_SPI_TransmitReceive(&hspi2, accel_read_tx, accel_read_rx, 7,
	HAL_MAX_DELAY);

	IMU_CS_HIGH();

	*az_raw = (int16_t) ((accel_read_rx[2] << 8 | accel_read_rx[1]) - az_bias);

	*ay_raw = (int16_t) ((accel_read_rx[4] << 8 | accel_read_rx[3]) - ay_bias);

	*ax_raw = (int16_t) ((accel_read_rx[6] << 8 | accel_read_rx[5]) - ax_bias);

	char msg[64];

	int len = snprintf(msg, sizeof(msg), "\n az_raw : %d ay_raw : %d ax_raw : %d", *az_raw, *ay_raw, *ax_raw);

	HAL_UART_Transmit(&huart2, (uint8_t *)msg, len, HAL_MAX_DELAY);
}

void IMU_Accel_Read_Conv(float *az_g, float *ay_g, float *ax_g) {
	IMU_Accel_Read(&az_raw, &ay_raw, &ax_raw);

	*az_g = az_raw * 0.000061f;

	*ay_g = ay_raw * 0.000061f;

	*ax_g = ax_raw * 0.000061f;

	char msg1[64];

	int len1 = snprintf(msg1, sizeof(msg1),
			"\nA_z : %.3f A_y : %.3f A_x : %.3f \n\r", *az_g, *ay_g, *ax_g);

	HAL_UART_Transmit(&huart2, (uint8_t*) msg1, len1, HAL_MAX_DELAY);

//	*az_g = az_raw * 0.000061f;
//
//	*ay_g = ay_raw * 0.000061f;
//
//	*ax_g = ax_raw * 0.000061f;
}

//I want to calibrate the accelerometer

void IMU_Calibrate_Accel(int32_t *az_bias, int32_t *ay_bias, int32_t *ax_bias){

	IMU_Accel_Read(&az_raw, &ay_raw, &ax_raw);

	int32_t sum_z = 0;

	int32_t sum_y = 0;

	int32_t sum_x = 0;

	for(int i = 0; i < ACCEL_SAMPLES; i++){

		sum_z +=  az_raw;

		sum_y +=  ay_raw;

		sum_x +=  ax_raw;

	}

	 *az_bias = (sum_z / ACCEL_SAMPLES) - 16000;

	 *ay_bias = sum_y / ACCEL_SAMPLES;

	 *ax_bias = sum_x / ACCEL_SAMPLES;


}

void IMU_Gyro_Read(int16_t *gx_raw, int16_t *gy_raw, int16_t *gz_raw) {
	uint8_t gyro_read_tx[7];
	uint8_t gyro_read_rx[7];

	gyro_read_tx[0] = 0x22 | SPI_READ_BIT;
	gyro_read_tx[1] = 0X00;

	IMU_CS_LOW();

	HAL_SPI_TransmitReceive(&hspi2, gyro_read_tx, gyro_read_rx, 7,
	HAL_MAX_DELAY);

	IMU_CS_HIGH();

	*gx_raw = (int16_t) (gyro_read_rx[2] << 8 | gyro_read_rx[1]);

	*gy_raw = (int16_t) (gyro_read_rx[4] << 8 | gyro_read_rx[3]);

	*gz_raw = (int16_t) (gyro_read_rx[6] << 8 | gyro_read_rx[5]);

}

void IMU_Gyro_Read_Conv(float *gx_dps, float *gy_dps, float *gz_dps) {
	IMU_Gyro_Read(&gx_raw, &gy_raw, &gz_raw);

	*gx_dps = gx_raw * 0.00875;

	*gy_dps = gy_raw * 0.00875;

	*gz_dps = gz_raw * 0.00875;

	char msg2[64];

	int len2 = snprintf(msg2, sizeof(msg2),
			"G_x : %.3f G_y : %.3f  G_z : %.3f ", *gx_dps, *gy_dps, *gz_dps);

	HAL_UART_Transmit(&huart2, (uint8_t*) msg2, len2, HAL_MAX_DELAY);

//	*gx_dps = gx_raw * 0.00875;
//
//	*gy_dps = gy_raw * 0.00875;
//
//	*gz_dps = gz_raw * 0.00875;
}

int16_t IMU_Read_Temp() {
	uint8_t temp_l = SPI_Read(TEMP_L, "Temp_l"); // Recall that all the times when you are reading the registers you will always use the int8_t data type!
	uint8_t temp_h = SPI_Read(TEMP_H, "Temp_h");

	return (int16_t) (temp_h << 8 | temp_l);
}

void IMU_Read_Temp_Conv() {
	int16_t raw = IMU_Read_Temp();

	float temperature = 25.0f + (raw / 256.0f);

	char msg[64];

	int len = snprintf(msg, sizeof(msg), "Temperature is : %.3f", temperature);

	HAL_UART_Transmit(&huart2, (uint8_t*) msg, len, HAL_MAX_DELAY);
}

void Gyro_Calibrate(float *gyro_bias_x, float *gyro_bias_y, float *gyro_bias_z) {
	int32_t sum_x = 0;

	int32_t sum_y = 0;

	int32_t sum_z = 0;

	for (int i = 0; i < GYRO_SAMPLES; i++) {
		IMU_Gyro_Read(&gx_raw, &gy_raw, &gz_raw);

		sum_x += gx_raw;

		sum_y += gy_raw;

		sum_z += gz_raw;

	}

	*gyro_bias_x = (float) sum_x / GYRO_SAMPLES;

	*gyro_bias_y = (float) sum_y / GYRO_SAMPLES;

	*gyro_bias_z = (float) sum_z / GYRO_SAMPLES;
}

void IMU_Gyro_Calibrated_Read(int16_t *gx_raw, int16_t *gy_raw, int16_t *gz_raw) {

//	Gyro_Calibrate(&gyro_bias_x, &gyro_bias_y, &gyro_bias_z);

	uint8_t gyro_read_tx[7];
	uint8_t gyro_read_rx[7];

	gyro_read_tx[0] = 0x22 | SPI_READ_BIT;
	gyro_read_tx[1] = 0X00;

	IMU_CS_LOW();

	HAL_SPI_TransmitReceive(&hspi2, gyro_read_tx, gyro_read_rx, 7,
	HAL_MAX_DELAY);

	IMU_CS_HIGH();

	*gx_raw =
			(int16_t) ((gyro_read_rx[2] << 8 | gyro_read_rx[1]) - gyro_bias_x);

	*gy_raw =
			(int16_t) ((gyro_read_rx[4] << 8 | gyro_read_rx[3]) - gyro_bias_y);

	*gz_raw =
			(int16_t) ((gyro_read_rx[6] << 8 | gyro_read_rx[5]) - gyro_bias_z);

}

void IMU_Gyro_Calibrated_Read_Conv(float *gx_dps, float *gy_dps, float *gz_dps) {
	IMU_Gyro_Calibrated_Read(&gx_raw, &gy_raw, &gz_raw);

	*gx_dps = gx_raw * 0.00875;

	*gy_dps = gy_raw * 0.00875;

	*gz_dps = gz_raw * 0.00875;

	char msg2[64];

	int len2 = snprintf(msg2, sizeof(msg2),
			"\nCalibrated \n\r G_x : %.3f G_y : %.3f  G_z : %.3f \n\r", *gx_dps,
			*gy_dps, *gz_dps);

	HAL_UART_Transmit(&huart2, (uint8_t*) msg2, len2, HAL_MAX_DELAY);
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI2_Init(void);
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

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */

	//  This is done to ensure that there is communication
	SPI_Read(0X0F, "Whoami");

	//  I now want to power on the accelerometer (Mark you that the accelerometer register is CTRL1)
	uint8_t accelerometer = SPI_Read(CTRL1, "Accelerometer");

	accelerometer &= 0x00;

	accelerometer |= 0X24;

	SPI_Write(CTRL1, accelerometer);

	//  SPI_Read(CTRL1, "Accelerometer2");

	//  I want to do register auto-increment (Mark you that the if_inc register is CTRL3)

	uint8_t if_inc = SPI_Read(CTRL3, "If-Inc");

	if_inc &= 0x00;

	if_inc |= 0x44;

	SPI_Write(CTRL3, if_inc);

	//  SPI_Read(CTRL3, "If-Inc2");

	//  I want to set the full-scale to 2g. (Mark you that Fs register is CTRL8)

	uint8_t fs = SPI_Read(CTRL8, "Fullscale");

	fs &= 0x00;

	fs |= 0xFC;

	SPI_Write(CTRL8, fs);

	//  SPI_Read(CTRL8, "fs2");

	//  Now we are ready to read the accelerometer data

	//   Power on the gyroscope(Mark you that the gyroscope register is

	uint8_t gyroscope = SPI_Read(CTRL2, "Gyroscope");

	gyroscope &= 0x00;

	gyroscope |= 0X04;  //high performance and at a frequency of 30Hz

	SPI_Write(CTRL2, gyroscope);

	//  Set Full Scale for the Gyroscope

	uint8_t gyro_fs = SPI_Read(CTRL6, "Gyro_fs");

	gyro_fs &= 0x00;

	gyro_fs |= 0x01;

	SPI_Write(CTRL6, gyro_fs);

	//  SPI_Read(CTRL6, "Gyro_fs2");

	//  Now we can read the Gyroscope registers(Check out the function IMU_Gyro_Read())

	Gyro_Calibrate(&gyro_bias_x, &gyro_bias_y, &gyro_bias_z);

	IMU_Calibrate_Accel(&az_bias, &ay_bias, &ax_bias);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//		IMU_Gyro_Read_Conv();

		if(reset_requested){

			reset_requested = false;

			possible_fall = false;
			fall_confirmed = false;
			human_present = false;

			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);

			angle_x = 0.0;
			angle_y = 0.0;
			angle_z = 0.0;

			fall_timestamp = 0;

		}



		IMU_Accel_Read_Conv(&az_g, &ay_g, &ax_g);

		float acc_mag = sqrtf(az_g * az_g + ay_g * ay_g + ax_g * ax_g);

//		printf("The acceleration Magnitude is : %.3f", acc_mag);

		char msg[64];

		int len = snprintf(msg, sizeof(msg),
				"\nMagnitude of acceleration is: %.3f\n\r", acc_mag);

		HAL_UART_Transmit(&huart2, (uint8_t*) msg, len, HAL_MAX_DELAY);

//		HAL_Delay(500);

		// First of all, please confirm that the gyro angle is beyond vertical

//		IMU_Gyro_Read_Conv(&gx_dps, &gy_dps, &gz_dps);

		IMU_Gyro_Calibrated_Read_Conv(&gx_dps, &gy_dps, &gz_dps);

		static uint32_t last_tick = 0;

		uint32_t now = HAL_GetTick();

		float dt = (now - last_tick) / 1000.0f;

		last_tick = now;

		angle_x += gx_dps * dt;
		angle_y += gy_dps * dt; //Intergration with respect to time


		char msg1[64];

		int len1 = snprintf(msg1, sizeof(msg1),
				"\nAngle_x : %.3f Angle_y : %.3f\n\r", angle_x,
				angle_y);

		HAL_UART_Transmit(&huart2, (uint8_t*) msg1, len1, HAL_MAX_DELAY);

		if (acc_mag > ACC_THRESHOLD
				&& (fabs(angle_x) > ANGLE_THRESHOLD
						|| fabs(angle_y) > ANGLE_THRESHOLD)) {

			possible_fall = true;
			fall_timestamp = HAL_GetTick();
		}

		if (possible_fall) {
			if (acc_mag < 1.2f) {
				if (HAL_GetTick() - fall_timestamp > 2000) {
					fall_confirmed = true;
				}
			}

		}

		float temperature = I2C_Free_Run(MODE_200HZ);

		char msg2[64];

		int len2 = snprintf(msg2, sizeof(msg2), "\nTemperature : %.3f\n\r",
				temperature);

		HAL_UART_Transmit(&huart2, (uint8_t*) msg2, len2, HAL_MAX_DELAY);

		if (fall_confirmed) {
			if (temperature >= BODY_TEMP_L && temperature <= BODY_TEMP_H) {

				human_present = true;

			}
		}

		else {
			human_present = false;
		}

		if(human_present){
			HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_7);

			char msg4[64];

			int len4 = snprintf (msg4, sizeof(msg4), "\nActual fall has been detected!\n\r");

			HAL_UART_Transmit(&huart2, (uint8_t *)msg4, len4, HAL_MAX_DELAY);


		}

		HAL_Delay(500);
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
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
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10D19CE4;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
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
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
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
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);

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
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB6 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PC7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(GPIO_Pin);

  /* NOTE: This function should not be modified, when the callback is needed,
           the HAL_GPIO_EXTI_Callback could be implemented in the user file
   */
  if(GPIO_Pin == GPIO_PIN_13){
	  reset_requested = true;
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
