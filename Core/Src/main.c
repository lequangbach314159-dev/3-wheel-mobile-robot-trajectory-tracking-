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
#include <math.h>
#include <stdio.h>
#include "string.h"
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
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
extern UART_HandleTypeDef huart2; 

void SendString(char* s) {
    HAL_UART_Transmit(&huart2, (uint8_t*)s, strlen(s), HAL_MAX_DELAY);
}



#define PWM_MAX 1023
#define PWM_MIN 0
#define V_MAX 1.2f   
#define L 0.133
#define pi 3.141592653589793239
float x_ref; float y_ref; float phi_ref;
float v_ref; float w_ref;
float x_dot, y_dot, phi_dot;
float x_dot2, y_dot2;
float x = 0;
float y = 0;
float v, w, phi = 0;

float pcr=0; float pcl = 0;
float pulsesL=0; float pulsesR=0;
float wr = 0; float wl = 0;
float vr = 0; float vl = 0;
float vr_fil = 0; float vl_fil = 0;
float t = 0; float dt = 0.1;  
float vl_ref; float vr_ref;
uint8_t bam_quy_dao = 0;
float Kp_l = 1200, Ki_l = 400, Kd_l = 30.0;
float integral_l = 0.0f, prev_error_l = 0.0f;
float Kp_r = 1200, Ki_r = 400, Kd_r = 30.0;
float integral_r = 0.0f, prev_error_r = 0.0f;
float pwmr = 0; float pwml = 0;
float vl_prev = 0.0f;
float vr_prev = 0.0f;

uint8_t flag_calculate_velocity = 0;
char msg[50];
uint32_t time_delay;

float Kp_dist = 1.5, Ki_dist = 0.0f, Kd_dist = 0.2f;
float Kp_angle = 3.0f, Ki_angle = 0.0f, Kd_angle = 0.1f;

float err_dist_prev = 0.0f, integral_dist = 0.0f;
float err_angle_prev = 0.0f, integral_angle = 0.0f;

void Control_PID(float x_target, float y_target)
{
    float dx = x_target - x;
    float dy = y_target - y;
    float distance_error = sqrtf(dx*dx + dy*dy);

    float angle_to_target = atan2f(dy, dx);
    float angle_error = angle_to_target - phi;

    while (angle_error > pi) angle_error -= 2*pi;
    while (angle_error < -pi) angle_error += 2*pi;

    integral_dist += distance_error * dt;
    float derivative_dist = (distance_error - err_dist_prev) / dt;
    v_ref = Kp_dist * distance_error + Ki_dist * integral_dist + Kd_dist * derivative_dist;
    err_dist_prev = distance_error;

    integral_angle += angle_error * dt;
    float derivative_angle = (angle_error - err_angle_prev) / dt;
    w_ref = Kp_angle * angle_error + Ki_angle * integral_angle + Kd_angle * derivative_angle;
    err_angle_prev = angle_error;

		if (fabs(v) < 0.1f) v = 0.0f;
		if (fabs(w) < 0.2f) w = 0.0f;
		
		vl_ref = v_ref - (w_ref * L / 2.0);
		vr_ref = v_ref + (w_ref * L / 2.0);
}
void elip_trajectory(){
		x_ref = 1*cos(0.5*t); 
    y_ref = 0.5*sin(0.5*t);
    x_dot = -1*0.5*sin(0.5*t);
    y_dot = 0.5*0.5*cos(0.5*t);
    x_dot2 = -1*0.5*0.5*cos(0.5*t);
    y_dot2 = -0.5*0.5*0.5*sin(0.5*t);

    v_ref = sqrt(x_dot * x_dot + y_dot * y_dot);
    phi_ref = atan2(y_dot, x_dot);
    w_ref = (x_dot * y_dot2 - y_dot * x_dot2) / (x_dot * x_dot + y_dot * y_dot);
		vl_ref = v_ref - (w_ref * 0.133 / 2.0);
		vr_ref = v_ref + (w_ref * 0.133 / 2.0);
}
void cosine_trajectory(){
		x_ref = 0.25*t; 
    y_ref = 1*cos(0.25*t);
    x_dot = 0.25;
    y_dot = -2*0.25*sin(0.25*t);
    x_dot2 = 0.0;
    y_dot2 = -2*0.25*0.25*cos(0.25*t);

    v_ref = sqrt(x_dot * x_dot + y_dot * y_dot);
    phi_ref = atan2(y_dot, x_dot);
    w_ref = (x_dot * y_dot2 - y_dot * x_dot2) / (x_dot * x_dot + y_dot * y_dot);
		vl_ref = v_ref - (w_ref * 0.133 / 2.0);
		vr_ref = v_ref + (w_ref * 0.133 / 2.0);
}
void line_trajectory(){
		x_ref = 0.2*t;																																						
    y_ref = 0.5*t - 3;
    x_dot = 0.2;
    y_dot = 0.5;
		x_dot2 = 0;
		y_dot2 = 0;

    v_ref = sqrt(x_dot * x_dot + y_dot * y_dot);
    phi_ref = atan2(y_dot, x_dot);
    w_ref = (x_dot * y_dot2 - y_dot * x_dot2) / (x_dot * x_dot + y_dot * y_dot);
		vl_ref = v_ref - (w_ref * 0.133 / 2.0);
		vr_ref = v_ref + (w_ref * 0.133 / 2.0);
}
void third_order_trajectory(){
		x_ref = 0.2*t; 
    y_ref = 0.2 * t * t * t - 1* t * t + 1.0*t + 0.5;
    x_dot = 0.2;
    y_dot = 0.6 * t * t - 2.0*t + 1.0;
    x_dot2 = 0.0;
    y_dot2 = 1.2 * t - 2;

    v_ref = sqrt(x_dot * x_dot + y_dot * y_dot);
    phi_ref = atan2(y_dot, x_dot);
    w_ref = (x_dot * y_dot2 - y_dot * x_dot2) / (x_dot * x_dot + y_dot * y_dot);
		vl_ref = v_ref - (w_ref * 0.133 / 2.0);
		vr_ref = v_ref + (w_ref * 0.133 / 2.0);
}
void circle_trajectory(){
		x_ref = 0.5*sin(t);																																						
    y_ref = 0.5*cos(t);
    x_dot = 0.5*cos(t);
    y_dot = -0.5*sin(t);
		x_dot2 = -0.5 * sin(t);
		y_dot2 = -0.5 * cos(t);

    v_ref = sqrt(x_dot * x_dot + y_dot * y_dot);
    phi_ref = atan2(y_dot, x_dot);
    w_ref = (x_dot * y_dot2 - y_dot * x_dot2) / (x_dot * x_dot + y_dot * y_dot);
		vl_ref = v_ref - (w_ref * 0.133 / 2.0);
		vr_ref = v_ref + (w_ref * 0.133 / 2.0);
}
void number_8_trajectory(){
		x_ref = sin(0.25*t);																																						
    y_ref = sin(0.25*t)*cos(0.25*t);
    x_dot = 0.25*cos(0.25*t);
    y_dot = 0.25*(cos(0.25*t)*cos(0.25*t)-sin(0.25*t)*sin(0.25*t));
		x_dot2 = -0.25*0.25*sin(0.25*t);
		y_dot2 = -2*0.25*0.25*sin(2*0.25*t);

    v_ref = sqrt(x_dot * x_dot + y_dot * y_dot);
    phi_ref = atan2(y_dot, x_dot);
    w_ref = (x_dot * y_dot2 - y_dot * x_dot2) / (x_dot * x_dot + y_dot * y_dot);
		vl_ref = v_ref - (w_ref * 0.133 / 2.0);
		vr_ref = v_ref + (w_ref * 0.133 / 2.0);
}

uint16_t pid_left(float vl_ref, float vl) {
    float error = vl_ref - vl;
    integral_l += error * dt;
    if (integral_l > 1000.0f) integral_l = 1000.0f;
    if (integral_l < -1000.0f) integral_l = -1000.0f;
    float derivative = (error - prev_error_l) / dt;
    prev_error_l = error;
    float pwm = Kp_l * error + Ki_l * integral_l + Kd_l * derivative;
    if (pwm > PWM_MAX) pwm = PWM_MAX;
    if (pwm < PWM_MIN) pwm = PWM_MIN;
    return (uint16_t)pwm;
}

uint16_t pid_right(float vr_ref, float vr) {
    float error = vr_ref - vr;
    integral_r += error * dt;
    if (integral_r > 1000.0f) integral_r = 1000.0f;
    if (integral_r < -1000.0f) integral_r = -1000.0f;
    float derivative = (error - prev_error_r) / dt;
    prev_error_r = error;
    float pwm = Kp_r * error + Ki_r * integral_r + Kd_r * derivative;
    if (pwm > PWM_MAX) pwm = PWM_MAX;
    if (pwm < PWM_MIN) pwm = PWM_MIN;
    return (uint16_t)pwm;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
    if(GPIO_Pin == GPIO_PIN_0){
        pcl++;
    }else if (GPIO_Pin == GPIO_PIN_1){
				pcr++;
		}
}
float filter_vl(float vl_raw, float dis_threshold) {
    float diff = vl_raw - vl_prev;
    float alpha = fabs(diff) / dis_threshold;
    if (alpha > 1.0f) alpha = 1.0f;
    float vl_filtered = alpha * vl_raw + (1.0f - alpha) * vl_prev;
    vl_prev = vl_filtered;
    return vl_filtered;
}
float filter_vr(float vr_raw, float dis_threshold) {
    float diff = vr_raw - vr_prev;
    float alpha = fabs(diff) / dis_threshold;
    if (alpha > 1.0f) alpha = 1.0f;
    float vr_filtered = alpha * vr_raw + (1.0f - alpha) * vr_prev;
    vr_prev = vr_filtered;
    return vr_filtered;
}

void calculate_velocity() { 
		//__disable_irq();
		pulsesL = pcl; 
		pulsesR = pcr; 
		pcl = 0;
		pcr = 0;
		//__enable_irq();
		wr = 2 * 3.1415926535 * pulsesR / (20*0.1);
		wl = 2 * 3.1415926535 * pulsesL / (20*0.1);
		vl = 0.033 * wl; 
		vr = 0.033 * wr;
		vl_fil = filter_vl((0.033 * wl), 10); 
		vr_fil = filter_vr((0.033 * wr), 10);	
}
void kinematic_model() {
	v = (vl+vr)/2;    
  w = (vr-vl)/0.133;
	x_dot = v * cos(phi);    
  y_dot = v * sin(phi);    
  phi_dot = w;         		
	x += x_dot * dt;
  y += y_dot * dt;																												
  phi += phi_dot * dt;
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
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, 1);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, 0);	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, 0);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, 1);	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		//HAL_TIM_Base_Start_IT(&htim2);
		if(HAL_GetTick() - time_delay >= 100){
		time_delay = HAL_GetTick();
		
		//line_trajectory();
		circle_trajectory();
		//elip_trajectory();
		//cosine_trajectory();
		//third_order_trajectory();
		//number_8_trajectory();
		Control_PID(x_ref,y_ref);
			
		calculate_velocity();				
		pwml = pid_left(vl_ref, vl);
		pwmr = pid_right(vr_ref, vr);
		kinematic_model();
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwml);	//left wheel
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwmr);  //right wheel
		sprintf(msg, "%.2f, %.2f; ",x ,y);
		//sprintf(msg, "%.4f, %.4f\n\r", vl, vr);
		SendString(msg);  
		t+=dt;
		}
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 63;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1023;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 7199;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 1199;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA0 PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB6 PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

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
