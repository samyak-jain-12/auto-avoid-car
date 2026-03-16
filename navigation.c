#include "stm32f4xx_hal.h"
#include "stm32f4xx_ll_rcc.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Ports
#define M1_IN1_PORT      GPIOA
#define M1_IN2_PORT      GPIOA
#define M2_IN3_PORT      GPIOC   
#define M2_IN4_PORT      GPIOC
#define M1_PWM_PORT      GPIOB
#define M2_PWM_PORT      GPIOB

// Direction pins
#define M1_IN1_PIN       GPIO_PIN_0        // PA0
#define M1_IN2_PIN       GPIO_PIN_1        // PA1
#define M2_IN3_PIN       GPIO_PIN_0        // PC0
#define M2_IN4_PIN       GPIO_PIN_1        // PC1

// PWM pins
#define M1_PWM_PIN       GPIO_PIN_6        // PB6 – TIM4 CH1 (Motor1 ENA)
#define M2_PWM_PIN       GPIO_PIN_7        // PB7 – TIM4 CH2 (Motor2 ENB)

// Timer
#define TIMx             TIM4
#define TIMx_CH1         TIM_CHANNEL_1
#define TIMx_CH2         TIM_CHANNEL_2
#define PWM_FREQ         10000UL         
#define PERIOD_COUNTS    100UL        

// Directions
#define FORWARD          1
#define BACKWARD         2
#define STOPPED          0
#define MOTOR1           1   
#define MOTOR2           2   


TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart6;        // GPS (USART6)
UART_HandleTypeDef huart2;        // XBee / PC (USART2)


uint8_t  gps_rx_byte;
char     gps_rx_buffer[128];
uint8_t  gps_rx_index = 0;


uint8_t  xbee_rx_byte;
char     xbee_rx_buffer[64];
uint8_t  xbee_rx_index = 0;


volatile float GPS_Latitude  = 0.0f;
volatile float GPS_Longitude = 0.0f;


volatile float Target_Latitude  = 0.0f;
volatile float Target_Longitude = 0.0f;
volatile uint8_t Target_Set = 0;     // 1 when we have a valid target


void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM4_Init(void);
void UART2_Init(void);
void UART6_Init(void);
void Motor_Control(uint8_t motor, uint8_t dir, uint8_t speed);
void Error_Handler(void);


void Drive_Forward(uint8_t speed);
void Drive_Backward(uint8_t speed);
void Drive_Stop(void);
void Turn_Left_InPlace(uint8_t speed);
void Turn_Right_InPlace(uint8_t speed);


void GPS_Parse_NMEA(char *nmea_sentence);
float Convert_NMEA_To_Decimal(float nmea_val);
void XBee_Parse_Command(char *cmd);
float GPS_Distance_m(float lat1, float lon1, float lat2, float lon2);
void Navigate_To_Target(void);


int main(void)
{
    char tx_buffer[96];

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_TIM4_Init();
    UART2_Init();   // XBee / PC
    UART6_Init();   // GPS

    // Start RX interrupts
    HAL_UART_Receive_IT(&huart6,  &gps_rx_byte,  1);
    HAL_UART_Receive_IT(&huart2, &xbee_rx_byte, 1);

    while (1)
    {
        
        int len = sprintf(tx_buffer,
                          "CUR,%.6f,%.6f,TGT,%.6f,%.6f,SET,%d\r\n",
                          (double)GPS_Latitude,
                          (double)GPS_Longitude,
                          (double)Target_Latitude,
                          (double)Target_Longitude,
                          (int)Target_Set);

        HAL_UART_Transmit(&huart2, (uint8_t*)tx_buffer, len, HAL_MAX_DELAY);

        Navigate_To_Target();

        HAL_Delay(500);
    }
}


static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* Motor1 direction pins: PA0 / PA1 */
    GPIO_InitStruct.Pin = M1_IN1_PIN | M1_IN2_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Motor2 direction pins: PC0 / PC1 */
    GPIO_InitStruct.Pin = M2_IN3_PIN | M2_IN4_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* PWM pins PB6/PB7 – AF2 TIM4 */
    GPIO_InitStruct.Pin = M1_PWM_PIN | M2_PWM_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* USART2 pins PA2/PA3 – AF7 (XBee) */
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}


static void MX_TIM4_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    uint32_t pclk, prescaler;

    __HAL_RCC_TIM4_CLK_ENABLE();  

    pclk = HAL_RCC_GetPCLK1Freq();
    if (LL_RCC_GetAPB1Prescaler() != LL_RCC_APB1_DIV_1)
        pclk *= 2;     

    prescaler = (pclk / (PWM_FREQ * PERIOD_COUNTS)) - 1;

    htim4.Instance = TIM4;
    htim4.Init.Prescaler = prescaler;
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4.Init.Period = PERIOD_COUNTS - 1;
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) Error_Handler();

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
        Error_Handler();

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIMx_CH1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIMx_CH2) != HAL_OK) Error_Handler();

    if (HAL_TIM_PWM_Start(&htim4, TIMx_CH1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Start(&htim4, TIMx_CH2) != HAL_OK) Error_Handler();
}


void UART2_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();

    huart2.Instance        = USART2;
    huart2.Init.BaudRate   = 9600;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits   = UART_STOPBITS_1;
    huart2.Init.Parity     = UART_PARITY_NONE;
    huart2.Init.Mode       = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }

    /* Enable NVIC for USART2 */
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}


void UART6_Init(void)
{
    __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    // PC6 (TX) & PC7 (RX)
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    huart6.Instance = USART6;
    huart6.Init.BaudRate = 9600;
    huart6.Init.WordLength = UART_WORDLENGTH_8B;
    huart6.Init.StopBits = UART_STOPBITS_1;
    huart6.Init.Parity = UART_PARITY_NONE;
    huart6.Init.Mode = UART_MODE_TX_RX;
    huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart6.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart6);

    // Enable NVIC Interrupt for USART6
    HAL_NVIC_SetPriority(USART6_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
}


void Motor_Control(uint8_t motor, uint8_t dir, uint8_t speed)
{
    if (speed > 100) speed = 100;
    uint32_t pulse = (speed * PERIOD_COUNTS) / 100;

    if (motor == MOTOR1)
    {
        __HAL_TIM_SET_COMPARE(&htim4, TIMx_CH1, pulse);

        if (dir == FORWARD)
        {
            HAL_GPIO_WritePin(M1_IN1_PORT, M1_IN1_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(M1_IN2_PORT, M1_IN2_PIN, GPIO_PIN_RESET);
        }
        else if (dir == BACKWARD)
        {
            HAL_GPIO_WritePin(M1_IN1_PORT, M1_IN1_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(M1_IN2_PORT, M1_IN2_PIN, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(M1_IN1_PORT, M1_IN1_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(M1_IN2_PORT, M1_IN2_PIN, GPIO_PIN_RESET);
        }
    }
    else if (motor == MOTOR2)
    {
        __HAL_TIM_SET_COMPARE(&htim4, TIMx_CH2, pulse);

        if (dir == FORWARD)
        {
            HAL_GPIO_WritePin(M2_IN3_PORT, M2_IN3_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(M2_IN4_PORT, M2_IN4_PIN, GPIO_PIN_RESET);
        }
        else if (dir == BACKWARD)
        {
            HAL_GPIO_WritePin(M2_IN3_PORT, M2_IN3_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(M2_IN4_PORT, M2_IN4_PIN, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(M2_IN3_PORT, M2_IN3_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(M2_IN4_PORT, M2_IN4_PIN, GPIO_PIN_RESET);
        }
    }
}


void Drive_Forward(uint8_t speed)
{
    Motor_Control(MOTOR1, FORWARD,  speed);
    Motor_Control(MOTOR2, FORWARD,  speed);
}

void Drive_Backward(uint8_t speed)
{
    Motor_Control(MOTOR1, BACKWARD, speed);
    Motor_Control(MOTOR2, BACKWARD, speed);
}

void Drive_Stop(void)
{
    Motor_Control(MOTOR1, STOPPED, 0);
    Motor_Control(MOTOR2, STOPPED, 0);
}

void Turn_Left_InPlace(uint8_t speed)
{
    Motor_Control(MOTOR1, BACKWARD, speed);  
    Motor_Control(MOTOR2, FORWARD,  speed);  
}

void Turn_Right_InPlace(uint8_t speed)
{
    Motor_Control(MOTOR1, FORWARD,  speed);  
    Motor_Control(MOTOR2, BACKWARD, speed);  
}


void GPS_Parse_NMEA(char *nmea)
{
    if (strncmp(nmea, "$GPGGA", 6) == 0)
    {
        char *token;
        int field_count = 0;

        token = strtok(nmea, ",");
        while (token != NULL)
        {
            field_count++;
            token = strtok(NULL, ",");

            if (token != NULL)
            {
                if (field_count == 2) {
                    GPS_Latitude = Convert_NMEA_To_Decimal(strtof(token, NULL));
                }
                else if (field_count == 3) {
                    if (*token == 'S') GPS_Latitude = -GPS_Latitude;
                }
                else if (field_count == 4) {
                    GPS_Longitude = Convert_NMEA_To_Decimal(strtof(token, NULL));
                }
                else if (field_count == 5) {
                    if (*token == 'W') GPS_Longitude = -GPS_Longitude;
                }
            }
        }
    }
}


float Convert_NMEA_To_Decimal(float nmea_val)
{
    int degrees = (int)(nmea_val / 100);
    float minutes = nmea_val - (degrees * 100);
    return degrees + (minutes / 60.0f);
}

/* Format:  GOTO,<lat>,<lon>\n */
void XBee_Parse_Command(char *cmd)
{
    char *token;

    // First token: command name
    token = strtok(cmd, ",");
    if (token == NULL)
        return;

    if (strcmp(token, "GOTO") == 0)
    {
        // Next tokens: latitude, longitude
        char *lat_str = strtok(NULL, ",");
        char *lon_str = strtok(NULL, ",");
        if (lat_str && lon_str)
        {
            Target_Latitude  = strtof(lat_str, NULL);
            Target_Longitude = strtof(lon_str, NULL);
            Target_Set = 1;
        }
    }
    else if (strcmp(token, "STOP") == 0)
    {
        Target_Set = 0;
        Drive_Stop();
    }
}

*/
float GPS_Distance_m(float lat1, float lon1, float lat2, float lon2)
{
    // Haversine formula
    const float R = 6371000.0f; // Earth radius in meters
    float p = (float)M_PI / 180.0f;

    float phi1 = lat1 * p;
    float phi2 = lat2 * p;
    float dphi = (lat2 - lat1) * p;
    float dlambda = (lon2 - lon1) * p;

    float a = sinf(dphi/2.0f)*sinf(dphi/2.0f) +
              cosf(phi1)*cosf(phi2)*
              sinf(dlambda/2.0f)*sinf(dlambda/2.0f);
    float c = 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
    return R * c;
}

void Navigate_To_Target(void)
{
    /* If no target: stay stopped */
    if (!Target_Set)
    {
        Drive_Stop();
        return;
    }

    /* If GPS not valid yet (both near 0): don't move */
    if (fabsf(GPS_Latitude) < 0.0001f && fabsf(GPS_Longitude) < 0.0001f)
    {
        Drive_Stop();
        return;
    }

    float dist = GPS_Distance_m(GPS_Latitude, GPS_Longitude,
                                Target_Latitude, Target_Longitude);

    const float ARRIVAL_THRESHOLD_M = 2.0f;  // stop within 2 m

    if (dist < ARRIVAL_THRESHOLD_M)
    {
        Drive_Stop();
        // If you only want to go once and then forget the target:
        // Target_Set = 0;
    }
    else
    {
        // SIMPLE STRAIGHT-LINE APPROACH:
        // Without a compass, we can't calculate heading properly,
        // so we just drive forward. Later you can add turning with IMU/compass.
        Drive_Forward(60);
    }
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6)
    {
        if (gps_rx_byte != '\n' && gps_rx_index < sizeof(gps_rx_buffer) - 1)
        {
            gps_rx_buffer[gps_rx_index++] = gps_rx_byte;
        }
        else
        {
            gps_rx_buffer[gps_rx_index] = '\0';
            GPS_Parse_NMEA(gps_rx_buffer);
            gps_rx_index = 0;
        }
        HAL_UART_Receive_IT(&huart6, &gps_rx_byte, 1);
    }

    else if (huart->Instance == USART2)
    {
        if (xbee_rx_byte != '\n' && xbee_rx_index < sizeof(xbee_rx_buffer) - 1)
        {
            xbee_rx_buffer[xbee_rx_index++] = xbee_rx_byte;
        }
        else
        {
            xbee_rx_buffer[xbee_rx_index] = '\0';
            XBee_Parse_Command(xbee_rx_buffer);
            xbee_rx_index = 0;
        }
        HAL_UART_Receive_IT(&huart2, &xbee_rx_byte, 1);
    }
}


void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 168;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = HAL_RCC_GetSysClockFreq() > 84000000 ? RCC_HCLK_DIV2 : RCC_HCLK_DIV1;

    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
}

void USART6_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart6);
}

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
