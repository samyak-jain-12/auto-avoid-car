#include "stm32f4xx_hal.h"
#include "stm32f4xx_ll_rcc.h"

// Ports
#define M1_IN1_PORT      GPIOA
#define M1_IN2_PORT      GPIOA
#define M2_IN3_PORT      GPIOA
#define M2_IN4_PORT      GPIOA
#define M1_PWM_PORT      GPIOB
#define M2_PWM_PORT      GPIOB

// Direction pins
#define M1_IN1_PIN       GPIO_PIN_0
#define M1_IN2_PIN       GPIO_PIN_1
#define M2_IN3_PIN       GPIO_PIN_2
#define M2_IN4_PIN       GPIO_PIN_3

// PWM pins
#define M1_PWM_PIN       GPIO_PIN_6    // PB6 – TIM4 CH1
#define M2_PWM_PIN       GPIO_PIN_7    // PB7 – TIM4 CH2

#define TIMx             TIM4
#define TIMx_CH1         TIM_CHANNEL_1
#define TIMx_CH2         TIM_CHANNEL_2
#define PWM_FREQ         10000UL       // 10 kHz
#define PERIOD_COUNTS    100UL         

// Directions
#define FORWARD          1
#define BACKWARD         2
#define STOPPED          0
#define MOTOR1           1
#define MOTOR2           2

TIM_HandleTypeDef htim4;

volatile float distance1_cm = 0.0f; // Sensor 1 (PE4, PE6)
volatile float distance2_cm = 0.0f; // Sensor 2 (PA5, PA6)
volatile float distance3_cm = 0.0f; // Sensor 3 (PA8, PA9)

void SystemClock_Config(void);
static void MX_GPIO_Init(void);   
static void MX_TIM4_Init(void);   // PWM timer for motors
void Motor_Control(uint8_t motor, uint8_t dir, uint8_t speed);
void Error_Handler(void);

void GPIO_Config(void);         
void TIM2_Config(void);           // Timer2 for echo timing

int main(void)
{
    HAL_Init();
    SystemClock_Config();   

    // Motor-related GPIO (L298N) and PWM
    MX_GPIO_Init();
    MX_TIM4_Init();

    // Ultrasonic sensors
    GPIO_Config();
    TIM2_Config();


    Motor_Control(MOTOR2, FORWARD, 100);
    Motor_Control(MOTOR1, FORWARD, 100);

    while (1)
    {
        if (!(GPIOE->IDR & (1 << 6))) // Only proceed if Echo is LOW
        {
            /* 2. Send Trigger Pulse (PE4) */
            GPIOE->BSRR = (1 << 4);              
            for(volatile int i=0; i<200; i++);   // Delay ~10us (Assuming ~16MHz CPU clock)
            GPIOE->BSRR = (1 << (4+16));         

            uint32_t timeout = 1000000;
            while (!(GPIOE->IDR & (1 << 6)))
            {
                if (--timeout == 0) break;
            }

            if (timeout != 0)
            {
                __disable_irq();
                TIM2->CNT = 0;
                TIM2->CR1 |= 1;      

                while (GPIOE->IDR & (1 << 6));

                TIM2->CR1 &= ~1;   
                uint32_t pulse_duration = TIM2->CNT;
                __enable_irq();

                /* 5. Calculate Distance */
                // Distance = Time (us) / 58
                if (pulse_duration > 35000)
                    distance1_cm = -1.0f; // Max range limit (~6m)
                else
                    distance1_cm = (float)pulse_duration / 58.0f;
            }
            else
            {
                distance1_cm = -2.0f; //Error
            }
        }

        if (distance1_cm > 7.0f)
        {
            // distance > 7cm -> Motor1 clockwise (FORWARD)
            Motor_Control(MOTOR1, FORWARD, 100);
	    Motor_Control(MOTOR2, FORWARD, 100);
        }
        else if (distance1_cm >= 0.0f && distance1_cm < 7.0f)
        {
            // valid reading and < 7cm -> Motor1 anti-clockwise (BACKWARD)
            Motor_Control(MOTOR1, BACKWARD, 100);
						HAL_Delay(3500);
						Motor_Control(MOTOR1, STOPPED, 0);
        }
        else
        {
            // error values (-1, -2, etc.) -> stop Motor1
            Motor_Control(MOTOR1, STOPPED, 0);
        }
        HAL_Delay(20);


        if (!(GPIOA->IDR & (1 << 6))) // Check PA6
        {
            GPIOA->BSRR = (1 << 5);              
            for(volatile int i=0; i<200; i++);   // Delay ~10us
            GPIOA->BSRR = (1 << (5+16));    

            uint32_t timeout = 1000000;
            while (!(GPIOA->IDR & (1 << 6)))
            {
                if (--timeout == 0) break;
            }

            if (timeout != 0)
            {
                __disable_irq();
                TIM2->CNT = 0;
                TIM2->CR1 |= 1;      // Start Timer

                while (GPIOA->IDR & (1 << 6)); 

                TIM2->CR1 &= ~1;   
                uint32_t pulse_duration = TIM2->CNT;
                __enable_irq();

                if (pulse_duration > 35000)
                    distance2_cm = -1.0f;
                else
                    distance2_cm = (float)pulse_duration / 58.0f;
            }
            else
            {
                distance2_cm = -2.0f; //Error
            }
        }

        HAL_Delay(20);

        if (!(GPIOA->IDR & (1 << 9))) // Check PA9
        {
            GPIOA->BSRR = (1 << 8);             
            for(volatile int i=0; i<200; i++);   // Delay ~10us
            GPIOA->BSRR = (1 << (8+16));         
            
            uint32_t timeout = 1000000;
            while (!(GPIOA->IDR & (1 << 9)))
            {
                if (--timeout == 0) break;
            }

            if (timeout != 0)
            {
                __disable_irq();
                TIM2->CNT = 0;
                TIM2->CR1 |= 1;      

                while (GPIOA->IDR & (1 << 9)); 

                TIM2->CR1 &= ~1;    
                uint32_t pulse_duration = TIM2->CNT;
                __enable_irq();

                /* 5. Calculate Distance */
                if (pulse_duration > 35000)
                    distance3_cm = -1.0f;
                else
                    distance3_cm = (float)pulse_duration / 58.0f;
            }
            else
            {
                distance3_cm = -2.0f; 
            }
        }

        HAL_Delay(150);
    }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Direction pins PA0/PA1/PA2/PA3
    GPIO_InitStruct.Pin = M1_IN1_PIN | M1_IN2_PIN | M2_IN3_PIN | M2_IN4_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // PWM pins PB6/PB7 – AF2 TIM4
    GPIO_InitStruct.Pin = M1_PWM_PIN | M2_PWM_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

static void MX_TIM4_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    uint32_t pclk, prescaler;

    __HAL_RCC_TIM4_CLK_ENABLE();

    pclk = HAL_RCC_GetPCLK1Freq();
    if (LL_RCC_GetAPB1Prescaler() != LL_RCC_APB1_DIV_1)
        pclk *= 2;    // timer clock is 2x when APB1 prescaler != 1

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

void SystemClock_Config(void)
{
    // Using default HSI clock from system_stm32f4xx.c
}


void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}


void GPIO_Config(void)
{
    // 1. Enable Clocks
    __HAL_RCC_GPIOE_CLK_ENABLE(); // For Sensor 1
    __HAL_RCC_GPIOA_CLK_ENABLE(); // For Sensor 2 & 3

    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // --- SENSOR 1 (PE4, PE6) ---
    // PE4 - Trigger (Output)
    GPIO_InitStruct.Pin = GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

    // PE6 - Echo (Input, Pulled Down)
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

    // --- SENSOR 2 & 3: PA5, PA8 (Trig) and PA6, PA9 (Echo) ---

    // PA5, PA8 - Trigger (Output)
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // PA6, PA9 - Echo (Input, Pulled Down)
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}


void TIM2_Config(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();

    // Prescaler 15 (for 16MHz clock) -> 1us tick
    TIM2->PSC = 15;
    TIM2->ARR = 0xFFFFFFFF;
    TIM2->EGR = 1;
    TIM2->SR = 0;
    TIM2->CR1 = 0;
}


void SysTick_Handler(void)
{
    HAL_IncTick();
}
