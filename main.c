#include "stm32f446xx.h"

#define SEG_A (1 << 0)
#define SEG_B (1 << 1)
#define SEG_C (1 << 2)
#define SEG_D (1 << 3)
#define SEG_E (1 << 4)
#define SEG_F (1 << 5)
#define SEG_G (1 << 6)
#define SEG_DP (1 << 7)

#define SEG_0 0b00111111
#define SEG_1 0b00000110
#define SEG_2 0b01011011
#define SEG_3 0b01001111
#define SEG_4 0b01100110
#define SEG_5 0b01101101
#define SEG_6 0b01111101
#define SEG_7 0b00000111
#define SEG_8 0b01111111
#define SEG_9 0b01101111
#define SEG_H 0b01110110
#define SEG_T 0b01110000
#define SEG_L 0b00111000
#define SEG_d 0b1011110

#define ULTRASONIC_TRIG (1 << 10)
#define ULTRASONIC_ECHO (1 << 9)

#define LEFT_MOTOR_OFFSET 0
#define RIGHT_MOTOR_OFFSET 6

volatile uint32_t sysTick_ms = 0;
volatile uint32_t calibration_display_time_prev = 0;
volatile uint32_t mode3_elapsed = 0;
volatile uint32_t mode4_elapsed = 0;
volatile uint32_t ultrasonic_prev_ms = 0;
volatile uint8_t mode = 0;
volatile uint8_t mode4_return_flag = 0;
volatile uint8_t last_mode = 0xFF;
volatile uint8_t calibrationStep = 0;
volatile uint8_t modificationFlag = 0;
volatile uint8_t display_index = 0;
volatile uint8_t stop_count = 0;
volatile uint8_t lap_count = 0;
volatile uint8_t clearedFlag = 0;
volatile uint8_t obstacle_count = 0;
volatile uint8_t sampleFlag = 0;
uint8_t button_PA2_prev = 0;
uint8_t button_PA3_prev = 0;
uint8_t button_PB0_prev = 1;
uint8_t button_PB1_prev = 1;
uint16_t avg_high = 0;
uint16_t avg_low = 0;
uint16_t threshold = 0;
uint16_t distance = 31;

const uint8_t seg_mask_zero_to_nine[10] = {SEG_0 , SEG_1 , SEG_2 , SEG_3 , SEG_4 , SEG_5 , SEG_6 , SEG_7 , SEG_8 , SEG_9};
const uint8_t seg_mask_calibration[4] = {SEG_1 , SEG_H , SEG_L , SEG_d};
const uint8_t seg_mask_display_abbrevations[3] = {SEG_L , SEG_T , SEG_H};

void Clock_Init_PLL(void)
{
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY));  // Wait until HSI is ready
    RCC->PLLCFGR = 0;

    RCC->PLLCFGR |= (16 << RCC_PLLCFGR_PLLM_Pos);  // PLL_M = 16
    RCC->PLLCFGR |= (336 << RCC_PLLCFGR_PLLN_Pos); // PLL_N = 336
    RCC->PLLCFGR |= (1 << RCC_PLLCFGR_PLLP_Pos);   // PLL_P = 4 (0=2,1=4,2=6,3=8)
    RCC->PLLCFGR |= RCC_PLLCFGR_PLLSRC_HSI;        // HSI as PLL source
    RCC->PLLCFGR |= (7 << RCC_PLLCFGR_PLLQ_Pos);   // PLL_Q = 7 (optional, USB)

    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY));  // Wait until PLL ready

    FLASH->ACR &= ~FLASH_ACR_LATENCY;
    FLASH->ACR |= FLASH_ACR_LATENCY_2WS; // 2 wait states for 84 MHz

    RCC->CFGR &= ~RCC_CFGR_SW;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL); // Wait until switched

    SystemCoreClock = 84000000;
}
void SysTick_Handler(void) 
{ 
		sysTick_ms++;
}

void ModeDisplay_Handler(void)
{
    if (mode != last_mode)
    {
        GPIOC->ODR = (GPIOC->ODR & ~(0xFF << 8)) | (seg_mask_zero_to_nine[mode] << 8);
        last_mode = mode;
    }
}

void SysTick_Init(void)
{
    SysTick->LOAD = (SystemCoreClock / 1000) - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = sysTick_ms;
    while ((sysTick_ms - start) < ms);
}

void delay_us(uint32_t us)
{
    uint32_t start = TIM2->CNT;
    while ((TIM2->CNT - start) < us);
}

void Init_peripheral(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
		RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;

    TIM2->PSC = 84 - 1; // prescaler: 84 MHz / 84 = 1 MHz -> 1 us per tick
    TIM2->ARR = 0xFFFFFFFF; // max period for 32-bit timer
    TIM2->CNT = 0; // reset counter
    TIM2->CR1 |= TIM_CR1_CEN;
	
		GPIOA->MODER |=  (0b11 << (0 * 2)); // PA0 analog
		GPIOA->MODER |=  (0b11 << (1 * 2)); // PA1 analog
		GPIOA->PUPDR &= ~((0b11 << (0 * 2)) | (0b11 << (1 * 2)));

    GPIOA->MODER &= ~(0b11 << (2*2));
    GPIOA->PUPDR &= ~(0b11 << (2*2)); 
    GPIOA->PUPDR |=  (0b10 << (2*2)); // Set PA2 to pull down
	
	  GPIOA->MODER &= ~(0b11 << (3*2));
    GPIOA->PUPDR &= ~(0b11 << (3*2)); 
    GPIOA->PUPDR |=  (0b10 << (3*2)); // Set PA3 to pull down
	
		GPIOB->MODER &= ~(0b11 << (0 * 2)); 
		GPIOB->PUPDR &= ~(0b11 << (0 * 2));
		GPIOB->PUPDR |=  (0b01 << (0 * 2));

		GPIOB->MODER &= ~(0b11 << (1 * 2));
		GPIOB->PUPDR &= ~(0b11 << (1 * 2));
		GPIOB->PUPDR |=  (0b01 << (1 * 2));
	
	  GPIOC->MODER &= ~(0xFFFF); // clear PC0 to PC7
    GPIOC->MODER |=  (0x5555); // Set PC0 to PC7 to output
    GPIOC->OTYPER &= ~(0xFF); // Set output type to push pull, that is 00000000
    GPIOC->OSPEEDR |= (0xFFFF); // Set speed to very high
    GPIOC->PUPDR &= ~(0xFFFF);  // no pull-up pull-down

    GPIOC->MODER &= ~((0xFFFF) << (8*2)); // clear PC8 to PC15
    GPIOC->MODER |=  ((0x5555) << (8*2)); // Set PC8 to PC15 to output
    GPIOC->OTYPER &= ~((0xFF) << 8); // Set output type to push pull, that is 00000000
    GPIOC->OSPEEDR |= ((0xFFFF) << (8*2)); // Set speed to very high
    GPIOC->PUPDR &= ~((0xFFFF) << (8*2));  // no pull-up pull-down
		
		/*motor setup*/
		GPIOB->MODER &= ~(0b11 << (6*2));
		GPIOB->MODER |=  (0b01 << (6*2));
		GPIOB->OTYPER &= ~(1 << 6);
		GPIOB->OSPEEDR |= (0b11 << (6*2));
		GPIOB->PUPDR &= ~(0b11 << (6*2));

		GPIOB->MODER &= ~(0b11 << (7*2));
		GPIOB->MODER |=  (0b01 << (7*2));
		GPIOB->OTYPER &= ~(1 << 7);
		GPIOB->OSPEEDR |= (0b11 << (7*2));
		GPIOB->PUPDR &= ~(0b11 << (7*2));
		
		GPIOA->MODER &= ~(0b11 << (12*2));
		GPIOA->MODER |=  (0b01 << (12*2));
		GPIOA->OTYPER &= ~(1 << 12);
		GPIOA->OSPEEDR |= (0b11 << (12*2));
		GPIOA->PUPDR &= ~(0b11 << (12*2));

		GPIOA->MODER &= ~(0b11 << (15*2));
		GPIOA->MODER |=  (0b01 << (15*2));
		GPIOA->OTYPER &= ~(1 << 15);
		GPIOA->OSPEEDR |= (0b11 << (15*2));
		GPIOA->PUPDR &= ~(0b11 << (15*2));
		
		/*PWM configuration*/
		/* PB4 – TIM3_CH1 */
		GPIOB->MODER &= ~(0b11 << (4 * 2));
		GPIOB->MODER |=  (0b10 << (4 * 2));
		GPIOB->AFR[0] &= ~(0xF << (4 * 4));
		GPIOB->AFR[0] |=  (0x2 << (4 * 4));
		GPIOB->OTYPER &= ~(1 << 4);
		GPIOB->OSPEEDR |= (0b11 << (4 * 2));
		GPIOB->PUPDR &= ~(0b11 << (4 * 2));

		/* PB5 – TIM3_CH2 */
		GPIOB->MODER &= ~(0b11 << (5 * 2));
		GPIOB->MODER |=  (0b10 << (5 * 2));
		GPIOB->AFR[0] &= ~(0xF << (5 * 4));
		GPIOB->AFR[0] |=  (0x2 << (5 * 4));
		GPIOB->OTYPER &= ~(1 << 5);
		GPIOB->OSPEEDR |= (0b11 << (5 * 2));
		GPIOB->PUPDR &= ~(0b11 << (5 * 2));
		
		/*servo setup*/
		/* PB8 - TIM4_CH3 */
		GPIOB->MODER &= ~(0b11 << (8*2));
		GPIOB->MODER |=  (0b10 << (8*2));
		GPIOB->AFR[1] &= ~(0xF);
		GPIOB->AFR[1] |=  (0x2);
		GPIOB->OTYPER &= ~(1 << 8);
		GPIOB->OSPEEDR |=  (0b10 << (8*2)); 
		GPIOB->PUPDR &= ~(0b11 << (8*2));
		
		/* Reset timer */
    TIM3->CR1 = 0;
    TIM3->CNT = 0;

    /* Prescaler and Auto-Reload */
    TIM3->PSC = 15;
    TIM3->ARR = 99;

    /* PWM mode 1 on CH1 (PB4) */
    TIM3->CCMR1 &= ~(TIM_CCMR1_OC1M);
    TIM3->CCMR1 |=  (6 << TIM_CCMR1_OC1M_Pos);
    TIM3->CCMR1 |=  TIM_CCMR1_OC1PE;

    /* PWM mode 1 on CH2 (PB5) */
    TIM3->CCMR1 &= ~(TIM_CCMR1_OC2M);
    TIM3->CCMR1 |=  (6 << TIM_CCMR1_OC2M_Pos);
    TIM3->CCMR1 |=  TIM_CCMR1_OC2PE;

    /* Enable output compare channels */
    TIM3->CCER |= TIM_CCER_CC1E;
    TIM3->CCER |= TIM_CCER_CC2E;

    /* Initial duty cycle = 0% */
    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;

    /* Enable auto-reload preload */
    TIM3->CR1 |= TIM_CR1_ARPE;

    /* Start timer */
    TIM3->CR1 |= TIM_CR1_CEN;

		/* Reset TIM4 */
		TIM4->CR1 = 0;
		TIM4->CNT = 0;
		TIM4->PSC = 84 - 1;
		TIM4->ARR = 20000 - 1;

		/* PWM mode 1 on CH3 */
		TIM4->CCMR2 &= ~TIM_CCMR2_OC3M;
		TIM4->CCMR2 |=  (6 << TIM_CCMR2_OC3M_Pos);
		TIM4->CCMR2 |=  TIM_CCMR2_OC3PE;

		/* Enable output on CH3 */
		TIM4->CCER |= TIM_CCER_CC3E;

		/* Default servo position: 1.5 ms (center) */
		TIM4->CCR3 = 500;

		/* Enable auto-reload preload */
		TIM4->CR1 |= TIM_CR1_ARPE;

		/* Start timer */
		TIM4->CR1 |= TIM_CR1_CEN;
		
		// ADC configuration
		RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
		
		ADC->CCR &= ~ADC_CCR_ADCPRE;
		ADC->CCR |=  ADC_CCR_ADCPRE_0;   // PCLK2 / 4
		
		ADC1->CR2 = 0; // single conversion
		ADC1->CR1 &= ~ADC_CR1_RES;     // clear RES bits
		ADC1->CR1 |= (0x1 << ADC_CR1_RES_Pos);  // set 10-bit
		
		ADC1->SMPR2 |= (0x7 << ADC_SMPR2_SMP0_Pos); // PA0 long sample time 
		ADC1->SMPR2 |= (0x7 << ADC_SMPR2_SMP1_Pos); // PA1 long sample time
		
		ADC1->CR2 |= ADC_CR2_ADON;
		
		// Ultrasonic configuration
		GPIOA->MODER &= ~(0b11 << (10*2));
		GPIOA->MODER |=  (0b01 << (10*2)); // trig
		GPIOA->OTYPER &= ~(1 << 10); // push-pull
		GPIOA->OSPEEDR |= (0b11 << (10*2)); // very high speed
		GPIOA->PUPDR &= ~(0b11 << (10*2));

		GPIOA->MODER &= ~(0b11 << (9*2)); // echo
		GPIOA->PUPDR &= ~(0b11 << (9*2));
}

uint16_t read_ADC(uint8_t channel)
{
    ADC1->SQR3 = channel & 0xF;  
    ADC1->CR2 |= ADC_CR2_SWSTART;
    
    while (!(ADC1->SR & ADC_SR_EOC));
	
		ADC1->SR &= ~ADC_SR_EOC;
    
    return ADC1->DR & 0x3FF;
}

uint16_t read_Distance(void)
{
    uint32_t pulse_duration_us = 0;
    uint32_t timeout_us = 5000; // timeout

    GPIOA->ODR &= ~ULTRASONIC_TRIG;
    delay_us(1000);
    GPIOA->ODR |= ULTRASONIC_TRIG;
    delay_us(10);
    GPIOA->ODR &= ~ULTRASONIC_TRIG;

    uint32_t t_us = TIM2->CNT;
	
    while(!(GPIOA->IDR & ULTRASONIC_ECHO))
    {
        if((TIM2->CNT - t_us) > timeout_us) return 31; // timeout
    }
    uint32_t pulse_start = TIM2->CNT;

    while(GPIOA->IDR & ULTRASONIC_ECHO)
    {
        if((TIM2->CNT - pulse_start) > timeout_us) return 31; // timeout
    }
    uint32_t pulse_end = TIM2->CNT;

    pulse_duration_us = pulse_end - pulse_start;
		float distance_cm = (pulse_duration_us * 0.0343f) / 2.0f;
		
		if (distance_cm >= 85.0f)
			distance_cm = 31.0f;

    return (uint16_t)distance_cm;
}

uint16_t sample_average_2s(void)
{
    uint32_t sum = 0, count = 0;
    uint32_t start = sysTick_ms;

    while(sysTick_ms - start < 2000){
        uint16_t val = read_ADC(0);
        sum += val;
        count++;
			  val = read_ADC(1);
        sum += val;
        count++;
    }

    return sum / count;
}
uint8_t map_ADC_to_7seg(uint16_t val)
{
    if(val >= 900) return 9;
    if(val >= 800) return 8;
    if(val >= 700) return 7;
    if(val >= 600) return 6;
    if(val >= 500) return 5;
    if(val >= 400) return 4;
    if(val >= 300) return 3;
    if(val >= 200) return 2;
    if(val >= 100) return 1;
    return 0;
}

void display_calibration_value(void)
{
		if (sysTick_ms - calibration_display_time_prev > 2000)
		{
				GPIOC->ODR &= ~(0xFF);
				GPIOC->ODR &= ~(0xFF << 8);
			
				switch(display_index)
				{
						case 0:
							GPIOC->ODR |= seg_mask_zero_to_nine[map_ADC_to_7seg(avg_low)];
							GPIOC->ODR |= (seg_mask_display_abbrevations[display_index] << 8);
							break;
						case 1:
							GPIOC->ODR |= seg_mask_zero_to_nine[map_ADC_to_7seg(threshold)];
							GPIOC->ODR |= (seg_mask_display_abbrevations[display_index] << 8);
							break;
						case 2:
							GPIOC->ODR |= seg_mask_zero_to_nine[map_ADC_to_7seg(avg_high)];
							GPIOC->ODR |= (seg_mask_display_abbrevations[display_index] << 8);						
							break;
				}
				
				calibration_display_time_prev = sysTick_ms;
				display_index++;
				if (display_index > 2) 
					display_index = 0;
		}	
}

void Forward(uint8_t duty_cycle)
{
    GPIOB->ODR |= (1 << 6);
		GPIOB->ODR &= ~(1 << 7);
	  GPIOA->ODR |= (1 << 12);
    GPIOA->ODR &= ~(1 << 15);
		TIM3->CCR2 = (duty_cycle+LEFT_MOTOR_OFFSET);
    TIM3->CCR1 = (duty_cycle+RIGHT_MOTOR_OFFSET);
	
		GPIOC->ODR &= ~(0xFF);
		GPIOC->ODR |= (SEG_F | SEG_E | SEG_G); 
}

void Left(uint8_t duty_cycle)
{
    GPIOB->ODR &= ~(1 << 6);
		GPIOB->ODR &= ~(1 << 7);
		TIM3->CCR2 = 0;
	
    GPIOA->ODR |= (1 << 12);
    GPIOA->ODR &= ~(1 << 15);
    TIM3->CCR1 = (duty_cycle+RIGHT_MOTOR_OFFSET);
	
		GPIOC->ODR &= ~(0xFF);
		GPIOC->ODR |= (SEG_E | SEG_A | SEG_B); 
}

void Right(uint8_t duty_cycle)
{
    GPIOB->ODR |= (1 << 6);
		GPIOB->ODR &= ~(1 << 7);
		TIM3->CCR2 = (duty_cycle+LEFT_MOTOR_OFFSET);
	
    GPIOA->ODR &= ~(1 << 12);
    GPIOA->ODR &= ~(1 << 15);
    TIM3->CCR1 = 0;
	
		GPIOC->ODR &= ~(0xFF);
		GPIOC->ODR |= (SEG_F | SEG_D | SEG_C); 
}

void Stop(void)
{
    GPIOB->ODR &= ~(1 << 6);
		GPIOB->ODR &= ~(1 << 7);
		TIM3->CCR2 = 0;
	
    GPIOA->ODR &= ~(1 << 12);
    GPIOA->ODR &= ~(1 << 15);
    TIM3->CCR1 = 0;
	
		GPIOC->ODR &= ~(0xFF);
		GPIOC->ODR |= (SEG_A | SEG_G | SEG_D | SEG_B | SEG_C); 	
}

void calibration_task(void)
{
	uint8_t button_PA3_curr = (GPIOA->IDR & GPIO_IDR_ID3) >> 3;
					
	if ((button_PA3_curr == 1) && (button_PA3_prev == 0))
	{
			calibrationStep++;
			sampleFlag = 0;
			if (calibrationStep > 3) calibrationStep = 0;
		
			GPIOC->ODR = (GPIOC->ODR & ~(0xFF << 8))|(seg_mask_calibration[calibrationStep] << 8); 

			delay_ms(100);
	}
	
	button_PA3_prev = button_PA3_curr;

	switch (calibrationStep)
	{
			case 1:
				if(!sampleFlag)
				{
						avg_high = sample_average_2s();
						sampleFlag = 1;
				}
				break;
			case 2:
				if(!sampleFlag)
				{
						avg_low = sample_average_2s();
						sampleFlag = 1;
				}
				break;
			case 3:
				threshold = (avg_high + avg_low)/2;
				display_calibration_value();
				break;
	}	
}
void navigation(uint16_t left_IR, uint16_t right_IR , uint16_t distance)
{
		if (left_IR <= threshold && right_IR <= threshold)
		{
				Forward(23);
		}
		else if (left_IR <= threshold && right_IR > threshold)
		{
				Right(30);
		}
		else if (left_IR > threshold && right_IR <= threshold)
		{
				Left(30);
		}
		else
		{
				Stop();
				mode = 4;
		}
		
		if (distance <= 30)
		{
				GPIOC->ODR &= ~(0xFF);
				GPIOC->ODR |= SEG_DP;
				if (distance <= 10)
				{
						Stop();
						mode = 3;
				}
		}
		
		return;
}
void cleaning_task(void)
{
		if (sysTick_ms - mode3_elapsed <= 2000)
		{
				GPIOC->ODR &= ~(0xFF);
				GPIOC->ODR |=  seg_mask_zero_to_nine[obstacle_count]; 
				GPIOC->ODR |=  SEG_DP; 
		}
		else if (sysTick_ms - mode3_elapsed <= 5000)
		{
				GPIOC->ODR &= ~(0xFF);
				
				if (sysTick_ms - mode3_elapsed <= 3000)
				{
						TIM4->CCR3 = 500;
						GPIOC->ODR |= (SEG_G | SEG_B | SEG_DP);
				}
				else if (sysTick_ms - mode3_elapsed <= 4000)
				{
						TIM4->CCR3 = 1500;
						GPIOC->ODR |= (SEG_G | SEG_DP);
				}
				else
				{
						TIM4->CCR3 = 2500;
						GPIOC->ODR |= (SEG_G | SEG_C | SEG_DP);		
				}									
		}
		else if (sysTick_ms - mode3_elapsed <= 7000)
		{
				if (clearedFlag == 0)
				{
						obstacle_count++;
						
						if (obstacle_count > 9)
								obstacle_count = 0;
						
						clearedFlag = 1;
				}
				
				GPIOC->ODR &= ~(0xFF);
				GPIOC->ODR |=  seg_mask_zero_to_nine[obstacle_count];	
				GPIOC->ODR |=  SEG_DP;
		}
		else
		{
				TIM4->CCR3 = 500;
				GPIOC->ODR &= ~(0xFF);
				mode3_elapsed = 0;
				mode = 2;
		}	
}
void display_lap_count(void)
{
		uint8_t button_PA3_curr = (GPIOA->IDR & GPIO_IDR_ID3) >> 3;
	
		if ((button_PA3_curr == 1) && (button_PA3_prev == 0))
		{
				modificationFlag++;
				if (modificationFlag > 2) modificationFlag = 0;

				delay_ms(100);
		}
		button_PA3_prev = button_PA3_curr;
		if (modificationFlag == 0)
		{
				if (mode4_elapsed == 0)
				{
						stop_count++;
					
						if (stop_count == 3)
						{
								lap_count++;
								
								if (lap_count > 9)
										lap_count = 0;
								
								stop_count = 0;
						}
						mode4_elapsed = sysTick_ms;
				}
				
				if (sysTick_ms - mode4_elapsed <= 2000)
				{
						GPIOC->ODR &= ~(0xFF);
						GPIOC->ODR |=  seg_mask_zero_to_nine[lap_count];
				}
				else
						GPIOC->ODR &= ~(0xFF);			
		}
		else if(modificationFlag == 1)
		{
				GPIOC->ODR &= ~(0xFF);
				GPIOC->ODR |=  seg_mask_zero_to_nine[stop_count];
			
				uint8_t button_PB0_curr = (GPIOB->IDR & GPIO_IDR_ID0) >> 0;
				uint8_t button_PB1_curr = (GPIOB->IDR & GPIO_IDR_ID1) >> 1;

				if ((button_PB0_curr == 0) && (button_PB0_prev == 1))
				{
						stop_count++;
						delay_ms(100);
				}
				button_PB0_prev = button_PB0_curr;
				if ((button_PB1_curr == 0) && (button_PB1_prev == 1))
				{
						stop_count--;
						delay_ms(100);
				}	
				button_PB1_prev = button_PB1_curr;				
				
				if (stop_count > 2) 
					stop_count = 0;
		}
		else if(modificationFlag == 2)
		{
				GPIOC->ODR &= ~(0xFF);
				GPIOC->ODR |=  seg_mask_zero_to_nine[lap_count];
			
				uint8_t button_PB0_curr = (GPIOB->IDR & GPIO_IDR_ID0) >> 0;
				uint8_t button_PB1_curr = (GPIOB->IDR & GPIO_IDR_ID1) >> 1;

				if ((button_PB0_curr == 0) && (button_PB0_prev == 1))
				{
						lap_count++;
						delay_ms(100);
				}
				button_PB0_prev = button_PB0_curr;
				if ((button_PB1_curr == 0) && (button_PB1_prev == 1))
				{
						lap_count--;
						delay_ms(100);
				}	
				button_PB1_prev = button_PB1_curr;				
				
				if (lap_count > 9) 
					lap_count = 0;
		}
		return;
}

int main(void){
		Clock_Init_PLL();
		Init_peripheral();
    SysTick_Init();

    while (1)
    {
				ModeDisplay_Handler();
        uint8_t button_PA2_curr = (GPIOA->IDR & GPIO_IDR_ID2) >> 2;

        if ((button_PA2_curr == 1) && (button_PA2_prev == 0))
        {
						if (mode == 4)
						{
								mode = 2;
								mode4_elapsed = 0;
								mode4_return_flag = 1;
								modificationFlag = 0;
						}
						else
						{
								mode++;
								if (mode > 4) mode = 0;							
						}
            delay_ms(100);
        }
				
				button_PA2_prev = button_PA2_curr;
				
				if (mode == 1)
				{
						calibration_task();
				}
				else if (mode == 2)
				{
						uint16_t left_IR = read_ADC(0);
            uint16_t right_IR = read_ADC(1);
						if (sysTick_ms - ultrasonic_prev_ms >= 60)
						{
								distance = read_Distance();
								ultrasonic_prev_ms = sysTick_ms;
						}
						
						if (mode4_return_flag == 1)
						{
								Forward(25);
								delay_ms(300);
								mode4_return_flag = 0;
						}
						else
						{
								navigation(left_IR, right_IR, distance);		
						}
				}
				else if (mode == 3)
				{
						if (mode3_elapsed == 0)
						{
								mode3_elapsed = sysTick_ms;
								clearedFlag = 0;
						}
						
						cleaning_task();
				}
				else if (mode == 4)
				{
						display_lap_count();
				}
    }
}
