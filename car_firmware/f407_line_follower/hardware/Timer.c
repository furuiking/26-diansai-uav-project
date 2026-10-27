#include "stm32f4xx.h"                  // Device header
#include "Time.h"

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	
	if(htim->Instance == TIM13)
	{
		time_10ms();
	}
}





