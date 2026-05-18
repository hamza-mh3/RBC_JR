

/* Includes ------------------------------------------------------------------*/
#include "main.h"

float X=0.1 , y;
Odrv_t myodrv;
uint8_t init = 1;
/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{
	set();

	HAL_Delay(Delay)

//	OdriveInit(&myodrv, &hcan1, ODRV3, 10, POSITION_CONTROL, POS_FILTER);

	OdriveInit(&myodrv, &hcan1, ODRV3, 10, VELOCITY_CONTROL, VEL_RAMP);
	myodrv.encoder_mode = ENCODER_MODE_SPI_ABS_AMS;
	uint32_t now, tik =0;
	OdriveVelocity(&myodrv, 1.0, VEL_RAMP);

	OdriveSetAxisRequestedState(&myodrv,8);


	while(1){
		now = HAL_GetTick();
		if (now - tik > 500)
		{

			if(init == 1){
//				OdriveTurn(&myodrv, 0.2, POS_FILTER);
				init=0;
				}

			OdriveGetEncoderFeedback(&myodrv);
			led2=!led2;
			tik = now;
		}

	}

}

void TIM6_DAC_IRQHandler(void)
{
	led1=!led1;
	HAL_TIM_IRQHandler(&htim6);
}


/**
 * @brief  This function is executed in case of error occurrence.
 */
void Error_Handler(void)
{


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


/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
