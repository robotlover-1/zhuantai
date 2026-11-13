#include "exti.h"
#include "delay.h"
#include "led.h"
#include "key.h"
#include "stdio.h"
#include "step_motor.h"

/* IN1(复位)/IN2(急停) 中断事件标志: ISR 置位, 主循环消费 */
volatile u8 g_reset_req = 0;
volatile u8 g_estop_req = 0;

extern u8  run_flag;   /* main.c: TIM6 仅在 1/2/3 时输出 PWM */
extern int error;

//外部中断初始化
void EXTI_Init(void)
{
//    GPIO_InitTypeDef GPIO_Initure;
//    
//    __HAL_RCC_GPIOA_CLK_ENABLE();               //开启GPIOA时钟
//    
//    GPIO_Initure.Pin=GPIO_PIN_0;                //PA0
//    GPIO_Initure.Mode=GPIO_MODE_IT_RISING;      //上升沿触发
//    GPIO_Initure.Pull=GPIO_PULLDOWN;
//    HAL_GPIO_Init(GPIOA,&GPIO_Initure);
//     
//    //中断线0-PA0
//    HAL_NVIC_SetPriority(EXTI0_IRQn,2,0);       //抢占优先级为2，子优先级为0
//    HAL_NVIC_EnableIRQ(EXTI0_IRQn);             //使能中断线0
//	  HAL_NVIC_DisableIRQ(EXTI0_IRQn);
}

//外部中断初始化
extern int Ring;
extern int Ding;
void EXTI0_IRQHandler(void)
{
   HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);		//调用中断处理公用函数
}

//外部中断服务函数

//GPIO_Pin:中断引脚号
/* PF6(IN1)/PF7(IN2) 共用 EXTI9_5 中断线 */
void EXTI9_5_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(ST1_IN1_GPIO_PIN);
    HAL_GPIO_EXTI_IRQHandler(ST1_IN2_GPIO_PIN);
}

//外部中断服务函数
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    switch(GPIO_Pin)
    {
        case GPIO_PIN_0:
            delay_ms(10);      // 消抖
            Ring = 1;
            break;

        case GPIO_PIN_6:       /* IN1 复位信号: 24V 接入=低, 下降沿 */
            if (HAL_GPIO_ReadPin(ST1_IN1_GPIO_PORT, ST1_IN1_GPIO_PIN) == GPIO_PIN_RESET)
                g_reset_req = 1;
            break;

        case GPIO_PIN_7:       /* IN2 急停信号: 24V 接入=低, 下降沿 */
            if (HAL_GPIO_ReadPin(ST1_IN2_GPIO_PORT, ST1_IN2_GPIO_PIN) == GPIO_PIN_RESET)
            {
                g_estop_req = 1;
                /* 立即停机: 先清 run_flag 阻止 TIM6(PID, 优先级0) 继续写 PWM,
                 * 再清两路 CCR; 顺序不能反, 否则 PWM 可能被重新写回非零 */
                run_flag = 0;
                motor_pwm_set(0);
                error = 1;
            }
            break;

        default:
            break;
    }
}
