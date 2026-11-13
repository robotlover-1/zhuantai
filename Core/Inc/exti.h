#ifndef _EXTI_H
#define _EXTI_H

#include "sys.h"

//////////////////////////////////////////////////////////////////////////////////	 
//ALIENTEK STM32F407开发板
//外部中断驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//创建日期:2019/9/17
//版本：V1.0
//外部中断驱动代码	   
//Copyright(C) 广州市星翼电子科技有限公司 2014-2024
//All rights reserved									  
////////////////////////////////////////////////////////////////////////////////// 	

extern volatile u8 g_reset_req;   /* IN1 复位事件 (EXTI) */
extern volatile u8 g_estop_req;   /* IN2 急停事件 (EXTI) */

void EXTI_Init(void);
#endif
