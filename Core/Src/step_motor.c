#include "step_motor.h"
#include "atim.h"
#include "app_util.h"
#include "math.h"
#include "delay.h"
#include "pid.h"
#include "exti.h"
#include "key.h"
#include "stdio.h"
#include "rtc.h"

/* D0 找孔速度: 找孔时临时把 V(time_c) 覆盖成此值(慢速环的目标速度) */
#define MOTOR_INIT_SPEED    120

extern TIM_HandleTypeDef g_timx_pwm_chy_handle;
extern TIM_HandleTypeDef g_timx_encode_chy_handle;
extern float speed_m;	  
extern float location;	  
extern int32_t motor_pwm; /* 电机PWM值 */
extern int32_t pluse_ele;

void step_motor_init(void)
{
	GPIO_InitTypeDef gpio_init_struct;
	ST1_SHUTDOWN_GPIO_CLK_ENABLE();
	ST1_ELE_GPIO_CLK_ENABLE();
	ST1_IO_GPIO_CLK_ENABLE();
	ST1_HAL1_GPIO_CLK_ENABLE();
	ST1_HAL2_GPIO_CLK_ENABLE();
	ST1_HAL3_GPIO_CLK_ENABLE();
	ST1_IN1_GPIO_CLK_ENABLE();
	ST1_IN2_GPIO_CLK_ENABLE();
	ST1_HOME_GPIO_CLK_ENABLE();
	ST1_DONE_GPIO_CLK_ENABLE();
	ST1_ALARM_GPIO_CLK_ENABLE();
	gpio_init_struct.Pin = ST1_SHUTDOWN_GPIO_PIN; 
	gpio_init_struct.Mode = GPIO_MODE_OUTPUT_OD;  /* 开漏输出(接24V) */
	gpio_init_struct.Pull = GPIO_NOPULL;
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;									  
	HAL_GPIO_Init(ST1_SHUTDOWN_GPIO_PORT, &gpio_init_struct);						  
	HAL_GPIO_WritePin(ST1_SHUTDOWN_GPIO_PORT, ST1_SHUTDOWN_GPIO_PIN, GPIO_PIN_RESET); 
	gpio_init_struct.Pin = ST1_ELE_GPIO_PIN;			 
	gpio_init_struct.Mode = GPIO_MODE_INPUT;			 
	gpio_init_struct.Pull = GPIO_PULLDOWN;				 
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;		 
	HAL_GPIO_Init(ST1_ELE_GPIO_PORT, &gpio_init_struct); 
	gpio_init_struct.Pin = ST1_HAL1_GPIO_PIN;			  
	gpio_init_struct.Mode = GPIO_MODE_INPUT;			  
	gpio_init_struct.Pull = GPIO_PULLDOWN;				  
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;		  
	HAL_GPIO_Init(ST1_HAL1_GPIO_PORT, &gpio_init_struct); 
	gpio_init_struct.Pin = ST1_HAL2_GPIO_PIN;			  
	gpio_init_struct.Mode = GPIO_MODE_INPUT;			  
	gpio_init_struct.Pull = GPIO_PULLDOWN;				  
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;		  
	HAL_GPIO_Init(ST1_HAL2_GPIO_PORT, &gpio_init_struct); 
	gpio_init_struct.Pin = ST1_HAL3_GPIO_PIN;			  
	gpio_init_struct.Mode = GPIO_MODE_INPUT;			  
	gpio_init_struct.Pull = GPIO_NOPULL;				  
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;		  
	HAL_GPIO_Init(ST1_HAL3_GPIO_PORT, &gpio_init_struct); 

	/* PF9: 平式光电信号输入(双向光耦) - 输入模式 */
	gpio_init_struct.Pin = ST1_IO_GPIO_PIN;		
	gpio_init_struct.Mode = GPIO_MODE_INPUT;		
	gpio_init_struct.Pull = GPIO_PULLDOWN;
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;		
	HAL_GPIO_Init(ST1_IO_GPIO_PORT, &gpio_init_struct); 
	dcmotor_stop(); 
	/* IN1(复位)/IN2(急停): 光耦输出, 24V 接入=低电平, 外部 4.7k 上拉, 内部不再上下拉 */
	/* 两路都是 24V 接入触发 -> 下降沿; 复位与急停各自独立处理 */
	gpio_init_struct.Pin = ST1_IN1_GPIO_PIN;
	gpio_init_struct.Mode = GPIO_MODE_IT_FALLING;
	gpio_init_struct.Pull = GPIO_NOPULL;
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(ST1_IN1_GPIO_PORT, &gpio_init_struct);

	gpio_init_struct.Pin = ST1_IN2_GPIO_PIN;
	gpio_init_struct.Mode = GPIO_MODE_IT_FALLING;
	gpio_init_struct.Pull = GPIO_NOPULL;
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(ST1_IN2_GPIO_PORT, &gpio_init_struct);

	/* PF6/PF7 共用 EXTI9_5 中断线 */
	HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0);
	HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
	// 平式步进回零完成信号输入(双向光耦) PF8
	gpio_init_struct.Pin = ST1_HOME_GPIO_PIN;
	gpio_init_struct.Mode = GPIO_MODE_INPUT;
	gpio_init_struct.Pull = GPIO_PULLDOWN;
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(ST1_HOME_GPIO_PORT, &gpio_init_struct);
	gpio_init_struct.Pin = ST1_DONE_GPIO_PIN;
	gpio_init_struct.Mode = GPIO_MODE_OUTPUT_PP;  /* 推挽输出(3.3V) */
	gpio_init_struct.Pull = GPIO_NOPULL;
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(ST1_DONE_GPIO_PORT, &gpio_init_struct);
	gpio_init_struct.Pin = ST1_ALARM_GPIO_PIN;
	gpio_init_struct.Mode = GPIO_MODE_OUTPUT_OD;  /* 开漏输出(24V信号输出2, 低有效) */
	gpio_init_struct.Pull = GPIO_NOPULL;
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(ST1_ALARM_GPIO_PORT, &gpio_init_struct);
	HAL_GPIO_WritePin(ST1_ALARM_GPIO_PORT, ST1_ALARM_GPIO_PIN, GPIO_PIN_SET); /* 初始无报警(NMOS关断) */

	/* PC5: 拍照信号输出(3.3V推挽) */
	ST1_PHOTO_GPIO_CLK_ENABLE();
	gpio_init_struct.Pin = ST1_PHOTO_GPIO_PIN;
	gpio_init_struct.Mode = GPIO_MODE_OUTPUT_PP;
	gpio_init_struct.Pull = GPIO_NOPULL;
	gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(ST1_PHOTO_GPIO_PORT, &gpio_init_struct);
}

extern u8 run_printf_flag;
extern u8 run_flag;
extern u8 printf_flag;
extern int time_c;          /* 匀速进孔速度(V), D0 找孔时临时覆盖 */
extern int time_delay;
extern int station_x;  
extern int error;
extern int DIR;	  
extern int start; 
extern u8 time_out;
extern u8 motion_timeout_limit;
extern TIM_HandleTypeDef TIM5_Handler; 
extern int32_t Encode_now;
extern int out;
extern int Ring;
extern int Ding;
extern int pulse_add;
extern int32_t force;
extern float SetPoint_P; 
extern float SetPoint_C; 
extern int duzhuan_flag;
extern int undershoot_cnt;  /* 欠冲计数 */
extern int overshoot_cnt;   /* 过冲计数 */
extern int passhole_cnt;    /* 过孔位计数 */
float SetPluse;
extern u8 lx_quiet;

extern int alarm;						 

void step_motor_motion(int num, int dir) 
{
	int hal_x = 0;
	int hal_y = 0;
	hal_x = read_hal(); 
	if (error == 1)
	{
		printf("Motor init failed!\r\n");
		return;
	}

	if (hal_x == 1 || hal_x == 2 || hal_x == 3 || hal_x == 4 || hal_x == 5)
	{
		char ts[32]; rtc_get_time_str(ts, sizeof(ts));
if (!lx_quiet) printf("[%s] Pos:%d\r\n", ts, hal_x);
	}

	if (run_printf_flag == 0 && error == 0 && run_flag == 0) 
	{
		if (ele_is_triggered()) 
		{
			if (dir == 0)  /* 正转 */
			{
				DIR = 0;
				pid_init();
				motor_start_motion();
				SetPoint_C = Encode_now;
				SetPoint_P = Encode_now + 39200;
				run_flag = 1;
				delay_ms(500);
				while (1)
				{
					if (Encode_now > SetPoint_C + pluse_ele)
					{
						if (ele_is_triggered())
						{
							Ring = 0;
							SetPluse = Encode_now - SetPoint_C;
							motor_stop_normal();
							//printf("Run done!\r\n");
							delay_ms(500);
							if (Encode_now > SetPoint_C + 1000){
								error = 0;
							}
							else
							{
								error = 1;
								alarm = 3;
								printf("Photo abnormal!\r\n");
								alarm_pulse();
							}
							//printf("before break\r\n");
							break;
						}
					}
					
					// /* 过孔位但光电未触发：正常停下触发回转，而非等到+5000报警 */
					// if (Encode_now > SetPoint_P + 300 && Encode_now <= SetPoint_P + 5000)
					// {
					// 	printf("过孔位,光电未触发,触发回转...\r\n");
					// 	passhole_cnt++;
					// 	motor_stop_normal();
					// 	break;  /* error=0, 下方 else 分支执行回转 */
					// }

					if (Encode_now > SetPoint_P + 5000)
					{
						motor_safe_stop();
						error = 1;
						alarm = 10;
						passhole_cnt++;
						printf("Pass-hole overrun!\r\n");
						SetPluse = Encode_now - SetPoint_C;
						printf("Pulses:%f\r\n", SetPluse);
						alarm_pulse();
						break;
					}

					if (check_motion_timeout(4, "Motion timeout!")) break;
					if (error == 1) { motor_safe_stop(); error = 1; break; }
					if (check_24v_loss()) break;
				}

				if (error == 1) return;

				/* 光电到达后验证工位 */
				if (ele_is_triggered())
				{
					printf_flag = 1;
					run_flag = 0;
					run_printf_flag = 0;
					hal_y = read_hal();
					//printf("hal_y=%d\r\n", hal_y);
					handle_station_verify(hal_x, hal_y);
					//printf("verify done\r\n");
				}

				else
				{

					/* 过孔到达但光电未触发，需调整 */
					if (Encode_now < SetPoint_P - 300)
					{
						char ts[32]; rtc_get_time_str(ts, sizeof(ts));
if (!lx_quiet) printf("[%s] Pos:%d\r\n", ts, Encode_now);
						undershoot_cnt++;
						delay_ms(100);
						SetPoint_C = Encode_now;  /* 重置起点, 用于堵转检测 */
						motor_start_motion();
						run_flag = 2;
						Ring = 0;
						while (1)
						{
							if (Encode_now > SetPoint_C + pluse_ele)
							{
								if (ele_is_triggered())
								{
									Ring = 0;
									SetPluse = Encode_now - SetPoint_C;
									motor_stop_normal();
									break;
								}
							}

							if (check_motion_timeout(5, "Motion timeout!")) break;
							if (error == 1) { motor_safe_stop(); error = 1; break; }
							if (check_24v_loss()) break;
						}
					}

					else if (Encode_now > SetPoint_P + 300)
					{
						char ts[32]; rtc_get_time_str(ts, sizeof(ts));
if (!lx_quiet) printf("[%s] Pos:%d\r\n", ts, Encode_now);
						overshoot_cnt++;
						delay_ms(100);
						SetPoint_C = Encode_now;  /* 重置起点, 用于堵转检测 */
						motor_start_motion();
						run_flag = 3;
						Ring = 0;
						while (1)
						{
							if (ele_is_triggered())
							{
								Ring = 0;
								SetPluse = Encode_now - SetPoint_C;
								motor_stop_normal();
								break;
							}

							if (check_motion_timeout(6, "Motion timeout!")) break;
							if (error == 1) { motor_safe_stop(); error = 1; break; }
							if (check_24v_loss()) break;
						}
					}

					if (error == 1) return;
					delay_ms(500);
					if (ele_is_triggered())
					{
						printf_flag = 1;
						run_flag = 0;
						run_printf_flag = 0;
						if (!lx_quiet) printf("Second arrival OK!\r\n");
						hal_y = read_hal();
						handle_station_verify(hal_x, hal_y);
					}

					else
					{
						error = 1;
						alarm = 7;
						printf("Second arrival fail!\r\n");
						alarm_pulse();
					}
				}
			}

			else if (dir == 1)  /* 反转 */
			{
				DIR = 1;
				pid_init();
				motor_start_motion();
				SetPoint_C = Encode_now;
				//printf("SetPoint_C=%d\r\n", (int)SetPoint_C);
				SetPoint_P = Encode_now - 39200;
				run_flag = 1;
				delay_ms(500);
				while (1)
				{
					if (Encode_now < SetPoint_C - pluse_ele)
					{
						if (ele_is_triggered())
						{
							Ring = 0;
							SetPluse = Encode_now - SetPoint_C;
							motor_stop_normal();
							delay_ms(500);
							if (Encode_now < SetPoint_C - 1000)
								error = 0;
							else
							{
								error = 1;
								alarm = 3;
								printf("Photo abnormal!\r\n");
								alarm_pulse();
							}

							break;
						}
					}

					/* 过孔位但光电未触发：正常停下触发正向调整，而非等到-5000报警 */
					// if (Encode_now < SetPoint_P - 300 && Encode_now >= SetPoint_P - 5000)
					// {
					// 	printf("过孔位,光电未触发,触发正向调整...\r\n");
					// 	passhole_cnt++;
					// 	motor_stop_normal();
					// 	break;  /* error=0, 下方 else 分支执行正向修正 */
					// }

					if (Encode_now < SetPoint_P - 5000)
					{
						motor_safe_stop();
						error = 1;
						alarm = 10;
						passhole_cnt++;
						printf("Reverse pass-hole overrun!\r\n");
						SetPluse = Encode_now - SetPoint_C;
						printf("Encode_now=%d, SetPoint_C=%d, Pulses:%f\r\n", Encode_now, (int)SetPoint_C, SetPluse);
						alarm_pulse();
						break;
					}

					if (check_motion_timeout(4, "Motion timeout!")) break;
					if (error == 1) { motor_safe_stop(); error = 1; break; }
					if (check_24v_loss()) break;
				}

				if (error == 1) return;

				/* 光电到达后验证工位 */
				if (ele_is_triggered())
				{
					printf_flag = 1;
					run_flag = 0;
					run_printf_flag = 0;
					hal_y = read_hal();
					handle_station_verify(hal_x, hal_y);
				}

				else
				{

					/* 过孔到达但光电未触发，需调整 */
					if (Encode_now > SetPoint_P + 300)
					{
						char ts[32]; rtc_get_time_str(ts, sizeof(ts));
if (!lx_quiet) printf("[%s] Pos:%d\r\n", ts, Encode_now);
						undershoot_cnt++;
						delay_ms(100);
						SetPoint_C = Encode_now;  /* 重置起点, 用于堵转检测 */
						motor_start_motion();
						run_flag = 3;
						Ring = 0;
						while (1)
						{
							if (Encode_now < SetPoint_C - pluse_ele)
							{
								if (ele_is_triggered())
								{
									Ring = 0;
									SetPluse = Encode_now - SetPoint_C;
									motor_stop_normal();
									break;
								}
							}

							if (check_motion_timeout(5, "Motion timeout!")) break;
							if (error == 1) { motor_safe_stop(); error = 1; break; }
							if (check_24v_loss()) break;
						}
					}

					else if (Encode_now < SetPoint_P - 300)
					{
						char ts[32]; rtc_get_time_str(ts, sizeof(ts));
if (!lx_quiet) printf("[%s] Pos:%d\r\n", ts, Encode_now);
						overshoot_cnt++;
						delay_ms(100);
						SetPoint_C = Encode_now;  /* 重置起点, 用于堵转检测 */
						motor_start_motion();
						run_flag = 2;
						Ring = 0;
						while (1)
						{
							if (ele_is_triggered())
							{
								Ring = 0;
								SetPluse = Encode_now - SetPoint_C;
								motor_stop_normal();
								break;
							}

							if (check_motion_timeout(6, "Motion timeout!")) break;
							if (error == 1) { motor_safe_stop(); error = 1; break; }
							if (check_24v_loss()) break;
						}
					}

					if (error == 1) return;
					delay_ms(500);
					if (ele_is_triggered())
					{
						printf_flag = 1;
						run_flag = 0;
						run_printf_flag = 0;
						if (!lx_quiet) printf("Second arrival OK!\r\n");
						hal_y = read_hal();
						handle_station_verify(hal_x, hal_y);
					}

					else
					{
						printf_flag = 0;
						error = 1;
						alarm = 7;
						printf("Second arrival fail!\r\n");
						alarm_pulse();
					}
				}
			}
		}

		else
		{
			printf("Photo abnormal, station fail!\r\n");
			alarm_pulse();
		} 
	}
	return;
}

void motor_init(void)
{
	int st;

	if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 0)
	{
		/* Already in a hole: report station, no movement */
		printf_flag = 1;
		run_flag = 0;
		run_printf_flag = 0;
		st = read_hal();
		if (st >= 1 && st <= 5)
			printf("已在孔位,P%d\r\n", st);
		return;

#if 0   /* 旧逻辑(在孔内转出再找孔沿)已按需求停用, 需要时删掉 #if 0 与 #endif */
		if (error == 1)
		{
			printf("Motor init, wait...\r\n");
			return;
		}

		else if (error == 0)
		{
			if (run_printf_flag == 0) 
				{
					pid_init();
					motor_start_motion();
					run_flag = 2;
				delay_ms(20);
				while (1) 
				{

				/* 找光电下降沿: 从不在孔内(1)变为在孔内(0) */
					if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 1)
					{
						delay_ms(10);
						if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 0)
						{
							Ring = 0;
							motor_stop_normal();
							break;
						}
					}

					if (error == 1) break;
					if (check_24v_loss()) break;
				}

				if (error == 1) return;
				delay_ms(300);
				if (ele_is_triggered())
				{
					printf_flag = 1;
					run_flag = 0;
					run_printf_flag = 0;
				}

				else
				{

					/* 第一次未找到, 再试一次 */
					pid_init();
					motor_start_motion();
					run_flag = 2;
					delay_ms(20);
					while (1) 
					{
						if (ele_is_triggered())
						{
							Ring = 0;
							motor_stop_normal();
							break;
						}

						if (error == 1) break;
						if (check_24v_loss()) break;
					}

					if (error == 1) return;
					delay_ms(300);
					if (ele_is_triggered())
					{
						printf_flag = 1;
						run_flag = 0;
						run_printf_flag = 0;
					}

					else
					{
						error = 1;
						run_flag = 0;
						run_printf_flag = 0;
						alarm = 8;
						printf("Motor init failed, check HW!\r\n");
						alarm_pulse();
					}
				}
			}
		}
#endif
	}

	else if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 1)
	{
		/* 不在孔内: 慢速转动找孔(光电由1变0), 消抖确认后停在孔内 */
		int32_t enc_start;
		int saved_time_c;

		if (error == 1)                     /* 报警/急停状态不动作, 需先发 CLC */
		{
			printf("Motor init, wait...\r\n");
			return;
		}

		if (run_printf_flag != 0) return;   /* 正在运动中, 不重入 */

		enc_start = Encode_now;
		saved_time_c = time_c;
		time_c = MOTOR_INIT_SPEED;          /* 找孔速度(比 V 快一些) */
		pid_init();
		motor_start_motion();
		run_flag = 2;                       /* 慢速段(目标速度=time_c) */
		delay_ms(20);
		while (1)
		{
			if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 0)
			{
				delay_ms(10);
				if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 0)
				{
					motor_stop_normal();
					break;
				}
			}

			/* 安全兜底: 转过一圈多仍未找到孔 → 报警8 */
			if ((Encode_now - enc_start) > 50000 || (Encode_now - enc_start) < -50000)
			{
				motor_stop_normal();
				error = 1;
				alarm = 8;
				printf("Motor init failed, check HW!\r\n");
				alarm_pulse();
				break;
			}

			if (error == 1) break;
			if (check_24v_loss()) break;
		}

		time_c = saved_time_c;              /* 恢复 V */

		delay_ms(300);
		if (error == 0 && !ele_is_triggered())   /* 停稳后仍不在孔内 → 报警8 */
		{
			error = 1;
			alarm = 8;
			printf("Motor init failed, check HW!\r\n");
			alarm_pulse();
		}
		else if (error == 0)
		{
			st = read_hal();
			if (st >= 1 && st <= 5)
				printf("到达孔位,P%d\r\n", st);
		}
	}
}

void set_speed(int32_t compare)
{
	__HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, ATIM_TIMX_PWM_CHY, compare); 
}

/**
 * @brief       读取单个霍尔引脚（3次采样多数表决消抖）
 * @param       GPIOx: 端口基址
 * @param       GPIO_Pin: 引脚号
 * @param       weight: 权重值(1/2/4)
 * @retval      0-引脚为低, weight-引脚为高
 * @note        连续采样3次取多数, 抵抗PC13等弱驱动引脚的浮动
 */
static int read_single_hal(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, int weight)
{
    int sum = 0;
    int i;
    for (i = 0; i < 5; i++) {
        sum += HAL_GPIO_ReadPin(GPIOx, GPIO_Pin);
        delay_ms(10);
    }
    /* 5次中至少3次为高才认定为高电平 */
    return (sum >= 3) ? weight : 0;
}

/**
 * @brief       读取霍尔工位
 * @retval      1-5 有效工位, -1 错误
 * @note        霍尔信号组合: HAL1(weight=1) + HAL2(weight=2) + HAL3(weight=4)
 *              7->5映射, 其他无效值返回-1
 */

int read_hal(void)
{
    int hal = 0;
    int retry = 0;

    /* 先检测光电传感器是否触发 */
    if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 1)
    {
        error = 1;
        alarm = 1;
        printf("Photo not triggered \r\n");
        alarm_pulse();
        return -1;
    }
    /* 最多重试2次读取霍尔 */
    for (retry = 0; retry < 2; retry++)
    {
        hal = 0;
        hal += read_single_hal(ST1_HAL1_GPIO_PORT, ST1_HAL1_GPIO_PIN, 1);
        hal += read_single_hal(ST1_HAL2_GPIO_PORT, ST1_HAL2_GPIO_PIN, 2);
        hal += read_single_hal(ST1_HAL3_GPIO_PORT, ST1_HAL3_GPIO_PIN, 4);
        /* 映射表: 实测权重 -> 工位号
         *   权重2 (0,1,0) → 工位1
         *   权重4 (0,0,1) → 工位2
         *   权重3 (1,1,0) → 工位3
         *   权重5 (1,0,1) → 工位4
         *   权重1 (1,0,0) → 工位5
         *   权重7 (1,1,1) → 工位5 (兼容旧项目 7→5)
         */
        switch (hal)
        {
			case 0: return 4;
            case 2: return 1;
            case 4: return 2;
            case 3: return 3;
            case 5: return 5;
			case 1: return 5;
            //case 7: return 5;
        }
        /* 无效值，延时后重试 */
        delay_ms(50);
    }
    /* 重试2次仍无效 */
    alarm = 2;
    printf("Hall read error:%d\r\n", hal);
    alarm_pulse();
    return hal;
}

extern int DIR;								 

/* 物理工位正转顺序: 正转(DIR=0)时按此顺序经过工位
 * 2026-09-15 现场确认: 正转(顺时针)时霍尔读数为 1→2→3→4→5→1,
 * 反转(逆时针)为 5→4→3→2→1。若日后霍尔接线/编码再改, 只改本表即可。 */
static const int station_order_fwd[5] = {1, 2, 3, 4, 5};

int dir_jud(int target_num, int current_num)
{
    int cur_idx = -1, tgt_idx = -1;
    int i;

    /* 在物理顺序表中查找当前工位和目标工位的索引 */
    for (i = 0; i < 5; i++) {
        if (station_order_fwd[i] == current_num) cur_idx = i;
        if (station_order_fwd[i] == target_num)  tgt_idx = i;
    }

    /* 未找到则回退到旧逻辑 */
    if (cur_idx < 0 || tgt_idx < 0) {
        int fwd = (target_num - current_num + 5) % 5;
        if (fwd <= 2) { DIR = 0; return 0; }
        else          { DIR = 1; return 1; }
    }

    /* 基于物理顺序计算正转步数 */
    int fwd = (tgt_idx - cur_idx + 5) % 5;
    if (fwd <= 2) {
        DIR = 0;  /* 正转步数 ≤ 2，走正转最短 */
        return 0;
    } else {
        DIR = 1;  /* 正转步数 > 2，走反转最短 */
        return 1;
    }
}

void step_motor_LX(int target_num, int dir)
{
	int i = 0;
	// for(i=0;i<5;i++)
	while (1)
	{
		i++;
		if (i > 5)
		{
			break;
		}

		if (error == 0)
		{
			step_motor_motion(1, dir);
			//printf("run_printf_flag=%d\r\n", run_printf_flag);
			while (1)
			{
				if (run_printf_flag == 0)
				{
					break;
				}
			}

			delay_ms(50);
			station_x = read_hal();
			if (station_x == target_num)
			{
				break;
			}
		}

		else
		{
			printf("Motion failed! alarm=%d\r\n", alarm);
			break;
		}
	}
}

void dcmotor_start(void)
{
	HAL_GPIO_WritePin(ST1_SHUTDOWN_GPIO_PORT, ST1_SHUTDOWN_GPIO_PIN, GPIO_PIN_SET); 
}

/**
 * @brief       停止电机
 * @param       无
 * @retval      无
 */

void dcmotor_stop(void)
{

    /* 先设0%，再停通道，最后关闭主输出 */
	/* Start两个通道设0%，确保引脚被主动拉低而非悬浮 */
    HAL_TIM_PWM_Start(&g_timx_pwm_chy_handle, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&g_timx_pwm_chy_handle, TIM_CHANNEL_4);
    __HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, TIM_CHANNEL_4, 0);
    // HAL_TIM_PWM_Stop(&g_timx_pwm_chy_handle, TIM_CHANNEL_1);
    // HAL_TIM_PWM_Stop(&g_timx_pwm_chy_handle, TIM_CHANNEL_4);
}

/**
 * @brief       设置电机方向
 * @param       para: 方向 0=正转(PA8 CH1) 1=反转(PA11 CH4)
 */

void dcmotor_dir(uint8_t para)
{

    /* 两个通道都Start确保引脚被主动驱动 */
    HAL_TIM_PWM_Start(&g_timx_pwm_chy_handle, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&g_timx_pwm_chy_handle, TIM_CHANNEL_4);
    __HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, TIM_CHANNEL_4, 0);
}

/**
 * @brief       设置PWM占空比
 * @param       para: PWM比较值, 正转时设置正转通道,反转时设置反转通道
 * @note        正数正转,负数反转,PWM值为绝对值
 * @retval      无
 */

void motor_pwm_set(int32_t para)
{
    if (para >= 0)
    {
        __HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, TIM_CHANNEL_1, para);
        __HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, TIM_CHANNEL_4, 0);
    }

    else if (para < 0)
    {
        para = -para;
        __HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&g_timx_pwm_chy_handle, TIM_CHANNEL_4, para);
    }
}
/*************************************    编码器测速    速度计算    ****************************************************/
ENCODE_TypeDef g_encode; 

extern float speed_m;

void speed_computer(int32_t encode_now, uint8_t ms)
{
	uint8_t i = 0, j = 0;
	float temp = 0.0;
	static uint8_t sp_count = 0, k = 0;
	static float speed_arr[10] = {0.0}; 
	if (sp_count == ms) 
	{
		/* 速度计算说明
		 * 编码器: 编码器线数 * 减速比 = 每圈脉冲数
		 * 速度: 1min内的脉冲数 = g_encode.speed * ((1000 / ms) * 60)
		 * 单位: 脉冲数/分钟 (RPM换算需要除以编码器分辨率)
		 * 滤波: 冒泡排序后取中间6个值做平均
		 */
		g_encode.encode_now = encode_now;							  
		g_encode.speed = (g_encode.encode_now - g_encode.encode_old); 
		speed_arr[k++] = g_encode.speed;
		speed_m = g_encode.speed;
		g_encode.encode_old = g_encode.encode_now; 
		if (k == 10)
		{
			for (i = 10; i >= 1; i--) 
			{
				for (j = 0; j < (i - 1); j++)
				{
					if (speed_arr[j] > speed_arr[j + 1]) 
					{
						temp = speed_arr[j]; 
						speed_arr[j] = speed_arr[j + 1];
						speed_arr[j + 1] = temp;
					}
				}
			}

			temp = 0.0;
			for (i = 2; i < 8; i++) 
			{
				temp += speed_arr[i]; 
			}

			temp = (float)(temp / 6); 
			/* 一阶低通滤波
			 * 公式:Y(n)= qX(n) + (1-q)Y(n-1)
			 * 其中X(n)为本次采样值,Y(n-1)为上次滤波输出,Y(n)为本次滤波输出,q为滤波系数
			 * q越小滤波效果越强,但响应越慢;q越大响应越快,但滤波效果越弱
			 */
			speed_m = (float)(((float)0.48 * temp) + (speed_m * (float)0.52));
			k = 0;
		}

		sp_count = 0;
	}

	sp_count++;
}
