/**
 ****************************************************************************************************
 * @file        app_util.c
 * @brief       应用层通用工具函数实现
 ****************************************************************************************************
 */
#include "app_util.h"
#include "step_motor.h"
#include "exti.h"
#include "usart.h"
#include "usart2.h"
#include "atim.h"
#include "delay.h"
#include "pid.h"
#include "rtc.h"

/******************************************************************************************/
/* 外部变量声明 */
/******************************************************************************************/
extern u8 run_printf_flag;
extern u8 run_flag;
extern u8 printf_flag;
extern u8 lx_quiet;
extern int error;
extern int alarm;
extern int duzhuan_flag;
extern u8 time_out;
extern TIM_HandleTypeDef TIM5_Handler;
extern int32_t total_cycles;
extern void param_save_all(void);

/* Motion timeout threshold in TIM5 ticks (0.5s each). Default 8 = ~4s.
 * D0 alignment temporarily raises it so multi-hole moves are not aborted. */
u8 motion_timeout_limit = 8;

/******************************************************************************************/
/* 报警/状态指示灯 */
/******************************************************************************************/

/**
 * @brief       报警IO输出（ALARM引脚输出50ms低电平脉冲, 24V输出低有效）
 * @note        开漏: 拉低(NMOS导通)=报警, 置高(NMOS关断)=消除
 */
void alarm_pulse(void)
{
    HAL_GPIO_WritePin(ST1_ALARM_GPIO_PORT, ST1_ALARM_GPIO_PIN, GPIO_PIN_RESET);
    delay_ms(50);
    HAL_GPIO_WritePin(ST1_ALARM_GPIO_PORT, ST1_ALARM_GPIO_PIN, GPIO_PIN_SET);
}

/**
 * @brief       完成IO脉冲（DONE引脚输出100ms脉冲）
 */
void done_pulse(void)
{
    HAL_GPIO_WritePin(ST1_DONE_GPIO_PORT, ST1_DONE_GPIO_PIN, GPIO_PIN_SET);
    delay_ms(100);
    HAL_GPIO_WritePin(ST1_DONE_GPIO_PORT, ST1_DONE_GPIO_PIN, GPIO_PIN_RESET);
}

/******************************************************************************************/
/* 光电传感器 */
/******************************************************************************************/

/**
 * @brief       光电传感器消抖读取
 * @retval      1-已触发, 0-未触发
 */
int ele_is_triggered(void)
{
    if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 0)
    {
        delay_ms(5);
        if (HAL_GPIO_ReadPin(ST1_ELE_GPIO_PORT, ST1_ELE_GPIO_PIN) == 0)
        {
            return 1;
        }
    }
    return 0;
}

/******************************************************************************************/
/* 电机安全控制 */
/******************************************************************************************/

/**
 * @brief       完整的安全停止序列（紧急/错误路径）
 * @note        停止PWM, 清除堵转标志, 清运行标志, 停止TIM5超时定时器
 */
void motor_safe_stop(void)
{
    dcmotor_stop();
    duzhuan_flag = 0;
    motor_pwm_set(0);
    run_flag = 0;
    run_printf_flag = 0;
    HAL_TIM_Base_Stop_IT(&TIM5_Handler);
}

/**
 * @brief       正常停止（成功到达路径）
 * @note        安全停止 + 置位printf_flag表示可以打印结果
 */
void motor_stop_normal(void)
{
    dcmotor_stop();
    duzhuan_flag = 0;
    motor_pwm_set(0);
    printf_flag = 1;
    run_flag = 0;
    run_printf_flag = 0;
    HAL_TIM_Base_Stop_IT(&TIM5_Handler);
}

/**
 * @brief       标准电机启动序列
 * @note        清零time_out, 启动TIM5超时定时器, 启动电机
 *              (PID重置由调用方在必要时自行调用pid_init())
 */
void motor_start_motion(void)
{
    extern int DIR;
    time_out = 0;
    HAL_TIM_Base_Start_IT(&TIM5_Handler);
    run_printf_flag = 1;
    /* 启动两个PWM通道，方向由motor_pwm_set通过CCR控制 */
    HAL_TIM_PWM_Start(&g_timx_pwm_chy_handle, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&g_timx_pwm_chy_handle, TIM_CHANNEL_4);
    dcmotor_start();
    duzhuan_flag = 1;
}

/******************************************************************************************/
/* 运行中异常检测 */
/******************************************************************************************/

/**
 * @brief       急停输入检测 (IN2/PF7: 24V 接入=低电平)
 * @retval      1-急停触发(已自动停止电机), 0-正常
 */
int check_24v_loss(void)
{
    /* EXTI 事件优先: 急停中断已置位, 运动循环中也能立即响应 */
    if (g_estop_req ||
        HAL_GPIO_ReadPin(ST1_IN2_GPIO_PORT, ST1_IN2_GPIO_PIN) == GPIO_PIN_RESET)
    {
        g_estop_req = 0;
        printf("急停信号!\r\n");
        motor_safe_stop();
        error = 1;
        return 1;
    }
    return 0;
}

/**
 * @brief       运动超时检测（区分堵转/机械故障/一般超时）
 * @param       alarm_code: 一般超时报警代码（堵转/机械故障会覆盖）
 * @param       msg:        报警信息（一般超时时使用）
 * @retval      1-超时(已自动停止电机), 0-未超时
 * @note        超时时根据编码器位移量分类：
 *              - delta < 1000:  堵转(电机卡死), alarm=11
 *              - delta > 215000: 机械结构异常(编码器飞车), alarm=12
 *              - 其他:           一般运动超时, alarm=alarm_code
 */
int check_motion_timeout(int alarm_code, const char *msg)
{
    if (time_out > motion_timeout_limit)
    {
        extern int32_t Encode_now;
        extern float SetPoint_C;
        int32_t delta = (int32_t)(Encode_now - SetPoint_C);

        if (delta < 0) delta = -delta;

        motor_safe_stop();
        error = 1;

        if (delta < 1000)
        {
            /* 编码器几乎没动 → 堵转 */
            alarm = 11;
            printf("Stall detected! delta=%d\r\n", (int)delta);
        }
        else if (delta > 43000 * 5)   /* 43000*5=215000, 超过一整圈 */
        {
            /* 编码器位移远超预期 → 机械结构异常 */
            alarm = 12;
            printf("Mechanical failure! delta=%d\r\n", (int)delta);
        }
        else
        {
            /* 一般超时 */
            alarm = alarm_code;
            printf("%s\r\n", msg);
        }

        alarm_pulse();
        return 1;
    }
    return 0;
}

/******************************************************************************************/
/* 电机运动等待 */
/******************************************************************************************/

/**
 * @brief       等待电机运行结束（忙等待run_printf_flag变为0）
 */
void wait_motion_done(void)
{
    while (run_printf_flag)
    {
        if (error == 1)
        {
            break;
        }
    }
}

/**
 * @brief       等待运行结束或出错
 * @retval      0-正常结束, 1-出错
 */
int wait_motion_done_or_error(void)
{
    while (1)
    {
        if (run_printf_flag == 0)
        {
            return 0;
        }
        if (error == 1)
        {
            return 1;
        }
    }
}

/******************************************************************************************/
/* 串口工具 */
/******************************************************************************************/

extern u32 tpingg(u32 tmp); // 10的幂次方

/**
 * @brief       解析串口接收的数字参数
 * @param       buf: 串口接收缓冲区
 * @param       len: 数据长度
 * @retval      解析出的整数值
 */
int parse_uart_number(u8 *buf, int len)
{
    int i = 0, t1 = 0, t2 = 0, datap = 0;
    i = len - 3;                        // 减去命令前缀('X:')长度
    len = len - 2;
    while (len--)                       // 位数递减
    {
        t1 = tpingg(len);               // 取对应位的基数(10^n)
        t2 = buf[i - len + 2] - '0';    // ASCII转数字
        datap += t1 * t2;
    }
    return datap;
}

extern UART_HandleTypeDef UART4_Handler;
extern u8 USART_TX_BUF_4[];

/**
 * @brief       触发拍照（PC5输出 + UART4发"OP"指令）
 * @note        PC5(3.3V推挽)输出500ms高电平作为拍照信号
 */
void trigger_photo(void)
{
    /* PC5输出3.3V拍照信号 */
    HAL_GPIO_WritePin(ST1_PHOTO_GPIO_PORT, ST1_PHOTO_GPIO_PIN, GPIO_PIN_SET);
    delay_ms(500);
    HAL_GPIO_WritePin(ST1_PHOTO_GPIO_PORT, ST1_PHOTO_GPIO_PIN, GPIO_PIN_RESET);

    /* UART4发送"OP"拍照指令 */
    USART_TX_BUF_4[0] = 'O';
    USART_TX_BUF_4[1] = 'P';
    HAL_UART_Transmit(&UART4_Handler, (uint8_t *)USART_TX_BUF_4, 2, 1000);
    while (__HAL_UART_GET_FLAG(&UART4_Handler, UART_FLAG_TC) != SET)
        ; // 等待发送结束
}

/******************************************************************************************/
/* Flash工具 */
/******************************************************************************************/

/**
 * @brief       保存参数到Flash
 * @param       addr: Flash地址
 * @param       data: 要保存的数据
 */
void flash_save_param(uint32_t addr, int32_t data)
{
    uint32_t SectorError = 0;

    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef f;
    f.TypeErase = FLASH_TYPEERASE_SECTORS;
    f.Sector = FLASH_SECTOR_7;
    f.NbSectors = 1;
    f.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    HAL_FLASHEx_Erase(&f, &SectorError);

    HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, data);
    HAL_FLASH_Lock();
}

/******************************************************************************************/
/* 工位验证 */
/******************************************************************************************/

/**
 * @brief       工位到达验证
 * @param       hal_start: 起始霍尔工位值(1-5)
 * @param       hal_end:   目标霍尔工位值(1-5)
 * @retval      1-验证通过, 0-位置错误
 * @note        正确路径: 正转1->5,2->1,3->2,4->3,5->4 / 反转1->2,2->3,3->4,4->5,5->1
 */
int check_station_valid(int hal_start, int hal_end)
{
    /* 正转时：1->5, 2->1, 3->2, 4->3, 5->4 */
    if (hal_start == 1 && hal_end == 5) return 1;
    if (hal_start == 2 && hal_end == 1) return 1;
    if (hal_start == 3 && hal_end == 2) return 1;
    if (hal_start == 4 && hal_end == 3) return 1;
    if (hal_start == 5 && hal_end == 4) return 1;

    /* 反转时：1->2, 2->3, 3->4, 4->5, 5->1 */
    if (hal_start == 1 && hal_end == 2) return 1;
    if (hal_start == 2 && hal_end == 3) return 1;
    if (hal_start == 3 && hal_end == 4) return 1;
    if (hal_start == 4 && hal_end == 5) return 1;
    if (hal_start == 5 && hal_end == 1) return 1;

    return 0;
}

/**
 * @brief       工位验证并输出结果（完成脉冲或报警）
 * @param       hal_start: 起始霍尔工位值(1-5)
 * @param       hal_end:   目标霍尔工位值(1-5)
 * @note        验证通过则打印工位并输出完成脉冲，失败则报警
 */
void handle_station_verify(int hal_start, int hal_end)
{
    //printf("hal_start=%d, hal_end=%d\r\n", hal_start, hal_end);
    if (check_station_valid(hal_start, hal_end))
    {
        char ts[32]; rtc_get_time_str(ts, sizeof(ts));
        total_cycles++;
        if (!lx_quiet) printf("[%s] 已经运动到位置:%d (总转动:%d)\r\n", ts, hal_end, total_cycles);
        /* 每1万次自动保存统计到Flash, 平衡数据持久性和Flash寿命 */
        if (total_cycles % 10000 == 0)
        {
            param_save_all();
            if (!lx_quiet) printf(">>> 自动保存统计 (第%d次) <<<\r\n", total_cycles);
        }
        done_pulse();
    }
    else
    {
        alarm = 9;
        printf("工位验证失败!\r\n");
        alarm_pulse();
    }
    return;
}
