/**
 ****************************************************************************************************
 * @file        cmd_handler.h
 * @brief       串口命令处理函数声明
 ****************************************************************************************************
 */
#ifndef __CMD_HANDLER_H
#define __CMD_HANDLER_H

#include "sys.h"

/* 产品版本号: 编译时常量, 随固件存放在MCU Flash(.rodata), 掉电不丢失, 用 VER 命令查询 */
#define PRODUCT_VERSION  "AA.32112.2"

/* 命令处理函数 - 参数设置类 */
void cmd_set_loop1(u8 *buf, int len);    /* T: 大循环次数设置 */

void cmd_set_loop2(u8 *buf, int len);    /* H: 速度设置 */

void cmd_set_force(u8 *buf, int len);    /* F: 运行最大速度 */

void cmd_set_duty(u8 *buf, int len);     /* R: 最大占空比 */

void cmd_set_speed(u8 *buf, int len);    /* V: 最后匀速进孔速度 */

void cmd_set_pulse_low(u8 *buf, int len);/* S: 慢速进孔脉冲数 */

// void cmd_set_pulse_buf(u8 *buf, int len);/* BS: 缓冲段起始脉冲数 (未启用, 已停用) */
// void cmd_set_speed_buf(u8 *buf, int len);/* BV: 缓冲段速度 (未启用, 已停用) */

void cmd_set_photo_pos(u8 *buf, int len);/* P: 拍照孔位 */

void cmd_set_pluse_ele(u8 *buf, int len);/* E: 光电检测限制脉冲数 */

void cmd_set_time(u8 *buf, int len);     /* TIME: 设置RTC时间 (格式 YYYY-MM-DD hh:mm:ss) */

void cmd_set_kp(u8 *buf, int len);       /* KP: 位置环P增益 (×1000) */
void cmd_set_ki(u8 *buf, int len);       /* KI: 位置环I增益 (×1000) */
void cmd_set_kd(u8 *buf, int len);       /* KD: 位置环D增益 (×1000) */
void cmd_set_skp(u8 *buf, int len);      /* SK: 速度环P增益 (×100) */
void cmd_set_ski(u8 *buf, int len);      /* SI: 速度环I增益 (×100) */
void cmd_set_skd(u8 *buf, int len);      /* SD: 速度环D增益 (×100) */
void cmd_set_pc(u8 *buf, int len);       /* PC: PID采样周期(ms) */

/* 命令处理函数 - 控制类 */
void cmd_ele_test(void);                 /* ELE: 光电信号检测 */

void cmd_photo_test(void);               /* OP:  拍照测试 */

void cmd_clc(void);                      /* CLC: 报警清除 */

void cmd_motor_init(void);               /* D0:  电机初始化 */

void cmd_hal_test(void);                 /* HAL: 霍尔位置检测 */

void cmd_red(void);                      /* RED: 读取当前位置 */

void cmd_rtf(void);                      /* RTF: 正转 */

void cmd_rtb(void);                      /* RTB: 反转 */

void cmd_tim3(void);                     /* TIM3: TIM4计时测试 */

void cmd_ring(void);                     /* RING: 上升沿检测 */

void cmd_rts(void);                      /* RTS: 恢复初始位置 */

void cmd_res(void);                      /* RES: 串口更新程序 */

void cmd_alarm(void);                    /* ALARM: 查询报警代码 */

void cmd_version(void);                  /* VER: 查询产品版本号 */

void cmd_stat(void);                     /* STAT:  运动统计(欠冲/过冲/过孔位次数) */
void cmd_stat_clear(void);               /* STATC: 清除运动统计 */

void cmd_cycle(void);                    /* CYCLE: 查询总转动计数(耐久验证) */
void cmd_cycle_clr(void);                /* CC: 清零总转动计数(并写入Flash) */

/* 命令处理函数 - 工位跳转 */
void cmd_goto_station(int station);      /* L1-L5: 跳转到指定工位 */

/* 命令处理函数 - 测试模式 */
void cmd_gnn_test(void);                 /* gnn: 磨合测试(5站循环) */

void cmd_goo_test(void);                 /* goo: 自动测试 */

void cmd_gff_test(void);                 /* gff: 正转拍照测试 */

void cmd_gmm_test(void);                 /* gmm: 反转拍照测试 */

/* 网络参数设置命令已停用
void cmd_set_ip(u8 *buf, int len);        // IP: 设置本机IP地址
void cmd_set_mask(u8 *buf, int len);      // MASK: 设置子网掩码
void cmd_set_gw(u8 *buf, int len);        // GW: 设置默认网关
void cmd_set_port(u8 *buf, int len);      // PORT: 设置TCP监听端口
*/

/* 命令分发 */
int cmd_dispatch(u8 *buf, int len);      /* 串口命令分发入口 */
#endif
