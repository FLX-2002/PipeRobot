/**
  ******************************************************************************
  * @file    motor.h
  * @brief   单台无刷电机（Hall + FOC）控制接口
  ******************************************************************************
  */

#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>
#include "foc.h"

/* 电机状态机 */
typedef enum
{
    MOTOR_IDLE = 0,     /* 停机，三相占空比 50%（零电压） */
    MOTOR_ALIGN,        /* 对齐：把转子强行拉到电角度 0 */
    MOTOR_OPENLOOP,     /* 开环 V/F 强拖，同时标定 Hall 角度表 */
    MOTOR_CLOSED,       /* Hall 闭环 FOC */
    MOTOR_FAULT         /* 故障锁死，必须重新使能才能恢复 */
} motor_state_t;

/* 故障位 */
#define FAULT_NONE      0x00
#define FAULT_NFAULT    0x01    /* 驱动板报错 */
#define FAULT_OVERCUR   0x02    /* 过流 */
#define FAULT_STALL     0x04    /* 堵转（Hall 长时间不跳变） */
#define FAULT_ADC       0x08    /* 电流采样异常 */

/* 运行数据（只读，调试用） */
typedef struct
{
    motor_state_t state;
    uint8_t  fault;             /* FAULT_xxx 位或 */
    uint8_t  hall_code;         /* 当前 Hall 原始码 1~6，0=无效 */
    uint8_t  hall_ready;        /* 1 = 角度表已标定 */

    float    target_rpm;        /* 目标转速 */
    float    speed_rpm;         /* 实测转速 */
    float    theta_e;           /* 电角度 rad */

    float    ia, ib, ic;        /* 三相电流 A */
    uint16_t adc_raw[3];        /* ADC 原始读数 (0A ≈ 2048) */
    float    id, iq;            /* dq 电流 A */
    float    iq_ref;            /* q 轴电流指令 */

    float    duty[3];           /* 当前三相占空比 0~1 */
    int32_t  hall_edges;        /* Hall 边沿累计，正转 +1 反转 -1（可当里程计） */
} motor_t;

extern motor_t g_motor;

/* ---- 对外接口 ---- */
void  motor_init(void);                 /* 上电初始化，不启动电机 */
void  motor_enable(void);               /* 使能：已标定直接闭环，否则先对齐+标定 */
void  motor_disable(void);              /* 停机 */
void  motor_set_rpm(float rpm);         /* 设目标转速 */
void  motor_clear_fault(void);          /* 清故障 */
void  motor_update(void);               /* 10 kHz 调用：整个控制环 */

/* 由串口调参用 */
void  motor_calib_enable(void);         /* 强制重新标定 Hall 角度表 */
void  motor_test_en(uint8_t on);        /* 仅切换 EN_C 电平（保持 IDLE，用于静态排查） */

#endif /* __MOTOR_H */