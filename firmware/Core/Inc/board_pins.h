/**
 * @file    board_pins.h
 * @brief   三电机驱动板：外设归属表 + 电机/驱动/采样参数
 *
 * 引脚号本身由 CubeMX 生成在 main.h（PA8 / PC6 / ... 这些宏），本文件只说明
 * "哪个外设归哪台电机"以及所有需要标定的电气参数。换板子/换电机时只改这里。
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "main.h"
#include "tim.h"
#include "adc.h"

/* ===================== 电机台数 ===================== */
#define MOTOR_COUNT             3u

/* ===================== 电机：鸣志 ECU22032H18-S001 ===================== */
#define MOTOR_POLE_PAIRS        1.0f        /* 2 极电机 = 1 对极 */
#define MOTOR_PHASE_R_OHM       2.78f       /* 相电阻 */
#define MOTOR_PHASE_L_H         171e-6f     /* 相电感 */
#define MOTOR_KV_RPM_PER_V      987.0f
#define MOTOR_KT_NM_PER_A       9.68e-3f    /* 9.68 mNm/A */

/* ===================== 驱动器：SimpleFOC mini V2 (DRV8316C) ===================== */
#define DRV_CSA_V_PER_A         0.3f        /* RGAIN 悬空 = 0.3 V/A */
#define DRV_CSA_MID_V           1.65f       /* 双向采样零点，理论 VREF/2，需标定 */

/* ===================== 功率级时间常数 ===================== */
#define PWM_FREQ_HZ             40000u      /* 中心对齐，实际每周期 2 次比较 */
#define CTRL_FREQ_HZ            10000u      /* TIM6 控制节拍 */
#define PWM_ARR_A               2099u       /* TIM1/TIM8: 168MHz/(2*40k) - 1 */
#define PWM_ARR_C               1049u       /* TIM2  : 84MHz /(2*40k) - 1 */

/* 低边采样窗口：峰值处三相下管全开，占空比上限要给窗口留时间 */
#define PWM_DUTY_MIN            0.03f
#define PWM_DUTY_MAX            0.92f

/* ===================== 保护/限幅 ===================== */
#define BUS_V_MIN               14.0f       /* 欠压（18V 母线） */
#define BUS_V_MAX               22.0f       /* 过压 */
#define CURRENT_LIMIT_A         1.5f        /* 运行限幅 */
#define CURRENT_FAULT_A         2.5f        /* 过流保护 */
#define VOLTAGE_LIMIT_V         8.0f        /* 调试期电压上限，跑通后放到 10 */
#define IQ_PI_KP                0.05f
#define IQ_PI_KI                200.0f
#define SPD_PI_KP               0.010f
#define SPD_PI_KI               0.50f

/* ===================== 外设 → 电机 映射 ===================== */
/* 每台电机 = 1 个 PWM 定时器（CH1/2/3 → U/V/W） + 1 个 Hall 定时器 + 1 个 ADC */
typedef struct {
    TIM_HandleTypeDef *pwm_tim;     /* TIM1 / TIM8 / TIM2 */
    uint32_t           arr;         /* 对应 PWM_ARR_x */
    TIM_HandleTypeDef *hall_tim;    /* TIM3 / TIM4 / TIM5 */
    ADC_HandleTypeDef *adc;         /* ADC1 / ADC2 / ADC3 */
    GPIO_TypeDef      *nsleep_port;
    uint16_t           nsleep_pin;
    GPIO_TypeDef      *nfault_port;
    uint16_t           nfault_pin;
} board_motor_map_t;

/* 由 CubeMX 生成的句柄，定义在 tim.c / adc.c 里 */
extern TIM_HandleTypeDef htim1, htim2, htim3, htim4, htim5, htim6, htim7, htim8;
extern ADC_HandleTypeDef hadc1, hadc2, hadc3;

#define MOTOR_A_MAP  { &htim1, PWM_ARR_A, &htim3, &hadc1, NSLEEP_A_GPIO_Port, NSLEEP_A_Pin, \
                       NFAULT_A_GPIO_Port, NFAULT_A_Pin }
#define MOTOR_B_MAP  { &htim8, PWM_ARR_A, &htim4, &hadc2, NSLEEP_B_GPIO_Port, NSLEEP_B_Pin, \
                       NFAULT_B_GPIO_Port, NFAULT_B_Pin }
#define MOTOR_C_MAP  { &htim2, PWM_ARR_C, &htim5, &hadc3, NSLEEP_C_GPIO_Port, NSLEEP_C_Pin, \
                       NFAULT_C_GPIO_Port, NFAULT_C_Pin }

/* ===================== Hall 引脚（用作扇区判定） ===================== */
/* Hall 定时器的 CH1/2/3 已经占用了这三个引脚做 XOR 输入，这里只额外读电平 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} hall_pin_t;

#define HALL_A_PINS  { {HALL_A1_GPIO_Port, HALL_A1_Pin}, {HALL_A2_GPIO_Port, HALL_A2_Pin}, \
                       {HALL_A3_GPIO_Port, HALL_A3_Pin} }
#define HALL_B_PINS  { {HALL_B1_GPIO_Port, HALL_B1_Pin}, {HALL_B2_GPIO_Port, HALL_B2_Pin}, \
                       {HALL_B3_GPIO_Port, HALL_B3_Pin} }
#define HALL_C_PINS  { {HALL_C1_GPIO_Port, HALL_C1_Pin}, {HALL_C2_GPIO_Port, HALL_C2_Pin}, \
                       {HALL_C3_GPIO_Port, HALL_C3_Pin} }

/* ===================== 相序 / 方向（上电后用串口标定） ===================== */
/* 三台电机的机械安装方向一样，但绕线相序可能不同，分别留开关 */
#define PHASE_ORDER_A   (+1)    /* +1: U-V-W；-1: 交换 V/W */
#define PHASE_ORDER_B   (+1)
#define PHASE_ORDER_C   (+1)

/* Hall 扇区相对电角度的偏移搜索出来后填进来（度，电角度） */
#define HALL_OFFSET_A   0.0f
#define HALL_OFFSET_B   0.0f
#define HALL_OFFSET_C   0.0f

#endif /* BOARD_PINS_H */