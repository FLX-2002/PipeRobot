/**
  ******************************************************************************
  * @file    foc.h
  * @brief   FOC 数学层：查表三角函数、Clarke/Park 变换、SVPWM、PI 调节器
  ******************************************************************************
  */

#ifndef __FOC_H
#define __FOC_H

#include <stdint.h>
#include <math.h>

#define FOC_PI          3.14159265358979f
#define FOC_2PI         6.28318530717959f
#define FOC_SQRT3_2     0.86602540378444f   /* sqrt(3)/2 */
#define FOC_1_SQRT3     0.57735026918963f   /* 1/sqrt(3)   */

/* 1024 点正弦表，实际只存 0~90° 共 256 个点，靠象限对称还原 */
extern const int16_t sin_q15[256];

/* ---- 三角函数（查表，不含任何库调用） ---- */
static inline float foc_sin(float rad)
{
    /* 折到 [0, 2π) 再乘 1024/2π 得到表索引 */
    int32_t idx = (int32_t)(rad * (1024.0f / FOC_2PI));
    idx &= 1023;

    uint32_t quad = (uint32_t)idx >> 8;   /* 0..3 象限 */
    uint32_t i    = (uint32_t)idx & 0xFFu;

    switch (quad)
    {
        case 0:  return  (float)sin_q15[i]          * (1.0f / 32767.0f);
        case 1:  return  (float)sin_q15[255u - i]   * (1.0f / 32767.0f);
        case 2:  return -(float)sin_q15[i]          * (1.0f / 32767.0f);
        default: return -(float)sin_q15[255u - i]   * (1.0f / 32767.0f);
    }
}

static inline float foc_cos(float rad)
{
    return foc_sin(rad + FOC_PI * 0.5f);
}

/* ---- 角度折回 [-π, π] ---- */
static inline float foc_wrap(float rad)
{
    while (rad >=  FOC_PI) rad -= FOC_2PI;
    while (rad <  -FOC_PI) rad += FOC_2PI;
    return rad;
}

/* ---- Clarke 变换：三相 → αβ（等幅值） ---- */
static inline void foc_clarke(float ia, float ib, float ic,
                              float *alpha, float *beta)
{
    (void)ic;                                   /* 三相平衡，ic 是冗余的 */
    *alpha = ia;
    *beta  = (ia + 2.0f * ib) * FOC_1_SQRT3;
}

/* ---- Park 变换：αβ → dq ---- */
static inline void foc_park(float alpha, float beta, float theta,
                            float *d, float *q)
{
    float s = foc_sin(theta);
    float c = foc_cos(theta);
    *d =  alpha * c + beta * s;
    *q = -alpha * s + beta * c;
}

/* ---- 反 Park 变换：dq → αβ ---- */
static inline void foc_inv_park(float d, float q, float theta,
                                float *alpha, float *beta)
{
    float s = foc_sin(theta);
    float c = foc_cos(theta);
    *alpha = d * c - q * s;
    *beta  = d * s + q * c;
}

/**
  * @brief  SVPWM：αβ 电压 → 三相占空比（0~1，已含中点注入）
  * @param  v_alpha/v_beta  αβ 轴电压指令
  * @param  vdc             母线电压
  * @param  duty[3]         输出占空比
  * @note   用"最大最小值中点注入"法，等效七段式 SVPWM，但只有几次比较
  */
static inline void foc_svpwm(float v_alpha, float v_beta, float vdc,
                             float duty[3])
{
    /* 反 Clarke，得到三相电压 */
    float a = v_alpha;
    float b = -0.5f * v_alpha + FOC_SQRT3_2 * v_beta;
    float c = -0.5f * v_alpha - FOC_SQRT3_2 * v_beta;

    /* 找最大最小，取中点做零序注入 */
    float mx = a > b ? a : b;
    if (c > mx) mx = c;
    float mn = a < b ? a : b;
    if (c < mn) mn = c;
    float offset = 0.5f * (mx + mn);

    float inv = 1.0f / vdc;

    duty[0] = 0.5f + (a - offset) * inv;
    duty[1] = 0.5f + (b - offset) * inv;
    duty[2] = 0.5f + (c - offset) * inv;

    /* 留 2% 余量，保证 PWM 峰值时刻下管仍然导通，电流才能采到 */
    for (int i = 0; i < 3; i++)
    {
        if (duty[i] < 0.02f) duty[i] = 0.02f;
        if (duty[i] > 0.98f) duty[i] = 0.98f;
    }
}

/* ---- PI 调节器 ---- */
typedef struct
{
    float kp;
    float ki;
    float out_min;
    float out_max;
    float integral;     /* 累加项 */
} pi_t;

static inline void pi_init(pi_t *p, float kp, float ki, float lo, float hi)
{
    p->kp = kp;
    p->ki = ki;
    p->out_min = lo;
    p->out_max = hi;
    p->integral = 0.0f;
}

static inline void pi_reset(pi_t *p)
{
    p->integral = 0.0f;
}

/**
  * @brief  PI 单步，带抗饱和
  */
static inline float pi_step(pi_t *p, float err, float dt)
{
    float out = p->kp * err + p->integral;

    /* 只有没顶到限幅时才继续累加，防止积分饱和 */
    if (!((out >= p->out_max && err > 0.0f) ||
          (out <= p->out_min && err < 0.0f)))
    {
        p->integral += p->ki * err * dt;
    }

    out = p->kp * err + p->integral;

    if (out > p->out_max) out = p->out_max;
    if (out < p->out_min) out = p->out_min;

    return out;
}

#endif /* __FOC_H */