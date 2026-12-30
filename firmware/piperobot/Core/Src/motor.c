/**
  ******************************************************************************
  * @file    motor.c
  * @brief   单台无刷电机 FOC 控制（TIM1 PWM / TIM3 Hall / ADC1 电流）
  *
  * 控制节拍 10 kHz，由 TIM6 中断驱动 motor_update()。
  *
  * 上电流程：
  *   IDLE ──使能──> ALIGN ──0.3s──> OPENLOOP ──转满一圈──> CLOSED
  *                                  （同时标定 Hall 角度表）
  *   已标定过时：IDLE ──使能──> CLOSED（不再重复对齐/标定）
  *
  * Hall 测速：
  *   TIM3 时钟 84 MHz / 840 = 100 kHz，1 个计数 = 10 µs。
  *   Hall 模式下每个边沿都会把 CNT 清零，并把清零前的值锁进 CCR1，
  *   所以 CCR1 = 上一个扇区用时，CNT = 进入本扇区后已过时间（单位都是 10 µs）。
  *   电机停住后 CCR1 不再更新，因此"转没转"改用软件计时判断。
  ******************************************************************************
  */

#include "main.h"
#include "tim.h"
#include "adc.h"
#include "foc.h"
#include "motor.h"

/* ======================== 硬件绑定 (F407_Carrier_2L Channel C) ======================== */
#define PWM_TIM         TIM2
#define PWM_ARR         2099u

/* ======================== 电机参数 ======================== */
#define MOTOR_PP        1           /* 极对数 */
#define VBUS_NOM        24.0f       /* 母线电压 V（电机标称 15 V，靠 V_LIMIT 限压） */
#define V_LIMIT         8.5f        /* 单相电压幅值上限 V（×√3 ≈ 14.7 V，不超过电机 15 V 额定电压） */
#define I_LIMIT         0.55f       /* q 轴电流限幅 A（保护 0.44 A 额定电机及 546:1 减速箱） */
#define I_MAX           1.5f        /* 过流保护阈值 A（电机堵转电流 2.85 A，DRV8316C OCP 8 A） */
#define OC_TICKS        5u          /* 过流消抖：连续 5 拍（0.5 ms）超限才报故障 */
#define RPM_RAMP_RATE   4000.0f     /* 速度指令斜坡 rpm/s（防阶跃猛拉过流） */

/* 电流采样：SimpleFOC Mini V2 的 DRV8316C GAIN 接 GND → 0.15 V/A，12 位 ADC，3.3V 参考 */
#define I_LSB_A         0.0053711f  /* A / LSB (3.3 / 4096 / 0.15) */
#define I_ZERO_LSB      2048.0f     /* 双向零点（VREF/2） */

/* ======================== 时间常数 ======================== */
#define DT              0.0001f     /* 10 kHz */
#define ALIGN_TIME      0.30f       /* 对齐时长 s */
#define ALIGN_V         1.6f        /* 对齐电压 V（5.27 Ω 下约 0.60 A 实际值，确保带减速箱能拖动） */
#define OL_ACCEL        100.0f      /* 开环加速度 rad/s² */
#define OL_TARGET_W     60.0f       /* 开环目标电角速度 rad/s（≈573 rpm） */
#define WAKE_BLANK_TIME 0.10f       /* EN 拉高后等 DRV8316C 唤醒稳定的消隐时间 s */
#define STALL_TIME      0.30f       /* 堵转判定：电流顶限且这么久没有 Hall 边沿 s */

/* Hall 超时：超过这么久没有新边沿就认为转速为 0（0.6 s ≈ 机械 17 rpm 以下） */
#define HALL_TIMEOUT    0.60f

/* ======================== 全局数据 ======================== */
motor_t g_motor;

static pi_t s_speed_pi;
static pi_t s_id_pi;
static pi_t s_iq_pi;

/* Hall 码 → 电角度中心（标定填出来的） */
static float s_hall_center[8];
static float s_hall_sin[8];
static float s_hall_cos[8];
static uint32_t s_hall_cnt[8];
static uint8_t s_hall_ready;

/* Hall 边沿跟踪（软件） */
static uint8_t s_hall_prev_raw; /* 上一拍 Hall 原始码（2 拍消抖用） */
static uint8_t s_hall_stable;   /* 消抖后的稳定 Hall 码 */
static uint8_t s_last_code;     /* 上一次接受的 Hall 码 */
static int8_t  s_dir = 1;       /* 最近一次边沿的方向 +1/-1 */
static uint8_t s_edge_run;      /* 连续有效边沿数，≥2 时 CCR1 才可信 */
static float   s_no_edge_t;     /* 距上一个边沿的时间 s */
static float   s_sector_period; /* 上一个扇区的持续时间 s */

static float s_timer;           /* 状态机计时 */
static float s_ol_theta;        /* 开环角度 */
static float s_ol_omega;        /* 开环电角速度 */
static float s_rpm_cmd;         /* 斜坡后的内部速度指令 rpm */
static float s_stall_timer;
static float s_wake_timer;
static uint8_t s_oc_cnt;        /* 连续过流拍数 */

/* ======================== 底层工具 ======================== */

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* 读 Hall 原始码：PG6=H1, PG7=H2, PG8=H3 (J_HALL_C) */
static inline uint8_t hall_read(void)
{
    uint32_t pg = GPIOG->IDR;
    uint8_t code = 0;
    if (pg & GPIO_PIN_6) code |= 0x01u;
    if (pg & GPIO_PIN_7) code |= 0x02u;
    if (pg & GPIO_PIN_8) code |= 0x04u;
    return code;
}

/**
  * 每拍调用：发现 Hall 码变化就记一个边沿，并判断方向。
  * 方向按标定后的角度表判断：新扇区中心在旧扇区前面就是正转。
  * 标定前（开环强拖阶段）只会正转，方向固定 +1。
  */
static void hall_track(uint8_t code)
{
    uint8_t last_ok = (s_last_code >= 1u && s_last_code <= 6u);
    uint8_t now_ok  = (code >= 1u && code <= 6u);

    if (now_ok && last_ok && code != s_last_code)
    {
        /* 最小扇区周期 0.5 ms（对应 20,000 rpm），滤掉开关噪声导致的假边沿 */
        if (s_no_edge_t >= 0.0005f)
        {
            if (s_hall_ready)
            {
                float d = foc_wrap(s_hall_center[code] - s_hall_center[s_last_code]);
                s_dir = (d >= 0.0f) ? 1 : -1;
            }
            else
            {
                s_dir = 1;
            }

            s_sector_period = s_no_edge_t;
            g_motor.hall_edges += s_dir;
            if (s_edge_run < 255u) s_edge_run++;
            s_no_edge_t = 0.0f;
            s_last_code = code;
        }
        else if (s_no_edge_t < 10.0f)
        {
            s_no_edge_t += DT;
        }
    }
    else
    {
        if (s_no_edge_t < 10.0f) s_no_edge_t += DT;
        if (s_no_edge_t > HALL_TIMEOUT)
        {
            s_edge_run = 0u;
            s_sector_period = 0.0f;
        }
        if (now_ok && !last_ok) s_last_code = code;
    }
}

/* Hall 是否在转（有新鲜的边沿，且上一扇区周期有效） */
static inline uint8_t hall_moving(void)
{
    return (s_edge_run >= 2u &&
            s_no_edge_t <= HALL_TIMEOUT &&
            s_sector_period > 0.0f &&
            s_sector_period <= HALL_TIMEOUT) ? 1u : 0u;
}

/* 电角速度 rad/s，带方向 */
static float hall_omega(void)
{
    if (!hall_moving()) return 0.0f;

    /* 本扇区已经比上个扇区还久了，说明在减速，用已过时间估算 */
    float p = (s_no_edge_t > s_sector_period) ? s_no_edge_t : s_sector_period;
    return (float)s_dir * (FOC_PI / 3.0f) / p;
}

/* 由 Hall 插值出当前电角度 */
static float hall_angle(uint8_t code)
{
    float theta = s_hall_center[code];

    /* 不转时取扇区中心，误差最多 ±30° */
    if (!hall_moving()) return foc_wrap(theta);

    /* 正转从扇区起点（中心 -30°）往前推，反转从中心 +30° 往回推 */
    float el = (s_no_edge_t < s_sector_period) ? s_no_edge_t : s_sector_period;
    float advance = (FOC_PI / 3.0f) * el / s_sector_period;
    theta += (float)s_dir * (advance - FOC_PI / 6.0f);
    return foc_wrap(theta);
}

/* 写三相占空比 */
static inline void pwm_apply(const float duty[3])
{
    PWM_TIM->CCR1 = (uint32_t)(duty[0] * (float)PWM_ARR);
    PWM_TIM->CCR2 = (uint32_t)(duty[1] * (float)PWM_ARR);
    PWM_TIM->CCR3 = (uint32_t)(duty[2] * (float)PWM_ARR);
}

/* 零电压矢量：三相 50%，电机不出力 */
static inline void pwm_zero(void)
{
    PWM_TIM->CCR1 = PWM_ARR / 2u;
    PWM_TIM->CCR2 = PWM_ARR / 2u;
    PWM_TIM->CCR3 = PWM_ARR / 2u;
}

/* 电流采样：注入组三个结果寄存器 */
static inline float adc_current(uint32_t jdr)
{
    return ((float)jdr - I_ZERO_LSB) * I_LSB_A;
}

/* ======================== 故障处理 ======================== */

static void motor_fault(uint8_t code)
{
    g_motor.fault |= code;
    g_motor.state = MOTOR_FAULT;
    HAL_GPIO_WritePin(NSLEEP_GPIO_Port, NSLEEP_Pin, GPIO_PIN_RESET);
    pwm_zero();
    pi_reset(&s_speed_pi);
    pi_reset(&s_id_pi);
    pi_reset(&s_iq_pi);
}

static void motor_protect(void)
{
    /* SimpleFOC Mini V2 2x5P header does not expose nFAULT; PE3 is EN_D (pulled low).
     * Keep software overcurrent and stall protection active. */

    /* 待机/故障时驱动休眠，SOA/B/C 不是 1.65V 零点，不做过流判断 */
    if (g_motor.state == MOTOR_IDLE || g_motor.state == MOTOR_FAULT)
    {
        s_stall_timer = 0.0f;
        s_oc_cnt = 0u;
        return;
    }

    /* EN 拉高后等驱动芯片 AVDD 与电流采样偏置建立完成 */
    if (s_wake_timer < WAKE_BLANK_TIME)
    {
        s_wake_timer += DT;
        s_oc_cnt = 0u;
        return;
    }

    /* 软件过流（连续 OC_TICKS 拍超限才触发，避开单拍噪声毛刺） */
    float ia = g_motor.ia, ib = g_motor.ib, ic = g_motor.ic;
    float m = ia < 0.0f ? -ia : ia;
    float t = ib < 0.0f ? -ib : ib;
    if (t > m) m = t;
    t = ic < 0.0f ? -ic : ic;
    if (t > m) m = t;

    if (m > I_MAX)
    {
        if (++s_oc_cnt >= OC_TICKS)
        {
            motor_fault(FAULT_OVERCUR);
            return;
        }
    }
    else
    {
        s_oc_cnt = 0u;
    }

    /* 堵转：闭环运行中，电流顶到限幅后连续 STALL_TIME 没有任何 Hall 边沿。
     * s_stall_timer 只在"电流顶限"期间累加，来一个边沿（s_no_edge_t 清零）就重来，
     * 这样刚使能、电流刚顶上去时还有 STALL_TIME 的起步时间。 */
    float tgt = g_motor.target_rpm < 0.0f ? -g_motor.target_rpm : g_motor.target_rpm;
    float iqr = g_motor.iq_ref < 0.0f ? -g_motor.iq_ref : g_motor.iq_ref;

    if (g_motor.state == MOTOR_CLOSED &&
        tgt > 100.0f &&
        iqr >= I_LIMIT * 0.9f &&
        s_no_edge_t > 0.0f)
    {
        s_stall_timer += DT;
        if (s_stall_timer > STALL_TIME) motor_fault(FAULT_STALL);
    }
    else
    {
        s_stall_timer = 0.0f;
    }
}

/* ======================== 状态机各段 ======================== */

static void do_align(void)
{
    /* 把 d 轴电压固定加在 0 度，转子会被硬拉到 0 度位置 */
    float valpha, vbeta;
    foc_inv_park(ALIGN_V, 0.0f, 0.0f, &valpha, &vbeta);
    foc_svpwm(valpha, vbeta, VBUS_NOM, g_motor.duty);
    pwm_apply(g_motor.duty);
    g_motor.theta_e = 0.0f;

    s_timer += DT;
    if (s_timer >= ALIGN_TIME)
    {
        s_timer = 0.0f;
        s_ol_theta = 0.0f;
        s_ol_omega = 0.0f;

        /* 清空标定累加器 */
        for (int i = 0; i < 8; i++)
        {
            s_hall_sin[i] = 0.0f;
            s_hall_cos[i] = 0.0f;
            s_hall_cnt[i] = 0u;
        }

        g_motor.state = MOTOR_OPENLOOP;
    }
}

static void do_openloop(void)
{
    /* 线性升速 */
    if (s_ol_omega < OL_TARGET_W)
    {
        s_ol_omega += OL_ACCEL * DT;
        if (s_ol_omega > OL_TARGET_W) s_ol_omega = OL_TARGET_W;
    }

    s_ol_theta += s_ol_omega * DT;
    if (s_ol_theta >= FOC_2PI) s_ol_theta -= FOC_2PI;

    /* 边转边标定：对每个 Hall 码（已消抖）累计它出现过的角度的圆均值 */
    uint8_t code = g_motor.hall_code;
    if (code >= 1u && code <= 6u)
    {
        s_hall_sin[code] += foc_sin(s_ol_theta);
        s_hall_cos[code] += foc_cos(s_ol_theta);
        s_hall_cnt[code]++;
    }

    /* 开环电压：d 轴给固定幅值，q 轴 0 */
    float valpha, vbeta;
    foc_inv_park(ALIGN_V, 0.0f, s_ol_theta, &valpha, &vbeta);
    foc_svpwm(valpha, vbeta, VBUS_NOM, g_motor.duty);
    pwm_apply(g_motor.duty);

    g_motor.theta_e = foc_wrap(s_ol_theta);

    /* 转满一整圈电角度 → 标定结束 */
    if (s_ol_theta >= FOC_2PI - 0.1f && s_ol_omega >= OL_TARGET_W * 0.9f)
    {
        uint8_t ok = 1;
        for (int i = 1; i <= 6; i++)
        {
            if (s_hall_cnt[i] == 0u) { ok = 0; break; }
            /* 圆均值：sector 跨过 0 度也不会算错 */
            s_hall_center[i] = atan2f(s_hall_sin[i], s_hall_cos[i]);
            if (s_hall_center[i] < 0.0f) s_hall_center[i] += FOC_2PI;
        }

        /* 六个扇区都要有数据才算标定成功，否则继续开环转 */
        if (ok)
        {
            s_hall_ready = 1;
            g_motor.hall_ready = 1;
            pi_reset(&s_speed_pi);
            pi_reset(&s_id_pi);
            pi_reset(&s_iq_pi);
            s_rpm_cmd = g_motor.speed_rpm;
            g_motor.state = MOTOR_CLOSED;
        }
        else
        {
            /* 重新来一轮 */
            for (int i = 0; i < 8; i++)
            {
                s_hall_sin[i] = 0.0f;
                s_hall_cos[i] = 0.0f;
                s_hall_cnt[i] = 0u;
            }
            s_ol_theta = 0.0f;
        }
    }
}

static void do_closed(void)
{
    uint8_t code = g_motor.hall_code;
    if (code < 1u || code > 6u)
    {
        /* Hall 信号丢了，退回开环保命 */
        g_motor.hall_ready = 0;
        s_hall_ready = 0;
        s_ol_theta = g_motor.theta_e;
        if (s_ol_theta < 0.0f) s_ol_theta += FOC_2PI;
        s_ol_omega = hall_omega();
        if (s_ol_omega < 0.0f) s_ol_omega = 0.0f;   /* 开环只会正转拖 */
        g_motor.state = MOTOR_OPENLOOP;
        return;
    }

    float theta = hall_angle(code);
    g_motor.theta_e = theta;

    /* Clarke + Park */
    float alpha, beta;
    foc_clarke(g_motor.ia, g_motor.ib, g_motor.ic, &alpha, &beta);
    foc_park(alpha, beta, theta, &g_motor.id, &g_motor.iq);

    /* 速度斜坡：限制内部指令每秒变化率，避免阶跃猛拉过流 */
    float max_step = RPM_RAMP_RATE * DT;
    float err_cmd = g_motor.target_rpm - s_rpm_cmd;
    if (err_cmd >  max_step) err_cmd =  max_step;
    if (err_cmd < -max_step) err_cmd = -max_step;
    s_rpm_cmd += err_cmd;

    /* 速度环 → q 轴电流指令 */
    g_motor.iq_ref = pi_step(&s_speed_pi,
                             s_rpm_cmd - g_motor.speed_rpm,
                             DT);

    /* 电流环 */
    float vd = pi_step(&s_id_pi, 0.0f - g_motor.id, DT);
    float vq = pi_step(&s_iq_pi, g_motor.iq_ref - g_motor.iq, DT);

    /* 电压矢量限幅 */
    float mag = sqrtf(vd * vd + vq * vq);
    if (mag > V_LIMIT)
    {
        float k = V_LIMIT / mag;
        vd *= k;
        vq *= k;
    }

    float valpha, vbeta;
    foc_inv_park(vd, vq, theta, &valpha, &vbeta);
    foc_svpwm(valpha, vbeta, VBUS_NOM, g_motor.duty);
    pwm_apply(g_motor.duty);
}

/* ======================== 对外接口 ======================== */

void motor_init(void)
{
    dwt_init();

    g_motor.state       = MOTOR_IDLE;
    g_motor.fault       = FAULT_NONE;
    g_motor.target_rpm  = 0.0f;
    g_motor.hall_ready  = 0u;
    g_motor.duty[0]     = 0.5f;
    g_motor.duty[1]     = 0.5f;
    g_motor.duty[2]     = 0.5f;
    g_motor.hall_edges  = 0;

    for (int i = 0; i < 8; i++)
    {
        s_hall_center[i] = 0.0f;
        s_hall_sin[i]    = 0.0f;
        s_hall_cos[i]    = 0.0f;
        s_hall_cnt[i]    = 0u;
    }

    /* 电流环：按新电机 R=5.27Ω / L=300µH 及真实 0.15 V/A 增益调整 */
    pi_init(&s_iq_pi,    0.90f, 4500.0f, -V_LIMIT, V_LIMIT);
    pi_init(&s_id_pi,    0.90f, 4500.0f, -V_LIMIT, V_LIMIT);
    /* 速度环：输出是 q 轴电流指令，单位 A/rpm（适配低转动惯量 22mm 空心杯 + 6 步 Hall 测速） */
    pi_init(&s_speed_pi, 0.00015f, 0.0020f, -I_LIMIT, I_LIMIT);

    /* 启动 TIM2 PWM 四个通道：CH1~CH3 驱动，CH4 内部产生 OC4REF/TRGO 给 ADC1 触发 */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

    /* 软件 Hall 跟踪初始状态（PG6/PG7/PG8） */
    s_hall_prev_raw = hall_read();
    s_hall_stable   = s_hall_prev_raw;
    s_last_code     = s_hall_stable;
    s_edge_run      = 0u;
    s_no_edge_t     = HALL_TIMEOUT + DT;
    s_sector_period = 0.0f;
    s_wake_timer    = 0.0f;
    s_rpm_cmd       = 0.0f;
    s_oc_cnt        = 0u;

    /* 启动 ADC1 注入组，之后每次 TIM2_TRGO (OC4REF) 上升沿自动采一轮 */
    HAL_ADCEx_InjectedStart(&hadc1);

    pwm_zero();
}

void motor_enable(void)
{
    if (g_motor.state == MOTOR_FAULT)
    {
        motor_clear_fault();
        if (g_motor.state == MOTOR_FAULT) return;
    }

    HAL_GPIO_WritePin(NSLEEP_GPIO_Port, NSLEEP_Pin, GPIO_PIN_SET);

    s_timer = 0.0f;
    s_stall_timer = 0.0f;
    s_wake_timer = 0.0f;
    s_rpm_cmd = 0.0f;
    s_oc_cnt = 0u;
    pi_reset(&s_speed_pi);
    pi_reset(&s_id_pi);
    pi_reset(&s_iq_pi);

    g_motor.speed_rpm = 0.0f;
    g_motor.iq_ref = 0.0f;
    g_motor.hall_ready = s_hall_ready;

    /* 已标定过就直接 Hall 闭环，否则先对齐+开环标定 */
    g_motor.state = s_hall_ready ? MOTOR_CLOSED : MOTOR_ALIGN;
}

void motor_disable(void)
{
    HAL_GPIO_WritePin(NSLEEP_GPIO_Port, NSLEEP_Pin, GPIO_PIN_RESET);
    pwm_zero();
    g_motor.state = MOTOR_IDLE;
    g_motor.speed_rpm = 0.0f;
    g_motor.iq_ref = 0.0f;
    s_rpm_cmd = 0.0f;
    s_wake_timer = 0.0f;
    s_oc_cnt = 0u;
    pi_reset(&s_speed_pi);
    pi_reset(&s_id_pi);
    pi_reset(&s_iq_pi);
}

void motor_set_rpm(float rpm)
{
    if (rpm >  20000.0f) rpm =  20000.0f;
    if (rpm < -20000.0f) rpm = -20000.0f;
    g_motor.target_rpm = rpm;
}

void motor_clear_fault(void)
{
    g_motor.fault = FAULT_NONE;
    s_stall_timer = 0.0f;
    s_oc_cnt = 0u;
    if (g_motor.state == MOTOR_FAULT) g_motor.state = MOTOR_IDLE;
}

void motor_calib_enable(void)
{
    /* 角度表作废，下次使能会重新对齐+标定 */
    s_hall_ready = 0u;
    g_motor.hall_ready = 0u;
}

void motor_test_en(uint8_t on)
{
    g_motor.state = MOTOR_IDLE;
    g_motor.fault = FAULT_NONE;
    g_motor.speed_rpm = 0.0f;
    g_motor.iq_ref = 0.0f;
    s_rpm_cmd = 0.0f;
    s_wake_timer = 0.0f;
    s_stall_timer = 0.0f;
    s_oc_cnt = 0u;
    pi_reset(&s_speed_pi);
    pi_reset(&s_id_pi);
    pi_reset(&s_iq_pi);
    pwm_zero();
    HAL_GPIO_WritePin(NSLEEP_GPIO_Port, NSLEEP_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
  * @brief  10 kHz 控制环，从 TIM6 中断里调
  */
void motor_update(void)
{
    /* 采样三相电流（注入组由 TIM2_TRGO 硬件触发，这里只是取结果） */
    g_motor.adc_raw[0] = (uint16_t)ADC1->JDR1;
    g_motor.adc_raw[1] = (uint16_t)ADC1->JDR2;
    g_motor.adc_raw[2] = (uint16_t)ADC1->JDR3;
    g_motor.ia = adc_current(g_motor.adc_raw[0]);
    g_motor.ib = adc_current(g_motor.adc_raw[1]);
    g_motor.ic = adc_current(g_motor.adc_raw[2]);

    /* Hall 2 拍消抖（过滤 PWM 开关耦合毛刺） */
    uint8_t raw_h = hall_read();
    if (raw_h == s_hall_prev_raw) s_hall_stable = raw_h;
    s_hall_prev_raw = raw_h;
    g_motor.hall_code = s_hall_stable;
    hall_track(g_motor.hall_code);

    /* 转速：电角速度 → 机械 rpm（带方向，10 ms 一阶低通，停转后自动归零） */
    float w_e = hall_omega();
    float raw_rpm = w_e * (60.0f / FOC_2PI) / (float)MOTOR_PP;
    g_motor.speed_rpm += (raw_rpm - g_motor.speed_rpm) * 0.01f;

    motor_protect();
    if (g_motor.state == MOTOR_FAULT) { pwm_zero(); return; }

    switch (g_motor.state)
    {
        case MOTOR_IDLE:     pwm_zero();              break;
        case MOTOR_ALIGN:    do_align();              break;
        case MOTOR_OPENLOOP: do_openloop();           break;
        case MOTOR_CLOSED:   do_closed();             break;
        default:             pwm_zero();              break;
    }
}