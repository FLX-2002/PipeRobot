/**
  ******************************************************************************
  * @file    app.c
  * @brief   应用层：启动控制节拍、串口命令解析、状态打印
  *
  * 串口 USART6，115200 8N1。命令：
  *   e        使能电机
  *   d        停机
  *   m1000    目标转速 1000 rpm（负数反转）
  *   c        强制重新标定 Hall 角度表（改过接线顺序后要重标）
  *   s        打印一次状态
  *   ?        帮助
  ******************************************************************************
  */

#include "main.h"
#include "app.h"
#include "motor.h"
#include "tim.h"
#include "usart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_MAX     40
#define STATUS_MS    1000u

static uint8_t  s_rx_byte;
static char     s_line[LINE_MAX];
static uint8_t  s_len;
static volatile uint8_t s_line_ready;

/* ======================== 串口工具 ======================== */

static void uart_puts(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static void print_help(void)
{
    uart_puts("\r\n"
              "  t        hold EN_C=1 (no fault, for ADC/voltage check)\r\n"
              "  e        enable motor\r\n"
              "  d        disable motor (EN_C=0)\r\n"
              "  m1000    target rpm (negative=reverse)\r\n"
              "  c        re-calibrate Hall table on next enable\r\n"
              "  s        print status once\r\n"
              "  ?        help\r\n");
}

static void print_status(void)
{
    motor_t *m = &g_motor;
    unsigned en = (HAL_GPIO_ReadPin(NSLEEP_GPIO_Port, NSLEEP_Pin) == GPIO_PIN_SET) ? 1u : 0u;
    char buf[224];

    int n = snprintf(buf, sizeof(buf),
        "st=%u flt=%u en=%u hall=%u cal=%u | rpm=%d tgt=%d | adc=%u,%u,%u | ia=%d ib=%d ic=%d | id=%d iq=%d\r\n",
        (unsigned)m->state, (unsigned)m->fault, en,
        (unsigned)m->hall_code, (unsigned)m->hall_ready,
        (int)m->speed_rpm, (int)m->target_rpm,
        (unsigned)m->adc_raw[0], (unsigned)m->adc_raw[1], (unsigned)m->adc_raw[2],
        (int)(m->ia * 1000.0f), (int)(m->ib * 1000.0f), (int)(m->ic * 1000.0f),
        (int)(m->id * 1000.0f), (int)(m->iq * 1000.0f));

    if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 100);
}

/* ======================== 命令解析 ======================== */

static void handle_line(char *line)
{
    /* 去前导空格 */
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    char cmd = *line;

    switch (cmd)
    {
        case 't':
        case 'T':
            motor_test_en(1);
            uart_puts("test EN_C=1 (hold)\r\n");
            break;

        case 'e':
        case 'E':
            motor_enable();
            uart_puts("enable\r\n");
            break;

        case 'd':
        case 'D':
            motor_disable();
            uart_puts("disable\r\n");
            break;

        case 's':
        case 'S':
            print_status();
            break;

        case 'c':
        case 'C':
            motor_calib_enable();
            uart_puts("calib on next enable\r\n");
            break;

        case 'm':
        case 'M':
        {
            const char *p = line + 1;
            while (*p == ' ' || *p == '\t') p++;

            if (*p == '\0')
            {
                uart_puts("m<rpm>\r\n");
                break;
            }

            float rpm = strtof(p, NULL);
            motor_set_rpm(rpm);

            char buf[48];
            int n = snprintf(buf, sizeof(buf), "target=%d rpm\r\n", (int)rpm);
            if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 100);
            break;
        }

        case '?':
            print_help();
            break;

        default:
            uart_puts("?\r\n");
            print_help();
            break;
    }
}

/* ======================== 中断回调 ======================== */

/* USART1 收 1 字节 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;

    char c = (char)s_rx_byte;

    if (c == '\r' || c == '\n')
    {
        if (s_len > 0)
        {
            s_line[s_len] = '\0';
            s_line_ready = 1;
        }
    }
    else if (s_len < (LINE_MAX - 1))
    {
        s_line[s_len++] = c;
    }

    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);
}

/* 10 kHz 控制节拍 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        motor_update();
    }
}

/* ======================== 对外接口 ======================== */

void app_init(void)
{
    motor_init();

    /* 启动 10 kHz 控制定时器 */
    HAL_TIM_Base_Start_IT(&htim6);

    /* 开串口接收 */
    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);

    uart_puts("\r\nPipeRobot F407 Ch-C FOC Test\r\n");
    uart_puts("? for help\r\n");
}

void app_poll(void)
{
    static uint32_t last = 0;

    if (s_line_ready)
    {
        s_line_ready = 0;
        handle_line(s_line);
        s_len = 0;
    }

    uint32_t now = HAL_GetTick();
    if ((now - last) >= STATUS_MS)
    {
        last = now;
        print_status();
    }
}