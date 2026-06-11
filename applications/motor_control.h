#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "main.h"
#include "tim.h"
#include "gpio.h"
#include <stdint.h>

/* ============================================================
 * 轮趣 GM513 GMR 编码器参数
 *   电机轴单通道磁极数：11 PPR
 *   编码器接口模式：TI1（x2），每圈计数 = PPR * GEAR_RATIO * 2
 *   减速比：根据实际型号修改 MOTOR_GEAR_RATIO（默认 30:1）
 * ============================================================ */
#define ENCODER_MOTOR_PPR        11
#define MOTOR_GEAR_RATIO         30
#define ENCODER_COUNTS_PER_REV   (ENCODER_MOTOR_PPR * MOTOR_GEAR_RATIO * 2)

/* ============================================================
 * DRV8701E PHASE/ENABLE 模式 (MODE=VCC)
 *
 * PHASE (IN1) → PC0-3，HIGH=正转，LOW=反转
 * ENABLE(IN2) → TIM8_CH1-4 PWM，占空比控制速度
 * nSLEEP      → PC4/PC5/PC10/PC11，HIGH=使能，LOW=睡眠
 *
 * ID  | PHASE | nSLEEP | ENABLE(PWM)   | 编码器
 * ----|-------|--------|---------------|-------
 * M1  | PC0   | PC4    | TIM8_CH1(PC6) | TIM2
 * M2  | PC1   | PC5    | TIM8_CH2(PC7) | TIM4
 * M3  | PC2   | PC10   | TIM8_CH3(PC8) | TIM3
 * M4  | PC3   | PC11   | TIM8_CH4(PC9) | TIM5
 *
 * 速度为零（ENABLE=0%）时的衰减模式由硬件 DECO 引脚决定：
 *   DECO=GND → 慢衰减（低侧刹车）
 *   DECO=VCC → 快衰减（高阻滑行）
 * ============================================================ */

/* PWM 参数：HSI 8MHz，TIM8 PSC=0，ARR=799 → 10 kHz */
#define PWM_PERIOD               799
#define PWM_MAX                  PWM_PERIOD

/* PID 更新周期（毫秒），须在主循环或定时器中按此间隔调用 Motor_PID_Update() */
#define PID_PERIOD_MS            10

/* 电机 ID */
typedef enum {
    MOTOR_1 = 0,
    MOTOR_2,
    MOTOR_3,
    MOTOR_4,
    MOTOR_COUNT
} Motor_ID_t;

/* PID 控制器 */
typedef struct {
    float kp;
    float ki;
    float kd;
    float setpoint;      /* 目标速度（编码器计数/PID周期，有符号） */
    float integral;
    float prev_error;
    float output;
    float output_min;
    float output_max;
} PID_t;

/* 单电机实例 */
typedef struct {
    /* PWM (ENABLE 引脚) */
    TIM_HandleTypeDef *pwm_tim;
    uint32_t           pwm_channel;

    /* 方向 (PHASE 引脚) */
    GPIO_TypeDef      *phase_port;
    uint16_t           phase_pin;

    /* 使能 (nSLEEP 引脚) */
    GPIO_TypeDef      *nsleep_port;
    uint16_t           nsleep_pin;

    /* 编码器 */
    TIM_HandleTypeDef *enc_tim;
    int32_t            enc_count;      /* 累积编码器计数 */
    int16_t            enc_last_raw;   /* 上次 16-bit 原始值 */
    int32_t            speed_counts;   /* 每 PID 周期内的计数增量 */

    /* PID */
    PID_t pid;
} Motor_t;

/* ============================================================
 * 公开 API
 * ============================================================ */

/**
 * @brief  初始化所有电机，启动编码器和 PWM，重配 TIM8 ARR 为 10kHz。
 *         须在所有 MX_TIMx_Init() 之后调用。
 */
void Motor_Init(void);

/**
 * @brief  设置电机目标转速（RPM）并启动 PID 闭环。
 *         正值=正转，负值=反转，0=停止。
 *         需周期性调用 Motor_PID_Update()。
 */
void Motor_SetTargetRPM(Motor_ID_t id, float rpm);

/**
 * @brief  直接设置 PWM 占空比（绕过 PID）。
 *         范围：-PWM_MAX ~ +PWM_MAX，正负决定方向。
 */
void Motor_SetPWM(Motor_ID_t id, int32_t pwm);

/**
 * @brief  停止电机（ENABLE=0，衰减模式由硬件 DECO 引脚决定）。
 */
void Motor_Stop(Motor_ID_t id);

/**
 * @brief  停止所有电机。
 */
void Motor_StopAll(void);

/**
 * @brief  将电机驱动器置入睡眠模式（nSLEEP=0，极低功耗）。
 */
void Motor_Sleep(Motor_ID_t id);

/**
 * @brief  唤醒电机驱动器（nSLEEP=1）。
 */
void Motor_Wake(Motor_ID_t id);

/**
 * @brief  PID 速度闭环更新，须每隔 PID_PERIOD_MS 毫秒调用一次。
 */
void Motor_PID_Update(void);

/**
 * @brief  修改 PID 增益并重置积分状态。
 */
void Motor_SetPIDGains(Motor_ID_t id, float kp, float ki, float kd);

/**
 * @brief  获取当前测速（RPM），正值正转，负值反转。
 */
float Motor_GetSpeedRPM(Motor_ID_t id);

/**
 * @brief  获取累积编码器计数（从初始化起）。
 */
int32_t Motor_GetCount(Motor_ID_t id);

/**
 * @brief  清零累积编码器计数。
 */
void Motor_ResetCount(Motor_ID_t id);

/**
 * @brief  获取电机实例指针（用于直接访问内部状态）。
 */
Motor_t *Motor_GetInstance(Motor_ID_t id);

#endif /* MOTOR_CONTROL_H */
