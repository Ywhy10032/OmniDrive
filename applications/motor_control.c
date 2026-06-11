#include "motor_control.h"
#include <string.h>
#include <math.h>

/* ============================================================
 * 外部定时器句柄（由 tim.c 定义）
 * ============================================================ */
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim8;

/* ============================================================
 * 硬件映射（DRV8701E PHASE/ENABLE 模式）
 * ============================================================ */
static const uint32_t k_pwm_ch[MOTOR_COUNT] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
};

/* PHASE 引脚（IN1，方向控制） */
static GPIO_TypeDef *const k_phase_port[MOTOR_COUNT] = {GPIOC, GPIOC, GPIOC, GPIOC};
static const uint16_t      k_phase_pin[MOTOR_COUNT]  = {GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_2, GPIO_PIN_3};

/* nSLEEP 引脚（使能/睡眠，HIGH=使能） */
static GPIO_TypeDef *const k_nsleep_port[MOTOR_COUNT] = {GPIOC, GPIOC, GPIOC, GPIOC};
static const uint16_t      k_nsleep_pin[MOTOR_COUNT]  = {GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_10, GPIO_PIN_11};

static Motor_t s_motors[MOTOR_COUNT];

/* ============================================================
 * 内部辅助函数
 * ============================================================ */

/* 读取编码器增量，有符号 16-bit 差分自动处理溢出回绕 */
static int32_t read_enc_delta(Motor_t *m)
{
    int16_t cur = (int16_t)__HAL_TIM_GET_COUNTER(m->enc_tim);
    int16_t delta = cur - m->enc_last_raw;
    m->enc_last_raw = cur;
    m->enc_count += (int32_t)delta;
    return (int32_t)delta;
}

/* 将 RPM 转换为每个 PID 周期内的编码器计数增量 */
static inline float rpm_to_counts(float rpm)
{
    return rpm * (float)ENCODER_COUNTS_PER_REV / 60.0f * ((float)PID_PERIOD_MS / 1000.0f);
}

/* 将每个 PID 周期内的计数增量转换为 RPM */
static inline float counts_to_rpm(int32_t c)
{
    return (float)c / (float)ENCODER_COUNTS_PER_REV * 60.0f / ((float)PID_PERIOD_MS / 1000.0f);
}

static void pid_reset(PID_t *p)
{
    p->integral   = 0.0f;
    p->prev_error = 0.0f;
    p->output     = 0.0f;
}

/* 位置式 PID，含积分抗饱和限幅 */
static float pid_update(PID_t *p, float measured)
{
    float err = p->setpoint - measured;

    p->integral += err;
    float ki_abs = fabsf(p->ki);
    if (ki_abs > 1e-9f) {
        float lim = (p->output_max - p->output_min) / ki_abs;
        if (p->integral >  lim) p->integral =  lim;
        if (p->integral < -lim) p->integral = -lim;
    }

    float out = p->kp * err + p->ki * p->integral + p->kd * (err - p->prev_error);
    p->prev_error = err;

    if (out > p->output_max) out = p->output_max;
    if (out < p->output_min) out = p->output_min;

    p->output = out;
    return out;
}

/* 根据有符号 PWM 值设置 PHASE 和 ENABLE
 *   signed_pwm > 0 → PHASE=H（正转），ENABLE=signed_pwm
 *   signed_pwm < 0 → PHASE=L（反转），ENABLE=|signed_pwm|
 *   signed_pwm = 0 → ENABLE=0（停止，衰减模式由 DECO 决定）
 */
static void apply_output(Motor_t *m, int32_t signed_pwm)
{
    if (signed_pwm > (int32_t)PWM_MAX)  signed_pwm =  (int32_t)PWM_MAX;
    if (signed_pwm < -(int32_t)PWM_MAX) signed_pwm = -(int32_t)PWM_MAX;

    if (signed_pwm > 0) {
        HAL_GPIO_WritePin(m->phase_port, m->phase_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_channel, (uint32_t)signed_pwm);
    } else if (signed_pwm < 0) {
        HAL_GPIO_WritePin(m->phase_port, m->phase_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_channel, (uint32_t)(-signed_pwm));
    } else {
        __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_channel, 0);
    }
}

/* ============================================================
 * 公开 API 实现
 * ============================================================ */

void Motor_Init(void)
{
    TIM_HandleTypeDef *enc_tims[MOTOR_COUNT] = {&htim2, &htim4, &htim3, &htim5};

    /* 重配 TIM8：8MHz HSI / (PSC+1) / (ARR+1) = 8MHz/1/800 = 10kHz PWM */
    __HAL_TIM_SET_AUTORELOAD(&htim8, PWM_PERIOD);

    for (int i = 0; i < MOTOR_COUNT; i++) {
        Motor_t *m = &s_motors[i];
        memset(m, 0, sizeof(Motor_t));

        m->pwm_tim      = &htim8;
        m->pwm_channel  = k_pwm_ch[i];
        m->phase_port   = k_phase_port[i];
        m->phase_pin    = k_phase_pin[i];
        m->nsleep_port  = k_nsleep_port[i];
        m->nsleep_pin   = k_nsleep_pin[i];
        m->enc_tim      = enc_tims[i];

        /* 默认 PID 增益（需根据实际电机负载调参）*/
        m->pid.kp         =  5.0f;
        m->pid.ki         =  0.5f;
        m->pid.kd         =  0.1f;
        m->pid.output_min = -(float)PWM_MAX;
        m->pid.output_max =  (float)PWM_MAX;

        /* 唤醒驱动器（nSLEEP=H）*/
        HAL_GPIO_WritePin(m->nsleep_port, m->nsleep_pin, GPIO_PIN_SET);

        /* 停止输出 */
        __HAL_TIM_SET_COMPARE(m->pwm_tim, m->pwm_channel, 0);

        /* 启动编码器 */
        HAL_TIM_Encoder_Start(m->enc_tim, TIM_CHANNEL_ALL);
        m->enc_last_raw = (int16_t)__HAL_TIM_GET_COUNTER(m->enc_tim);

        /* 启动 PWM */
        HAL_TIM_PWM_Start(m->pwm_tim, m->pwm_channel);
    }

    /* TIM8 为高级定时器，必须手动使能主输出 */
    __HAL_TIM_MOE_ENABLE(&htim8);
}

void Motor_SetTargetRPM(Motor_ID_t id, float rpm)
{
    if (id >= MOTOR_COUNT) return;
    s_motors[id].pid.setpoint = rpm_to_counts(rpm);
}

void Motor_SetPWM(Motor_ID_t id, int32_t pwm)
{
    if (id >= MOTOR_COUNT) return;
    pid_reset(&s_motors[id].pid);
    s_motors[id].pid.setpoint = 0.0f;
    apply_output(&s_motors[id], pwm);
}

void Motor_Stop(Motor_ID_t id)
{
    if (id >= MOTOR_COUNT) return;
    pid_reset(&s_motors[id].pid);
    s_motors[id].pid.setpoint = 0.0f;
    __HAL_TIM_SET_COMPARE(s_motors[id].pwm_tim, s_motors[id].pwm_channel, 0);
}

void Motor_StopAll(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) Motor_Stop((Motor_ID_t)i);
}

void Motor_Sleep(Motor_ID_t id)
{
    if (id >= MOTOR_COUNT) return;
    Motor_Stop(id);
    HAL_GPIO_WritePin(s_motors[id].nsleep_port, s_motors[id].nsleep_pin, GPIO_PIN_RESET);
}

void Motor_Wake(Motor_ID_t id)
{
    if (id >= MOTOR_COUNT) return;
    HAL_GPIO_WritePin(s_motors[id].nsleep_port, s_motors[id].nsleep_pin, GPIO_PIN_SET);
    /* DRV8701E 唤醒后需等待约 1ms 内部稳定 */
    HAL_Delay(1);
}

void Motor_PID_Update(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        Motor_t *m = &s_motors[i];
        int32_t delta = read_enc_delta(m);
        m->speed_counts = delta;
        float out = pid_update(&m->pid, (float)delta);
        apply_output(m, (int32_t)out);
    }
}

void Motor_SetPIDGains(Motor_ID_t id, float kp, float ki, float kd)
{
    if (id >= MOTOR_COUNT) return;
    s_motors[id].pid.kp = kp;
    s_motors[id].pid.ki = ki;
    s_motors[id].pid.kd = kd;
    pid_reset(&s_motors[id].pid);
}

float Motor_GetSpeedRPM(Motor_ID_t id)
{
    if (id >= MOTOR_COUNT) return 0.0f;
    return counts_to_rpm(s_motors[id].speed_counts);
}

int32_t Motor_GetCount(Motor_ID_t id)
{
    if (id >= MOTOR_COUNT) return 0;
    return s_motors[id].enc_count;
}

void Motor_ResetCount(Motor_ID_t id)
{
    if (id >= MOTOR_COUNT) return;
    s_motors[id].enc_count = 0;
}

Motor_t *Motor_GetInstance(Motor_ID_t id)
{
    if (id >= MOTOR_COUNT) return NULL;
    return &s_motors[id];
}
