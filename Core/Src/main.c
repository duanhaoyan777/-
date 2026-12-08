/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drive_frame.h"
#include "arm_control.h"
#include <math.h>
#include <stdlib.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

// 左前 TIM2、左后 TIM3、右前 TIM4、右后 TIM8。计数 0 到 65535 循环。
volatile uint16_t encoder_count[4];
// 左前、左后、右前、右后。计数减少时转速为正。
volatile float encoder_rpm[4];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM8_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define LINE_FOLLOW_ENABLED 1  // 自动模式执行循迹。
static const uint32_t CONTROL_PERIOD_MS = 3U;
static const uint32_t MANUAL_CONTROL_PERIOD_MS = 1U;
#define DEFAULT_ROUTE_NUMBER 1U  // 暂未接视觉时默认路线 1，可改为 3

#if LINE_FOLLOW_ENABLED
#define BLACK_LEVEL GPIO_PIN_RESET
static const float LEFT_BASE_PWM = 56.0f;   // 所选版本基础占空比提高 2 个百分点
static const float RIGHT_BASE_PWM = 55.15f;
#endif

static const float MAX_PWM = 88.0f;
static const float PWM_FALL_STEP = 1.8f;
static const uint32_t MOTOR_ZERO_WAIT_MS = 20U;   // 零驱动保持时间，不代表已经测得机械停转
static const uint32_t MOTOR_RESTART_WAIT_MS = 3U;
#if LINE_FOLLOW_ENABLED
static const float PWM_RISE_STEP = 0.6f;   // 每 3 ms 最多增加 0.6个百分点，0 到 60% 约需 300 ms
static const float MOTOR_REVERSE_RISE_STEP = 0.6f;
static const float MOTOR_REVERSE_DEADBAND = 8.0f;

static const float KP = 1.38f;
static const float KI = 0.0f;   // 暂时关闭积分，用 P、D 调整循迹。
static const float KD = 0.0047f;
static const float CURVE_SLOWDOWN_PWM = 48.0f;
static const float CURVE_TURN_PWM = 56.0f;
static const float CURVE_STRAFE_PWM = 1.5f;

static const uint32_t LINE_HOLD_MS = 25U;
static const uint32_t SIDE_MEMORY_MS = 150U;
static const float GAP_PWM = 48.0f;
static const uint32_t LINE_LOST_STOP_MS = 250U;  // 持续丢线达到此时间后保持制动
static const float SEARCH_PWM = 58.0f;

// 圈内独立参数，进圆和出圆仍使用下方原有入口/出口参数。
static const float RING_FOLLOW_BASE_PWM = 32.0f;
static const float RING_FOLLOW_KP = 1.60f;
static const float RING_FOLLOW_KD = 0.0045f;
static const float RING_FOLLOW_BASE_TURN_PWM = 32.0f;
static const float RING_FOLLOW_TURN_PWM = 52.0f;
static const float RING_FOLLOW_SLOWDOWN_PWM = 12.0f;
static const float RING_FOLLOW_MAX_PWM = 60.0f;
static const float RING_FOLLOW_RISE_STEP = 0.9f;
static const float RING_WHEEL_ZERO_BAND_PWM = 6.0f;

static const uint32_t RING_BRANCH_SAMPLES = 5U;
static const float RING_ENTRY_FORWARD_PWM = 20.0f;
static const float RING_ENTRY_TURN_PWM = 34.0f;
static const uint32_t RING_SETTLE_MS = 18U;
static const uint32_t RING_ENTRY_LIMIT_MS = 450U;
static const float RING_EXIT_PWM = 38.0f;
static const float RING_EXIT_TRIM_PWM = 8.0f;
static const uint32_t RING_EXIT_LIMIT_MS = 700U;

#endif

// 顺序为左前、左后、右前、右后。
static const uint32_t motor_channels[4] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_4, TIM_CHANNEL_3
};
static float motor_pwm[4];

// 主控板 P1：TIM1 接 AT8236 的 IN1，这四个 GPIO 分别接 IN2。
static GPIO_TypeDef *const motor_in2_ports[4] = {GPIOA, GPIOB, GPIOB, GPIOA};
static const uint16_t motor_in2_pins[4] = {
    GPIO_PIN_3, GPIO_PIN_1, GPIO_PIN_9, GPIO_PIN_12
};
static const uint32_t motor_pwm_polarity[4] = {
    TIM_CCER_CC1P, TIM_CCER_CC2P, TIM_CCER_CC4P, TIM_CCER_CC3P
};
static GPIO_PinState motor_direction[4];
static const uint32_t motor_idle_bits[4] = {
    TIM_CR2_OIS1, TIM_CR2_OIS2, TIM_CR2_OIS4, TIM_CR2_OIS3
};
typedef enum {
    MOTOR_RUN, MOTOR_RAMP_DOWN, MOTOR_DEAD_TIME,
    MOTOR_CHANGE_DIRECTION, MOTOR_RAMP_UP
} MotorStage;
static MotorStage motor_stage = MOTOR_RUN;
static uint32_t motor_phase_tick;

static float Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static void Motor_WritePwm(uint32_t channel, float duty)
{
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
    uint32_t compare = (uint32_t)(period * duty / 100.0f + 0.5f);
    __HAL_TIM_SET_COMPARE(&htim1, channel, compare);
}

static void Motors_ZeroOutputs(void)
{
    for (int i = 0; i < 4; i++)
    {
        motor_pwm[i] = 0.0f;
        Motor_WritePwm(motor_channels[i], 0.0f);
    }
    htim1.Instance->EGR = TIM_EGR_UG;
}

static void Motors_GatePwm(void)
{
    uint32_t idle = 0U;
    for (int i = 0; i < 4; i++)
        if (motor_direction[i] == GPIO_PIN_SET) idle |= motor_idle_bits[i];

    // CCR=0 时正向为双低、反向为双高；MOE 关闭后保持同样的 IN1 电平。
    const uint32_t idle_mask = TIM_CR2_OIS1 | TIM_CR2_OIS2 | TIM_CR2_OIS3 | TIM_CR2_OIS4;
    MODIFY_REG(htim1.Instance->CR2, idle_mask, idle);
    SET_BIT(htim1.Instance->BDTR, TIM_BDTR_OSSI | TIM_BDTR_OSSR);
    CLEAR_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
}

static void Motor_ChangeDirection(int index, GPIO_PinState direction)
{
    // 仅在四轮 CCR=0、MOE 关闭时调用。MOE 是 PWM 门控，并非 AT8236 的 EN。
    // 板级无独立 EN 接线记录，IN1/IN2 的 GPIO 过渡波形仍须架空实测。
    uint32_t saved_mask = __get_PRIMASK();
    __disable_irq();
    uint32_t polarity = 0U;
    uint32_t idle_bits = 0U;
    if (direction == GPIO_PIN_SET)
    {
        polarity = motor_pwm_polarity[index];
        idle_bits = motor_idle_bits[index];
    }

    MODIFY_REG(htim1.Instance->CCER, motor_pwm_polarity[index], polarity);
    MODIFY_REG(htim1.Instance->CR2, motor_idle_bits[index], idle_bits);
    HAL_GPIO_WritePin(motor_in2_ports[index], motor_in2_pins[index], direction);
    motor_direction[index] = direction;
    __set_PRIMASK(saved_mask);
}

static void Motors_Stop(void)
{
    Motors_ZeroOutputs();
    Motors_GatePwm();
    motor_stage = MOTOR_RUN;
    motor_phase_tick = HAL_GetTick();
}

static void Remote_ResetTranslation(void);

static void Motors_Brake(void)
{
    Remote_ResetTranslation();
    Motors_Stop();
    uint32_t saved_mask = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < 4; i++)
        if (motor_direction[i] != GPIO_PIN_SET) Motor_ChangeDirection(i, GPIO_PIN_SET);
    htim1.Instance->EGR = TIM_EGR_UG;
    SET_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
    __set_PRIMASK(saved_mask);
}

static void Motors_ApplyWithRise(const float target[4], float rise_step, float forward_rise_scale,
                                float restart_rise_limit, float step_scale)
{
    const uint32_t now = HAL_GetTick();
    const float fall_step = PWM_FALL_STEP * step_scale;
    rise_step *= step_scale;
    restart_rise_limit *= step_scale;
    float peak = MAX_PWM;
    for (int i = 0; i < 4; i++)
        if (fabsf(target[i]) > peak) peak = fabsf(target[i]);

    float duties[4];
    GPIO_PinState directions[4];
    int switching = 0;
    for (int i = 0; i < 4; i++)
    {
        duties[i] = fabsf(target[i]) * MAX_PWM / peak;
        if (target[i] == 0.0f)
        {
            directions[i] = motor_direction[i];
        }
        else if (target[i] < 0.0f)
        {
            directions[i] = GPIO_PIN_SET;
        }
        else
        {
            directions[i] = GPIO_PIN_RESET;
        }
        if (directions[i] != motor_direction[i]) switching = 1;
    }

    if ((motor_stage == MOTOR_RUN || motor_stage == MOTOR_RAMP_UP) && switching)
        motor_stage = MOTOR_RAMP_DOWN;

    if (motor_stage == MOTOR_RAMP_DOWN)
    {
        if (!switching)
        {
            // 请求在减速途中回到原方向，无需执行已经取消的反转。
            motor_stage = MOTOR_RUN;
        }
        else
        {
            int all_zero = 1;
            for (int i = 0; i < 4; i++)
            {
                motor_pwm[i] = Clamp(motor_pwm[i] - fall_step, 0.0f, MAX_PWM);
                Motor_WritePwm(motor_channels[i], motor_pwm[i]);
                if (motor_pwm[i] > 0.0f) all_zero = 0;
            }
            if (all_zero)
            {
                htim1.Instance->EGR = TIM_EGR_UG;
                Motors_GatePwm();
                motor_phase_tick = now;
                motor_stage = MOTOR_DEAD_TIME;
            }
            return;
        }
    }

    if (motor_stage == MOTOR_DEAD_TIME)
    {
        if (now - motor_phase_tick >= MOTOR_ZERO_WAIT_MS)
            motor_stage = MOTOR_CHANGE_DIRECTION;
        return;
    }

    if (motor_stage == MOTOR_CHANGE_DIRECTION)
    {
        // 使用本轮最新请求，不保存会过期的反转目标。
        uint32_t saved_mask = __get_PRIMASK();
        __disable_irq();
        for (int i = 0; i < 4; i++)
            if (directions[i] != motor_direction[i]) Motor_ChangeDirection(i, directions[i]);
        htim1.Instance->EGR = TIM_EGR_UG;
        motor_phase_tick = now;
        motor_stage = MOTOR_RAMP_UP;
        __set_PRIMASK(saved_mask);
        return;
    }

    if (motor_stage == MOTOR_RAMP_UP)
    {
        if (!(htim1.Instance->BDTR & TIM_BDTR_MOE))
        {
            if (now - motor_phase_tick < MOTOR_RESTART_WAIT_MS) return;
            SET_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
        }
        rise_step = Clamp(rise_step, 0.0f, restart_rise_limit);
    }
    else
    {
        // 停车后沿原方向重新起步，也从零比较值恢复输出。
        SET_BIT(htim1.Instance->BDTR, TIM_BDTR_MOE);
    }

    int reached = 1;
    for (int i = 0; i < 4; i++)
    {
        const float wheel_rise_step = directions[i] == GPIO_PIN_RESET
            ? rise_step * forward_rise_scale : rise_step;
        motor_pwm[i] += Clamp(duties[i] - motor_pwm[i], -fall_step, wheel_rise_step);
        Motor_WritePwm(motor_channels[i], motor_pwm[i]);
        if (fabsf(duties[i] - motor_pwm[i]) > 0.001f) reached = 0;
    }
    if (reached) motor_stage = MOTOR_RUN;
}

static void Mecanum_Mix(float forward, float right_strafe, float right_turn, float wheels[4])
{
    // 轮序：左前、左后、右前、右后。正值为前进，负值为反转。
    wheels[0] = forward + right_strafe + right_turn;
    wheels[1] = forward - right_strafe + right_turn;
    wheels[2] = forward - right_strafe - right_turn;
    wheels[3] = forward + right_strafe - right_turn;
}

#if LINE_FOLLOW_ENABLED
static void Mecanum_DriveWithDirection(float forward, float right_strafe, float right_turn,
                                      int reverse_enabled)
{
    float wheels[4];
    Mecanum_Mix(forward, right_strafe, right_turn, wheels);
    if (!reverse_enabled)
        for (int i = 0; i < 4; i++) wheels[i] = Clamp(wheels[i], 0.0f, MAX_PWM);
    const float right_offset = RIGHT_BASE_PWM - LEFT_BASE_PWM;
    for (int i = 2; i < 4; i++)
    {
        float magnitude = fabsf(wheels[i]) + right_offset;
        if (magnitude < 0.0f) magnitude = 0.0f;
        if (wheels[i] < 0.0f)
        {
            wheels[i] = -magnitude;
        }
        else
        {
            wheels[i] = magnitude;
        }
    }

    // 小幅度反向指令不立即触发换向，避免电机反复正反切换。
    for (int i = 0; i < 4; i++)
    {
        if (wheels[i] != 0.0f && fabsf(wheels[i]) < MOTOR_REVERSE_DEADBAND)
        {
            GPIO_PinState requested_direction = GPIO_PIN_RESET;
            if (wheels[i] < 0.0f)
            {
                requested_direction = GPIO_PIN_SET;
            }
            if (requested_direction != motor_direction[i]) wheels[i] = 0.0f;
        }
    }

    float peak = MAX_PWM;
    for (int i = 0; i < 4; i++)
        if (fabsf(wheels[i]) > peak) peak = fabsf(wheels[i]);

    float current_total = 0.0f, target_total = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        wheels[i] *= MAX_PWM / peak;
        current_total += motor_pwm[i];
        target_total += fabsf(wheels[i]);
    }
    const float allowed_total = current_total + 4.0f * PWM_RISE_STEP;
    float scale = 1.0f;
    if (target_total > allowed_total)
    {
        scale = allowed_total / target_total;
    }

    float released_pwm = 0.0f;
    int rising_wheels = 0;
    for (int i = 0; i < 4; i++)
    {
        wheels[i] *= scale;
        float magnitude = fabsf(wheels[i]);
        released_pwm += Clamp(motor_pwm[i] - magnitude, 0.0f, PWM_FALL_STEP);
        if (magnitude > motor_pwm[i]) rising_wheels++;
    }
    float rise_step = PWM_RISE_STEP;
    if (rising_wheels > 0)
        rise_step += Clamp(released_pwm / (float)rising_wheels, 0.0f, 0.9f);
    Motors_ApplyWithRise(wheels, rise_step, 1.0f, MOTOR_REVERSE_RISE_STEP, 1.0f);
}

static void Mecanum_Drive(float forward, float right_strafe, float right_turn)
{
    Mecanum_DriveWithDirection(forward, right_strafe, right_turn, 1);
}

static void Mecanum_DriveArc(float forward, float right_strafe, float right_turn)
{
    Mecanum_DriveWithDirection(forward, right_strafe, right_turn, 0);
}

// 圈内保留正反转，按同一比例限幅四轮，保持麦轮解算的转向比例。
static void Mecanum_FollowRing(float forward, float right_turn)
{
    float wheels[4];
    Mecanum_Mix(forward, 0.0f, right_turn, wheels);
    const float right_gain = RIGHT_BASE_PWM / LEFT_BASE_PWM;
    wheels[2] *= right_gain;
    wheels[3] *= right_gain;
    float peak = RING_FOLLOW_MAX_PWM;
    for (int i = 0; i < 4; ++i)
    {
        float magnitude = wheels[i];
        if (magnitude < 0.0f)
        {
            magnitude = -magnitude;
        }
        if (magnitude > peak) peak = magnitude;
    }
    for (int i = 0; i < 4; ++i)
    {
        wheels[i] *= RING_FOLLOW_MAX_PWM / peak;
        // 零附近的微小目标保持零输出，减少内侧轮反复换向。
        if (wheels[i] > -RING_WHEEL_ZERO_BAND_PWM && wheels[i] < RING_WHEEL_ZERO_BAND_PWM)
            wheels[i] = 0.0f;
    }
    Motors_ApplyWithRise(wheels, RING_FOLLOW_RISE_STEP, 1.0f, MOTOR_REVERSE_RISE_STEP, 1.0f);
}

#endif

static void Motors_Init(void)
{
    Motors_Stop();
    for (int i = 0; i < 4; i++)
        Motor_ChangeDirection(i, GPIO_PIN_RESET);
    for (int i = 0; i < 4; i++)
    {
        if (HAL_TIM_PWM_Start(&htim1, motor_channels[i]) != HAL_OK)
        {
            Error_Handler();
        }
    }
    Motors_GatePwm();
}

#if LINE_FOLLOW_ENABLED
// 0 普通路段，1 圆环分支接管输出，2 对线完成，3 圆内沿用 PID。
static int Line_RingStep(const int black[5], uint32_t now, int enabled, int reset, int *follow_side)
{
    *follow_side = 0;
    enum { OUTSIDE, ENTER, FOLLOW_RING, EXIT, DONE, FAULT };
    static int state = OUTSIDE, inside_side = 0, hint = 0;
    static unsigned branch_hits = 0, center_hits = 0, clear_hits = 0;
    static int junction_cleared = 0;
    static uint32_t entry_tick, stage_tick, center_tick;
    if (reset)
    {
        state = OUTSIDE;
        inside_side = hint = junction_cleared = 0;
        branch_hits = center_hits = clear_hits = 0;
        entry_tick = stage_tick = center_tick = now;
        return 0;
    }

    const int centered = black[2] && !black[0] && !black[4];
    // 中间主线与单侧旁支之间有白色间隔，区别于连续覆盖的直角横线。
    int branch = 0;
    if (black[2] && black[0] && !black[1] && !black[4]) branch = -1;
    else if (black[2] && black[4] && !black[3] && !black[0]) branch = 1;
    if (!centered) center_hits = 0;
    else if (center_hits < 3U)
    {
        ++center_hits;
        if (center_hits == 3U) center_tick = now;
    }
    if (branch != 0)
    {
        if (branch == hint)
        {
            branch_hits++;
        }
        else
        {
            branch_hits = 1U;
        }
        if (branch_hits > RING_BRANCH_SAMPLES) branch_hits = RING_BRANCH_SAMPLES;
        hint = branch;
    }
    else
    {
        hint = 0;
        branch_hits = 0;
    }

    if (state == ENTER &&
        now - entry_tick >= RING_ENTRY_LIMIT_MS)
    {
        Motors_Brake();
        state = FAULT;
    }

    switch (state)
    {
        case OUTSIDE:
            if (!enabled)
            {
                hint = 0;
                branch_hits = 0;
                return 0;
            }
            if (branch_hits >= RING_BRANCH_SAMPLES)
            {
                inside_side = branch;
                junction_cleared = 0;
                clear_hits = 0;
                entry_tick = stage_tick = now;
                state = ENTER;
                Mecanum_DriveArc(RING_ENTRY_FORWARD_PWM, 0.0f,
                              inside_side * RING_ENTRY_TURN_PWM);
                return 1;
            }
            return 0;

        case ENTER:
            // 回中后轻纠偏，连续稳定达到设定时间就交给圈内 PID。
            if (centered)
            {
                Mecanum_DriveArc(RING_ENTRY_FORWARD_PWM, 0.0f,
                                 (black[3] - black[1]) * RING_EXIT_TRIM_PWM);
            }
            else
            {
                Mecanum_DriveArc(RING_ENTRY_FORWARD_PWM, 0.0f,
                                 inside_side * RING_ENTRY_TURN_PWM);
            }
            if (center_hits >= 3U && now - center_tick >= RING_SETTLE_MS)
            {
                state = FOLLOW_RING;
                branch_hits = clear_hits = 0;
                hint = 0;
                return 2;
            }
            return 1;

        case FOLLOW_RING:
            // 离开入环岔口后才允许识别下一次经过同一岔口。
            if (!junction_cleared)
            {
                if (branch == 0 && centered)
                {
                    if (clear_hits < 8U) ++clear_hits;
                }
                else clear_hits = 0;
                if (clear_hits >= 8U) junction_cleared = 1;
            }
            if (junction_cleared && branch == inside_side && branch_hits >= RING_BRANCH_SAMPLES)
            {
                state = EXIT;
                stage_tick = now;
                center_hits = 0;
                Mecanum_DriveArc(RING_EXIT_PWM, 0.0f, 0.0f);
                return 1;
            }
            *follow_side = inside_side;
            return 3;

        case EXIT:
            if (center_hits >= 3U)
            {
                state = DONE;
                return 2;
            }
            if (now - stage_tick >= RING_EXIT_LIMIT_MS ||
                !(black[0] || black[1] || black[2] || black[3] || black[4]))
            {
                Motors_Brake();
                state = FAULT;
                return 1;
            }
            // 通过岔口时跟随中部主线，单侧远探头的圆环旁支不参与转向。
            Mecanum_DriveArc(RING_EXIT_PWM, 0.0f,
                          (black[3] - black[1]) * RING_EXIT_TRIM_PWM);
            return 1;

        case FAULT:
            if (center_hits >= 3U)
            {
                state = OUTSIDE;
                hint = 0;
                branch_hits = 0;
                return 2;
            }
            return 1;

        case DONE:
            return 0;
    }
    return 0;
}

#endif

// 视觉程序识别出数字后用此接口，接收数值 1、3
static volatile uint8_t requested_route_number = DEFAULT_ROUTE_NUMBER;

void Vision_SetRouteNumber(uint8_t number)
{
    if (number == 1U || number == 3U) requested_route_number = number;
}

uint8_t Vision_GetRouteNumber(void)
{
    return requested_route_number;
}

typedef enum { CONTROL_READY, CONTROL_MANUAL, CONTROL_AUTO } ControlMode;

static volatile ControlMode control_mode = CONTROL_READY;
static uint8_t manual_armed, have_frame, last_sequence, last_has_sequence, up_released;
static uint8_t arm_enabled, arm_ready, arm_keys;
static uint32_t last_frame_ms;
static int forward_cmd, strafe_cmd, turn_cmd, shoulder_cmd;
#if LINE_FOLLOW_ENABLED
static uint8_t restart_tracking;
#endif

static void Remote_ClearMotion(void)
{
    manual_armed = arm_enabled = arm_ready = arm_keys = 0;
    forward_cmd = strafe_cmd = turn_cmd = shoulder_cmd = 0;
}

static void Remote_Expire(void)
{
    have_frame = up_released = 0;
    Remote_ClearMotion();
    if (control_mode != CONTROL_AUTO) Motors_Brake();
}

static void Control_AdvanceMode(void)
{
    Motors_Brake();
    if (control_mode == CONTROL_MANUAL)
    {
        control_mode = CONTROL_AUTO;
    }
    else
    {
        control_mode = CONTROL_MANUAL;
    }
#if LINE_FOLLOW_ENABLED
    restart_tracking = control_mode == CONTROL_AUTO;
#endif
    Remote_ClearMotion();
}

static void Remote_Accept(const uint8_t *frame, uint32_t now, uint8_t has_sequence)
{
    if (have_frame && last_has_sequence && has_sequence && frame[FRAME_SEQUENCE] == last_sequence) return;
    have_frame = 1;
    last_has_sequence = has_sequence;
    last_sequence = frame[FRAME_SEQUENCE];
    last_frame_ms = now;

    const int has_arm = frame[FRAME_TYPE] == DRIVE_TYPE;
    uint8_t keys = frame[FRAME_KEYS];
    if (!has_arm)
    {
        keys = keys & KEY_UP;
    }
    forward_cmd = (int)frame[FRAME_FORWARD] - AXIS_ZERO;
    strafe_cmd = (int)frame[FRAME_STRAFE] - AXIS_ZERO;
    turn_cmd = (int)frame[FRAME_TURN] - AXIS_ZERO;
    shoulder_cmd = 0;
    if (has_arm)
    {
        shoulder_cmd = (int)frame[FRAME_SHOULDER] - AXIS_ZERO;
    }
    arm_keys = keys;
    const int neutral = !forward_cmd && !strafe_cmd && !turn_cmd && !shoulder_cmd &&
                        !(keys & ARM_MOTION_KEYS);
    const int up = (keys & KEY_UP) != 0;

    /* Arm the next press only after a received release, including after startup or link loss. */
    if (!up) {
        up_released = 1;
    } else if (up_released) {
        up_released = 0;
        Control_AdvanceMode();
        return;
    }

    if (control_mode != CONTROL_MANUAL) return;
    if (!up && neutral) {
        manual_armed = 1;
        arm_ready = 1;
    }
    arm_enabled = arm_ready && has_arm && !up;
}

enum { REMOTE_QUEUE_SIZE = 128, REMOTE_RX_ERROR = 0x100, CARROT_LINE_SIZE = 31 };
static volatile uint16_t remote_queue[REMOTE_QUEUE_SIZE];
static volatile unsigned remote_read, remote_write;
static volatile uint8_t remote_overflow;
static unsigned rx_used, carrot_used;
static uint8_t carrot_discard;
static char carrot_line[CARROT_LINE_SIZE];
static uint32_t last_byte_ms;

void Remote_UartRxInterrupt(void)
{
    const uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE;
    const uint32_t status = USART3->SR;
    if (!(status & (USART_SR_RXNE | errors))) return;

    const uint8_t byte = (uint8_t)USART3->DR;
    const unsigned next = (remote_write + 1u) % REMOTE_QUEUE_SIZE;
    if (next == remote_read) {
        remote_overflow = 1;
        return;
    }
    if (status & errors)
    {
        remote_queue[remote_write] = REMOTE_RX_ERROR;
    }
    else
    {
        remote_queue[remote_write] = byte;
    }
    remote_write = next;
}

static int Carrot_Axis(int raw, int low, int center, int high)
{
    const int dead = 120;
    const int delta = raw - center;
    int magnitude = delta;
    if (magnitude < 0)
    {
        magnitude = -magnitude;
    }

    if (magnitude <= dead)
    {
        return 0;
    }

    int span;
    if (delta < 0)
    {
        span = center - low;
    }
    else
    {
        span = high - center;
    }

    int scaled;
    if (magnitude >= span)
    {
        scaled = 100;
    }
    else
    {
        scaled = 1 + (magnitude - dead - 1) * 99 / (span - dead);
    }

    if (delta < 0)
    {
        return -scaled;
    }
    return scaled;
}

static int Carrot_TrimCrossAxis(int primary, int secondary, int max_trim)
{
    const int trim_start = 70;
    const int strength = abs(primary);
    if (strength <= trim_start)
    {
        return secondary;
    }

    const int trim = (strength - trim_start) * max_trim / (100 - trim_start);
    const int magnitude = abs(secondary);
    if (magnitude <= trim)
    {
        return 0;
    }

    const int scaled = (magnitude - trim) * 100 / (100 - trim);
    return secondary < 0 ? -scaled : scaled;
}

static void Carrot_Frame(const char *line, unsigned length, uint32_t now)
{
    static const char button_order[] = "ADSWudlrRL";
    static const uint8_t button_masks[] = {
        KEY_A, KEY_D, KEY_S, KEY_W, KEY_UP, KEY_DOWN, KEY_LEFT, KEY_RIGHT, 0, 0
    };
    const char *cursor = line;
    const char *end = line + length;
    uint8_t keys = 0;
    unsigned adc[4];

    if (cursor < end && end[-1] == '\r') --end;
    for (unsigned i = 0; i < sizeof(button_masks) && cursor < end; ++i) {
        if (*cursor == button_order[i]) {
            keys |= button_masks[i];
            ++cursor;
        }
    }
    for (unsigned axis = 0; axis < 4; ++axis) {
        if (cursor == end || *cursor++ != ',') return;
        unsigned digits = 0;
        unsigned value = 0;
        while (cursor < end && *cursor >= '0' && *cursor <= '9') {
            if (++digits > 4u) return;
            value = 10u * value + (unsigned)(*cursor++ - '0');
        }
        if (!digits || value > 4095u) return;
        adc[axis] = value;
    }
    if (cursor != end) return;

    /* IN1, IN2, IN4, IN5: measured endpoints and midpoint of each observed release range. */
    const int strafe = Carrot_Axis(adc[0], 162, 2058, 4042);
    const int forward = -Carrot_Axis(adc[1], 201, 2091, 3872);
    const int shoulder = -Carrot_Axis(adc[2], 141, 2027, 3761);
    const int turn = Carrot_Axis(adc[3], 24, 1963, 3896);

    /* On strong single-stick moves, trim measured leakage and keep full diagonals. */
    uint8_t frame[FRAME_SIZE] = { [FRAME_TYPE] = DRIVE_TYPE, [FRAME_KEYS] = keys };
    frame[FRAME_FORWARD] = AXIS_ZERO + Carrot_TrimCrossAxis(strafe, forward, 8);
    frame[FRAME_STRAFE] = AXIS_ZERO + Carrot_TrimCrossAxis(forward, strafe, 24);
    frame[FRAME_TURN] = AXIS_ZERO + Carrot_TrimCrossAxis(shoulder, turn, 14);
    frame[FRAME_SHOULDER] = AXIS_ZERO + shoulder;
    Remote_Accept(frame, now, 0);
}

static void Remote_BinaryByte(uint8_t byte, uint32_t now)
{
    static uint8_t frame[FRAME_SIZE];
    if (!rx_used && byte != DRIVE_SYNC) return;
    if (rx_used == 1 && !Drive_FrameSize(byte)) {
        rx_used = byte == DRIVE_SYNC;
        return;
    }
    frame[rx_used++] = byte;
    if (rx_used < 2) return;
    const unsigned length = Drive_FrameSize(frame[FRAME_TYPE]);
    if (rx_used < length) return;

    rx_used = 0;
    if (frame[length - 1] == Drive_Crc(frame, length) &&
        frame[FRAME_FORWARD] <= 200 && frame[FRAME_STRAFE] <= 200 &&
        frame[FRAME_TURN] <= 200 &&
        (length == DRIVE_LEGACY_SIZE || frame[FRAME_SHOULDER] <= 200)) {
        Remote_Accept(frame, now, 1);
        return;
    }

    /* A damaged packet may contain the start of the following packet. */
    for (unsigned i = 1; i < length; ++i) {
        if (frame[i] == DRIVE_SYNC && (i + 1 == length || Drive_FrameSize(frame[i + 1]))) {
            rx_used = length - i;
            for (unsigned j = 0; j < rx_used; ++j) frame[j] = frame[i + j];
            break;
        }
    }
}

static void Remote_Receive(unsigned byte, uint32_t now)
{
    if (now - last_byte_ms >= 50u) {
        rx_used = carrot_used = carrot_discard = 0;
    }
    last_byte_ms = now;
    if (byte == REMOTE_RX_ERROR) {
        rx_used = carrot_used = 0;
        carrot_discard = 1;
    } else if (rx_used || byte == DRIVE_SYNC) {
        carrot_used = carrot_discard = 0;
        Remote_BinaryByte((uint8_t)byte, now);
    } else if (byte == '\n') {
        if (!carrot_discard) Carrot_Frame(carrot_line, carrot_used, now);
        carrot_used = carrot_discard = 0;
    } else if (!carrot_discard) {
        if (carrot_used < sizeof(carrot_line)) carrot_line[carrot_used++] = (char)byte;
        else carrot_discard = 1;
    }
}

static void Remote_Poll(uint32_t now)
{
    if (have_frame && now - last_frame_ms >= 500u) Remote_Expire();

    uint32_t saved_mask = __get_PRIMASK();
    __disable_irq();
    const unsigned end = remote_write;
    const uint8_t overflow = remote_overflow;
    if (overflow) {
        remote_read = end;
        remote_overflow = 0;
    }
    __set_PRIMASK(saved_mask);

    if (overflow) Remote_Receive(REMOTE_RX_ERROR, now);
    while (remote_read != end) {
        const unsigned index = remote_read;
        const unsigned byte = remote_queue[index];
        remote_read = (index + 1u) % REMOTE_QUEUE_SIZE;
        Remote_Receive(byte, now);
    }
}

static const float REMOTE_RISE_STEP = 1.6f;
static const float REMOTE_POSITIVE_RISE_SCALE = 10.5f;
static const float REMOTE_NEGATIVE_PWM = 50.0f;
static const int8_t remote_motor_sign[4] = {1, 1, -1, -1};
static const float remote_positive_pwm[4] = {90.0f, 90.0f, 88.0f, 88.0f};

typedef struct {
    float max_rpm;
    float start_pwm[4];
    float cruise_pwm[4];
} StraightCalibration;

// 左前、左后、右前、右后。起步用两次实测起转值，巡航按稳态数据插值。
static const StraightCalibration straight_forward =
    {330.0f, {60.0f, 60.0f, 10.5f, 10.5f}, {73.8f, 73.9f, 42.0f, 44.1f}};
static const StraightCalibration straight_reverse =
    {360.0f, {11.5f, 11.5f, 54.0f, 54.0f}, {44.0f, 44.1f, 73.0f, 73.5f}};
static const uint32_t STRAIGHT_START_RAMP_MS = 50U;
static const uint32_t TRANSLATION_SETTLE_RAMP_MS = 80U;

static int remote_translation_mode;

static void Remote_ResetTranslation(void)
{
    remote_translation_mode = 0;
}

static void Remote_DriveTranslation(int command, int sideways, float wheels[4])
{
    static int output_started;
    static uint32_t output_start_ms, last_update_ms;
    static float filtered_rpm[4], integral[4], trim_pwm[4];

    const uint32_t now = HAL_GetTick();
    const int mode = (command > 0 ? 1 : -1) * (sideways ? 2 : 1);
    const float max_rpm = sideways ? 300.0f :
                          (command > 0 ? straight_forward.max_rpm : straight_reverse.max_rpm);
    const float target_rpm = Clamp(max_rpm * (float)abs(command) / 100.0f, 20.0f, max_rpm);

    if (mode != remote_translation_mode) {
        remote_translation_mode = mode;
        output_started = 0;
        for (unsigned i = 0; i < 4; ++i)
            filtered_rpm[i] = integral[i] = trim_pwm[i] = 0.0f;
    }

    if (!output_started) {
        // 等驱动器结束换向保护，四路都已给 PWM，再开始起步计时。
        int all_driving = 1;
        for (unsigned i = 0; i < 4; ++i) {
            const int wheel_sign = wheels[i] > 0.0f ? 1 : -1;
            const GPIO_PinState expected = wheel_sign * remote_motor_sign[i] < 0
                ? GPIO_PIN_SET : GPIO_PIN_RESET;
            if (motor_direction[i] != expected || motor_pwm[i] <= 0.0f)
                all_driving = 0;
        }
        if (all_driving) {
            output_started = 1;
            output_start_ms = last_update_ms = now;
        }
    }

    const uint32_t elapsed = output_started ? now - output_start_ms : 0U;
    const float launch = Clamp(((float)elapsed + 1.0f) / STRAIGHT_START_RAMP_MS, 0.0f, 1.0f);
    const float settle = Clamp(((float)elapsed - STRAIGHT_START_RAMP_MS) / TRANSLATION_SETTLE_RAMP_MS, 0.0f, 1.0f);
    const uint32_t dt = output_started ? now - last_update_ms : 0U;
    if (dt >= 10U) last_update_ms = now;

    for (unsigned i = 0; i < 4; ++i) {
        const int direction = wheels[i] > 0.0f ? 1 : -1;
        const StraightCalibration *cal = direction > 0 ? &straight_forward : &straight_reverse;
        const int drive_sign = direction * remote_motor_sign[i];
        const float limit = drive_sign > 0 ? Clamp(remote_positive_pwm[i], 0.0f, MAX_PWM)
                                          : REMOTE_NEGATIVE_PWM;
        const float pwm_per_rpm = (cal->cruise_pwm[i] - cal->start_pwm[i]) / (cal->max_rpm - 20.0f);
        const float base_pwm = cal->start_pwm[i] * launch +
                               pwm_per_rpm * (target_rpm - 20.0f) * settle;
        if (dt >= 10U) {
            const float measured = direction * encoder_rpm[i];
            filtered_rpm[i] += 0.25f * (measured - filtered_rpm[i]);

            // 无有效测速时退回标定 PWM，避免上一轮的纠偏继续叠加。
            if (measured < 5.0f) integral[i] = trim_pwm[i] = 0.0f;

            if (settle > 0.0f && measured >= 5.0f) {
                const float requested_rpm = 20.0f + (target_rpm - 20.0f) * settle;
                const float error = requested_rpm - filtered_rpm[i];
                const float p = 0.55f * pwm_per_rpm * error;
                const float requested_pwm = base_pwm + p + integral[i];
                // 输出顶到上限时暂停向上积分，避免降速后长时间恢复不过来。
                if ((requested_pwm < limit || error < 0.0f) &&
                    (requested_pwm > 0.0f || error > 0.0f))
                    integral[i] = Clamp(integral[i] + 1.4f * pwm_per_rpm * error * (dt / 1000.0f),
                                        -10.0f, 10.0f);
                trim_pwm[i] = Clamp(p + integral[i], -12.0f, 12.0f);
            }
        }
        wheels[i] = drive_sign * Clamp(base_pwm + trim_pwm[i] * settle, 0.0f, limit);
    }
}
static void Remote_Drive(void)
{
    if (!manual_armed || (!forward_cmd && !strafe_cmd && !turn_cmd)) {
        Motors_Brake();
        return;
    }

    float wheels[4];
    Mecanum_Mix(forward_cmd, strafe_cmd, turn_cmd, wheels);
    const float step_scale = (float)MANUAL_CONTROL_PERIOD_MS / CONTROL_PERIOD_MS;
    if (turn_cmd == 0 && (strafe_cmd == 0 || forward_cmd == 0)) {
        const int sideways = strafe_cmd != 0;
        Remote_DriveTranslation(sideways ? strafe_cmd : forward_cmd, sideways, wheels);
        Motors_ApplyWithRise(wheels, REMOTE_RISE_STEP, REMOTE_POSITIVE_RISE_SCALE,
                             REMOTE_RISE_STEP, step_scale);
        return;
    }

    Remote_ResetTranslation();
    float peak = 100.0f;
    for (unsigned i = 0; i < 4; ++i) {
        const float magnitude = fabsf(wheels[i]);
        if (magnitude > peak) peak = magnitude;
    }

    // 换算成电机驱动方向，再使用该电气方向对应的 PWM 上限。
    for (unsigned i = 0; i < 4; ++i) {
        const float drive = wheels[i] * remote_motor_sign[i];
        const float limit = drive > 0.0f ? remote_positive_pwm[i] : REMOTE_NEGATIVE_PWM;
        wheels[i] = drive * limit / peak;
    }

    Motors_ApplyWithRise(wheels, REMOTE_RISE_STEP, REMOTE_POSITIVE_RISE_SCALE,
                         REMOTE_RISE_STEP, step_scale);
}

#if LINE_FOLLOW_ENABLED
// ==================== 路线 1、3：普通连续循迹 ====================
static void Line_ContinuousStep(uint32_t now)
{
    static int started = 0;
    static int tracking = 0;
    static int line_hits = 0;
    static int last_side = 0;
    static int search_side = 0;
    static uint32_t last_line_ms = 0U;
    static uint32_t last_side_ms = 0U;
    static float filtered_error = 0.0f;
    static float integral = 0.0f;
    static float correction = 0.0f;

    const int reset = restart_tracking;
    if (reset)
    {
        restart_tracking = 0;
        started = tracking = line_hits = last_side = search_side = 0;
        last_line_ms = last_side_ms = now;
        filtered_error = integral = correction = 0.0f;
    }

    // 从左到右读五路，低电平表示看见黑线。
    const int black[5] = {
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == BLACK_LEVEL,
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == BLACK_LEVEL,
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == BLACK_LEVEL,
        HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == BLACK_LEVEL,
        HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8)  == BLACK_LEVEL
    };
    int sum = 0;
    int count = 0;

    for (int i = 0; i < 5; i++)
    {
        sum += (i - 2) * black[i];
        count += black[i];
    }

    // 路线 1、3 使用普通连续循迹，共用圆环进出逻辑。
    int ring_side = 0;
    const int ring_result = Line_RingStep(black, now, started, reset, &ring_side);
    const int in_ring = ring_result == 3;
    if (ring_result == 1 || ring_result == 2)
    {
        tracking = 0;
        line_hits = 0;
        filtered_error = integral = correction = 0.0f;
        last_line_ms = now;
        if (ring_result == 2)
        {
            // 对线后清除旧转向和 PID 记忆，下一轮接回连续循迹。
            tracking = 1;
            last_side = search_side = 0;
            last_side_ms = now;
            filtered_error = (float)sum / (2.0f * (float)count);
        }
        return;
    }

    if (count == 0)
    {
        line_hits = 0;
        if (!started) return; // 上电先把车放在线上。

        uint32_t lost_ms = now - last_line_ms;
        if (lost_ms < LINE_HOLD_MS) return; // 忽略很短的读数跳变。

        if (tracking)
        {
            tracking = 0;
            integral = 0.0f;
            correction = 0.0f;
            search_side = 0;
            if (now - last_side_ms <= SIDE_MEMORY_MS)
            {
                search_side = last_side;
            }
        }

        if (search_side == 0 || lost_ms >= LINE_LOST_STOP_MS)
        {
            Motors_Brake();
            return;
        }

        // 只沿最近有效偏向短时找线，到期停车，等重新稳定见线。
        float half_pwm = SEARCH_PWM / 2.0f;
        Mecanum_DriveArc(half_pwm, 0.0f, search_side * half_pwm);
        return;
    }

    if (!tracking)
    {
        line_hits++;
        if (line_hits < 3) return; // 连续三次见线才接回 PID。
        line_hits = 0;
        last_side = 0;
        filtered_error = (float)sum / (2.0f * (float)count);
    }

    int was_tracking = tracking;
    tracking = 1;
    started = 1;
    last_line_ms = now;

    // 横线或宽黑区上先慢速直走，继续读取下一轮。
    if (count == 5)
    {
        filtered_error = 0.0f;
        integral = 0.0f;
        correction = 0.0f;
        last_side = 0;
        if (in_ring)
            Mecanum_FollowRing(RING_FOLLOW_BASE_PWM, ring_side * RING_FOLLOW_BASE_TURN_PWM);
        else
            Mecanum_Drive(GAP_PWM, 0.0f, 0.0f);
        return;
    }

    float error = (float)sum / (2.0f * (float)count);
    if (error >= 0.2f || error <= -0.2f)
    {
        if (error > 0.0f)
        {
            last_side = 1;
        }
        else
        {
            last_side = -1;
        }
        last_side_ms = now;
    }

    // P 看当前偏向，I 积累持续偏差，D 看偏差变化。
    const float dt = CONTROL_PERIOD_MS / 1000.0f;
    // 中部读数跳变多时加强平滑，明显偏外时快速跟随。
    const int near_center = error >= -0.25f && error <= 0.25f;
    float filter_alpha = 0.55f;
    if (in_ring)
    {
        filter_alpha = 0.45f;
    }
    else if (near_center)
    {
        filter_alpha = 0.20f;
    }
    float change = filter_alpha * (error - filtered_error);
    filtered_error += change;

    float kp = KP;
    float kd = KD;
    float ki = KI;
    if (in_ring)
    {
        kp = RING_FOLLOW_KP;
        kd = RING_FOLLOW_KD;
        ki = 0.0f;
    }
    float p = kp * filtered_error;
    integral = Clamp(integral + ki * filtered_error * dt, -0.08f, 0.08f);
    float d = 0.0f;
    if (was_tracking)
    {
        d = Clamp(kd * change / dt, -0.12f, 0.12f);
    }
    // 中部小修正减轻摆动，较大弯道使用完整纠偏力度。
    float center_gain = 1.0f;
    if (!in_ring && near_center)
    {
        center_gain = 0.45f;
    }
    float wanted = Clamp((p + integral + d) * center_gain, -1.0f, 1.0f);

    // 入弯逐步加转向，回中或换弯方向时更快撤掉上一弯的转向。
    float wanted_strength = fabsf(wanted);
    float current_strength = fabsf(correction);
    float correction_step = 0.16f;
    if (in_ring)
    {
        correction_step = 0.24f;
    }

    if (wanted_strength < current_strength || wanted * correction < 0.0f)
    {
        if (in_ring)
        {
            correction_step = 0.35f;
        }
        else
        {
            correction_step = 0.28f;
        }
    }
    correction += Clamp(wanted - correction, -correction_step, correction_step);

    float strength = correction;
    if (strength < 0.0f) strength = -strength;

    // 明确偏外时提前减速；中部的小偏差随滤波后的纠偏量平滑减速。
    float raw_strength = fabsf(error);
    float bend_strength = strength;
    if (raw_strength >= 0.5f && raw_strength > strength)
    {
        bend_strength = raw_strength;
    }
    if (in_ring)
    {
        // 基础转向跟随圆的左右方向，PD 根据探头偏差继续增减转向量。
        Mecanum_FollowRing(RING_FOLLOW_BASE_PWM - RING_FOLLOW_SLOWDOWN_PWM * strength,
                          ring_side * RING_FOLLOW_BASE_TURN_PWM + RING_FOLLOW_TURN_PWM * correction);
    }
    else
    {
        Mecanum_Drive(LEFT_BASE_PWM - CURVE_SLOWDOWN_PWM * bend_strength,
                      CURVE_STRAFE_PWM * correction,
                      CURVE_TURN_PWM * correction);
    }
}
// 所有视觉路线从这里选择，遥控模式仍由主循环优先处理。
static void Line_FollowStep(uint32_t now)
{
    static uint8_t active_route_number = 0U;
    const uint8_t selected = requested_route_number;
    if (selected != active_route_number)
    {
        Motors_Brake();
        restart_tracking = 1;
        active_route_number = selected;
    }

    switch (selected)
    {
        case 1U:
        case 3U:
            Line_ContinuousStep(now);
            break;
        default:
            Motors_Brake();
            break;
    }
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
  Arm_Init();
  Motors_Init();
  Motors_Brake();
  uint32_t last_control_tick = HAL_GetTick();
  if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK ||
      HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK)
  {
    Error_Handler();
  }
  uint32_t last_encoder_tick = HAL_GetTick();
  uint16_t previous_encoder_count[4] = {
    (uint16_t)__HAL_TIM_GET_COUNTER(&htim2),
    (uint16_t)__HAL_TIM_GET_COUNTER(&htim3),
    (uint16_t)__HAL_TIM_GET_COUNTER(&htim4),
    (uint16_t)__HAL_TIM_GET_COUNTER(&htim8)
  };
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    const uint32_t encoder_elapsed_ms = now - last_encoder_tick;
    if (encoder_elapsed_ms >= 10U)
    {
      last_encoder_tick = now;
      encoder_count[0] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
      encoder_count[1] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
      encoder_count[2] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
      encoder_count[3] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);

      // 四轮统一按轮端每圈 1067 个计数换算。
      const float rpm_per_count = 60000.0f / (1067.0f * encoder_elapsed_ms);
      for (unsigned i = 0; i < 4; ++i)
      {
        const uint16_t count = encoder_count[i];
        int32_t delta = (int32_t)count - previous_encoder_count[i];
        if (delta > 32767) delta -= 65536;
        if (delta < -32768) delta += 65536;
        previous_encoder_count[i] = count;
        encoder_rpm[i] = -delta * rpm_per_count;
      }
    }
    Remote_Poll(now);
    // 右杆横向占主导时交给底盘，纵向占主导且左杆回中时才控制肩关节。
    const int arm_shoulder = !forward_cmd && !strafe_cmd && abs(shoulder_cmd) > abs(turn_cmd)
        ? shoulder_cmd : 0;
    if (Arm_Poll(now, arm_enabled, arm_shoulder, arm_keys)) manual_armed = 0;
    const uint32_t control_period_ms = control_mode == CONTROL_MANUAL
        ? MANUAL_CONTROL_PERIOD_MS : CONTROL_PERIOD_MS;
    if (now - last_control_tick >= control_period_ms)
    {
      last_control_tick = now;
      if (control_mode == CONTROL_MANUAL) Remote_Drive();
#if LINE_FOLLOW_ENABLED
      else if (control_mode == CONTROL_AUTO) Line_FollowStep(now);
#endif
      else Motors_Brake();
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 399;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim8, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */
  /* Buffer the text and binary bursts at 115200 while the main loop drives the motors. */
  SET_BIT(USART3->CR3, USART_CR3_EIE);
  SET_BIT(USART3->CR1, USART_CR1_RXNEIE);

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3|GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1|GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA3 PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB1 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

#if LINE_FOLLOW_ENABLED
  /*Configure GPIO pins : PB12 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PC8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

#endif

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
