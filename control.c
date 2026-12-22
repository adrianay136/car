#include "control.h"
#include "sensor.h"
#include "motor.h"

/* ===== 基础速度 ===== */

#define BASE_SPEED             17
#define MIN_FORWARD_PWM        13
#define MAX_FORWARD_PWM        25

/* ===== P控制 ===== */

#define KP                     2
#define MAX_CORRECTION         7
#define CORRECTION_SLEW        2

/* ===== 电机速度变化限制 ===== */

#define MOTOR_SLEW             3

/* ===== 丢线搜索 ===== */

#define LOST_CONFIRM_COUNT     2
#define SEARCH_STRAIGHT_COUNT  14
#define SEARCH_PHASE_COUNT     60

#define SEARCH_INNER_SPEED     17
#define SEARCH_OUTER_SPEED     23

/* ===== 方向记忆 ===== */

#define DIRECTION_THRESHOLD    100
#define CENTER_THRESHOLD       40
#define CENTER_CLEAR_COUNT     12


/* ===== 内部变量 ===== */

static int filtered_position = 0;
static int applied_correction = 0;

static int current_left_speed = BASE_SPEED;
static int current_right_speed = BASE_SPEED;

static signed char last_turn_direction = 0;

static unsigned char filter_initialized = 0;
static unsigned char line_was_lost = 0;

static unsigned char lost_count = 0;
static unsigned char search_phase_count = 0;
static unsigned char search_reverse = 0;
static unsigned char center_count = 0;


/* ===== 平滑改变数值 ===== */

static int slew_toward(int current, int target, int step)
{
    if (target > current + step)
        return current + step;

    if (target < current - step)
        return current - step;

    return target;
}


/* ===== 限制纠偏 ===== */

static int limit_correction(int value)
{
    if (value > MAX_CORRECTION)
        value = MAX_CORRECTION;

    if (value < -MAX_CORRECTION)
        value = -MAX_CORRECTION;

    return value;
}


/* ===== 初始化 ===== */

void control_init(void)
{
    filtered_position = 0;
    applied_correction = 0;

    current_left_speed = BASE_SPEED;
    current_right_speed = BASE_SPEED;

    last_turn_direction = 0;

    filter_initialized = 0;
    line_was_lost = 0;

    lost_count = 0;
    search_phase_count = 0;
    search_reverse = 0;
    center_count = 0;
}


/* ===== 主控制函数 ===== */

void control_run(void)
{
    unsigned char sensor_value;
    unsigned char left_target;
    unsigned char right_target;

    int position;
    int abs_position;
    int target_correction;
    int direction;

    int left_command;
    int right_command;


    /* ===== 读取传感器 ===== */

    sensor_value = sensor_read();


    /* ===== 丢线处理 ===== */

    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count == 0)
        {
            search_phase_count = 0;
            search_reverse = 0;
        }

        if (lost_count < 255)
            lost_count++;

        /* 短暂丢线，保持当前速度 */
        if (lost_count < LOST_CONFIRM_COUNT)
        {
            motor_run(
                current_left_speed,
                current_right_speed
            );

            return;
        }

        /* 没有方向记忆时，先直行寻找 */
        if ((last_turn_direction == 0) &&
            (lost_count <=
             LOST_CONFIRM_COUNT + SEARCH_STRAIGHT_COUNT))
        {
            left_target = BASE_SPEED;
            right_target = BASE_SPEED;
        }
        else
        {
            /* 定时切换搜索方向 */
            if (search_phase_count < SEARCH_PHASE_COUNT)
            {
                search_phase_count++;
            }
            else
            {
                search_phase_count = 0;
                search_reverse = !search_reverse;
            }

            direction = last_turn_direction;

            if (direction == 0)
                direction = -1;

            if (search_reverse)
                direction = -direction;

            if (direction < 0)
            {
                /* 左转搜索 */
                left_target = SEARCH_INNER_SPEED;
                right_target = SEARCH_OUTER_SPEED;
            }
            else
            {
                /* 右转搜索 */
                left_target = SEARCH_OUTER_SPEED;
                right_target = SEARCH_INNER_SPEED;
            }
        }

        current_left_speed =
            slew_toward(
                current_left_speed,
                left_target,
                MOTOR_SLEW
            );

        current_right_speed =
            slew_toward(
                current_right_speed,
                right_target,
                MOTOR_SLEW
            );

        motor_run(
            current_left_speed,
            current_right_speed
        );

        line_was_lost = 1;

        return;
    }


    /* ===== 找回黑线 ===== */

    lost_count = 0;

    search_phase_count = 0;
    search_reverse = 0;

    if (!filter_initialized || line_was_lost)
    {
        filtered_position = position;

        applied_correction = 0;

        /*
         * 关键修复：
         * 清除搜索阶段遗留的左右轮速度差。
         */
        current_left_speed = BASE_SPEED;
        current_right_speed = BASE_SPEED;

        filter_initialized = 1;
        line_was_lost = 0;
    }
    else
    {
        /* 轻量位置滤波 */
        filtered_position =
            (filtered_position + position * 2) / 3;
    }


    /* ===== 计算偏差 ===== */

    abs_position = filtered_position;

    if (abs_position < 0)
        abs_position = -abs_position;


    /* ===== 方向记忆 ===== */

    if (filtered_position <= -DIRECTION_THRESHOLD)
    {
        last_turn_direction = -1;
        center_count = 0;
    }
    else if (filtered_position >= DIRECTION_THRESHOLD)
    {
        last_turn_direction = 1;
        center_count = 0;
    }
    else if (abs_position <= CENTER_THRESHOLD)
    {
        if (center_count < CENTER_CLEAR_COUNT)
            center_count++;

        if (center_count >= CENTER_CLEAR_COUNT)
            last_turn_direction = 0;
    }
    else
    {
        center_count = 0;
    }


    /* ===== P比例纠偏 ===== */

    if (abs_position <= 25)
    {
        target_correction = 0;
    }
    else
    {
        target_correction =
            (filtered_position * KP) / 100;
    }

    target_correction =
        limit_correction(target_correction);


    /* ===== 限制纠偏变化 ===== */

    applied_correction =
        slew_toward(
            applied_correction,
            target_correction,
            CORRECTION_SLEW
        );


    /* ===== 左右轮速度 ===== */

    left_command =
        BASE_SPEED + applied_correction;

    right_command =
        BASE_SPEED - applied_correction;


    /* ===== 限制速度 ===== */

    if (left_command < MIN_FORWARD_PWM)
        left_command = MIN_FORWARD_PWM;

    if (right_command < MIN_FORWARD_PWM)
        right_command = MIN_FORWARD_PWM;

    if (left_command > MAX_FORWARD_PWM)
        left_command = MAX_FORWARD_PWM;

    if (right_command > MAX_FORWARD_PWM)
        right_command = MAX_FORWARD_PWM;


    /* ===== 输出电机 ===== */

    current_left_speed = left_command;
    current_right_speed = right_command;

    motor_run(
        current_left_speed,
        current_right_speed
    );
}