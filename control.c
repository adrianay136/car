#include "control.h"
#include "sensor.h"
#include "motor.h"

/* ===== 基础速度：比原版略快，但弯道自动降速 ===== */
#define BASE_SPEED              22
#define CURVE_SPEED             18
#define SHARP_SPEED             14
#define MAX_SPEED               44

/* ===== PD 参数 ===== */
#define KP                      14
#define KD                       2
#define MAX_CORRECTION          42

/* ===== 响应速度 ===== */
#define CORRECTION_SLEW         12
#define MOTOR_SLEW               8
#define CENTER_DEADZONE         20

/* ===== 弯道判断 ===== */
#define CURVE_THRESHOLD        180
#define SHARP_THRESHOLD        330

/* ===== 丢线搜索 ===== */
#define LOST_HOLD_COUNT          2
#define LOST_STRAIGHT_COUNT     12
#define LOST_REVERSE_START      24
#define LOST_STRONG_START       70
#define LOST_FLIP_START         80
#define LOST_FLIP_PERIOD        45
#define LOST_SEARCH_TIMEOUT    220

#define LOST_STRAIGHT_SPEED     18
#define SEARCH_INNER_SOFT       10
#define SEARCH_OUTER_SOFT       30
#define SEARCH_INNER_MEDIUM     -8
#define SEARCH_OUTER_MEDIUM     36
#define SEARCH_INNER_HARD      -16
#define SEARCH_OUTER_HARD       40

/* ===== 控制状态 ===== */
static int filtered_position = 0;
static int previous_position = 0;
static int applied_correction = 0;

static int current_left_speed = 0;
static int current_right_speed = 0;

/* -1：最后一次在线的左侧；1：右侧；0：没有明显偏向 */
static signed char last_side = 0;
static int last_position = 0;

static unsigned char filter_ready = 0;
static unsigned char lost_count = 0;
static unsigned char searching = 0;


/* ===== 绝对值 ===== */
static int abs_value(int value)
{
    return value < 0 ? -value : value;
}


/* ===== 速度平滑 ===== */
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


/* ===== 停车并清除速度 ===== */
static void stop_and_clear_speed(void)
{
    motor_stop();
    current_left_speed = 0;
    current_right_speed = 0;
}


/* ===== 初始化 ===== */
void control_init(void)
{
    filtered_position = 0;
    previous_position = 0;
    applied_correction = 0;

    current_left_speed = 0;
    current_right_speed = 0;

    last_side = 0;
    last_position = 0;

    filter_ready = 0;
    lost_count = 0;
    searching = 0;

    motor_stop();
}


/* ===== 主控制 ===== */
void control_run(void)
{
    unsigned char sensor_value;

    int position;
    int abs_position;
    int derivative;

    int base_speed;
    int target_correction;

    int left_target;
    int right_target;

    int search_inner;
    int search_outer;

    signed char search_direction;

    sensor_value = sensor_read();

    /* ===== 丢线：先保持极短时间，再主动搜索 ===== */
    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count < 255)
            lost_count++;

        /* 上电后还没见过黑线，不允许盲目转圈 */
        if (!filter_ready)
        {
            stop_and_clear_speed();
            return;
        }

        if (lost_count <= LOST_HOLD_COUNT)
        {
            motor_run(current_left_speed,
                      current_right_speed);
            return;
        }

        searching = 1;

        /* 搜索超时后停车 */
        if (lost_count > LOST_SEARCH_TIMEOUT)
        {
            stop_and_clear_speed();
            return;
        }

        /* 完全居中且没有历史偏向：短暂直行穿过断线 */
        if (last_side == 0 &&
            abs_value(last_position) <= 80 &&
            lost_count <= LOST_STRAIGHT_COUNT)
        {
            current_left_speed =
                slew_toward(current_left_speed,
                            LOST_STRAIGHT_SPEED,
                            MOTOR_SLEW);

            current_right_speed =
                slew_toward(current_right_speed,
                            LOST_STRAIGHT_SPEED,
                            MOTOR_SLEW);
        }
        else
        {
            /* 有历史偏向时先向该方向找 */
            search_direction = last_side;

            /* 没有历史方向时，左右交替搜索 */
            if (search_direction == 0)
            {
                search_direction =
                    (((lost_count / LOST_FLIP_PERIOD) % 2) == 0)
                    ? 1 : -1;
            }
            else if (lost_count > LOST_FLIP_START &&
                     (((lost_count - LOST_FLIP_START) /
                       LOST_FLIP_PERIOD) % 2) != 0)
            {
                search_direction = -search_direction;
            }

            /* 搜索力度逐渐增加 */
            if (lost_count < LOST_REVERSE_START)
            {
                search_inner = SEARCH_INNER_SOFT;
                search_outer = SEARCH_OUTER_SOFT;
            }
            else if (lost_count < LOST_STRONG_START)
            {
                search_inner = SEARCH_INNER_MEDIUM;
                search_outer = SEARCH_OUTER_MEDIUM;
            }
            else
            {
                search_inner = SEARCH_INNER_HARD;
                search_outer = SEARCH_OUTER_HARD;
            }

            /* 负位置代表黑线在左边 */
            if (search_direction < 0)
            {
                current_left_speed =
                    slew_toward(current_left_speed,
                                search_inner,
                                MOTOR_SLEW);

                current_right_speed =
                    slew_toward(current_right_speed,
                                search_outer,
                                MOTOR_SLEW);
            }
            else
            {
                current_left_speed =
                    slew_toward(current_left_speed,
                                search_outer,
                                MOTOR_SLEW);

                current_right_speed =
                    slew_toward(current_right_speed,
                                search_inner,
                                MOTOR_SLEW);
            }
        }

        motor_run(current_left_speed,
                  current_right_speed);
        return;
    }

    /* ===== 重新找到黑线 ===== */
    lost_count = 0;

    if (!filter_ready || searching)
    {
        /* 重捕获时立即采用新位置 */
        filtered_position = position;
        previous_position = position;

        derivative = 0;
        applied_correction = 0;

        filter_ready = 1;
        searching = 0;
    }
    else
    {
        previous_position = filtered_position;

        /* 新采样占75%，旧滤波值占25% */
        filtered_position =
            (filtered_position + position * 3) / 4;

        derivative =
            filtered_position - previous_position;
    }

    last_position = position;

    /* 记录最后偏向，供丢线搜索使用 */
    if (position < -40)
        last_side = -1;
    else if (position > 40)
        last_side = 1;

    abs_position = abs_value(filtered_position);

    /* ===== 弯道降速 ===== */
    if (abs_position >= SHARP_THRESHOLD)
        base_speed = SHARP_SPEED;
    else if (abs_position >= CURVE_THRESHOLD)
        base_speed = CURVE_SPEED;
    else
        base_speed = BASE_SPEED;

    /* ===== PD 纠偏 ===== */
    target_correction =
        (filtered_position * KP +
         derivative * KD) / 100;

    target_correction =
        limit_correction(target_correction);

    if (abs_position <= CENTER_DEADZONE)
        target_correction = 0;

    applied_correction =
        slew_toward(applied_correction,
                    target_correction,
                    CORRECTION_SLEW);

    /* ===== 左右轮差速 ===== */
    left_target =
        base_speed + applied_correction;

    right_target =
        base_speed - applied_correction;

    /* 小幅纠偏时，避免内侧轮占空比过低 */
    if (abs_value(applied_correction) < 30)
    {
        if (left_target < 12)
            left_target = 12;

        if (right_target < 12)
            right_target = 12;
    }
    else
    {
        /* 大偏差时允许内侧轮短暂反转 */
        if (left_target < -16)
            left_target = -16;

        if (right_target < -16)
            right_target = -16;
    }

    if (left_target > MAX_SPEED)
        left_target = MAX_SPEED;

    if (right_target > MAX_SPEED)
        right_target = MAX_SPEED;

    /* ===== 电机速度平滑 ===== */
    current_left_speed =
        slew_toward(current_left_speed,
                    left_target,
                    MOTOR_SLEW);

    current_right_speed =
        slew_toward(current_right_speed,
                    right_target,
                    MOTOR_SLEW);

    motor_run(current_left_speed,
              current_right_speed);
}