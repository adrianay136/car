
#include "control.h"
#include "sensor.h"
#include "motor.h"

/* ===== 速度 ===== */
#define BASE_SPEED          14
#define CURVE_SPEED         11
#define SHARP_SPEED          8

#define MIN_SPEED            0
#define MAX_SPEED           28

/* ===== PD ===== */
#define KP                   5
#define KD                   2
#define MAX_CORRECTION      20

/* ===== 平滑 ===== */
#define CORRECTION_SLEW      4
#define MOTOR_SLEW           3

/* ===== 弯道阈值 ===== */
#define CURVE_THRESHOLD    120
#define SHARP_THRESHOLD   300

/* ===== 丢线保护 ===== */
#define LOST_HOLD_COUNT     2
#define LOST_FORWARD_COUNT  4
#define LOST_SEARCH_LIMIT  40

#define SEARCH_INNER         5
#define SEARCH_OUTER        17

/* ===== 状态 ===== */
static int filtered_position = 0;
static int previous_position = 0;
static int applied_correction = 0;

static int current_left_speed = 0;
static int current_right_speed = 0;

static signed char last_direction = 0;

static unsigned char filter_ready = 0;
static unsigned char lost_count = 0;
static unsigned char searching = 0;


/* ===== 绝对值 ===== */
static int abs_value(int value)
{
    return value < 0 ? -value : value;
}


/* ===== 平滑 ===== */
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
    previous_position = 0;
    applied_correction = 0;

    current_left_speed = 0;
    current_right_speed = 0;

    last_direction = 0;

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

    sensor_value = sensor_read();

    /* ===== 丢线保护 ===== */
    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count < 255)
            lost_count++;

        if (lost_count <= LOST_HOLD_COUNT)
        {
            motor_run(current_left_speed,
                      current_right_speed);
            return;
        }

        searching = 1;

        if (lost_count <=
            LOST_HOLD_COUNT + LOST_FORWARD_COUNT)
        {
            current_left_speed =
                slew_toward(current_left_speed, 7, MOTOR_SLEW);

            current_right_speed =
                slew_toward(current_right_speed, 7, MOTOR_SLEW);

            motor_run(current_left_speed,
                      current_right_speed);
            return;
        }

        if (lost_count > LOST_SEARCH_LIMIT)
        {
            motor_stop();

            current_left_speed = 0;
            current_right_speed = 0;

            return;
        }

        if (last_direction < 0)
        {
            current_left_speed =
                slew_toward(current_left_speed,
                            SEARCH_INNER, MOTOR_SLEW);

            current_right_speed =
                slew_toward(current_right_speed,
                            SEARCH_OUTER, MOTOR_SLEW);
        }
        else if (last_direction > 0)
        {
            current_left_speed =
                slew_toward(current_left_speed,
                            SEARCH_OUTER, MOTOR_SLEW);

            current_right_speed =
                slew_toward(current_right_speed,
                            SEARCH_INNER, MOTOR_SLEW);
        }
        else
        {
            motor_stop();

            current_left_speed = 0;
            current_right_speed = 0;

            return;
        }

        motor_run(current_left_speed,
                  current_right_speed);
        return;
    }

    /* ===== 找回黑线 ===== */
    lost_count = 0;

    if (!filter_ready || searching)
    {
        filtered_position = position;
        previous_position = position;
        applied_correction = 0;

        derivative = 0;

        filter_ready = 1;
        searching = 0;
    }
    else
    {
        previous_position = filtered_position;

        filtered_position =
            (filtered_position + position * 2) / 3;

        derivative =
            filtered_position - previous_position;
    }

    abs_position = abs_value(filtered_position);

    /* ===== 记录方向 ===== */
    if (filtered_position < -60)
        last_direction = -1;
    else if (filtered_position > 60)
        last_direction = 1;

    /* ===== 提前降速 ===== */
    if (abs_position >= SHARP_THRESHOLD)
        base_speed = SHARP_SPEED;
    else if (abs_position >= CURVE_THRESHOLD)
        base_speed = CURVE_SPEED;
    else
        base_speed = BASE_SPEED;

    /* ===== PD ===== */
    target_correction =
        (filtered_position * KP +
         derivative * KD) / 100;

    target_correction =
        limit_correction(target_correction);

    /* 小误差不追逐 */
    if (abs_position <= 25)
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

    if (left_target < MIN_SPEED)
        left_target = MIN_SPEED;

    if (right_target < MIN_SPEED)
        right_target = MIN_SPEED;

    if (left_target > MAX_SPEED)
        left_target = MAX_SPEED;

    if (right_target > MAX_SPEED)
        right_target = MAX_SPEED;

    /* ===== 输出 ===== */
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