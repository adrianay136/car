
#include "control.h"
#include "sensor.h"
#include "motor.h"

/* ================= 基础速度 ================= */

#define BASE_SPEED          17
#define MIN_SPEED            5
#define MAX_SPEED           32

/* ================= PD 控制 ================= */

#define KP                   5
#define KD                   4
#define MAX_CORRECTION      16

/* ================= 平滑控制 ================= */

#define FILTER_OLD_WEIGHT    1
#define FILTER_NEW_WEIGHT    2
#define MOTOR_SLEW           3

/* ================= 转弯降速 ================= */

#define NORMAL_LIMIT       100
#define CURVE_LIMIT        250
#define SHARP_LIMIT        400

#define CURVE_SPEED         15
#define SHARP_SPEED         13
#define EXTREME_SPEED       12

/* ================= 丢线搜索 ================= */

#define LOST_CONFIRM         3
#define SEARCH_STRAIGHT     10
#define SEARCH_SWITCH      50

#define SEARCH_INNER         8
#define SEARCH_OUTER        23

/* ================= 全局状态 ================= */

static int filtered_position = 0;
static int previous_position = 0;
static int last_position = 0;

static int current_left_speed = BASE_SPEED;
static int current_right_speed = BASE_SPEED;

static int applied_correction = 0;

static signed char last_direction = 0;

static unsigned char filter_ready = 0;
static unsigned char lost_count = 0;
static unsigned char search_count = 0;
static unsigned char search_reverse = 0;


/* ================= 数值绝对值 ================= */

static int abs_value(int value)
{
    if (value < 0)
        return -value;

    return value;
}


/* ================= 速度平滑 ================= */

static int slew_toward(int current, int target, int step)
{
    if (target > current + step)
        return current + step;

    if (target < current - step)
        return current - step;

    return target;
}


/* ================= 限制纠偏幅度 ================= */

static int limit_correction(int value)
{
    if (value > MAX_CORRECTION)
        value = MAX_CORRECTION;

    if (value < -MAX_CORRECTION)
        value = -MAX_CORRECTION;

    return value;
}


/* ================= 初始化 ================= */

void control_init(void)
{
    filtered_position = 0;
    previous_position = 0;
    last_position = 0;

    current_left_speed = BASE_SPEED;
    current_right_speed = BASE_SPEED;

    applied_correction = 0;

    last_direction = 0;

    filter_ready = 0;
    lost_count = 0;
    search_count = 0;
    search_reverse = 0;
}


/* ================= 主控制函数 ================= */

void control_run(void)
{
    unsigned char sensor_value;

    int position;
    int abs_position;
    int derivative;

    int target_correction;
    int base_speed;

    int left_target;
    int right_target;

    int direction;

    sensor_value = sensor_read();

    /* ==========================================
       一、丢线处理
       ========================================== */

    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count < 255)
            lost_count++;

        /* 短暂丢线：暂时保持当前速度 */
        if (lost_count < LOST_CONFIRM)
        {
            motor_run(current_left_speed,
                      current_right_speed);
            return;
        }

        /* 先短暂向前寻找 */
        if (lost_count <= LOST_CONFIRM + SEARCH_STRAIGHT)
        {
            left_target = SEARCH_INNER;
            right_target = SEARCH_INNER;
        }
        else
        {
            /* 依据最后一次偏差决定搜索方向 */
            direction = last_direction;

            if (direction == 0)
                direction = -1;

            /* 定期切换搜索方向 */
            search_count++;

            if (search_count >= SEARCH_SWITCH)
            {
                search_count = 0;
                search_reverse = !search_reverse;
            }

            if (search_reverse)
                direction = -direction;

            if (direction < 0)
            {
                /* 左转搜索 */
                left_target = SEARCH_INNER;
                right_target = SEARCH_OUTER;
            }
            else
            {
                /* 右转搜索 */
                left_target = SEARCH_OUTER;
                right_target = SEARCH_INNER;
            }
        }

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

        return;
    }

    /* ==========================================
       二、重新检测到黑线
       ========================================== */

    lost_count = 0;
    search_count = 0;
    search_reverse = 0;

    /* 第一次检测或重新找回黑线时重置滤波 */
    if (!filter_ready)
    {
        filtered_position = position;
        previous_position = position;

        derivative = 0;

        filter_ready = 1;
    }
    else
    {
        previous_position = filtered_position;

        filtered_position =
            (filtered_position * FILTER_OLD_WEIGHT +
             position * FILTER_NEW_WEIGHT) /
            (FILTER_OLD_WEIGHT + FILTER_NEW_WEIGHT);

        derivative =
            filtered_position - previous_position;
    }

    last_position = filtered_position;

    abs_position = abs_value(filtered_position);

    /* ==========================================
       三、记录最后偏向
       ========================================== */

    if (filtered_position < -60)
    {
        last_direction = -1;
    }
    else if (filtered_position > 60)
    {
        last_direction = 1;
    }

    /* ==========================================
       四、根据弯道大小降低基础速度
       ========================================== */

    if (abs_position <= NORMAL_LIMIT)
    {
        base_speed = BASE_SPEED;
    }
    else if (abs_position <= CURVE_LIMIT)
    {
        base_speed = CURVE_SPEED;
    }
    else if (abs_position <= SHARP_LIMIT)
    {
        base_speed = SHARP_SPEED;
    }
    else
    {
        base_speed = EXTREME_SPEED;
    }

    /* ==========================================
       五、PD 计算
       ========================================== */

    target_correction =
        (filtered_position * KP +
         derivative * KD) / 100;

    /* 中心附近减少不必要的小幅摆动 */
    if (abs_position <= 25)
    {
        target_correction = 0;
    }

    target_correction =
        limit_correction(target_correction);

    applied_correction = target_correction;

    /* ==========================================
       六、左右轮差速
       ========================================== */

    left_target =
        base_speed + applied_correction;

    right_target =
        base_speed - applied_correction;

    /* 允许内轮明显减速，但不主动反转 */
    if (left_target < MIN_SPEED)
        left_target = MIN_SPEED;

    if (right_target < MIN_SPEED)
        right_target = MIN_SPEED;

    if (left_target > MAX_SPEED)
        left_target = MAX_SPEED;

    if (right_target > MAX_SPEED)
        right_target = MAX_SPEED;

    /* ==========================================
       七、电机输出
       ========================================== */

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