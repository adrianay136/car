
#include "control.h"
#include "sensor.h"
#include "motor.h"

/* 普通循迹参数 */
#define BASE_SPEED 15
#define MAX_SPEED 55

#define KP 8
#define KD 1

#define MAX_CORRECTION 40
#define MAX_DERIVATIVE 3

/* 丢线搜索速度 */
#define SEARCH_INNER 12
#define SEARCH_OUTER 35

/* 急弯速度：负数代表反转 */
#define ACUTE_INNER_SPEED 8
#define ACUTE_OUTER_SPEED 25

/* 急弯进入和退出阈值 */
#define ACUTE_THRESHOLD 300
#define CENTER_THRESHOLD 150

/* 连续确认次数 */
#define LOST_CONFIRM_COUNT 2
#define ACUTE_CONFIRM_COUNT 2
#define CENTER_CONFIRM_COUNT 3

/* 最后一次误差 */
static int last_error = 0;

/* 最后一次偏向方向 */
static int last_turn_direction = 0;

/* 丢线计数 */
static unsigned char lost_count = 0;

/* 急弯状态：-1左弯，1右弯，0普通 */
static int acute_direction = 0;

/* 左右急弯独立计数 */
static unsigned char left_acute_count = 0;
static unsigned char right_acute_count = 0;

/* 回中计数 */
static unsigned char center_count = 0;

/* 是否刚刚重新找到黑线 */
static unsigned char was_lost = 0;


/* 限制普通循迹速度 */
static int limit_speed(int speed)
{
    if (speed > MAX_SPEED)
        speed = MAX_SPEED;

    if (speed < 0)
        speed = 0;

    return speed;
}


/* 初始化 */
void control_init(void)
{
    last_error = 0;
    last_turn_direction = 0;

    lost_count = 0;
    acute_direction = 0;

    left_acute_count = 0;
    right_acute_count = 0;

    center_count = 0;
    was_lost = 0;
}


/* 主循迹控制 */
void control_run(void)
{
    unsigned char sensor_value;

    int position;
    int error;
    int derivative;
    int correction;

    int left_speed;
    int right_speed;

    /* 读取传感器 */
    sensor_value = sensor_read();

    /* 计算黑线位置 */
    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count < LOST_CONFIRM_COUNT)
            lost_count++;

        if (lost_count >= LOST_CONFIRM_COUNT)
        {
            was_lost = 1;

            /* 丢线后退出急弯状态 */
            acute_direction = 0;
            left_acute_count = 0;
            right_acute_count = 0;
            center_count = 0;

            /* 按最后一次方向搜索 */
            if (last_turn_direction < 0)
            {
                motor_run(SEARCH_INNER, SEARCH_OUTER);
            }
            else if (last_turn_direction > 0)
            {
                motor_run(SEARCH_OUTER, SEARCH_INNER);
            }
            else
            {
                motor_stop();
            }
        }

        return;
    }

    /* 找回黑线 */
    if (lost_count > 0)
        was_lost = 1;

    lost_count = 0;

    /* 记录最后一次偏向方向 */
    if (position <= -100)
        last_turn_direction = -1;
    else if (position >= 100)
        last_turn_direction = 1;


    /*
     * 第一阶段：判断是否进入急弯
     */

    if (acute_direction == 0)
    {
        if (position <= -ACUTE_THRESHOLD)
        {
            if (left_acute_count < ACUTE_CONFIRM_COUNT)
                left_acute_count++;

            right_acute_count = 0;

            if (left_acute_count >= ACUTE_CONFIRM_COUNT)
            {
                acute_direction = -1;
                center_count = 0;
            }
        }
        else if (position >= ACUTE_THRESHOLD)
        {
            if (right_acute_count < ACUTE_CONFIRM_COUNT)
                right_acute_count++;

            left_acute_count = 0;

            if (right_acute_count >= ACUTE_CONFIRM_COUNT)
            {
                acute_direction = 1;
                center_count = 0;
            }
        }
        else
        {
            left_acute_count = 0;
            right_acute_count = 0;
        }
    }


    /*
     * 第二阶段：左急弯
     */

    if (acute_direction == -1)
    {
        /* 左轮反转，右轮正转 */
        motor_run(-ACUTE_INNER_SPEED,
                   ACUTE_OUTER_SPEED);

        /* 黑线回到中间附近，准备退出 */
        if (position >= -CENTER_THRESHOLD)
        {
            if (center_count < CENTER_CONFIRM_COUNT)
                center_count++;

            if (center_count >= CENTER_CONFIRM_COUNT)
            {
                acute_direction = 0;
                center_count = 0;
                left_acute_count = 0;
                right_acute_count = 0;
            }
        }
        else
        {
            center_count = 0;
        }

        last_error = position / 100;
        was_lost = 0;

        return;
    }


    /*
     * 第三阶段：右急弯
     */

    if (acute_direction == 1)
    {
        /* 左轮正转，右轮反转 */
        motor_run(ACUTE_OUTER_SPEED,
                  -ACUTE_INNER_SPEED);

        /* 黑线回到中间附近，准备退出 */
        if (position <= CENTER_THRESHOLD)
        {
            if (center_count < CENTER_CONFIRM_COUNT)
                center_count++;

            if (center_count >= CENTER_CONFIRM_COUNT)
            {
                acute_direction = 0;
                center_count = 0;
                left_acute_count = 0;
                right_acute_count = 0;
            }
        }
        else
        {
            center_count = 0;
        }

        last_error = position / 100;
        was_lost = 0;

        return;
    }


    /*
     * 第四阶段：普通 PD 循迹
     */

    error = position / 100;

    if (was_lost)
    {
        derivative = 0;
        was_lost = 0;
    }
    else
    {
        derivative = error - last_error;
    }

    /* 限制微分 */
    if (derivative > MAX_DERIVATIVE)
        derivative = MAX_DERIVATIVE;

    if (derivative < -MAX_DERIVATIVE)
        derivative = -MAX_DERIVATIVE;

    /* PD 计算 */
    correction = KP * error + KD * derivative;

    /* 限制修正量 */
    if (correction > MAX_CORRECTION)
        correction = MAX_CORRECTION;

    if (correction < -MAX_CORRECTION)
        correction = -MAX_CORRECTION;

    /* 计算左右轮速度 */
    left_speed = BASE_SPEED + correction;
    right_speed = BASE_SPEED - correction;

    left_speed = limit_speed(left_speed);
    right_speed = limit_speed(right_speed);

    motor_run(left_speed, right_speed);

    last_error = error;
}