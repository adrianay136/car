#include "control.h"
#include "sensor.h"
#include "motor.h"

/* 基础速度和最大速度 */
#define BASE_SPEED 15
#define MAX_SPEED 55

/* 转向参数 */
#define KP 8
#define KD 1

/* 最大转向修正 */
#define MAX_CORRECTION 40

/* 限制微分突变 */
#define MAX_DERIVATIVE 3

/* 丢线搜索速度 */
#define SEARCH_INNER 12
#define SEARCH_OUTER 35

/* 连续丢线确认次数 */
#define LOST_CONFIRM_COUNT 2

/* 上一次误差 */
static int last_error = 0;

/* 上一次明显偏向
   -1：左侧
    1：右侧
    0：未知
*/
static int last_turn_direction = 0;

/* 丢线计数 */
static unsigned char lost_count = 0;

/* 是否刚刚重新找到黑线 */
static unsigned char was_lost = 0;


/* 速度限制 */
int limit_speed(int speed)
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
    was_lost = 0;
}


/* 循迹控制 */
void control_run(void)
{
    unsigned char sensor_value;

    int position;
    int error;
    int derivative;
    int correction;

    int left_speed;
    int right_speed;

    /* 读取六路传感器 */
    sensor_value = sensor_read();

    /* 计算黑线位置 */
    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count < LOST_CONFIRM_COUNT)
            lost_count++;

        /* 连续丢线后再启动搜索 */
        if (lost_count >= LOST_CONFIRM_COUNT)
        {
            was_lost = 1;

            if (last_turn_direction < 0)
            {
                /* 黑线最后在左边，向左搜索 */
                motor_run(SEARCH_INNER, SEARCH_OUTER);
            }
            else if (last_turn_direction > 0)
            {
                /* 黑线最后在右边，向右搜索 */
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

    /* 记录偏向方向 */
    if (position <= -100)
    {
        last_turn_direction = -1;
    }
    else if (position >= 100)
    {
        last_turn_direction = 1;
    }

    /* 计算偏差 */
    error = position / 100;

    /* 计算微分 */
    if (was_lost)
    {
        derivative = 0;
        was_lost = 0;
    }
    else
    {
        derivative = error - last_error;
    }

    /* 限制微分突变 */
    if (derivative > MAX_DERIVATIVE)
        derivative = MAX_DERIVATIVE;

    if (derivative < -MAX_DERIVATIVE)
        derivative = -MAX_DERIVATIVE;

    /*
       PD控制

       黑线偏左：
       correction为负
       左轮减速，右轮加速

       黑线偏右：
       correction为正
       左轮加速，右轮减速
    */
    correction = KP * error + KD * derivative;

    /* 限制转向力度 */
    if (correction > MAX_CORRECTION)
        correction = MAX_CORRECTION;

    if (correction < -MAX_CORRECTION)
        correction = -MAX_CORRECTION;

    /* 计算左右轮速度 */
    left_speed = BASE_SPEED + correction;
    right_speed = BASE_SPEED - correction;

    /* 限制速度 */
    left_speed = limit_speed(left_speed);
    right_speed = limit_speed(right_speed);

    /* 输出电机 */
    motor_run(left_speed, right_speed);

    /* 保存误差 */
    last_error = error;
}