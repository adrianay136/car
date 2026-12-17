#include "control.h"
#include "sensor.h"
#include "motor.h"

#define BASE_SPEED 15
#define MAX_SPEED 55

#define KP 7
#define KD 1

#define MAX_CORRECTION 35
#define MAX_DERIVATIVE 3

/* 丢线搜索参数 */
#define SEARCH_INNER 12
#define SEARCH_OUTER 35

/* 连续丢线确认次数 */
#define LOST_CONFIRM_COUNT 3

/* 上一次误差 */
static int last_error = 0;

/* 最近一次明显偏向的方向
 * -1：左侧
 *  1：右侧
 *  0：尚未确定
 */
static int last_turn_direction = 0;

/* 丢线计数 */
static unsigned char lost_count = 0;

/* 是否经历过丢线 */
static unsigned char was_lost = 0;


/* 初始化 */
void control_init(void)
{
    last_error = 0;
    last_turn_direction = 0;
    lost_count = 0;
    was_lost = 0;
}


/* 速度限制 */
int limit_speed(int speed)
{
    if (speed > MAX_SPEED)
        speed = MAX_SPEED;

    if (speed < 0)
        speed = 0;

    return speed;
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

    /* 读取传感器 */
    sensor_value = sensor_read();

    /* 判断是否检测到黑线 */
    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count < LOST_CONFIRM_COUNT)
            lost_count++;

        /* 连续丢线达到阈值才开始搜索 */
        if (lost_count >= LOST_CONFIRM_COUNT)
        {
            was_lost = 1;

            if (last_turn_direction < 0)
            {
                /* 上次偏左，继续向左寻找 */
                motor_run(SEARCH_INNER, SEARCH_OUTER);
            }
            else if (last_turn_direction > 0)
            {
                /* 上次偏右，继续向右寻找 */
                motor_run(SEARCH_OUTER, SEARCH_INNER);
            }
            else
            {
                motor_stop();
            }
        }

        return;
    }

    /* 如果刚刚经历过丢线，恢复时不使用微分项 */
    if (lost_count > 0)
        was_lost = 1;

    lost_count = 0;

    /* 更新最近一次明显偏向的方向 */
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

    /* 微分控制 */
    if (was_lost)
    {
        derivative = 0;
        was_lost = 0;
    }
    else
    {
        derivative = error - last_error;
    }

    /* 限制微分变化 */
    if (derivative > MAX_DERIVATIVE)
        derivative = MAX_DERIVATIVE;

    if (derivative < -MAX_DERIVATIVE)
        derivative = -MAX_DERIVATIVE;

    /* PD 修正 */
    /* 左右转弯分别使用不同力度 */
		if (error < 0)
		{
				/* 黑线偏左：增强左转力度 */
				correction = 9 * error + KD * derivative;
		}
		else
		{
				/* 黑线偏右：保持原来的右转力度 */
				correction = 7 * error + KD * derivative;
		}

    /* 限制最大修正力度 */
    if (correction > MAX_CORRECTION)
        correction = MAX_CORRECTION;

    if (correction < -MAX_CORRECTION)
        correction = -MAX_CORRECTION;

    /* 左右轮差速 */
    left_speed = BASE_SPEED + correction;
    right_speed = BASE_SPEED - correction;

    /* 限制电机速度 */
    left_speed = limit_speed(left_speed);
    right_speed = limit_speed(right_speed);

    /* 输出电机控制 */
    motor_run(left_speed, right_speed);

    /* 保存误差 */
    last_error = error;
}