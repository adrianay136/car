
#include "control.h"
#include "sensor.h"
#include "motor.h"

/* 基础速度 */
#define BASE_SPEED 18
#define MAX_SPEED 55

/* PD 参数：先降低微分力度，减少左右抖动 */
#define KP 6
#define KD 4

/* 丢线搜索速度 */
#define SEARCH_INNER 12
#define SEARCH_OUTER 35

int last_position = 0;
int last_error = 0;

/* 初始化 */
void control_init(void)
{
    last_position = 0;
    last_error = 0;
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

    sensor_value = sensor_read();

    /* 丢线处理 */
    if (!sensor_position(sensor_value, &position))
    {
        if (last_position < 0)
        {
            /* 黑线在左侧，向左寻找 */
            motor_run(SEARCH_INNER, SEARCH_OUTER);
        }
        else if (last_position > 0)
        {
            /* 黑线在右侧，向右寻找 */
            motor_run(SEARCH_OUTER, SEARCH_INNER);
        }
        else
        {
            motor_stop();
        }

        return;
    }

    /* 记录当前位置 */
    last_position = position;

    /* 计算偏差 */
    error = position / 100;

    /* PD 控制 */
    derivative = error - last_error;

    correction = KP * error + KD * derivative;

    /* 左右轮差速 */
    left_speed = BASE_SPEED + correction;
    right_speed = BASE_SPEED - correction;

    /* 限制速度 */
    left_speed = limit_speed(left_speed);
    right_speed = limit_speed(right_speed);

    /* 输出电机控制 */
    motor_run(left_speed, right_speed);

    /* 保存误差 */
    last_error = error;
}