#include "control.h"
#include "sensor.h"
#include "motor.h"

#define BASE_SPEED 48
#define MAX_SPEED 90

#define KP 7
#define KD 12

int last_position = 0;
int last_error = 0;

void control_init(void)
{
    last_position = 0;
    last_error = 0;
}

int limit_speed(int speed)
{
    if (speed > MAX_SPEED)
        speed = MAX_SPEED;

    if (speed < 0)
        speed = 0;

    return speed;
}

void control_run(void)
{
    /* 所有局部变量放在函数开头 */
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
        if (last_position < 0)
            motor_run(18, 55);

        else if (last_position > 0)
            motor_run(55, 18);

        else
            motor_stop();

        return;
    }

    last_position = position;

    /* 计算误差 */
    error = position / 100;

    /* 计算误差变化 */
    derivative = error - last_error;

    /* PD控制 */
    correction = KP * error + KD * derivative;

    /* 计算左右电机速度 */
    left_speed = BASE_SPEED + correction;
    right_speed = BASE_SPEED - correction;

    left_speed = limit_speed(left_speed);
    right_speed = limit_speed(right_speed);

    motor_run(left_speed, right_speed);

    last_error = error;
}