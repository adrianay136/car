
#include "control.h"
#include "motor.h"

/* 电机测试速度：PWM 25 / 90 */
#define TEST_SPEED 25

void control_init(void)
{
    motor_stop();
}

void control_run(void)
{
    /* 左右轮使用完全相同的正向速度 */
    motor_run(TEST_SPEED, TEST_SPEED);
}