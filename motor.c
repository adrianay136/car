#include <REG52.H>
#include "motor.h"
#include "timer.h"

sbit AIN1 = P1^0;
sbit AIN2 = P1^1;
sbit BIN1 = P1^2;
sbit BIN2 = P1^3;
sbit STBY = P1^6;

#define MAX_SPEED 90

void motor_init(void)
{
    STBY = 0;

    AIN1 = 0;
    AIN2 = 0;
    BIN1 = 0;
    BIN2 = 0;

    pwm_set_duty(0, 0);

    STBY = 1;
}

void motor_left(int speed)
{
    if (speed > MAX_SPEED) speed = MAX_SPEED;
    if (speed < 0) speed = 0;

    if (speed == 0)
    {
        AIN1 = 0;
        AIN2 = 0;
    }
    else
    {
        AIN1 = 1;
        AIN2 = 0;
    }

    pwm_set_duty((unsigned char)speed,
                 pwm_get_right());
}

void motor_right(int speed)
{
    if (speed > MAX_SPEED) speed = MAX_SPEED;
    if (speed < 0) speed = 0;

    if (speed == 0)
    {
        BIN1 = 0;
        BIN2 = 0;
    }
    else
    {
        BIN1 = 1;
        BIN2 = 0;
    }

    pwm_set_duty(pwm_get_left(),
                 (unsigned char)speed);
}

void motor_run(int left, int right)
{
    motor_left(left);
    motor_right(right);
}

void motor_stop(void)
{
    pwm_set_duty(0, 0);

    AIN1 = 0;
    AIN2 = 0;
    BIN1 = 0;
    BIN2 = 0;
}
