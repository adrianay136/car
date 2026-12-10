#include <REG52.H>
#include "timer.h"

sbit PWMA = P1^4;
sbit PWMB = P1^5;

#define T0_RELOAD_H 0xFF
#define T0_RELOAD_L 0xA4

#define PWM_STEPS 100

volatile unsigned char pwm_tick = 0;
volatile unsigned char left_duty = 0;
volatile unsigned char right_duty = 0;

void pwm_set_duty(unsigned char left,
                  unsigned char right)
{
    if (left > 100) left = 100;
    if (right > 100) right = 100;

    left_duty = left;
    right_duty = right;
}

unsigned char pwm_get_left(void)
{
    return left_duty;
}

unsigned char pwm_get_right(void)
{
    return right_duty;
}

void timer0_init(void)
{
    TMOD &= 0xF0;
    TMOD |= 0x01;

    TH0 = T0_RELOAD_H;
    TL0 = T0_RELOAD_L;

    ET0 = 1;
    EA = 1;
    TR0 = 1;
}

void timer0_isr(void) interrupt 1
{
    TH0 = T0_RELOAD_H;
    TL0 = T0_RELOAD_L;

    pwm_tick++;

    if (pwm_tick >= PWM_STEPS)
        pwm_tick = 0;

    PWMA = (pwm_tick < left_duty);
    PWMB = (pwm_tick < right_duty);
}