#include <REG52.H>

#include "motor.h"
#include "sensor.h"
#include "timer.h"
#include "control.h"


void delay_ms(unsigned int ms)
{
    unsigned int i, j;

    for (i = 0; i < ms; i++)
        for (j = 0; j < 110; j++);
}


/* 保留原工程 INT0 中断向量 */
void int0_isr(void) interrupt 0
{
}


void main(void)
{
    motor_init();
    sensor_init();
    timer0_init();
    control_init();

    while (1)
    {
        control_run();

        delay_ms(3);
    }
}