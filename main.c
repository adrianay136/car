#include <REG52.H>
#include "motor.h"
#include "sensor.h"
#include "timer.h"
#include "control.h"
#include "key.h"

volatile bit running = 0;

void delay_ms(unsigned int ms)
{
    unsigned int i, j;

    for (i = 0; i < ms; i++)
        for (j = 0; j < 110; j++);
}

void main(void)
{
    motor_init();
    sensor_init();
    timer0_init();
    control_init();
    key_init();

    while (1)
    {
        if (key_pressed())
        {
            running = !running;

            if (running)
                control_init();
            else
                motor_stop();
        }

        if (running)
            control_run();
        else
            motor_stop();

        delay_ms(5);
    }
}
