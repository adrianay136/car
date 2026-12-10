#include <REG52.H>
#include "key.h"

sbit KEY_START = P3^2;

void key_init(void)
{
    KEY_START = 1;
}

void delay_key(unsigned int ms)
{
    unsigned int i, j;

    for (i = 0; i < ms; i++)
        for (j = 0; j < 110; j++);
}

/* 按下一次返回1 */
bit key_pressed(void)
{
    if (KEY_START == 0)
    {
        delay_key(20);

        if (KEY_START == 0)
        {
            while (KEY_START == 0);

            delay_key(20);

            return 1;
        }
    }

    return 0;
}
