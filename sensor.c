#include <REG52.H>
#include "sensor.h"

/* 六路灰度传感器引脚 */
sbit S0 = P2^0;
sbit S1 = P2^1;
sbit S2 = P2^2;
sbit S3 = P2^3;
sbit S4 = P2^4;
sbit S5 = P2^5;

/* 传感器初始化 */
void sensor_init(void)
{
    P2 |= 0x3F;
}

/* 读取六路灰度传感器 */
unsigned char sensor_read(void)
{
    unsigned char value = 0;

    if(S0) value |= 0x01;
    if(S1) value |= 0x02;
    if(S2) value |= 0x04;
    if(S3) value |= 0x08;
    if(S4) value |= 0x10;
    if(S5) value |= 0x20;

    return value;
}