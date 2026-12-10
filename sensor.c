
#include <REG52.H>
#include "sensor.h"

/* 六路传感器引脚 */
sbit S0 = P2^0;
sbit S1 = P2^1;
sbit S2 = P2^2;
sbit S3 = P2^3;
sbit S4 = P2^4;
sbit S5 = P2^5;

/* 传感器初始化 */
void sensor_init(void)
{
    P2 = 0xFF;
}

/* 读取传感器 */
unsigned char sensor_read(void)
{
    unsigned char sensor_value = 0;

    if (S0 == 0) sensor_value |= 0x20;
    if (S1 == 0) sensor_value |= 0x10;
    if (S2 == 0) sensor_value |= 0x08;
    if (S3 == 0) sensor_value |= 0x04;
    if (S4 == 0) sensor_value |= 0x02;
    if (S5 == 0) sensor_value |= 0x01;

    return sensor_value;
}

/* 计算黑线位置 */
bit sensor_position(unsigned char sensor_value,
                    int *position)
{
    int sum = 0;
    unsigned char count = 0;

    if (sensor_value & 0x20)
    {
        sum -= 500;
        count++;
    }

    if (sensor_value & 0x10)
    {
        sum -= 300;
        count++;
    }

    if (sensor_value & 0x08)
    {
        sum -= 100;
        count++;
    }

    if (sensor_value & 0x04)
    {
        sum += 100;
        count++;
    }

    if (sensor_value & 0x02)
    {
        sum += 300;
        count++;
    }

    if (sensor_value & 0x01)
    {
        sum += 500;
        count++;
    }

    if (count == 0)
        return 0;

    *position = sum / count;

    return 1;
}