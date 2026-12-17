#include <REG52.H>
#include "sensor.h"

/*
 * 黑线电平设置：
 * 0：黑线时 OUT 为低电平
 * 1：黑线时 OUT 为高电平
 *
 * 当前先按 0 测试。
 */
#define BLACK_LEVEL 0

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
    /* P2.0 ~ P2.5 置高，作为输入 */
    P2 |= 0x3F;
}

/*
 * 读取六路传感器
 *
 * 统一规定：
 * bit5 = 最左侧 P2.5
 * bit4 = P2.4
 * bit3 = P2.3
 * bit2 = P2.2
 * bit1 = P2.1
 * bit0 = 最右侧 P2.0
 *
 * 检测到黑线时，对应位置为 1。
 */
unsigned char sensor_read(void)
{
    unsigned char value = 0;

    if (S5 == BLACK_LEVEL) value |= 0x20;
    if (S4 == BLACK_LEVEL) value |= 0x10;
    if (S3 == BLACK_LEVEL) value |= 0x08;
    if (S2 == BLACK_LEVEL) value |= 0x04;
    if (S1 == BLACK_LEVEL) value |= 0x02;
    if (S0 == BLACK_LEVEL) value |= 0x01;

    return value;
}

/*
 * 计算黑线位置
 *
 * 左侧为负数，右侧为正数。
 *
 * P2.5 = -500
 * P2.4 = -300
 * P2.3 = -100
 * P2.2 = +100
 * P2.1 = +300
 * P2.0 = +500
 *
 * 多个传感器检测到黑线时取平均值。
 *
 * 返回：
 * 1：检测到了黑线
 * 0：没有检测到黑线
 */
bit sensor_position(unsigned char sensor_value, int *position)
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
    {
        *position = 0;
        return 0;
    }

    *position = sum / count;

    return 1;
}