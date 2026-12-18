//#include <REG52.H>
//#include "sensor.h"

///*
// * 黑线电平设置：
// * 0：黑线时 OUT 为低电平
// * 1：黑线时 OUT 为高电平
// *
// * 当前先按 0 测试。
// */
//#define BLACK_LEVEL 0

///* 六路灰度传感器引脚 */
//sbit S0 = P2^0;
//sbit S1 = P2^1;
//sbit S2 = P2^2;
//sbit S3 = P2^3;
//sbit S4 = P2^4;
//sbit S5 = P2^5;

///* 传感器初始化 */
//void sensor_init(void)
//{
//    /* P2.0 ~ P2.5 置高，作为输入 */
//    P2 |= 0x3F;
//}

///*
// * 读取六路传感器
// *
// * 统一规定：
// * bit5 = 最左侧 P2.5
// * bit4 = P2.4
// * bit3 = P2.3
// * bit2 = P2.2
// * bit1 = P2.1
// * bit0 = 最右侧 P2.0
// *
// * 检测到黑线时，对应位置为 1。
// */
//unsigned char sensor_read(void)
//{
//    unsigned char value = 0;

//    if (S5 == BLACK_LEVEL) value |= 0x20;
//    if (S4 == BLACK_LEVEL) value |= 0x10;
//    if (S3 == BLACK_LEVEL) value |= 0x08;
//    if (S2 == BLACK_LEVEL) value |= 0x04;
//    if (S1 == BLACK_LEVEL) value |= 0x02;
//    if (S0 == BLACK_LEVEL) value |= 0x01;

//    return value;
//}

///*
// * 计算黑线位置
// *
// * 左侧为负数，右侧为正数。
// *
// * P2.5 = -500
// * P2.4 = -300
// * P2.3 = -100
// * P2.2 = +100
// * P2.1 = +300
// * P2.0 = +500
// *
// * 多个传感器检测到黑线时取平均值。
// *
// * 返回：
// * 1：检测到了黑线
// * 0：没有检测到黑线
// */
//bit sensor_position(unsigned char sensor_value, int *position)
//{
//    int sum = 0;
//    unsigned char count = 0;

//    if (sensor_value & 0x20)
//    {
//        sum -= 500;
//        count++;
//    }

//    if (sensor_value & 0x10)
//    {
//        sum -= 300;
//        count++;
//    }

//    if (sensor_value & 0x08)
//    {
//        sum -= 100;
//        count++;
//    }

//    if (sensor_value & 0x04)
//    {
//        sum += 100;
//        count++;
//    }

//    if (sensor_value & 0x02)
//    {
//        sum += 300;
//        count++;
//    }

//    if (sensor_value & 0x01)
//    {
//        sum += 500;
//        count++;
//    }

//    if (count == 0)
//    {
//        *position = 0;
//        return 0;
//    }

//    *position = sum / count;

//    return 1;
//}

#include <REG52.H>
#include "sensor.h"

/* 黑线电平：已经确认正确 */
#define BLACK_LEVEL 0

/* 六路传感器 */
sbit S0 = P2^0;
sbit S1 = P2^1;
sbit S2 = P2^2;
sbit S3 = P2^3;
sbit S4 = P2^4;
sbit S5 = P2^5;

/*
 * 每一路保存最近三次采样
 * bit0：最新采样
 * bit1：上一次采样
 * bit2：上上次采样
 */
static unsigned char history[6];

/* 初始化 */
void sensor_init(void)
{
    unsigned char i;

    P2 |= 0x3F;

    for (i = 0; i < 6; i++)
    {
        history[i] = 0;
    }
}

/* 判断三次采样是否至少两次为黑线 */
unsigned char majority_filter(unsigned char h)
{
    if (((h & 0x03) == 0x03) ||
        ((h & 0x05) == 0x05) ||
        ((h & 0x06) == 0x06))
    {
        return 1;
    }

    return 0;
}

/* 读取六路传感器并进行滤波 */
unsigned char sensor_read(void)
{
    unsigned char raw;
    unsigned char value = 0;
    unsigned char i;

    raw = 0;

    /* 统一转换：检测到黑线记为1 */
    if (S0 == BLACK_LEVEL) raw |= 0x01;
    if (S1 == BLACK_LEVEL) raw |= 0x02;
    if (S2 == BLACK_LEVEL) raw |= 0x04;
    if (S3 == BLACK_LEVEL) raw |= 0x08;
    if (S4 == BLACK_LEVEL) raw |= 0x10;
    if (S5 == BLACK_LEVEL) raw |= 0x20;

    /* 每一路独立更新历史记录 */
    for (i = 0; i < 6; i++)
    {
        history[i] <<= 1;

        if (raw & (1 << i))
            history[i] |= 0x01;

        history[i] &= 0x07;

        /* 多数表决 */
        if (majority_filter(history[i]))
            value |= (1 << i);
    }

    return value;
}

/*
 * 位置计算
 * 最左P2.5 = -500
 * 最右P2.0 = +500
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