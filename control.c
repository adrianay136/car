
#include "control.h"
#include "sensor.h"
#include "motor.h"

/* ===== 速度参数 ===== */

#define BASE_SPEED          17
#define CURVE_SPEED         15
#define SHARP_SPEED         12
#define EXTREME_SPEED       10

#define MAX_SPEED           55

/* ===== 比例转向参数 ===== */

#define KP                  5
#define MAX_CORRECTION      24

/* ===== 丢线搜索 ===== */

#define SEARCH_INNER        8
#define SEARCH_OUTER        22
#define LOST_CONFIRM_COUNT  2

/* ===== 速度恢复 ===== */

/* 每10个控制周期恢复1级速度 */
#define SPEED_RECOVER_COUNT 10

/* ===== 内部变量 ===== */

static int last_turn_direction = 0;
static int current_base_speed = BASE_SPEED;

static unsigned char lost_count = 0;
static unsigned char recover_count = 0;


/* ===== 限制速度 ===== */

static int limit_speed(int speed)
{
    if (speed > MAX_SPEED)
        speed = MAX_SPEED;

    if (speed < 0)
        speed = 0;

    return speed;
}


/* ===== 初始化 ===== */

void control_init(void)
{
    last_turn_direction = 0;
    current_base_speed = BASE_SPEED;

    lost_count = 0;
    recover_count = 0;
}


/* ===== 主控制函数 ===== */

void control_run(void)
{
    unsigned char sensor_value;

    int position;
    int abs_position;

    int correction;
    int target_speed;

    int left_speed;
    int right_speed;


    /* 读取传感器 */
    sensor_value = sensor_read();


    /* ===== 计算黑线位置 ===== */

    if (!sensor_position(sensor_value, &position))
    {
        if (lost_count < LOST_CONFIRM_COUNT)
            lost_count++;

        if (lost_count >= LOST_CONFIRM_COUNT)
        {
            recover_count = 0;

            /* 按最后一次方向搜索 */
            if (last_turn_direction < 0)
            {
                motor_run(
                    SEARCH_INNER,
                    SEARCH_OUTER
                );
            }
            else if (last_turn_direction > 0)
            {
                motor_run(
                    SEARCH_OUTER,
                    SEARCH_INNER
                );
            }
            else
            {
                motor_stop();
            }
        }

        return;
    }


    lost_count = 0;


    /* ===== 计算偏差绝对值 ===== */

    abs_position = position;

    if (abs_position < 0)
        abs_position = -abs_position;


    /* ===== 记录最后偏向方向 ===== */

    if (position <= -100)
        last_turn_direction = -1;

    else if (position >= 100)
        last_turn_direction = 1;


    /* ===== 自适应目标速度 ===== */

    target_speed = BASE_SPEED;

    if (abs_position >= 100)
        target_speed = CURVE_SPEED;

    if (abs_position >= 250)
        target_speed = SHARP_SPEED;

    if (abs_position >= 400)
        target_speed = EXTREME_SPEED;


    /* ===== 速度控制 ===== */

    /* 降速立即执行 */
    if (target_speed < current_base_speed)
    {
        current_base_speed = target_speed;
        recover_count = 0;
    }
    /* 加速缓慢恢复 */
    else if (target_speed > current_base_speed)
    {
        recover_count++;

        if (recover_count >= SPEED_RECOVER_COUNT)
        {
            current_base_speed++;

            if (current_base_speed > target_speed)
                current_base_speed = target_speed;

            recover_count = 0;
        }
    }
    else
    {
        recover_count = 0;
    }


    /* ===== 比例转向控制 ===== */

    correction = (position * KP) / 100;


    /* 限制最大转向修正 */
    if (correction > MAX_CORRECTION)
        correction = MAX_CORRECTION;

    if (correction < -MAX_CORRECTION)
        correction = -MAX_CORRECTION;


    /* ===== 左右轮速度 ===== */

    left_speed = current_base_speed + correction;
    right_speed = current_base_speed - correction;

    left_speed = limit_speed(left_speed);
    right_speed = limit_speed(right_speed);


    /* 输出电机 */
    motor_run(left_speed, right_speed);
}