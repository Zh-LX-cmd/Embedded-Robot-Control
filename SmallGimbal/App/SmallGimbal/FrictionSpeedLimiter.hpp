#ifndef FRICTION_SPEED_LIMITER_HPP
#define FRICTION_SPEED_LIMITER_HPP

#include <cstdint>

class FrictionSpeedLimiter_c
{
public:
    constexpr bool Update(uint16_t allowance_17mm,
                          float initial_speed,
                          int16_t &friction_rpm)
    {
        if (!allowance_initialized_)
        {
            last_allowance_17mm_ = allowance_17mm;
            allowance_initialized_ = true;
            return false;
        }

        const bool bullet_fired = allowance_17mm < last_allowance_17mm_;
        last_allowance_17mm_ = allowance_17mm;

        if (!bullet_fired)
        {
            return false;
        }

        if (initial_speed < IGNORE_BULLET_SPEED)
        {
            return true;
        }

        int32_t adjusted_rpm = friction_rpm;

        if (initial_speed > AVERAGE_BULLET_SPEED + DIFF_BULLET_SPEED)
        {
            adjusted_rpm -= CHANGE_SHOOT_SPEED;
        }
        else if (initial_speed < AVERAGE_BULLET_SPEED - DIFF_BULLET_SPEED)
        {
            adjusted_rpm += CHANGE_SHOOT_SPEED;
        }
        else
        {
            return true;
        }

        if (adjusted_rpm < MIN_FRICTION_SPEED)
        {
            adjusted_rpm = MIN_FRICTION_SPEED;
        }
        else if (adjusted_rpm > MAX_FRICTION_SPEED)
        {
            adjusted_rpm = MAX_FRICTION_SPEED;
        }

        friction_rpm = static_cast<int16_t>(adjusted_rpm);

        return true;
    }

private:
    static constexpr float AVERAGE_BULLET_SPEED = 23.5f;       // 目标弹速，单位：m/s
    static constexpr float IGNORE_BULLET_SPEED = 20.0f;        // 异常低速弹忽略，单位：m/s
    static constexpr float DIFF_BULLET_SPEED = 0.5f;           // 允许误差，单位：m/s
    static constexpr int16_t CHANGE_SHOOT_SPEED = 15;          // 单次调整摩擦轮转速，单位：rpm
    static constexpr int16_t MIN_FRICTION_SPEED = 5500;        // 摩擦轮最低转速，单位：rpm
    static constexpr int16_t MAX_FRICTION_SPEED = 6200;        // 摩擦轮最高转速，单位：rpm

    uint16_t last_allowance_17mm_ = 0;
    bool allowance_initialized_ = false;
};

#endif
