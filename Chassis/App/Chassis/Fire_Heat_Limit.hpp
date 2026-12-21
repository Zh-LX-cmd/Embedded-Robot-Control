#ifndef SENTRY_CHASSIS_FIRE_HEAT_LIMIT_HPP
#define SENTRY_CHASSIS_FIRE_HEAT_LIMIT_HPP

#include <cstdint>

namespace Chassis_Ctrl_n
{
    struct FireHeatLimitInput_t
    {
        bool referee_online;
        uint8_t game_progress;
        uint16_t current_heat;
        uint16_t heat_limit;
        uint16_t cooling_value;
        uint16_t cooling_buff;
    };

    class FireHeatLimit_c
    {
    public:
        bool Update(const FireHeatLimitInput_t &input)
        {
            const bool valid_stage = input.game_progress >= 1U && input.game_progress <= 4U;
            if (!input.referee_online ||
                !valid_stage ||
                input.heat_limit == 0U)
            {
                can_fire_ = true;
                return can_fire_;
            }

            const uint16_t effective_heat_limit = input.heat_limit > kHeatSafetyMargin
                                                      ? input.heat_limit - kHeatSafetyMargin
                                                      : 0U;
            if (input.current_heat >= effective_heat_limit)
            {
                can_fire_ = false;
                return can_fire_;
            }

            const float heat_left = static_cast<float>(effective_heat_limit - input.current_heat);
            const float cooling_rate = static_cast<float>(input.cooling_value) +
                                       static_cast<float>(input.cooling_buff);
            const float net_heat_rate = kShootFrequencyHz * kHeatPerBullet - cooling_rate;

            if (net_heat_rate <= 0.0f)
            {
                can_fire_ = true;
                return can_fire_;
            }

            const float shoot_time_left = heat_left / net_heat_rate;
            if (can_fire_)
            {
                if (shoot_time_left <= kEnterLimitTimeS)
                {
                    can_fire_ = false;
                }
            }
            else if (shoot_time_left > kExitLimitTimeS)
            {
                can_fire_ = true;
            }
            return can_fire_;
        }

    private:
        static constexpr float kShootFrequencyHz = 15.0f;
        static constexpr float kHeatPerBullet = 10.0f;
        static constexpr float kEnterLimitTimeS = 0.5f;
        static constexpr float kExitLimitTimeS = 0.8f;
        static constexpr uint16_t kHeatSafetyMargin = 20U;

        bool can_fire_ = true;
    };
}

#endif // SENTRY_CHASSIS_FIRE_HEAT_LIMIT_HPP
