#include <cassert>

#include "Fire_Heat_Limit.hpp"

using Chassis_Ctrl_n::FireHeatLimitInput_t;
using Chassis_Ctrl_n::FireHeatLimit_c;

static void TestBlocksAtEnterBoundary()
{
    FireHeatLimit_c limiter;
    const FireHeatLimitInput_t input{
        .referee_online = true,
        .game_progress = 4U,
        .current_heat = 100U,
        .heat_limit = 200U,
        .cooling_value = 50U,
        .cooling_buff = 0U,
    };

    assert(!limiter.Update(input));
}

static FireHeatLimitInput_t MakeValidInput()
{
    return FireHeatLimitInput_t{
        .referee_online = true,
        .game_progress = 4U,
        .current_heat = 0U,
        .heat_limit = 200U,
        .cooling_value = 50U,
        .cooling_buff = 0U,
    };
}

static void TestUsesTwoSecondExitHysteresis()
{
    FireHeatLimit_c limiter;
    auto input = MakeValidInput();
    input.current_heat = 100U;
    assert(!limiter.Update(input));

    input.current_heat = 0U;
    assert(!limiter.Update(input));

    input.cooling_value = 51U;
    assert(limiter.Update(input));
}

static void TestBlocksWhenHeatReachesOrExceedsLimit()
{
    FireHeatLimit_c limiter;
    auto input = MakeValidInput();
    input.current_heat = 200U;
    assert(!limiter.Update(input));

    input.current_heat = 201U;
    assert(!limiter.Update(input));
}

static void TestReservesTwoBulletsBelowRefereeHeatLimit()
{
    FireHeatLimit_c limiter;
    auto input = MakeValidInput();
    input.current_heat = 180U;
    input.cooling_value = 150U;
    assert(!limiter.Update(input));

    input.current_heat = 179U;
    assert(limiter.Update(input));
}

static void TestAllowsFireWhenCoolingOffsetsHeating()
{
    FireHeatLimit_c limiter;
    auto input = MakeValidInput();
    input.current_heat = 199U;
    input.cooling_value = 150U;
    assert(limiter.Update(input));
}

static void TestUnavailableRefereeDataResetsToAllowFire()
{
    FireHeatLimit_c limiter;
    auto input = MakeValidInput();
    input.current_heat = 100U;
    assert(!limiter.Update(input));

    input.referee_online = false;
    assert(limiter.Update(input));

    input.referee_online = true;
    input.game_progress = 0U;
    assert(limiter.Update(input));

    input.game_progress = 4U;
    input.heat_limit = 0U;
    assert(limiter.Update(input));
}

int main()
{
    TestBlocksAtEnterBoundary();
    TestUsesTwoSecondExitHysteresis();
    TestBlocksWhenHeatReachesOrExceedsLimit();
    TestReservesTwoBulletsBelowRefereeHeatLimit();
    TestAllowsFireWhenCoolingOffsetsHeating();
    TestUnavailableRefereeDataResetsToAllowFire();
    return 0;
}
