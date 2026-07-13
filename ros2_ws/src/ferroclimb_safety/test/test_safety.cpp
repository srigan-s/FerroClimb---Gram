#include <gtest/gtest.h>
#include "ferroclimb_safety/safety_logic.hpp"
using namespace ferroclimb_safety;
TEST(Safety,Nominal){EXPECT_EQ(evaluate({}).level,Level::NOMINAL);}
TEST(Safety,Caution){Inputs i;i.max_utilization=.85;EXPECT_EQ(evaluate(i).level,Level::CAUTION);}
TEST(Safety,Recovery){Inputs i;i.slip=true;EXPECT_EQ(evaluate(i).level,Level::RECOVERY);}
TEST(Safety,Hold){Inputs i;i.reliable_feet=2;EXPECT_EQ(evaluate(i).level,Level::HOLD);}
TEST(Safety,Emergency){Inputs i;i.sensor_age=.6;EXPECT_EQ(evaluate(i).level,Level::EMERGENCY_STOP);}
