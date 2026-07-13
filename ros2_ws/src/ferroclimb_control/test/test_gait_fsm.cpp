#include <gtest/gtest.h>
#include "ferroclimb_control/gait_fsm.hpp"
using namespace ferroclimb_control;
TEST(GaitFsm, RefusesUnsafeAdvance){TransitionFsm f;EXPECT_FALSE(f.update({2,false,false,false,.1}));EXPECT_EQ(f.stage(),TransitionStage::APPROACH_WALL);}
TEST(GaitFsm, AdvancesAndVerifies){TransitionFsm f;GuardInput g{4,true,true,false,.1};EXPECT_TRUE(f.update(g));EXPECT_EQ(f.stage(),TransitionStage::ALIGN_BODY);}
TEST(GaitFsm, FaultFails){TransitionFsm f;EXPECT_FALSE(f.update({4,true,true,true,.1}));EXPECT_EQ(f.stage(),TransitionStage::FAILED);}
