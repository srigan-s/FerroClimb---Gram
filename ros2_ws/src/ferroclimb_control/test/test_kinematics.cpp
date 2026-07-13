#include <gtest/gtest.h>
#include "ferroclimb_control/kinematics.hpp"
using namespace ferroclimb_control;
TEST(Kinematics, ReachableRoundTrip){Eigen::Vector3d p=forwardKinematics({.1,.8,-.6});auto q=solveLegIK(p);ASSERT_TRUE(q);EXPECT_LT((forwardKinematics(*q)-p).norm(),1e-8);}
TEST(Kinematics, Unreachable){EXPECT_FALSE(solveLegIK({2.0,0.0,0.0}));}
TEST(Kinematics, Invalid){EXPECT_FALSE(solveLegIK({NAN,0.0,0.0}));}
TEST(Kinematics, Boundary){auto q=solveLegIK({0.43,0.0,0.0});ASSERT_TRUE(q);EXPECT_NEAR(q->tibia_pitch,0.0,1e-7);}
