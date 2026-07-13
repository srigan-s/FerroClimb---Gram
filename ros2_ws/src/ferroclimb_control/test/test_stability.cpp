#include <gtest/gtest.h>
#include "ferroclimb_control/stability.hpp"
using namespace ferroclimb_control;
static FootContact foot(const char*n,double x,double y,double z=0,double u=0){return {n,{x,y,z},true,true,false,u};}
TEST(Stability, StableTriangle){auto r=evaluateStability({foot("a",-.2,-.2),foot("b",.2,-.2),foot("c",0,.2)},{0,0,.2},{0,0,-9.81},{});EXPECT_TRUE(r.stable);EXPECT_GT(r.margin,.02);}
TEST(Stability, Outside){auto r=evaluateStability({foot("a",-.2,-.2),foot("b",.2,-.2),foot("c",0,.2)},{.4,0,.2},{0,0,-9.81},{});EXPECT_FALSE(r.stable);EXPECT_LT(r.margin,0);}
TEST(Stability, Collinear){auto r=evaluateStability({foot("a",-.2,0),foot("b",0,0),foot("c",.2,0)},{0,0,.2},{0,0,-9.81},{});EXPECT_FALSE(r.valid);}
TEST(Stability, TooFew){auto r=evaluateStability({foot("a",0,0),foot("b",1,0)},{0,0,.2},{0,0,-9.81},{});EXPECT_FALSE(r.valid);}
TEST(Stability, OverloadedExcluded){auto r=evaluateStability({foot("a",-.2,-.2),foot("b",.2,-.2),foot("c",0,.2,0,.95)},{0,0,.2},{0,0,-9.81},{});EXPECT_FALSE(r.valid);}
TEST(Stability, VerticalSurface){SurfaceFrame s; s.normal={-1,0,0};s.tangent_x={0,0,1};auto r=evaluateStability({foot("a",0,-.2,-.2),foot("b",0,.2,-.2),foot("c",0,0,.2)},{.2,0,0},{-9.81,0,0},s);EXPECT_TRUE(r.stable);}
TEST(Stability, Invalid){auto r=evaluateStability({}, {NAN,0,0},{0,0,-9.81},{});EXPECT_FALSE(r.valid);}
