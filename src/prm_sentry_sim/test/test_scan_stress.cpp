// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "prm_sentry_sim/scan_stress.hpp"
using prm_sentry_sim::ScanStress;
TEST(ScanStress, IdentityPreservesStampsFramesAndNonreturns)
{
  sensor_msgs::msg::LaserScan input;
  input.header.frame_id="scanner"; input.header.stamp.sec=12;
  input.range_min=.1;input.range_max=12;input.angle_increment=.01;
  input.ranges={1,2,INFINITY,NAN};
  ScanStress stress(1,0,0); auto out=stress.apply(input);ASSERT_TRUE(out);
  EXPECT_EQ(out->header,input.header);EXPECT_EQ(out->angle_increment,input.angle_increment);
  EXPECT_EQ(out->ranges[0],1);EXPECT_TRUE(std::isinf(out->ranges[2]));EXPECT_TRUE(std::isnan(out->ranges[3]));
}
TEST(ScanStress, RepeatedSeedsAndInputStreamsMatchButNoiseIsNotZero)
{
  sensor_msgs::msg::LaserScan input;input.range_min=.1;input.range_max=12;input.ranges=std::vector<float>(32,1);
  ScanStress a(17,.03,.15),b(17,.03,.15);
  bool noisy=false,dropped=false;
  for(int n=0;n<100;++n){
    auto x=a.apply(input),y=b.apply(input);ASSERT_EQ(bool(x),bool(y));
    if(x){EXPECT_EQ(x->ranges,y->ranges);noisy=noisy||x->ranges[0]!=1;for(auto r:x->ranges){EXPECT_GE(r,.1f);EXPECT_LE(r,12.f);}}
    else {dropped=true;}
  }
  EXPECT_TRUE(noisy);EXPECT_TRUE(dropped);
  EXPECT_THROW(ScanStress(0,NAN,0),std::invalid_argument);
  EXPECT_THROW(ScanStress(0,0,1),std::invalid_argument);
}
