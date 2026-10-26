// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <ros_gz_bridge/convert/ros_gz_interfaces.hpp>
#include <ignition/msgs/param.pb.h>

TEST(ContactBridge, InstalledConverterPreservesFlatTypesAndSimulationStamp)
{
  ignition::msgs::Param native;
  native.mutable_header()->mutable_stamp()->set_sec(12);
  native.mutable_header()->mutable_stamp()->set_nsec(345000000);
  auto & fields = *native.mutable_params();
  fields["ready"].set_type(ignition::msgs::Any::BOOLEAN); fields["ready"].set_bool_value(false);
  fields["episodes"].set_type(ignition::msgs::Any::INT32); fields["episodes"].set_int_value(0);
  fields["contact_seconds"].set_type(ignition::msgs::Any::DOUBLE); fields["contact_seconds"].set_double_value(.003);
  fields["run_id"].set_type(ignition::msgs::Any::STRING); fields["run_id"].set_string_value("native-run");
  ros_gz_interfaces::msg::ParamVec ros;
  ros_gz_bridge::convert_gz_to_ros(native, ros);
  EXPECT_EQ(ros.header.stamp.sec, 12); EXPECT_EQ(ros.header.stamp.nanosec, 345000000u);
  ASSERT_EQ(ros.params.size(), 4u);
  for (const auto & parameter : ros.params) {
    const auto & p = parameter.value;
    if (parameter.name == "ready") {
      EXPECT_EQ(p.type, rcl_interfaces::msg::ParameterType::PARAMETER_BOOL); EXPECT_FALSE(p.bool_value);
    } else if (parameter.name == "episodes") {
      EXPECT_EQ(p.type, rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER); EXPECT_EQ(p.integer_value, 0);
    } else if (parameter.name == "contact_seconds") {
      EXPECT_EQ(p.type, rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE); EXPECT_DOUBLE_EQ(p.double_value, .003);
    } else {
      EXPECT_EQ(parameter.name, "run_id");
      EXPECT_EQ(p.type, rcl_interfaces::msg::ParameterType::PARAMETER_STRING); EXPECT_EQ(p.string_value, "native-run");
    }
  }
}
