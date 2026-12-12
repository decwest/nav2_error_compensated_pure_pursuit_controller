// Copyright (c) 2026 Fumiya Ohnishi
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "nav2_error_compensated_pure_pursuit_controller/dynamic_window_pure_pursuit_functions.hpp"
#include "gtest/gtest.h"

namespace dwpp = nav2_error_compensated_pure_pursuit_controller::dynamic_window_pure_pursuit;

TEST(DynamicWindow, RegulationRespectsReachableMinimum)
{
  geometry_msgs::msg::Twist speed;
  speed.linear.x = 0.5;
  speed.angular.z = -0.25;
  auto bounds = dwpp::computeDynamicWindow(
    speed, 0.5, 0.0, 1.0, -1.0, 0.5, -0.5, 1.5, -1.5, 0.125);
  EXPECT_EQ(bounds.min_linear_vel, 0.4375);
  EXPECT_EQ(bounds.max_linear_vel, 0.5);
  EXPECT_EQ(bounds.min_angular_vel, -0.4375);
  EXPECT_EQ(bounds.max_angular_vel, -0.0625);

  dwpp::applyRegulationToDynamicWindow(0.125, bounds);
  EXPECT_EQ(bounds.min_linear_vel, 0.4375);
  EXPECT_EQ(bounds.max_linear_vel, 0.4375);
}

TEST(DynamicWindow, AngularLimitReducesSpeedForBothCurvatureSigns)
{
  const geometry_msgs::msg::Twist stopped;
  for (double curvature : {-8.0, 8.0}) {
    const auto [linear, angular] = dwpp::computeDynamicWindowVelocities(
      stopped, 0.5, 0.0, 1.0, -1.0, 0.5, -0.5, 1.5, -1.5, 0.5, curvature, 1.0, 0.125);
    EXPECT_EQ(linear, 0.0234375);
    EXPECT_EQ(angular, curvature < 0.0 ? -0.1875 : 0.1875);
  }
}
