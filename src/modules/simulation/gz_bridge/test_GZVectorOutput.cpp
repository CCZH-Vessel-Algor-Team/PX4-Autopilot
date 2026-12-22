// Copyright (c) 2026 PX4 Development Team. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause
#include "GZVectorOutput.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace
{
constexpr double angle = 28.0 * 3.14159265358979323846 / 180.0;

std::array<double, 3> command(double throttle, double steering, bool enabled = true)
{
	return gz_vector_output::convert(throttle, 80., 120., steering, 0., 1000., -angle, angle, 20., enabled);
}
}

TEST(GZVectorOutput, NeutralAndDisarmed)
{
	EXPECT_EQ(command(100., 500.), (std::array<double, 3> {0., 0., 0.}));
	EXPECT_EQ(command(120., 1000., false), (std::array<double, 3> {}));
}

TEST(GZVectorOutput, ForwardPowerAndSaturation)
{
	EXPECT_EQ(command(110., 500.), (std::array<double, 3> {10., 10., 0.}));
	EXPECT_EQ(command(120., 500.), (std::array<double, 3> {20., 20., 0.}));
	EXPECT_EQ(command(150., 500.), command(120., 500.));
	EXPECT_EQ(command(80., 500.), command(100., 500.));
	EXPECT_EQ(command(-100., 500.), command(100., 500.));
}

TEST(GZVectorOutput, CommonSteeringAndSaturation)
{
	EXPECT_DOUBLE_EQ(command(110., 0.)[2], -angle);
	EXPECT_DOUBLE_EQ(command(110., 1000.)[2], angle);
	EXPECT_DOUBLE_EQ(command(110., 1500.)[2], angle);
	EXPECT_DOUBLE_EQ(command(110., -500.)[2], -angle);
}

TEST(GZVectorOutput, InvalidTripletIsNeutral)
{
	for (const double bad : {
		     std::numeric_limits<double>::quiet_NaN(),
		     std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()
	     }) {
		EXPECT_EQ(command(bad, 500.), (std::array<double, 3> {}));
		EXPECT_EQ(command(120., bad), (std::array<double, 3> {}));
	}

	EXPECT_EQ(gz_vector_output::convert(120., 80., 80., 500., 0., 1000., -angle, angle, 20., true),
		  (std::array<double, 3> {}));
	EXPECT_EQ(gz_vector_output::convert(120., 80., 120., 500., 1000., 0., -angle, angle, 20., true),
		  (std::array<double, 3> {}));
	EXPECT_EQ(gz_vector_output::convert(120., 80., 120., 500., 0., 1000., -angle, angle, 21., true),
		  (std::array<double, 3> {}));
	EXPECT_EQ(gz_vector_output::convert(120., 80., 120., 500., 0., 1000., -1., 1., 20., true),
		  (std::array<double, 3> {}));
}
