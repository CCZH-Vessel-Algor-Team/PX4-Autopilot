// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "GZMagnetometer.hpp"

TEST(GZMagnetometer, TeslaFluToGaussFrd)
{
	const matrix::Vector3f converted = gzMagnetometerToFrdGauss(matrix::Vector3f(2e-5f, 3e-5f, -4e-5f), true);
	EXPECT_NEAR(converted(0), 0.2f, 1e-6f);
	EXPECT_NEAR(converted(1), -0.3f, 1e-6f);
	EXPECT_NEAR(converted(2), 0.4f, 1e-6f);
}

TEST(GZMagnetometer, LegacyConventionUnchanged)
{
	const matrix::Vector3f converted = gzMagnetometerToFrdGauss(matrix::Vector3f(0.1f, -0.2f, 0.4f), false);
	EXPECT_FLOAT_EQ(converted(0), 0.2f);
	EXPECT_FLOAT_EQ(converted(1), -0.1f);
	EXPECT_FLOAT_EQ(converted(2), 0.4f);
}

TEST(GZMagnetometer, EarthFieldIsPreservedAcrossRollPitchAndYaw)
{
	const matrix::Vector3f earth_enu_tesla(-3.4e-6f, 3.1e-5f, -4e-5f);

	for (float roll : {-0.2f, 0.f, 0.2f}) {
		for (float pitch : {-0.3f, 0.f, 0.3f}) {
			for (float yaw : {0.f, 1.5707963f, -1.5707963f, 3.1415926f}) {
				const matrix::Dcmf world_from_body(matrix::Eulerf(roll, pitch, yaw));
				const matrix::Vector3f sensor_flu = world_from_body.transpose() * earth_enu_tesla;
				const matrix::Vector3f px4_frd = gzMagnetometerToFrdGauss(sensor_flu, true);
				const matrix::Vector3f recovered_flu = 1e-4f * matrix::Vector3f(px4_frd(0), -px4_frd(1), -px4_frd(2));
				const matrix::Vector3f recovered_world = world_from_body * recovered_flu;

				for (int axis = 0; axis < 3; axis++) {
					EXPECT_NEAR(recovered_world(axis), earth_enu_tesla(axis), 1e-10f);
				}
			}
		}
	}
}
