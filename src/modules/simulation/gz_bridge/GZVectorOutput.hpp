// Copyright (c) 2026 PX4 Development Team. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace gz_vector_output
{
// The simulator models forward electrical power, not signed thrust or RPM.
// Channel 0 is a centered reversible motor output; channel 1 is steering.
inline std::array<double, 3> convert(double throttle, double motor_min, double motor_max,
				     double steering, double servo_min, double servo_max,
				     double angle_min, double angle_max, double power_max_kw, bool enabled)
{
	const std::array<double, 9> inputs{
		throttle, motor_min, motor_max, steering, servo_min, servo_max,
		angle_min, angle_max, power_max_kw
	};

	for (const double value : inputs) {
		if (!std::isfinite(value)) {
			return {};
		}
	}

	constexpr double max_angle = 28.0 * 3.14159265358979323846 / 180.0;

	if (!enabled || motor_max <= motor_min || servo_max <= servo_min ||
	    angle_min >= angle_max || angle_min < -max_angle - 1e-6 ||
	    angle_max > max_angle + 1e-6 || power_max_kw < 0.0 || power_max_kw > 20.0) {
		return {};
	}

	const double motor = std::clamp(2.0 * (throttle - motor_min) / (motor_max - motor_min) - 1.0, 0.0, 1.0);
	const double fraction = std::clamp((steering - servo_min) / (servo_max - servo_min), 0.0, 1.0);
	const double power = motor * power_max_kw;
	return {power, power, angle_min + fraction *(angle_max - angle_min)};
}
}
