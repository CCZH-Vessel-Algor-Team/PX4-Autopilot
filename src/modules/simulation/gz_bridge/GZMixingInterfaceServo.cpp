/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "GZMixingInterfaceServo.hpp"
#include "GZVectorOutput.hpp"

#include <gz/msgs/double.pb.h>


float
GZMixingInterfaceServo::get_servo_angle_max(const size_t index)
{
	float angle;

	switch (index) {
	case 0: {angle = _servo_max_angle_1.get(); break;}

	case 1: {angle = _servo_max_angle_2.get(); break;}

	case 2: {angle = _servo_max_angle_3.get(); break;}

	case 3: {angle = _servo_max_angle_4.get(); break;}

	case 4: {angle = _servo_max_angle_5.get(); break;}

	case 5: {angle = _servo_max_angle_6.get(); break;}

	case 6: {angle = _servo_max_angle_7.get(); break;}

	case 7: {angle = _servo_max_angle_8.get(); break;}

	default: {angle = NAN; break;}
	}

	if (!PX4_ISFINITE(angle)) {
		PX4_ERR("max_angle: index out of range, i= %ld, expected i < 8", index);
		return NAN;
	}

	return math::radians(angle);
}

float
GZMixingInterfaceServo::get_servo_angle_min(const size_t index)
{
	float angle;

	switch (index) {
	case 0: {angle = _servo_min_angle_1.get(); break;}

	case 1: {angle = _servo_min_angle_2.get(); break;}

	case 2: {angle = _servo_min_angle_3.get(); break;}

	case 3: {angle = _servo_min_angle_4.get(); break;}

	case 4: {angle = _servo_min_angle_5.get(); break;}

	case 5: {angle = _servo_min_angle_6.get(); break;}

	case 6: {angle = _servo_min_angle_7.get(); break;}

	case 7: {angle = _servo_min_angle_8.get(); break;}

	default: {angle = NAN; break;}

	}

	if (!PX4_ISFINITE(angle)) {
		PX4_ERR("min_angle: index out of range, i= %ld, expected i < 8", index);
		return NAN;
	}

	return math::radians(angle);
}

bool GZMixingInterfaceServo::init(const std::string &model_name)
{
	updateParams();
	const bool ackermann_pair = _usv_layout.get() == 1;
	_vector_mode = _usv_layout.get() == 2;

	for (int i = 0; i < (_vector_mode ? 3 : 8); i++) {
		std::string servo_topic;

		if (_vector_mode) {
			const std::array<std::string, 3> names{"left/power", "right/power", "steering_angle"};
			servo_topic = "/" + model_name + "/thrusters/" + names[i];

		} else if (ackermann_pair) {
			switch (i) {
			case 0: servo_topic = "/usv_1/thrusters/left/thrust"; break;

			case 1: servo_topic = "/usv_1/thrusters/right/thrust"; break;

			case 2: servo_topic = "/usv_1/thrusters/left/pos"; break;

			case 3: servo_topic = "/usv_1/thrusters/right/pos"; break;

			default: servo_topic = "/usv_1/servo_" + std::to_string(i); break;
			}

		} else if (i == 0) {
			servo_topic = "/usv_1/thrusters/left/thrust";

		} else if (i == 1) {
			servo_topic = "/usv_1/thrusters/right/thrust";

		} else {
			std::string joint_name = "servo_" + std::to_string(i);
			servo_topic = "/usv_1/" + joint_name;
		}

		_servos_pub.push_back(_node.Advertise<gz::msgs::Double>(servo_topic));

		if (!_servos_pub.back().Valid()) {
			PX4_ERR("failed to advertise %s", servo_topic.c_str());
			return false;
		}

		double min_val = (double)get_servo_angle_min(i);
		double max_val = (double)get_servo_angle_max(i);
		_angle_min_rad.push_back(min_val);
		_angular_range_rad.push_back(max_val - min_val);
	}

	pthread_mutex_init(&_node_mutex, nullptr);

	ScheduleNow();

	return true;
}
bool GZMixingInterfaceServo::updateOutputs(float outputs[MAX_ACTUATORS],
		unsigned num_outputs, unsigned num_control_groups_updated)
{
	bool updated = false;
	int i = 0;

	if (_vector_mode) {
		const auto &armed = _mixing_output.armed();
		const bool enabled = num_outputs >= 2 && _mixing_output.isMotor(0) &&
				     _mixing_output.isFunctionSet(1) &&
				     _mixing_output.outputFunction(1) == OutputFunction::Servo1 &&
				     armed.armed && !armed.lockdown && !armed.kill && !armed.termination;
		const auto command = gz_vector_output::convert(
					     num_outputs >= 1 ? outputs[0] : NAN, _mixing_output.minValue(0), _mixing_output.maxValue(0),
					     num_outputs >= 2 ? outputs[1] : NAN, _mixing_output.minValue(1), _mixing_output.maxValue(1),
					     _angle_min_rad[1], _angle_min_rad[1] + _angular_range_rad[1],
					     (double)_usv_power_max.get() * 0.001, enabled);

		// Publish the complete triplet every mixer update, including neutral when
		// disarmed/invalid. The model retains its independent input-age watchdog.
		for (size_t channel = 0; channel < command.size(); ++channel) {
			gz::msgs::Double message;
			message.set_data(command[channel]);
			updated = _servos_pub[channel].Publish(message) || updated;
		}

		return updated;
	}

	if (_usv_layout.get() == 1) {
		// M10 ackermann parallel layout:
		//   channel 0 (Motor1) -> equal signed thrust on left/right thrusters
		//   channel 1 (Servo1) -> equal angle on left/right steering joints
		if (_mixing_output.isFunctionSet(0) && _servos_pub.size() >= 4) {
			const double output_range = (double)_mixing_output.maxValue(0) -
						    (double)_mixing_output.minValue(0);

			if (output_range > 0.0) {
				double normalized = 2.0 * ((double)outputs[0] -
							   (double)_mixing_output.minValue(0)) / output_range - 1.0;
				normalized = math::constrain(normalized, -1.0, 1.0);
				const double limit = normalized >= 0.0 ?
						     (double)_usv_thrust_max.get() : (double)_usv_thrust_rev.get();
				gz::msgs::Double message;
				message.set_data(normalized * limit);

				if (_servos_pub[0].Valid()) {
					_servos_pub[0].Publish(message);
					updated = true;
				}

				if (_servos_pub[1].Valid()) {
					_servos_pub[1].Publish(message);
					updated = true;
				}
			}
		}

		if (_mixing_output.isFunctionSet(1) && _servos_pub.size() >= 4) {
			const double output_range = (double)_mixing_output.maxValue(1) -
						    (double)_mixing_output.minValue(1);

			if (output_range > 0.0) {
				const double angle = _angle_min_rad[1] + _angular_range_rad[1] *
						     ((double)outputs[1] - (double)_mixing_output.minValue(1)) / output_range;
				gz::msgs::Double message;
				message.set_data(angle);

				if (_servos_pub[2].Valid()) {
					_servos_pub[2].Publish(message);
					updated = true;
				}

				if (_servos_pub[3].Valid()) {
					_servos_pub[3].Publish(message);
					updated = true;
				}
			}
		}

		return updated;
	}

	for (auto &servo_pub : _servos_pub) {
		if (_mixing_output.isFunctionSet(i)) {
			gz::msgs::Double servo_output;

			double output_range = (double)_mixing_output.maxValue(i) - (double)_mixing_output.minValue(i);

			if (output_range <= 0.0) {
				i++;
				continue;
			}

			if (i == 0 || i == 1) {
				static constexpr double kThrusterMaxCommand = 2350.0;

				double normalized = 2.0 * ((double)outputs[i] - (double)_mixing_output.minValue(i))
						    / output_range - 1.0;

				if (normalized > 1.0) {
					normalized = 1.0;

				} else if (normalized < -1.0) {
					normalized = -1.0;
				}

				servo_output.set_data(normalized * kThrusterMaxCommand);

			} else {
				double output = _angle_min_rad[i] + _angular_range_rad[i]
						* ((double)outputs[i] - (double)_mixing_output.minValue(i)) / output_range;

				servo_output.set_data(output);
			}

			if (servo_pub.Valid()) {
				servo_pub.Publish(servo_output);
				updated = true;
			}
		}

		i++;
	}

	return updated;
}

void GZMixingInterfaceServo::Run()
{
	pthread_mutex_lock(&_node_mutex);
	_mixing_output.update();
	_mixing_output.updateSubscriptions(false);
	pthread_mutex_unlock(&_node_mutex);
}
