#include "mc_att_control.hpp"

MulticopterAttitudeControl::MulticopterAttitudeControl() : px4::WorkItem("mc_att_control")
{
	// Debt: main loads MC_ROLL_P, MC_PITCH_P, MC_YAW_P and the rate limits
	// from parameters. These numbers are for the unit-inertia plant.
	const float proportional[3] = {4.f, 4.f, 2.f};
	const float rate_limit[3] = {3.f, 3.f, 1.f};
	_attitude_control.setProportionalGain(proportional, 1.f);
	_attitude_control.setRateLimit(rate_limit);
}

void MulticopterAttitudeControl::Run(float dt)
{
	vehicle_control_mode_s mode{};

	if (_mode_sub.update(mode)) {
		_attitude_enabled = mode.flag_control_attitude_enabled;
	}

	if (!_attitude_enabled) {
		return;
	}

	vehicle_attitude_setpoint_s attitude_sp{};

	if (_attitude_sp_sub.update(attitude_sp)) {
		// A rejected attitude keeps the previous setpoint and its thrust.
		if (_attitude_control.setAttitudeSetpoint(attitude_sp.q_d, 0.f, dt)) {
			_thrust_body[0] = attitude_sp.thrust_body[0];
			_thrust_body[1] = attitude_sp.thrust_body[1];
			_thrust_body[2] = attitude_sp.thrust_body[2];
		}
	}

	vehicle_attitude_s attitude{};

	if (!_attitude_sub.update(attitude)) {
		return;
	}

	float rate_sp[3];
	_attitude_control.update(attitude.q, rate_sp);

	vehicle_rates_setpoint_s rates{};
	rates.roll = rate_sp[0];
	rates.pitch = rate_sp[1];
	rates.yaw = rate_sp[2];
	rates.thrust_body[0] = _thrust_body[0];
	rates.thrust_body[1] = _thrust_body[1];
	rates.thrust_body[2] = _thrust_body[2];
	_rates_sp_pub.publish(rates);
}
