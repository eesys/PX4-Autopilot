#include "MulticopterRateControl.hpp"

MulticopterRateControl::MulticopterRateControl() : px4::WorkItem("mc_rate_control")
{
	// Debt: main loads MC_ROLLRATE_P and the I and D gains from parameters.
	// Integral and derivative stay 0. Angular acceleration is not in the
	// angular-velocity message yet, so the D term would be zero anyway.
	const float proportional[3] = {4.f, 4.f, 2.f};
	const float zero[3]{};
	_rate_control.setPidGains(proportional, zero, zero);
}

void MulticopterRateControl::Run(float dt)
{
	vehicle_control_mode_s mode{};

	if (_mode_sub.update(mode)) {
		_rates_enabled = mode.flag_control_rates_enabled;
	}

	if (!_rates_enabled) {
		return;
	}

	vehicle_rates_setpoint_s rates_sp{};

	if (_rates_sp_sub.update(rates_sp)) {
		_rate_sp[0] = rates_sp.roll;
		_rate_sp[1] = rates_sp.pitch;
		_rate_sp[2] = rates_sp.yaw;
		_thrust_body[0] = rates_sp.thrust_body[0];
		_thrust_body[1] = rates_sp.thrust_body[1];
		_thrust_body[2] = rates_sp.thrust_body[2];
	}

	vehicle_angular_velocity_s rate{};

	if (!_rate_sub.update(rate)) {
		return;
	}

	const float angular_accel[3]{};
	float torque[3];
	_rate_control.update(rate.xyz, _rate_sp, angular_accel, dt, false, torque);

	vehicle_torque_setpoint_s torque_sp{};
	torque_sp.xyz[0] = torque[0];
	torque_sp.xyz[1] = torque[1];
	torque_sp.xyz[2] = torque[2];
	_torque_pub.publish(torque_sp);

	vehicle_thrust_setpoint_s thrust_sp{};
	thrust_sp.xyz[0] = _thrust_body[0];
	thrust_sp.xyz[1] = _thrust_body[1];
	thrust_sp.xyz[2] = _thrust_body[2];
	_thrust_pub.publish(thrust_sp);
}
