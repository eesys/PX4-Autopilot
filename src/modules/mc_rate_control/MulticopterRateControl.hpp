#pragma once

// Attitude-loop slice of main's MulticopterRateControl. When rate control is
// enabled, the rate error becomes a body torque and thrust_body is forwarded
// onto vehicle_thrust_setpoint. main also applies gain compression, a yaw
// low-pass, and battery scaling. This copy is a WorkItem with a caller-supplied
// dt. main is woken by the angular-velocity subscription.

#include <lib/rate_control/rate_control.hpp>

#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

class MulticopterRateControl : public px4::WorkItem
{
public:
	MulticopterRateControl();

protected:
	void Run(float dt) override;

private:
	RateControl _rate_control;
	float _rate_sp[3]{};
	float _thrust_body[3]{};
	bool _rates_enabled{false};

	uORB::Subscription<vehicle_angular_velocity_s> _rate_sub{};
	uORB::Subscription<vehicle_rates_setpoint_s> _rates_sp_sub{};
	uORB::Subscription<vehicle_control_mode_s> _mode_sub{};
	uORB::Publication<vehicle_torque_setpoint_s> _torque_pub{};
	uORB::Publication<vehicle_thrust_setpoint_s> _thrust_pub{};
};
