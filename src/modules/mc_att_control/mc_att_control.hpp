#pragma once

// Attitude-loop slice of main's MulticopterAttitudeControl. When attitude
// control is enabled, the quaternion error becomes a body-rate setpoint and
// the attitude setpoint's thrust_body is forwarded. main also reads sticks,
// parameters, and a reference model. This copy is a WorkItem with a
// caller-supplied dt. main is a ModuleBase woken by the attitude subscription.

#include "AttitudeControl/AttitudeControl.hpp"

#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_rates_setpoint.h>

class MulticopterAttitudeControl : public px4::WorkItem
{
public:
	MulticopterAttitudeControl();

protected:
	void Run(float dt) override;

private:
	AttitudeControl _attitude_control;
	float _thrust_body[3]{};
	bool _attitude_enabled{false};

	uORB::Subscription<vehicle_attitude_s> _attitude_sub{};
	uORB::Subscription<vehicle_attitude_setpoint_s> _attitude_sp_sub{};
	uORB::Subscription<vehicle_control_mode_s> _mode_sub{};
	uORB::Publication<vehicle_rates_setpoint_s> _rates_sp_pub{};
};
