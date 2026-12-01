#pragma once

// Two arming states from main's Commander::isArmed(). While disarmed, the
// four Quad-X motor commands are 0. main keeps isArmed() private, runs
// preflight checks inside arm(), and leaves motor gating to MixingOutput.

#include <uORB/Publication.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_status.h>

class Commander
{
public:
	Commander();

	// True only when arming_state is ARMING_STATE_ARMED.
	bool isArmed() const { return _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED; }

	void arm();
	void disarm();

	// controller is the four Quad-X commands from the mixer.
	// Disarmed writes 0 into those slots. Armed copies them.
	// The other eight actuator_motors slots stay NaN.
	void publishMotors(const float controller[4]);

private:
	void publishStatus();

	vehicle_status_s _vehicle_status{};
	uORB::Publication<vehicle_status_s> _status_pub{};
	uORB::Publication<vehicle_control_mode_s> _mode_pub{};
	uORB::Publication<actuator_motors_s> _motors_pub{};
};
