#include "Commander.hpp"

#include <uORB/Subscription.hpp>

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

constexpr int kQuadXMotors = 4;

void expect_near(float actual, float expected, float tolerance)
{
	assert(std::fabs(actual - expected) <= tolerance);
}

} // namespace

Commander::Commander()
{
	_vehicle_status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	publishStatus();
}

void Commander::arm()
{
	_vehicle_status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	publishStatus();
}

void Commander::disarm()
{
	_vehicle_status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	publishStatus();
}

void Commander::publishStatus()
{
	_status_pub.publish(_vehicle_status);

	vehicle_control_mode_s mode{};
	mode.flag_armed = isArmed();
	_mode_pub.publish(mode);
}

void Commander::publishMotors(const float controller[4])
{
	actuator_motors_s motors{};

	for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) {
		motors.control[i] = std::nanf("");
	}

	for (int i = 0; i < kQuadXMotors; i++) {
		motors.control[i] = isArmed() ? controller[i] : 0.f;
	}

	_motors_pub.publish(motors);
}

namespace {

void test_starts_disarmed()
{
	Commander commander;
	assert(!commander.isArmed());

	uORB::Subscription<vehicle_status_s> status_sub;
	vehicle_status_s status{};
	assert(status_sub.copy(status));
	assert(status.arming_state == vehicle_status_s::ARMING_STATE_DISARMED);

	uORB::Subscription<vehicle_control_mode_s> mode_sub;
	vehicle_control_mode_s mode{};
	assert(mode_sub.copy(mode));
	assert(!mode.flag_armed);
}

void test_disarmed_motors_are_zero()
{
	Commander commander;
	const float controller[4] = {0.25f, -0.1f, 0.4f, 0.05f};
	commander.publishMotors(controller);

	uORB::Subscription<actuator_motors_s> motors_sub;
	actuator_motors_s motors{};
	assert(motors_sub.copy(motors));

	for (int i = 0; i < kQuadXMotors; i++) {
		expect_near(motors.control[i], 0.f, 1.e-5f);
	}

	for (int i = kQuadXMotors; i < actuator_motors_s::NUM_CONTROLS; i++) {
		assert(!std::isfinite(motors.control[i]));
	}
}

void test_armed_motors_follow_the_controller()
{
	Commander commander;
	commander.arm();
	assert(commander.isArmed());

	uORB::Subscription<vehicle_status_s> status_sub;
	vehicle_status_s status{};
	assert(status_sub.copy(status));
	assert(status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

	uORB::Subscription<vehicle_control_mode_s> mode_sub;
	vehicle_control_mode_s mode{};
	assert(mode_sub.copy(mode));
	assert(mode.flag_armed);

	const float controller[4] = {0.1f, 0.2f, 0.3f, 0.4f};
	commander.publishMotors(controller);

	uORB::Subscription<actuator_motors_s> motors_sub;
	actuator_motors_s motors{};
	assert(motors_sub.copy(motors));

	for (int i = 0; i < kQuadXMotors; i++) {
		expect_near(motors.control[i], controller[i], 1.e-5f);
	}

	for (int i = kQuadXMotors; i < actuator_motors_s::NUM_CONTROLS; i++) {
		assert(!std::isfinite(motors.control[i]));
	}
}

void test_disarm_writes_zero_again()
{
	Commander commander;
	commander.arm();
	commander.disarm();
	assert(!commander.isArmed());

	uORB::Subscription<vehicle_control_mode_s> mode_sub;
	vehicle_control_mode_s mode{};
	assert(mode_sub.copy(mode));
	assert(!mode.flag_armed);

	const float controller[4] = {0.5f, 0.5f, 0.5f, 0.5f};
	commander.publishMotors(controller);

	uORB::Subscription<actuator_motors_s> motors_sub;
	actuator_motors_s motors{};
	assert(motors_sub.copy(motors));

	for (int i = 0; i < kQuadXMotors; i++) {
		expect_near(motors.control[i], 0.f, 1.e-5f);
	}
}

} // namespace

int main()
{
	test_starts_disarmed();
	test_disarmed_motors_are_zero();
	test_armed_motors_follow_the_controller();
	test_disarm_writes_zero_again();
	std::puts("PASS");
	return 0;
}
