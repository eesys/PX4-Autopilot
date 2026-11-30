#include "ActuatorEffectivenessRotors.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

void expect_near(float actual, float expected, float tolerance)
{
	assert(std::fabs(actual - expected) <= tolerance);
}

void test_quadrotor_x_effectiveness_matches_geometry()
{
	float effectiveness[ActuatorEffectivenessRotors::NUM_AXES][ActuatorEffectivenessRotors::NUM_MOTORS];
	ActuatorEffectivenessRotors::computeEffectivenessMatrix(effectiveness);

	const float expected[6][4] = {
		{-1.f, 1.f, 1.f, -1.f},
		{1.f, -1.f, 1.f, -1.f},
		{0.05f, 0.05f, -0.05f, -0.05f},
		{0.f, 0.f, 0.f, 0.f},
		{0.f, 0.f, 0.f, 0.f},
		{-1.f, -1.f, -1.f, -1.f},
	};

	for (int axis = 0; axis < 6; axis++) {
		for (int motor = 0; motor < 4; motor++) {
			expect_near(effectiveness[axis][motor], expected[axis][motor], 1.e-5f);
		}
	}
}

void test_pure_roll_torque_drives_each_diagonal_in_opposite_directions()
{
	const float torque[3] = {1.f, 0.f, 0.f};
	float motors[4];
	ActuatorEffectivenessRotors::allocate(torque, 0.f, motors);

	// Diagonal front-right / rear-left.
	assert(motors[0] < 0.f);
	assert(motors[1] > 0.f);
	expect_near(motors[0], -motors[1], 1.e-5f);

	// Diagonal front-left / rear-right.
	assert(motors[2] > 0.f);
	assert(motors[3] < 0.f);
	expect_near(motors[2], -motors[3], 1.e-5f);

	expect_near(motors[0] + motors[1] + motors[2] + motors[3], 0.f, 1.e-5f);
}

void test_upward_thrust_spins_all_four_motors_the_same_way()
{
	const float torque[3] = {};
	float motors[4];
	ActuatorEffectivenessRotors::allocate(torque, -1.f, motors);

	for (int motor = 0; motor < 4; motor++) {
		expect_near(motors[motor], 0.25f, 1.e-5f);
	}
}

} // namespace

int main()
{
	test_quadrotor_x_effectiveness_matches_geometry();
	test_pure_roll_torque_drives_each_diagonal_in_opposite_directions();
	test_upward_thrust_spins_all_four_motors_the_same_way();
	std::puts("PASS");
	return 0;
}
