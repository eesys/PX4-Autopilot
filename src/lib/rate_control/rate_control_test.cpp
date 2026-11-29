#include "rate_control.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

void expect_near(float actual, float expected, float tolerance)
{
	assert(std::fabs(actual - expected) <= tolerance);
}

void test_zero_error_commands_zero_torque()
{
	RateControl rate_control;
	const float zero[3] = {};
	const float proportional[3] = {2.f, 3.f, 4.f};
	rate_control.setPidGains(proportional, zero, zero);

	float torque[3] = {1.f, 1.f, 1.f};
	rate_control.update(zero, zero, zero, 0.1f, false, torque);
	expect_near(torque[0], 0.f, 1.e-5f);
	expect_near(torque[1], 0.f, 1.e-5f);
	expect_near(torque[2], 0.f, 1.e-5f);
}

void test_roll_rate_error_scales_with_proportional_gain()
{
	RateControl rate_control;
	const float proportional[3] = {2.f, 3.f, 4.f};
	const float zero[3] = {};
	const float rate[3] = {};
	const float rate_sp[3] = {0.5f, 0.f, 0.f};
	rate_control.setPidGains(proportional, zero, zero);

	float torque[3]{};
	rate_control.update(rate, rate_sp, zero, 0.1f, false, torque);
	expect_near(torque[0], 1.f, 1.e-5f);
	expect_near(torque[1], 0.f, 1.e-5f);
	expect_near(torque[2], 0.f, 1.e-5f);
}

void test_integral_appears_on_the_next_update_and_then_stops_at_the_limit()
{
	RateControl rate_control;
	const float proportional[3] = {};
	const float integral[3] = {2.f, 0.f, 0.f};
	const float zero[3] = {};
	const float limit[3] = {0.15f, 0.15f, 0.15f};
	const float rate_sp[3] = {0.5f, 0.f, 0.f};
	rate_control.setPidGains(proportional, integral, zero);
	rate_control.setIntegratorLimit(limit);

	float torque[3]{};
	rate_control.update(zero, rate_sp, zero, 0.1f, false, torque);
	expect_near(torque[0], 0.f, 1.e-5f);

	rate_control.update(zero, rate_sp, zero, 0.1f, false, torque);
	expect_near(torque[0], 0.1f, 1.e-5f);

	rate_control.update(zero, rate_sp, zero, 0.1f, false, torque);
	expect_near(torque[0], limit[0], 1.e-5f);
}

void test_derivative_opposes_angular_acceleration()
{
	RateControl rate_control;
	const float zero[3] = {};
	const float derivative[3] = {0.5f, 0.f, 0.f};
	const float angular_accel[3] = {1.f, 0.f, 0.f};
	rate_control.setPidGains(zero, zero, derivative);

	float torque[3]{};
	rate_control.update(zero, zero, angular_accel, 0.1f, false, torque);
	expect_near(torque[0], -0.5f, 1.e-5f);
	expect_near(torque[1], 0.f, 1.e-5f);
	expect_near(torque[2], 0.f, 1.e-5f);
}

void test_feedforward_follows_the_rate_setpoint()
{
	RateControl rate_control;
	const float zero[3] = {};
	const float feedforward[3] = {0.4f, 0.f, 0.f};
	const float rate[3] = {0.5f, 0.f, 0.f};
	rate_control.setPidGains(zero, zero, zero);
	rate_control.setFeedForwardGain(feedforward);

	float torque[3]{};
	rate_control.update(rate, rate, zero, 0.1f, false, torque);
	expect_near(torque[0], 0.2f, 1.e-5f);
}

void test_landed_does_not_accumulate_integral()
{
	RateControl rate_control;
	const float zero[3] = {};
	const float integral[3] = {2.f, 0.f, 0.f};
	const float limit[3] = {1.f, 1.f, 1.f};
	const float rate_sp[3] = {0.5f, 0.f, 0.f};
	rate_control.setPidGains(zero, integral, zero);
	rate_control.setIntegratorLimit(limit);

	float torque[3]{};
	rate_control.update(zero, rate_sp, zero, 0.1f, true, torque);
	rate_control.update(zero, rate_sp, zero, 0.1f, true, torque);
	expect_near(torque[0], 0.f, 1.e-5f);
}

} // namespace

int main()
{
	test_zero_error_commands_zero_torque();
	test_roll_rate_error_scales_with_proportional_gain();
	test_integral_appears_on_the_next_update_and_then_stops_at_the_limit();
	test_derivative_opposes_angular_acceleration();
	test_feedforward_follows_the_rate_setpoint();
	test_landed_does_not_accumulate_integral();
	std::puts("PASS");
	return 0;
}
