#include "AttitudeControl.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

void expect_near(float actual, float expected, float tolerance)
{
	assert(std::fabs(actual - expected) <= tolerance);
}

void test_matching_attitude_commands_zero_rate()
{
	AttitudeControl attitude_control;
	const float gain[3] = {2.f, 3.f, 4.f};
	const float limit[3] = {10.f, 10.f, 10.f};
	const float level[4] = {1.f, 0.f, 0.f, 0.f};
	attitude_control.setProportionalGain(gain, 1.f);
	attitude_control.setRateLimit(limit);
	assert(attitude_control.setAttitudeSetpoint(level, 0.f));

	float rate[3] = {1.f, 1.f, 1.f};
	attitude_control.update(level, rate);
	expect_near(rate[0], 0.f, 1.e-5f);
	expect_near(rate[1], 0.f, 1.e-5f);
	expect_near(rate[2], 0.f, 1.e-5f);
}

void test_roll_error_scales_with_gain()
{
	AttitudeControl attitude_control;
	const float gain[3] = {2.f, 3.f, 4.f};
	const float limit[3] = {10.f, 10.f, 10.f};
	const float half = 0.1f;
	const float level[4] = {1.f, 0.f, 0.f, 0.f};
	const float rolled[4] = {std::cos(half), std::sin(half), 0.f, 0.f};
	attitude_control.setProportionalGain(gain, 1.f);
	attitude_control.setRateLimit(limit);
	assert(attitude_control.setAttitudeSetpoint(rolled, 0.f));

	float rate[3]{};
	attitude_control.update(level, rate);
	expect_near(rate[0], 2.f * std::sin(half) * gain[0], 1.e-5f);
	expect_near(rate[1], 0.f, 1.e-5f);
	expect_near(rate[2], 0.f, 1.e-5f);

	const float antipode[4] = {-rolled[0], -rolled[1], -rolled[2], -rolled[3]};
	assert(attitude_control.setAttitudeSetpoint(antipode, 0.f));
	float antipodal_rate[3]{};
	attitude_control.update(level, antipodal_rate);
	expect_near(antipodal_rate[0], rate[0], 1.e-5f);
	expect_near(antipodal_rate[1], rate[1], 1.e-5f);
	expect_near(antipodal_rate[2], rate[2], 1.e-5f);
}

void test_yaw_weight_keeps_pure_yaw_gain_and_zero_weight_drops_it()
{
	const float yaw_gain = 2.8f;
	const float yaw_sp = 0.1f;
	const float pure_yaw[4] = {std::cos(yaw_sp / 2.f), 0.f, 0.f, std::sin(yaw_sp / 2.f)};
	const float level[4] = {1.f, 0.f, 0.f, 0.f};
	const float gain[3] = {6.5f, 6.5f, yaw_gain};
	const float limit[3] = {1000.f, 1000.f, 1000.f};

	AttitudeControl attitude_control;
	attitude_control.setProportionalGain(gain, 0.4f);
	attitude_control.setRateLimit(limit);
	assert(attitude_control.setAttitudeSetpoint(pure_yaw, 0.f));

	float rate[3]{};
	attitude_control.update(level, rate);
	expect_near(rate[0], 0.f, 1.e-4f);
	expect_near(rate[1], 0.f, 1.e-4f);
	expect_near(rate[2], yaw_sp * yaw_gain, 1.e-4f);

	attitude_control.setProportionalGain(gain, 0.f);
	attitude_control.update(level, rate);
	expect_near(rate[0], 0.f, 1.e-5f);
	expect_near(rate[1], 0.f, 1.e-5f);
	expect_near(rate[2], 0.f, 1.e-5f);
}

void test_rate_limit_caps_each_axis()
{
	AttitudeControl attitude_control;
	const float gain[3] = {100.f, 100.f, 100.f};
	const float limit[3] = {0.25f, 0.25f, 0.25f};
	const float half = 0.4f;
	const float level[4] = {1.f, 0.f, 0.f, 0.f};
	const float rolled[4] = {std::cos(half), std::sin(half), 0.f, 0.f};
	attitude_control.setProportionalGain(gain, 1.f);
	attitude_control.setRateLimit(limit);
	assert(attitude_control.setAttitudeSetpoint(rolled, 0.f));

	float rate[3]{};
	attitude_control.update(level, rate);
	expect_near(rate[0], limit[0], 1.e-5f);
	expect_near(rate[1], 0.f, 1.e-5f);
	expect_near(rate[2], 0.f, 1.e-5f);
}

void test_invalid_setpoint_keeps_the_previous_one()
{
	AttitudeControl attitude_control;
	const float gain[3] = {2.f, 2.f, 2.f};
	const float limit[3] = {10.f, 10.f, 10.f};
	const float half = 0.1f;
	const float level[4] = {1.f, 0.f, 0.f, 0.f};
	const float rolled[4] = {std::cos(half), std::sin(half), 0.f, 0.f};
	attitude_control.setProportionalGain(gain, 1.f);
	attitude_control.setRateLimit(limit);
	assert(attitude_control.setAttitudeSetpoint(rolled, 0.f));

	const float zero[4] = {};
	assert(!attitude_control.setAttitudeSetpoint(zero, 0.f));

	float rate[3]{};
	attitude_control.update(level, rate);
	expect_near(rate[0], 2.f * std::sin(half) * gain[0], 1.e-5f);
}

} // namespace

int main()
{
	test_matching_attitude_commands_zero_rate();
	test_roll_error_scales_with_gain();
	test_yaw_weight_keeps_pure_yaw_gain_and_zero_weight_drops_it();
	test_rate_limit_caps_each_axis();
	test_invalid_setpoint_keeps_the_previous_one();
	std::puts("PASS");
	return 0;
}
