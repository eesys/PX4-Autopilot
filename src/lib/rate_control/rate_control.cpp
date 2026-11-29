#include "rate_control.hpp"

#include <cmath>

namespace {

float constrain(float value, float low, float high)
{
	if (value < low) {
		return low;
	}

	if (value > high) {
		return high;
	}

	return value;
}

} // namespace

void RateControl::setPidGains(const float proportional[3], const float integral[3], const float derivative[3])
{
	for (int i = 0; i < 3; i++) {
		_gain_p[i] = proportional[i];
		_gain_i[i] = integral[i];
		_gain_d[i] = derivative[i];
	}
}

void RateControl::setIntegratorLimit(const float limit[3])
{
	for (int i = 0; i < 3; i++) {
		_lim_int[i] = limit[i];
	}
}

void RateControl::setFeedForwardGain(const float feedforward[3])
{
	for (int i = 0; i < 3; i++) {
		_gain_ff[i] = feedforward[i];
	}
}

void RateControl::resetIntegral()
{
	_rate_int[0] = 0.f;
	_rate_int[1] = 0.f;
	_rate_int[2] = 0.f;
}

void RateControl::update(const float rate[3], const float rate_sp[3], const float angular_accel[3], const float dt,
			 const bool landed, float torque[3])
{
	float rate_error[3];

	for (int i = 0; i < 3; i++) {
		rate_error[i] = rate_sp[i] - rate[i];
		torque[i] = _gain_p[i] * rate_error[i] + _rate_int[i] - _gain_d[i] * angular_accel[i] + _gain_ff[i] * rate_sp[i];
	}

	if (landed) {
		return;
	}

	for (int i = 0; i < 3; i++) {
		// Debt: main also stops the integral from growing into a saturated allocator,
		// and shrinks it when the rate error is large.
		const float rate_i = _rate_int[i] + _gain_i[i] * rate_error[i] * dt;

		if (std::isfinite(rate_i)) {
			_rate_int[i] = constrain(rate_i, -_lim_int[i], _lim_int[i]);
		}
	}
}
