#pragma once

// PID part of main's RateControl. Rate error becomes a body torque.
// main also reduces the integral while the allocator is saturated, and
// scales the integral down when the rate error is large. Signatures there
// use matrix::Vector3f; this copy uses float arrays because src/lib/matrix
// is not in the tree yet.

class RateControl
{
public:
	RateControl() = default;

	// Per axis: roll, pitch, yaw. Torque = P * error + integral - D * angular_accel + FF * rate_sp.
	void setPidGains(const float proportional[3], const float integral[3], const float derivative[3]);

	// Absolute cap on the stored integral. The default is 0, so the integral stays 0 until this is set.
	void setIntegratorLimit(const float limit[3]);

	void setFeedForwardGain(const float feedforward[3]);

	void resetIntegral();

	// Writes body FRD torque, about -1..1 in the full stack. The integral is updated after the
	// torque is written, so this call still uses the integral from the previous call.
	// landed skips that update.
	void update(const float rate[3], const float rate_sp[3], const float angular_accel[3], float dt, bool landed,
		    float torque[3]);

private:
	float _gain_p[3]{};
	float _gain_i[3]{};
	float _gain_d[3]{};
	float _gain_ff[3]{};
	float _lim_int[3]{};
	float _rate_int[3]{};
};
