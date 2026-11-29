#pragma once

// Proportional part of main's AttitudeControl. The quaternion error becomes a
// body rate setpoint. main also runs a 2nd-order reference model and adds
// feedforward. Signatures there use matrix::Quatf; this copy uses float
// arrays because src/lib/matrix is not in the tree yet.

class AttitudeControl
{
public:
	AttitudeControl() = default;

	// yaw_weight is in [0, 1]. It scales how much heading error is kept
	// after the thrust direction is matched. The stored yaw gain is divided
	// by that weight so a pure yaw error still tracks the passed-in gain.
	void setProportionalGain(const float proportional_gain[3], float yaw_weight);

	void setRateLimit(const float rate_limit[3]);

	// Stores a normalized copy of qd. Returns false and keeps the previous
	// setpoint when qd's length is below 1e-3 or not finite.
	// yawspeed_setpoint and dt are unused until the reference model exists.
	bool setAttitudeSetpoint(const float qd[4], float yawspeed_setpoint, float dt = -1.f);

	// rate_setpoint is body FRD rad/s: roll, pitch, yaw.
	void update(const float q[4], float rate_setpoint[3]) const;

private:
	float _proportional_gain[3]{};
	float _rate_limit[3]{};
	float _yaw_w{0.f};
	float _q_ref[4]{1.f, 0.f, 0.f, 0.f};
};
