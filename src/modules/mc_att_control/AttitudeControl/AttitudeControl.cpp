#include "AttitudeControl.hpp"

#include <cmath>
#include <cfloat>

namespace {

float dot3(const float a[3], const float b[3])
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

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

void quat_mul(const float a[4], const float b[4], float out[4])
{
	out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
	out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
	out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
	out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

void quat_normalize(float q[4])
{
	const float n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
	q[0] /= n;
	q[1] /= n;
	q[2] /= n;
	q[3] /= n;
}

void quat_inversed(const float q[4], float out[4])
{
	const float norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
	out[0] = q[0] / norm_sq;
	out[1] = -q[1] / norm_sq;
	out[2] = -q[2] / norm_sq;
	out[3] = -q[3] / norm_sq;
}

// Flip so the first non-tiny component is positive. q and -q are the same attitude.
void quat_canonicalize(float q[4])
{
	for (int i = 0; i < 4; i++) {
		if (std::fabs(q[i]) > FLT_EPSILON) {
			if (q[i] < 0.f) {
				q[0] = -q[0];
				q[1] = -q[1];
				q[2] = -q[2];
				q[3] = -q[3];
			}

			return;
		}
	}
}

// Body +Z expressed in the same frame as q (NED when q is body to NED).
void dcm_z(const float q[4], float out[3])
{
	const float a = q[0];
	const float b = q[1];
	const float c = q[2];
	const float d = q[3];
	out[0] = 2.f * (a * c + b * d);
	out[1] = 2.f * (c * d - a * b);
	out[2] = a * a - b * b - c * c + d * d;
}

// Shortest rotation from src to dst. Same construction as matrix::Quatf(src, dst).
void quat_from_two_vectors(const float src[3], const float dst[3], float q[4])
{
	float cr[3] = {
		src[1] * dst[2] - src[2] * dst[1],
		src[2] * dst[0] - src[0] * dst[2],
		src[0] * dst[1] - src[1] * dst[0],
	};
	const float dt = dot3(src, dst);
	const float eps = 1.e-5f;

	if (std::sqrt(dot3(cr, cr)) < eps && dt < 0.f) {
		float axis[3];
		const float a0 = std::fabs(src[0]);
		const float a1 = std::fabs(src[1]);
		const float a2 = std::fabs(src[2]);

		if (a0 < a1) {
			if (a0 < a2) {
				axis[0] = 1.f;
				axis[1] = 0.f;
				axis[2] = 0.f;

			} else {
				axis[0] = 0.f;
				axis[1] = 0.f;
				axis[2] = 1.f;
			}

		} else {
			if (a1 < a2) {
				axis[0] = 0.f;
				axis[1] = 1.f;
				axis[2] = 0.f;

			} else {
				axis[0] = 0.f;
				axis[1] = 0.f;
				axis[2] = 1.f;
			}
		}

		q[0] = 0.f;
		cr[0] = src[1] * axis[2] - src[2] * axis[1];
		cr[1] = src[2] * axis[0] - src[0] * axis[2];
		cr[2] = src[0] * axis[1] - src[1] * axis[0];

	} else {
		q[0] = dt + std::sqrt(dot3(src, src) * dot3(dst, dst));
	}

	q[1] = cr[0];
	q[2] = cr[1];
	q[3] = cr[2];
	quat_normalize(q);
}

void quat_copy(const float src[4], float dst[4])
{
	dst[0] = src[0];
	dst[1] = src[1];
	dst[2] = src[2];
	dst[3] = src[3];
}

} // namespace

void AttitudeControl::setProportionalGain(const float proportional_gain[3], const float yaw_weight)
{
	_proportional_gain[0] = proportional_gain[0];
	_proportional_gain[1] = proportional_gain[1];
	_proportional_gain[2] = proportional_gain[2];
	_yaw_w = constrain(yaw_weight, 0.f, 1.f);

	if (_yaw_w > 1.e-4f) {
		_proportional_gain[2] /= _yaw_w;
	}
}

void AttitudeControl::setRateLimit(const float rate_limit[3])
{
	_rate_limit[0] = rate_limit[0];
	_rate_limit[1] = rate_limit[1];
	_rate_limit[2] = rate_limit[2];
}

bool AttitudeControl::setAttitudeSetpoint(const float qd[4], const float yawspeed_setpoint, const float dt)
{
	(void)yawspeed_setpoint;
	(void)dt;

	const float norm = std::sqrt(qd[0] * qd[0] + qd[1] * qd[1] + qd[2] * qd[2] + qd[3] * qd[3]);

	if (!std::isfinite(norm) || (norm < 1.e-3f)) {
		return false;
	}

	_q_ref[0] = qd[0] / norm;
	_q_ref[1] = qd[1] / norm;
	_q_ref[2] = qd[2] / norm;
	_q_ref[3] = qd[3] / norm;
	return true;
}

void AttitudeControl::update(const float q[4], float rate_setpoint[3]) const
{
	float qd[4];
	quat_copy(_q_ref, qd);

	float e_z[3];
	float e_z_d[3];
	dcm_z(q, e_z);
	dcm_z(qd, e_z_d);

	float qd_red[4];
	quat_from_two_vectors(e_z, e_z_d, qd_red);

	if (std::fabs(qd_red[1]) > (1.f - 1.e-5f) || std::fabs(qd_red[2]) > (1.f - 1.e-5f)) {
		quat_copy(qd, qd_red);

	} else {
		float tilted[4];
		quat_mul(qd_red, q, tilted);
		quat_copy(tilted, qd_red);
	}

	float qd_red_inv[4];
	quat_inversed(qd_red, qd_red_inv);
	float qd_dyaw[4];
	quat_mul(qd_red_inv, qd, qd_dyaw);
	quat_canonicalize(qd_dyaw);
	qd_dyaw[0] = constrain(qd_dyaw[0], -1.f, 1.f);
	qd_dyaw[3] = constrain(qd_dyaw[3], -1.f, 1.f);

	const float yaw_q[4] = {
		std::cos(_yaw_w * std::acos(qd_dyaw[0])),
		0.f,
		0.f,
		std::sin(_yaw_w * std::asin(qd_dyaw[3])),
	};
	float qd_mixed[4];
	quat_mul(qd_red, yaw_q, qd_mixed);

	float q_inv[4];
	quat_inversed(q, q_inv);
	float qe[4];
	quat_mul(q_inv, qd_mixed, qe);
	quat_canonicalize(qe);

	const float eq[3] = {2.f * qe[1], 2.f * qe[2], 2.f * qe[3]};

	for (int i = 0; i < 3; i++) {
		rate_setpoint[i] = constrain(eq[i] * _proportional_gain[i], -_rate_limit[i], _rate_limit[i]);
	}
}
