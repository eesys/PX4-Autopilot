#include "ActuatorEffectivenessRotors.hpp"

namespace {

struct Rotor {
	float position[3];
	float axis[3];
	float thrust_coef;
	float moment_ratio;
};

// Same Quad-X geometry as main's ActuatorEffectivenessRotors QuadrotorX test.
// Positions are FRD metres. Axis -Z is the upward thrust direction.
// moment_ratio sign is the propeller's yaw torque.
constexpr Rotor kQuadX[ActuatorEffectivenessRotors::NUM_MOTORS] = {
	{{1.f, 1.f, 0.f}, {0.f, 0.f, -1.f}, 1.f, 0.05f},
	{{-1.f, -1.f, 0.f}, {0.f, 0.f, -1.f}, 1.f, 0.05f},
	{{1.f, -1.f, 0.f}, {0.f, 0.f, -1.f}, 1.f, -0.05f},
	{{-1.f, 1.f, 0.f}, {0.f, 0.f, -1.f}, 1.f, -0.05f},
};

void cross3(const float a[3], const float b[3], float out[3])
{
	out[0] = a[1] * b[2] - a[2] * b[1];
	out[1] = a[2] * b[0] - a[0] * b[2];
	out[2] = a[0] * b[1] - a[1] * b[0];
}

} // namespace

void ActuatorEffectivenessRotors::computeEffectivenessMatrix(float effectiveness[NUM_AXES][NUM_MOTORS])
{
	for (int motor = 0; motor < NUM_MOTORS; motor++) {
		const Rotor &rotor = kQuadX[motor];
		float lever[3];
		cross3(rotor.position, rotor.axis, lever);

		// moment = ct * (position × axis) - ct * km * axis
		// thrust = ct * axis
		for (int axis = 0; axis < 3; axis++) {
			effectiveness[axis][motor] =
				rotor.thrust_coef * lever[axis] - rotor.thrust_coef * rotor.moment_ratio * rotor.axis[axis];
			effectiveness[axis + 3][motor] = rotor.thrust_coef * rotor.axis[axis];
		}
	}
}

void ActuatorEffectivenessRotors::allocate(const float torque[3], const float thrust_z, float motors[NUM_MOTORS])
{
	float effectiveness[NUM_AXES][NUM_MOTORS];
	computeEffectivenessMatrix(effectiveness);

	for (int motor = 0; motor < NUM_MOTORS; motor++) {
		motors[motor] = 0.f;
	}

	// Roll, pitch, yaw, then body-Z thrust. Thrust X and Y stay zero on this quad.
	const int rows[4] = {0, 1, 2, 5};
	const float demand[4] = {torque[0], torque[1], torque[2], thrust_z};

	for (int control = 0; control < 4; control++) {
		const int row = rows[control];
		float norm_sq = 0.f;

		for (int motor = 0; motor < NUM_MOTORS; motor++) {
			norm_sq += effectiveness[row][motor] * effectiveness[row][motor];
		}

		if (norm_sq == 0.f) {
			continue;
		}

		const float scale = demand[control] / norm_sq;

		for (int motor = 0; motor < NUM_MOTORS; motor++) {
			motors[motor] += effectiveness[row][motor] * scale;
		}
	}
}
