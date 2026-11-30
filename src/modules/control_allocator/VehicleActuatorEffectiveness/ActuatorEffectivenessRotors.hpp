#pragma once

// Quad-X slice of main's ActuatorEffectivenessRotors. Four motors, each
// column of the effectiveness matrix is the roll, pitch, yaw, and thrust
// that motor produces. allocate() is the unsaturated mix of those columns.
// main also handles other geometries, tilt, and sequential desaturation.

class ActuatorEffectivenessRotors
{
public:
	static constexpr int NUM_MOTORS = 4;
	static constexpr int NUM_AXES = 6;

	// Rows: roll, pitch, yaw, thrust X, thrust Y, thrust Z. Columns: motors.
	// Motor order, FRD: 0 front-right, 1 rear-left, 2 front-left, 3 rear-right.
	static void computeEffectivenessMatrix(float effectiveness[NUM_AXES][NUM_MOTORS]);

	// torque is body FRD. thrust_z is body FRD; negative is upward.
	// Writes one command per motor. Rows of the Quad-X matrix are orthogonal,
	// so each demand is spread with that row and the four demands add.
	static void allocate(const float torque[3], float thrust_z, float motors[NUM_MOTORS]);
};
