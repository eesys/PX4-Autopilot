# Debt: main builds this into the control_allocator library and runs gtest.
# This copy is a host executable so the Quad-X mix test can run.

px4_add_module(
	MODULE modules__control_allocator__VehicleActuatorEffectiveness
	MAIN actuator_effectiveness_rotors
	SRCS
		ActuatorEffectivenessRotors.cpp
		ActuatorEffectivenessRotorsTest.cpp
	)
