# Debt: main builds a static library named AttitudeControl and runs gtest.
# This copy is a host executable so the proportional-term test can run.

px4_add_module(
	MODULE modules__mc_att_control__AttitudeControl
	MAIN attitude_control
	SRCS
		AttitudeControl.cpp
		AttitudeControlTest.cpp
	)
