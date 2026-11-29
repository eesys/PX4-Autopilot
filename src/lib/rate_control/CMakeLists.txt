# Debt: main builds a static library named RateControl and runs gtest.
# This copy is a host executable so the rate-to-torque test can run.

px4_add_module(
	MODULE lib__rate_control
	MAIN rate_control
	SRCS
		rate_control.cpp
		rate_control_test.cpp
	)
