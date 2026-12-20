# Debt: main builds this as a static library and links the full SIH sources.
# This copy is a host executable. It also links the attitude and rate modules
# so the closed-loop test can run in this process.

px4_add_module(
	MODULE modules__simulation__simulator_sih
	MAIN simulator_sih
	SRCS
		sih.cpp
		../../mc_att_control/mc_att_control_main.cpp
		../../mc_att_control/AttitudeControl/AttitudeControl.cpp
		../../mc_rate_control/MulticopterRateControl.cpp
		../../../lib/rate_control/rate_control.cpp
	)
