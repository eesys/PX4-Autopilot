# Debt: main builds the commander module as a static library.
# This copy is a host executable so the arming test can run.

px4_add_module(
	MODULE modules__commander
	MAIN commander
	SRCS
		Commander.cpp
	)
