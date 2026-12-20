# Debt: main adds every module. This copy reaches the rigid-body simulator,
# the attitude and rate modules, the Quad-X mixer, and the arming gate.

add_subdirectory(simulation)
add_subdirectory(mc_att_control)
add_subdirectory(mc_rate_control)
add_subdirectory(control_allocator)
add_subdirectory(commander)
