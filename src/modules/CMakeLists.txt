# Debt: main adds every module. This copy reaches the rigid-body simulator,
# the proportional attitude law, and the Quad-X mixer.

add_subdirectory(simulation)
add_subdirectory(mc_att_control)
add_subdirectory(control_allocator)
