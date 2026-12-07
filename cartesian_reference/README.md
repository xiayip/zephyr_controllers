# Cartesian reference geometry and timing

This Eigen-only library samples a natural cubic TCP pose curve with a quintic
progress law. It has no controller, ROS graph or task state. The caller supplies
velocity, acceleration, jerk and optional chord-deviation bounds, and may supply
a unit direction with a one-sided velocity bound. Times are relative seconds.

Applications can send the result to a timed reference interface. Changing the
reference timing changes desired speed; actual motion remains subject to the
tracking controller, hardware limits and load. This library does not check
collisions or authorize robot motion.

The original conservative timing remains the default. Local derivative bounds
are opt-in. The OCS2/MPC legacy untimed path API reuses the same implementation;
it does not configure application-specific directional limits.

`Pose.h` and `RelativeEstimator.h` provide backend-independent SE(3) geometry
and stationary visual-target estimation for task acquisition. Camera motion,
observation age, covariance and orientation locking retain their regression tests.
They do not depend on any robot controller or task server.
