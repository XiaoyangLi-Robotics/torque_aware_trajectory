# The first moment a trajectory is over one kind of limit.

# "torque": value, limit and excess in Nm.
# "speed": in rad/s.
# "velocity_step": the velocity jumps at a point, which no arm can follow;
# value is the jump in rad/s, limit is 0 and excess is its size.
string kind
# Since the start of the trajectory, as time_from_start. The first instant
# looked at that is over; the crossing itself is less than one step
# earlier, 0.1 ms where the controller's motion was judged.
float64 time_from_start_sec
# The joint that is furthest over at that moment, by its share of the limit.
string joint
# Signed.
float64 value
float64 limit
# How far past the limit: the size of value, less limit. The limit is the
# published one, whatever the node's tolerance is; the plugin's speed
# limit is scaled by the request's max_velocity_scaling_factor.
float64 excess
