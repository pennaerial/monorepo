# Broadcast by each IARC drone on /shared/drone_state so the other drones can avoid it.
# Position is PX4's EKF global position; receivers convert it to their own local NED frame.

builtin_interfaces/Time stamp       # publisher's ROS time when sampled
string vehicle_name                 # e.g. "uav_0"
uint32 seq                          # monotonically increasing sequence number
bool armed                          # true while PX4 is armed (disarmed drones sit on the ground)

# --- Position (EKF global position) ---
float64 lat                         # degrees
float64 lon                         # degrees
float32 alt                         # metres above mean sea level
float32 eph                         # horizontal position accuracy, metres
float32 epv                         # vertical position accuracy, metres

# --- Velocity ---
float32[3] velocity_ned             # north, east, down, m/s
