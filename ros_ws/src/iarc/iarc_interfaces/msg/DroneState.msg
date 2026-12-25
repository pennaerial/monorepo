# Broadcast by each IARC drone on /shared/drone_state so the other drones can avoid it.
# Position is PX4's EKF global position; receivers convert it to their own local NED frame.

builtin_interfaces/Time stamp       # publisher's ROS time when sampled
string vehicle_name                 # e.g. "uav_0"
uint32 seq                          # monotonically increasing sequence number
bool armed                          # true while PX4 is armed (disarmed drones sit on the ground)
bool tracking                       # true while following a trajectory and yielding to lower IDs;
                                    # false when hovering/taking off/landing/stopping (everyone avoids it)

# --- Position (EKF global position) ---
float64 lat                         # degrees
float64 lon                         # degrees
float32 alt                         # metres above mean sea level
float32 eph                         # horizontal position accuracy, metres
float32 epv                         # vertical position accuracy, metres

# --- Velocity ---
float32[3] velocity_ned             # north, east, down, m/s

# --- Planned path (optional; relative NED offsets from lat/lon/alt, plan_dt apart) ---
# Empty means no plan attached; receivers fall back to constant-velocity prediction.
float32 plan_dt                     # s between planned points
float32[] plan_north                # m, north offset from current position at each step
float32[] plan_east                 # m, east offset from current position at each step
float32[] plan_down                 # m, down offset from current position at each step
