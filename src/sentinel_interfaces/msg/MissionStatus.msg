# Live status of the patrol mission, published by patrol_manager.

uint8 STATE_IDLE=0
uint8 STATE_NAVIGATING=1
uint8 STATE_DWELLING=2
uint8 STATE_PAUSED=3
uint8 STATE_COMPLETED=4
uint8 STATE_FAILED=5

builtin_interfaces/Time stamp
uint8 state
string state_name

string current_waypoint
uint32 waypoint_index
uint32 waypoint_count

uint32 loops_completed
uint32 goals_succeeded
uint32 goals_failed
uint32 retries_current_goal

# Distance left to the current goal, as reported by Nav2 feedback (m)
float32 distance_remaining
# True while the safety governor is blocking motion
bool safety_stop_active

geometry_msgs/Pose target_pose
