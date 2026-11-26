# Periodic status report of a single robot (published at 2 Hz by robot_agent).

uint8 STATE_IDLE=0
uint8 STATE_TO_PICKUP=1
uint8 STATE_TO_DROP=2
uint8 STATE_CHARGING=3
uint8 STATE_ERROR=4
uint8 STATE_LOADING=5
uint8 STATE_UNLOADING=6
uint8 STATE_TO_CHARGER=7

std_msgs/Header header
string robot_id
geometry_msgs/PoseStamped pose          # in the shared "map" frame
float32 battery                         # percent, 0..100
uint8 state
string current_task
float64 distance_traveled               # metres since start-up
bool on_hold                            # true while yielding to traffic control
bool localized                          # false until AMCL pose is received
