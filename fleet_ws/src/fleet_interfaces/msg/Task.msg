# A unit of work handled by the fleet.

# --- status values ---
uint8 STATUS_PENDING=0
uint8 STATUS_ASSIGNED=1
uint8 STATUS_IN_PROGRESS=2
uint8 STATUS_COMPLETED=3
uint8 STATUS_FAILED=4
uint8 STATUS_CANCELLED=5

# --- task types ---
uint8 TYPE_DELIVERY=0
uint8 TYPE_CHARGE=1

string id
uint8 task_type
geometry_msgs/PoseStamped pickup_pose   # for TYPE_CHARGE: the dock pose
geometry_msgs/PoseStamped drop_pose     # unused for TYPE_CHARGE
string pickup_station
string drop_station
uint8 priority                          # 1 (low) .. 5 (urgent)
uint8 status
string assigned_robot
builtin_interfaces/Time created_at
uint32 retries
