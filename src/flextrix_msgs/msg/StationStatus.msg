uint8 OFFLINE=0
uint8 IDLE=1
uint8 BUSY=2
uint8 MAINTENANCE=3
uint8 FAULT=4

# Process types, used in supported_operations and capacity_keys
uint8 DRILL_HOLE = 1
uint8 INSPECTION = 2
uint8 MOUNT_PCB = 3
uint8 MOUNT_FUSE = 4
uint8 UNLOAD_PHONE = 6

# Back cover, one type per colour
uint8 MOUNT_BACK_BLACK = 10
uint8 MOUNT_BACK_WHITE = 11
uint8 MOUNT_BACK_BLUE = 12
uint8 MOUNT_BACK_RED = 13
uint8 MOUNT_BACK_GREEN = 14
uint8 MOUNT_BACK_YELLOW = 15

# Front cover, one type per colour
uint8 MOUNT_FRONT_BLACK = 20
uint8 MOUNT_FRONT_WHITE = 21
uint8 MOUNT_FRONT_BLUE = 22
uint8 MOUNT_FRONT_RED = 23
uint8 MOUNT_FRONT_GREEN = 24
uint8 MOUNT_FRONT_YELLOW = 25

builtin_interfaces/Time stamp
string station_identifier
uint8 state

string controller_name

uint8[] supported_operations
uint8[] max_capacity_keys
uint32[] max_capacity_values

string robot_ip

string position
int16 rotation

flextrix_msgs/SignalDescriptor[] signals
