uint8 OFFLINE=0
uint8 IDLE=1
uint8 BUSY=2
uint8 MAINTENANCE=3
uint8 FAULT=4

# Process types, used in supported_operations and capacity_keys
uint8 LASER = 1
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

int8 status
string station_id

string position
int16 rotation

string operation_margins #Margin values for how much space is needed for the stations sequence of local operations(If it has any), and can either be symetric or defined for each side: Ex. "x_marign,y_margin" or "margin_top, margin_right, margin_bottom, margin_left".

# Remaining stock per process type: capacity_values[i] belongs to capacity_keys[i].
# -1 means unlimited, a process type without an entry is unlimited too
int8[] capacity_keys
int8[] capacity_values

uint8[<=32] supported_operations

float32 cycle_time