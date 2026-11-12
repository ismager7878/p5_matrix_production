uint8 OFFLINE=0
uint8 IDLE=1
uint8 BUSY=2
uint8 MAINTENANCE=3
uint8 FAULT=4

uint8 MOUNT_BACK = 0
uint8 LASER = 1
uint8 INSPECTION = 2
uint8 MOUNT_PCB = 3
uint8 MOUNT_FUSE = 4
uint8 MOUNT_FRONT = 5
uint8 UNLOAD_PHONE = 6

builtin_interfaces/Time stamp
string station_identifier
uint8 state
uint8[10] supported_operations
flextrix_msgs/SignalDescriptor[<=20] signals