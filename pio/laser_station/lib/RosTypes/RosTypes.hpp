#include <Arduino.h>
#include <vector>

namespace RosTypes {
    
    //Status constants
    enum Status {
        OFFLINE=0,
        IDLE=1,
        BUSY=2,
        MAINTENANCE=3,
        FAULT=4,
        WAITING_FOR_ROS=5
    };
    // Suported operations constants
    enum Operation {
        DRILL_HOLE = 1,
        INSPECTION = 2,
        MOUNT_PCB = 3,
        MOUNT_FUSE = 4,
        UNLOAD_PHONE = 6,
        MOUNT_BACK_BLACK = 10,
        MOUNT_BACK_WHITE = 11,
        MOUNT_BACK_BLUE = 12,
        MOUNT_BACK_RED = 13,
        MOUNT_BACK_GREEN = 14,
        MOUNT_BACK_YELLOW = 15,
        MOUNT_FRONT_BLACK = 20,
        MOUNT_FRONT_WHITE = 21,
        MOUNT_FRONT_BLUE = 22,
        MOUNT_FRONT_RED = 23,
        MOUNT_FRONT_GREEN = 24,
        MOUNT_FRONT_YELLOW = 25
    };

        struct Parameter{

        uint8_t type;

        int64_t int_value;
        double float_value;
        String string_value;
        bool bool_value;

    };

    struct SignalDescriptor {
        String name;
        uint8_t direction;
        Parameter value;
    };

    struct StatusMsg {
        String station_identifier;
        Status state;
        std::vector<Operation> supported_operations;
        String controller_name;

        std::vector<SignalDescriptor> signals;

        String robot_ip;

        String postion;
        int16_t rotation;

        std::vector<uint8_t> capacity_keys;
        std::vector<uint32_t> capacity_values;

        StatusMsg(String id, Status s, std::vector<Operation> ops, std::vector<SignalDescriptor> sigs)
            : station_identifier(id), state(s), supported_operations(ops), signals(sigs) {}

    };


    enum ParameterType {
        BOOLEAN = 1,
        INTEGER = 2,
        FLOAT = 3,
        STRING = 4
    };


}