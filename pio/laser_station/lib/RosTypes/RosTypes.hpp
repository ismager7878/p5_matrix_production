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
        MOUNT_BACK = 0,
        LASER = 1,
        INSPECTION = 2,
        MOUNT_PCB = 3,
        MOUNT_FUSE = 4,
        MOUNT_FRONT = 5,
        UNLOAD_PHONE = 6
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
        std::vector<SignalDescriptor> signals;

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