How to launch PCB_station

1. Make sure the flip switch is turn off

2. Power on the ESP32 mounted onto the PCB_station

3. On your computer, connect to the WiFi "TP_Link_285E" using the password "gruppe543"

4. Build and enter the container by entering CTRL+SHIFT+P, entering >rebuild (autocorrect... sumn sumn)

5. Build and source the directory

``` 
colcon build
source install/setup.bash 
```

6. Run the ros2 launch script "restapi.launch.py using: 

``` ros2 launch flextrix_restapi restapi.launch.py ```

7. Run a split terminal, and run this command to dispense 1 PCB:

``` ros2 topic pub --once /station_esp/e4e11ae12a2c47d5a2bcf0abd56f2059/cmd std_msgs/String {"data: activate"} ```

`restapi.launch.py` starts two persistent signal-service nodes. Call the scalar service with a `rcl_interfaces/ParameterValue` for `value`. Its `type` field determines the signal's wire type:

```bash
ros2 service call   \
  /station_esp/a401326602484881b0a2dae3b7a99bff/call_send_to_esp \
  flextrix_msgs/srv/SendSignalDescriptor \
  "{signal_name: string_array_test, value: {type: 9, string_array_value: ['Hello','World']}}"
```

```bash
ros2 service call \
  /station_esp/a401326602484881b0a2dae3b7a99bff/call_send_to_esp \
  flextrix_msgs/srv/SendSignalDescriptor \
  "{signal_name: byte_array_test, value: {type: 5, integer_array_value: [0, 1]}}"
```


The `value.type` field uses `rcl_interfaces/ParameterType` codes: bool `1`, integer `2`, double `3`, string `4`, byte array `5`, bool array `6`, integer array `7`, double array `8`, and string array `9`. Set the matching value field in `ParameterValue`.

To send multiple signals in one command, use the array service. `values` must be a typed array and `value_types` is optional (an empty array means infer the wire type for each value):

```bash
ros2 service call \
  /station_esp/a401326602484881b0a2dae3b7a99bff/call_send_to_esp_array \
  flextrix_msgs/srv/SendSignalDescriptors \
  "{signal_names: ['servo_A_pos', 'servo_B_pos'], values: {type: 7, integer_array_value: [110, 110]}, value_types: [2, 2]}"
```

Both services publish to the bridge's `send_to_esp` topic and retry the active command every second. Accepted requests are queued; each `StationStatus` received on `receive_from_esp` advances the queue. Status messages are not correlated with commands and may be periodic, so a response or status does not prove that the ESP32 received or applied a command. Values in one array request must share an array type. The scalar service can send one signal with an array value.