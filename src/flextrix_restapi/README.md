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

To publish a WiFi command with `esp_cmd.py`, set its ROS 2 parameters when starting the node:

```bash
ros2 run flextrix_restapi esp_cmd.py --ros-args -p command:=31
```

`command` accepts `30`, `31`, `32`, `33`, `34`, `35`, `36`, `39`-`48`, or `50` (default: `30`). The node republishes the command every second until the ESP32 acknowledges its command ID. This requires the updated ESP32 firmware and the bridge configuration exposing the `/ack` topic.