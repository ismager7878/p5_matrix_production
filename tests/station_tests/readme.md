After Launching program with the following command:

```bash
ros2 launch flextrix_bringup flextrix.launch.py ip:=<ip_address>
```

Run station tests with the following command:

```bash
ros2 run flextrix_pmc station_tester --ros-args -p namespace:=<namespace>
```