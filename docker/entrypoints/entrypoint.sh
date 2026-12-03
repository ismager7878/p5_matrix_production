#!/bin/bash

cd /home/ws
colcon build
source /home/ws/install/setup.bash
echo "source /opt/ros/jazzy/setup.bash" >> /home/rosdev/.bashrc
echo "source /home/ws/install/setup.bash" >> /home/rosdev/.bashrc

echo "Launching Stuff"

bash