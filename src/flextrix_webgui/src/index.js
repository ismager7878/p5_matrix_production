import rclnodejs from 'rclnodejs';

await rclnodejs.init();
const node = new rclnodejs.Node('publisher_example_node');
const publisher = node.createPublisher('std_msgs/msg/String', 'topic');
publisher.publish(`Hello ROS 2 from rclnodejs`);

const timer = node.createTimer(BigInt(1000) * 1000000n, () => {
    publisher.publish(`Hello ROS 2 from rclnodejs`);
    node.getLogger().info('Publishing: Hello ROS 2 from rclnodejs');
});


timer.reset();

node.spin();
