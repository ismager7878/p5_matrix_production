import rclnodejs from 'rclnodejs';

await rclnodejs.init();
const node = new rclnodejs.Node('subscriber_example_node');
const subscriber = node.createSubscription('std_msgs/msg/String', 'topic', (msg) => {
    node.getLogger().info(`Received message: ${msg.data}`);
    publisher.publish(`I have seen your message: ${msg.data}`);
});

const publisher = node.createPublisher('std_msgs/msg/String', 'response_topic');


node.spin();
