#!/usr/bin/env python3
"""Publish the uncorrected Gazebo Classic poses for the benchmark recorder."""
import rospy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from std_msgs.msg import Header


def main():
    rospy.init_node('ground_truth')
    outputs = {ns: rospy.Publisher('/' + ns + '/gt_pose', Odometry, queue_size=1)
               for ns in rospy.get_param('~robots')}

    def receive(msg):
        stamp = rospy.Time.now()
        for index, name in enumerate(msg.name):
            if name in outputs:
                odom = Odometry(header=Header(stamp=stamp, frame_id='world'),
                                child_frame_id=name + '/base_footprint')
                odom.pose.pose = msg.pose[index]
                odom.twist.twist = msg.twist[index]
                outputs[name].publish(odom)

    subscriber = rospy.Subscriber('/gazebo/model_states', ModelStates, receive, queue_size=1)
    rospy.spin()
    subscriber.unregister()


if __name__ == '__main__':
    main()
