// drive_bot: offers the /ball_chaser/command_robot service and turns each
// request into a geometry_msgs/Twist on /cmd_vel, which the Gazebo
// differential-drive plugin turns into wheel speeds.
#include <string>

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>

#include "ball_chaser/DriveToTarget.h"

namespace
{
ros::Publisher motor_command_publisher;

bool handleDriveRequest(ball_chaser::DriveToTarget::Request& request, ball_chaser::DriveToTarget::Response& response)
{
  geometry_msgs::Twist cmd_vel;
  cmd_vel.linear.x = request.linear_x;
  cmd_vel.angular.z = request.angular_z;
  motor_command_publisher.publish(cmd_vel);

  response.msg_feedback =
      "Sent linear_x = " + std::to_string(request.linear_x) + ", angular_z = " + std::to_string(request.angular_z);
  ROS_INFO_STREAM(response.msg_feedback);
  return true;
}
}  // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "drive_bot");
  ros::NodeHandle n;

  motor_command_publisher = n.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
  ros::ServiceServer service = n.advertiseService("/ball_chaser/command_robot", handleDriveRequest);
  ROS_INFO("Ready to send wheel commands");

  ros::spin();
  return 0;
}
