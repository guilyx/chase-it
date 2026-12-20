// process_image: looks for a white ball in the camera image and asks
// drive_bot (through the /ball_chaser/command_robot service) to turn
// towards it, drive at it, or stop when it is out of sight.
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>

#include "ball_chaser/DriveToTarget.h"
#include "ball_chaser/ball_detection.h"

namespace
{
ros::ServiceClient client;
double linear_speed = 0.5;
double angular_speed = 0.2;

// The last command drive_bot accepted, so a still scene doesn't call the
// service 30 times a second with the same numbers.
bool have_last = false;
ball_chaser::Command last;

void driveRobot(const ball_chaser::Command& cmd)
{
  if (have_last && cmd.linear_x == last.linear_x && cmd.angular_z == last.angular_z)
    return;

  ball_chaser::DriveToTarget srv;
  srv.request.linear_x = cmd.linear_x;
  srv.request.angular_z = cmd.angular_z;
  if (!client.call(srv))
  {
    ROS_ERROR("Failed to call service %s", client.getService().c_str());
    return;  // try again on the next frame
  }
  last = cmd;
  have_last = true;
}

void processImageCallback(const sensor_msgs::ImageConstPtr& img)
{
  namespace enc = sensor_msgs::image_encodings;
  if (img->encoding != enc::RGB8 && img->encoding != enc::BGR8)
  {
    ROS_ERROR_THROTTLE(5.0, "Expected rgb8 or bgr8 image, got %s: stopping", img->encoding.c_str());
    driveRobot({});
    return;
  }
  if (img->step < img->width * 3 || img->data.size() < static_cast<std::size_t>(img->step) * img->height)
  {
    ROS_ERROR_THROTTLE(5.0, "Malformed image (step %u, width %u, %zu bytes): stopping", img->step, img->width,
                       img->data.size());
    driveRobot({});
    return;
  }

  const ball_chaser::Detection ball = ball_chaser::findWhite(img->data.data(), img->height, img->width, img->step);
  const ball_chaser::Region region = ball_chaser::regionOf(ball, img->width);

  if (region == ball_chaser::Region::None)
    ROS_INFO_THROTTLE(2.0, "White ball out of sight: stopping");
  else
    ROS_INFO_THROTTLE(2.0, "White ball at column %.0f of %u (%zu px): driving towards it", ball.column, img->width,
                      ball.pixels);

  driveRobot(ball_chaser::commandFor(region, linear_speed, angular_speed));
}
}  // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "process_image");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  pnh.param("linear_speed", linear_speed, linear_speed);
  pnh.param("angular_speed", angular_speed, angular_speed);

  const std::string service = "/ball_chaser/command_robot";
  ROS_INFO("Waiting for %s", service.c_str());
  ros::service::waitForService(service);
  client = nh.serviceClient<ball_chaser::DriveToTarget>(service);

  ros::Subscriber sub = nh.subscribe("/camera/rgb/image_raw", 1, processImageCallback);
  ros::spin();
  return 0;
}
