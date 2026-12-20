// Pure image logic for process_image: no ROS types, so it can be unit tested.
#ifndef BALL_CHASER_BALL_DETECTION_H
#define BALL_CHASER_BALL_DETECTION_H

#include <cstddef>
#include <cstdint>

namespace ball_chaser
{

struct Detection
{
  bool found = false;
  std::size_t pixels = 0;  // how many white pixels
  double column = -1.0;    // mean column of the white pixels, in pixels (0 .. width-1)
};

// Scan a packed 3-channel image (rgb8 or bgr8: white is 255,255,255 in both).
// `step` is the length of one row in BYTES and can be larger than width * 3
// (row padding), so a pixel is at data[row * step + col * 3 .. + 2].
inline Detection findWhite(const std::uint8_t* data, std::size_t height, std::size_t width, std::size_t step,
                           std::uint8_t threshold = 255)
{
  Detection d;
  double column_sum = 0.0;
  for (std::size_t row = 0; row < height; ++row)
  {
    const std::uint8_t* line = data + row * step;
    for (std::size_t col = 0; col < width; ++col)
    {
      const std::uint8_t* px = line + col * 3;
      if (px[0] >= threshold && px[1] >= threshold && px[2] >= threshold)
      {
        ++d.pixels;
        column_sum += static_cast<double>(col);
      }
    }
  }
  if (d.pixels > 0)
  {
    d.found = true;
    d.column = column_sum / static_cast<double>(d.pixels);
  }
  return d;
}

enum class Region
{
  None,
  Left,
  Middle,
  Right
};

// Which third of the image the ball is in.
inline Region regionOf(const Detection& d, std::size_t width)
{
  if (!d.found || width == 0)
    return Region::None;
  const double third = static_cast<double>(width) / 3.0;
  if (d.column < third)
    return Region::Left;
  if (d.column < 2.0 * third)
    return Region::Middle;
  return Region::Right;
}

struct Command
{
  double linear_x = 0.0;
  double angular_z = 0.0;
};

// REP 103: x forward, z up, so a positive angular_z turns LEFT (counter-clockwise).
inline Command commandFor(Region region, double linear_speed, double angular_speed)
{
  Command c;
  switch (region)
  {
    case Region::Left:
      c.angular_z = angular_speed;
      break;
    case Region::Middle:
      c.linear_x = linear_speed;
      break;
    case Region::Right:
      c.angular_z = -angular_speed;
      break;
    case Region::None:
      break;  // no ball: stop
  }
  return c;
}

}  // namespace ball_chaser

#endif  // BALL_CHASER_BALL_DETECTION_H
