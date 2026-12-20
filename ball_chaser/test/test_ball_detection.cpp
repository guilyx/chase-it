#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "ball_chaser/ball_detection.h"

using ball_chaser::Detection;
using ball_chaser::Region;

namespace
{
// A black rgb8 image whose rows are `pad` bytes longer than width * 3.
struct Image
{
  std::size_t width, height, step;
  std::vector<std::uint8_t> data;

  Image(std::size_t w, std::size_t h, std::size_t pad = 0) : width(w), height(h), step(w * 3 + pad), data(step * h, 0)
  {
  }

  void set(std::size_t row, std::size_t col, std::uint8_t r, std::uint8_t g, std::uint8_t b)
  {
    std::uint8_t* px = &data[row * step + col * 3];
    px[0] = r;
    px[1] = g;
    px[2] = b;
  }

  Detection detect() const
  {
    return ball_chaser::findWhite(data.data(), height, width, step);
  }
};
}  // namespace

TEST(FindWhite, EmptyImageHasNoBall)
{
  Image img(9, 4);
  EXPECT_FALSE(img.detect().found);
  EXPECT_EQ(ball_chaser::regionOf(img.detect(), img.width), Region::None);
}

// The original code tested single bytes: a pure red pixel (255,0,0) counted as "white".
TEST(FindWhite, OneSaturatedChannelIsNotWhite)
{
  Image img(9, 4);
  img.set(1, 1, 255, 0, 0);
  img.set(2, 4, 0, 255, 0);
  img.set(3, 7, 0, 0, 255);
  EXPECT_FALSE(img.detect().found);
}

TEST(FindWhite, AllThreeChannelsMakeWhite)
{
  Image img(9, 4);
  img.set(2, 7, 255, 255, 255);
  const Detection d = img.detect();
  ASSERT_TRUE(d.found);
  EXPECT_EQ(d.pixels, 1u);
  EXPECT_DOUBLE_EQ(d.column, 7.0);
}

// Byte column != pixel column: byte 21 of a row is pixel 7, channel 0.
TEST(FindWhite, ColumnIsInPixelsNotBytes)
{
  Image img(30, 2);
  img.set(0, 10, 255, 255, 255);
  EXPECT_DOUBLE_EQ(img.detect().column, 10.0);
  EXPECT_EQ(ball_chaser::regionOf(img.detect(), img.width), Region::Middle);
}

// Padding bytes at the end of a row are not pixels, even if they are 255.
TEST(FindWhite, RowPaddingIsIgnored)
{
  Image img(4, 3, 5);
  for (std::size_t row = 0; row < img.height; ++row)
    for (std::size_t b = img.width * 3; b < img.step; ++b)
      img.data[row * img.step + b] = 255;
  EXPECT_FALSE(img.detect().found);

  img.set(2, 3, 255, 255, 255);  // last pixel of the last row
  ASSERT_TRUE(img.detect().found);
  EXPECT_DOUBLE_EQ(img.detect().column, 3.0);
}

TEST(FindWhite, ColumnIsTheMeanOfTheBall)
{
  Image img(30, 3);
  for (std::size_t col = 20; col <= 26; ++col)
    img.set(1, col, 255, 255, 255);
  const Detection d = img.detect();
  EXPECT_EQ(d.pixels, 7u);
  EXPECT_DOUBLE_EQ(d.column, 23.0);
  EXPECT_EQ(ball_chaser::regionOf(d, img.width), Region::Right);
}

TEST(RegionOf, Thirds)
{
  Detection d;
  d.found = true;
  d.column = 0.0;
  EXPECT_EQ(ball_chaser::regionOf(d, 30), Region::Left);
  d.column = 9.9;
  EXPECT_EQ(ball_chaser::regionOf(d, 30), Region::Left);
  d.column = 10.0;
  EXPECT_EQ(ball_chaser::regionOf(d, 30), Region::Middle);
  d.column = 19.9;
  EXPECT_EQ(ball_chaser::regionOf(d, 30), Region::Middle);
  d.column = 20.0;
  EXPECT_EQ(ball_chaser::regionOf(d, 30), Region::Right);
  d.column = 29.0;
  EXPECT_EQ(ball_chaser::regionOf(d, 30), Region::Right);
}

TEST(CommandFor, TurnsTowardsTheBallAndStopsWithoutIt)
{
  const auto left = ball_chaser::commandFor(Region::Left, 0.5, 0.2);
  EXPECT_DOUBLE_EQ(left.linear_x, 0.0);
  EXPECT_GT(left.angular_z, 0.0);  // counter-clockwise = left (REP 103)

  const auto right = ball_chaser::commandFor(Region::Right, 0.5, 0.2);
  EXPECT_DOUBLE_EQ(right.linear_x, 0.0);
  EXPECT_LT(right.angular_z, 0.0);

  const auto ahead = ball_chaser::commandFor(Region::Middle, 0.5, 0.2);
  EXPECT_DOUBLE_EQ(ahead.linear_x, 0.5);
  EXPECT_DOUBLE_EQ(ahead.angular_z, 0.0);

  const auto none = ball_chaser::commandFor(Region::None, 0.5, 0.2);
  EXPECT_DOUBLE_EQ(none.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(none.angular_z, 0.0);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
