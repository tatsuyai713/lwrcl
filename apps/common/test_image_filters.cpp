// c++ -std=c++17 test_image_filters.cpp $(pkg-config --cflags --libs opencv4) && ./a.out
#include <cassert>
#include <cstdint>
#include <string>
#include <vector>
#include "image_filters.hpp"
#include "../advanced/src/pipeline_utils.hpp"

struct Image {
  int header;
  std::uint32_t width, height, step;
  std::string encoding;
  bool is_bigendian;
  std::vector<std::uint8_t> data;
};

int main()
{
  assert(pipeline::frame_period(30).count() == 33333333);
  assert(pipeline::frame_period(0.5).count() == 2000000000);
  for (double fps : {0., -1., 1e10, 1e-30, std::nan("")}) {
    try { pipeline::frame_period(fps); assert(false); }
    catch (const std::invalid_argument &) {}
  }
  assert(pipeline::checked_pixels(1280, 720, 3) == 921600);
  try { pipeline::checked_pixels(65536, 65536, 3); assert(false); }
  catch (const std::invalid_argument &) {}
  assert(!pipeline::is_keyframe(0, 1));
  assert(pipeline::is_keyframe(1, 1));
  assert(pipeline::is_keyframe(2, 1));
  assert(!pipeline::is_keyframe(30, 30));
  assert(pipeline::is_keyframe(31, 30));
  assert(std::string(pipeline::diagnostic_level(255)) == "UNKNOWN");

  using image_example::Filter;
  Image input{17, 1, 2, 5, "rgb8", false, {255, 0, 0, 0, 0, 0, 0, 255, 0, 0}};
  auto rgb = filter_image(input, Filter::Mono);
  input.encoding = "bgr8";
  auto bgr = filter_image(input, Filter::Mono);
  assert(rgb->data == std::vector<std::uint8_t>({76, 29}));
  assert(bgr->data == std::vector<std::uint8_t>({29, 76}));
  assert(rgb->step == 1 && rgb->header == 17 && rgb->encoding == "mono8");
  assert(!filter_image(input, Filter::Edge));
  input.data.pop_back();
  assert(!filter_image(input, Filter::Mono));

  Image edge{23, 8, 8, 10, "mono8", false, std::vector<std::uint8_t>(80, 255)};
  for (int row = 0; row < 8; ++row)
    for (int col = 0; col < 4; ++col) edge.data[row * 10 + col] = 0;
  auto result = filter_image(edge, Filter::Edge);
  assert(result->step == 8 && result->data.size() == 64 && result->header == 23);
  for (int i = 0; i < 64; ++i) assert(result->data[i] == (i % 8 == 3 ? 255 : 0));
  edge.step = 7;
  assert(!filter_image(edge, Filter::Edge));
}
