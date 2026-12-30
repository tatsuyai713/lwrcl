#pragma once

#include <cstddef>
#include <limits>

namespace image_example
{
  // OpenCV takes signed dimensions and expects all rows, including padding, to be accessible.
  template <typename Image>
  bool valid_layout(const Image &image, std::size_t channels)
  {
    const auto limit = static_cast<unsigned>(std::numeric_limits<int>::max());
    return image.width > 0 && image.width <= limit && image.height > 0 && image.height <= limit &&
           channels > 0 && image.width <= image.step / channels &&
           image.step <= image.data.size() / image.height;
  }
}
