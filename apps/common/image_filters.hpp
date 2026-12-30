#pragma once

#include <memory>
#include <opencv2/imgproc.hpp>
#include "image_layout.hpp"

namespace image_example
{
  enum class Filter { Mono, Edge };

  template<class Image>
  std::shared_ptr<Image> filter_image(Image &image, Filter filter)
  {
    const bool mono = filter == Filter::Mono;
    if (mono ? (image.encoding != "rgb8" && image.encoding != "bgr8") : image.encoding != "mono8")
      return {};
    if (!valid_layout(image, mono ? 3 : 1)) return {};

    // In-process subscribers can retain earlier frames. Write directly into a new,
    // tightly packed output message and respect input row padding.
    auto output = std::make_shared<Image>();
    output->header = image.header;
    output->width = image.width;
    output->height = image.height;
    output->encoding = "mono8";
    output->is_bigendian = false;
    output->step = image.width;
    output->data.resize(static_cast<std::size_t>(output->step) * output->height);

    const int width = static_cast<int>(image.width);
    const int height = static_cast<int>(image.height);
    const cv::Mat input(height, width, mono ? CV_8UC3 : CV_8UC1, image.data.data(), image.step);
    cv::Mat result(height, width, CV_8UC1, output->data.data());
    if (mono)
      cv::cvtColor(input, result, image.encoding == "rgb8" ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
    else
      cv::Canny(input, result, 50, 150);
    return output;
  }
}
