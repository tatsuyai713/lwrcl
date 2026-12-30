#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace pipeline
{
  // The serialized sequence length and Image::step are both uint32.
  inline std::uint32_t checked_pixels(int width, int height, unsigned channels)
  {
    if (width <= 0 || height <= 0 || channels == 0 ||
        static_cast<unsigned>(width) > std::numeric_limits<std::uint32_t>::max() / channels / height)
      throw std::invalid_argument("Image dimensions exceed the payload range or are not positive");
    return static_cast<std::uint32_t>(width) * height;
  }

  inline std::chrono::nanoseconds frame_period(double fps)
  {
    if (!(fps > 0 && fps <= 1e9))
      throw std::invalid_argument("FPS must be positive and allow at least one nanosecond per frame");
    const double ns = 1e9 / fps;
    if (ns >= static_cast<double>(std::numeric_limits<std::int64_t>::max()))
      throw std::invalid_argument("Frame period exceeds the timer range");
    return std::chrono::nanoseconds(std::llround(ns));
  }

  inline bool is_keyframe(std::uint64_t frame, int interval)
  {
    return frame != 0 && interval > 0 && (frame - 1) % interval == 0;
  }

  inline const char *diagnostic_level(unsigned level)
  {
    constexpr const char *names[] = {"OK", "WARN", "ERROR", "STALE"};
    return level < 4 ? names[level] : "UNKNOWN";
  }
}
