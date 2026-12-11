#ifndef RCUTILS__STRERROR_H_
#define RCUTILS__STRERROR_H_

#include <cerrno>
#include <cstring>

inline const char * rcutils_strerror(char * buffer, size_t buffer_size)
{
  if (buffer == nullptr || buffer_size == 0) {
    return "";
  }
  buffer[0] = '\0';
#if defined(_GNU_SOURCE) && defined(__GLIBC__)
  const char * msg = strerror_r(errno, buffer, buffer_size);
  if (msg != nullptr && msg != buffer) {
    std::strncpy(buffer, msg, buffer_size - 1);
    buffer[buffer_size - 1] = '\0';
  }
#else
  if (strerror_r(errno, buffer, buffer_size) != 0) {
    buffer[0] = '\0';
  }
  buffer[buffer_size - 1] = '\0';
#endif
  return buffer;
}

#endif  // RCUTILS__STRERROR_H_
