#pragma once

#include "memory/buffer_handle.hpp"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/memfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <system_error>
#include <unistd.h>

namespace lwrcl::native
{
  inline int checked(int result, const char *operation)
  {
    if (result < 0) throw std::system_error(errno, std::generic_category(), operation);
    return result;
  }

  class Fd
  {
    int fd_;

  public:
    explicit Fd(int fd = -1) : fd_(fd) {}
    ~Fd() { if (fd_ >= 0) close(fd_); }
    Fd(const Fd &) = delete;
    Fd &operator=(const Fd &) = delete;
    Fd(Fd &&other) noexcept : fd_(std::exchange(other.fd_, -1)) {}
    int get() const { return fd_; }
  };

  inline constexpr int seals = F_SEAL_WRITE | F_SEAL_GROW | F_SEAL_SHRINK | F_SEAL_SEAL;

  inline std::shared_ptr<Fd> create_loan_fd()
  {
    // Take ownership before allocating the control block, which may throw.
    Fd fd(checked(syscall(SYS_memfd_create, "lwrcl", MFD_CLOEXEC | MFD_ALLOW_SEALING),
                  "memfd_create"));
    return std::make_shared<Fd>(std::move(fd));
  }

  // A writable loan is never exported. After commit even the sender cannot
  // truncate the backing object while another process is reading it.
  class SharedLoan
  {
    std::shared_ptr<Fd> fd_;
    size_t size_;
    uint8_t *ptr_ = nullptr;

  public:
    explicit SharedLoan(size_t size)
        : fd_(create_loan_fd()), size_(size)
    {
      if (!size || size > INT32_MAX) throw std::invalid_argument("Invalid loan size");
      checked(ftruncate(fd_->get(), size), "ftruncate");
      auto ptr = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_->get(), 0);
      if (ptr == MAP_FAILED) checked(-1, "mmap loan");
      ptr_ = static_cast<uint8_t *>(ptr);
#ifdef MADV_POPULATE_WRITE
      // Batch first-touch faults for large sequential writes. Older kernels
      // can ignore this optimization without affecting the loan or its seals.
      if (size >= 64 * 1024) (void)madvise(ptr_, size, MADV_POPULATE_WRITE);
#endif
    }
    SharedLoan(const SharedLoan &) = delete;
    SharedLoan &operator=(const SharedLoan &) = delete;
    ~SharedLoan() { if (ptr_) munmap(ptr_, size_); }
    uint8_t *data() const { return ptr_; }
    // The IPC sender only needs a descriptor when a separate local sample
    // already exists. Never hand out this descriptor until sealing succeeds.
    std::shared_ptr<Fd> seal();
    BufferHandle commit();
  };

  inline BufferHandle map_readonly(std::shared_ptr<Fd> fd, size_t size, bool dma = false)
  {
    if (!dma && (checked(fcntl(fd->get(), F_GET_SEALS), "get seals") & seals) != seals)
      throw std::invalid_argument("Unsealed shared buffer");
    struct stat st{};
    checked(fstat(fd->get(), &st), "fstat");
    if (!size || size > INT32_MAX || st.st_size < static_cast<off_t>(size))
      throw std::invalid_argument("Invalid buffer length");
    auto ptr = mmap(nullptr, size, PROT_READ, MAP_SHARED, fd->get(), 0);
    if (ptr == MAP_FAILED) checked(-1, "mmap read");
    if (dma)
    {
      dma_buf_sync sync{DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ};
      if (ioctl(fd->get(), DMA_BUF_IOCTL_SYNC, &sync) < 0)
      {
        const int error = errno;
        munmap(ptr, size);
        throw std::system_error(error, std::generic_category(), "DMA-BUF begin read");
      }
    }
    std::shared_ptr<const uint8_t> data(static_cast<uint8_t *>(ptr),
        [fd, size, dma](const uint8_t *p) {
          if (dma)
          {
            dma_buf_sync sync{DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ};
            while (ioctl(fd->get(), DMA_BUF_IOCTL_SYNC, &sync) < 0 && errno == EINTR) {}
          }
          munmap(const_cast<uint8_t *>(p), size);
        });
    return BufferHandle(std::move(data), size, fd->get(),
                        dma ? BufferKind::DmaBuf : BufferKind::SharedMemory);
  }

  // With an existing contiguous payload, write directly into the new memfd.
  // This avoids a writable mapping and faults on every destination page.
  inline BufferHandle sealed_copy(const uint8_t *data, size_t size)
  {
    if (!data || !size || size > INT32_MAX) throw std::invalid_argument("Invalid shared copy");
    auto fd = create_loan_fd();
    size_t offset = 0;
    while (offset < size)
    {
      auto n = pwrite(fd->get(), data + offset, size - offset, offset);
      if (n < 0 && errno == EINTR) continue;
      if (n < 0) checked(-1, "write memfd");
      if (!n) throw std::system_error(EIO, std::generic_category(), "short memfd write");
      offset += static_cast<size_t>(n);
    }
    checked(fcntl(fd->get(), F_ADD_SEALS, seals), "seal copy");
    return map_readonly(std::move(fd), size);
  }

  inline std::shared_ptr<Fd> SharedLoan::seal()
  {
    if (!ptr_) throw std::logic_error("Loan already committed");
    checked(munmap(ptr_, size_), "unmap loan");
    ptr_ = nullptr;
    checked(fcntl(fd_->get(), F_ADD_SEALS, seals), "seal loan");
    return std::move(fd_);
  }

  inline BufferHandle SharedLoan::commit()
  {
    return map_readonly(seal(), size_);
  }

  inline BufferHandle import_dmabuf(int fd, size_t size)
  {
    Fd copy(checked(fcntl(fd, F_DUPFD_CLOEXEC, 0), "duplicate DMA-BUF"));
    return map_readonly(std::make_shared<Fd>(std::move(copy)), size, true);
  }
} // namespace lwrcl::native
