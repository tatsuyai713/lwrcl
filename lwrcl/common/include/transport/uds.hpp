#pragma once

#include "transport/native_codec.hpp"
#include "memory/loan_reserve.hpp"
#include "transport/routing.hpp"
#include "transport/native_wait_set.hpp"
#include <atomic>
#include <chrono>
#include <dirent.h>
#include <mutex>
#include <sys/inotify.h>
#include <random>
#include <sys/socket.h>
#include <sys/un.h>
#include <typeinfo>

namespace lwrcl::native
{
  template <class T, bool Mapped = mapped_idl<T>>
  class Loan
  {
    std::unique_ptr<T> value_ = std::make_unique<T>();
  public:
    bool is_valid() const { return !!value_; }
    bool is_loaned() const { return false; }
    T &get()
    {
      if (!value_) throw std::logic_error("Loan already published");
      return *value_;
    }
    T *operator->() { return &get(); }
    T &operator*() { return get(); }
    std::unique_ptr<T> release()
    {
      get();
      return std::move(value_);
    }
  };

  template <class T>
  class Loan<T, true>
  {
    std::unique_ptr<SharedLoan> storage_;
    T *value_;
  public:
    Loan() : Loan(nullptr) {}
    explicit Loan(LoanReserve *reserve)
        : storage_(reserve ? reserve->borrow(sizeof(T)) : nullptr)
    {
      if (!storage_) storage_ = std::make_unique<SharedLoan>(sizeof(T));
      value_ = ::new (storage_->data()) T{};
    }
    Loan(const Loan &) = delete;
    Loan &operator=(const Loan &) = delete;
    bool is_valid() const { return value_ != nullptr; }
    bool is_loaned() const { return is_valid(); }
    T &operator*() { return get(); }
    T &get()
    {
      if (!value_) throw std::logic_error("Loan already published");
      return *value_;
    }
    T *operator->() { return &get(); }
    BufferHandle commit()
    {
      value_ = nullptr;
      return storage_->commit();
    }
  };

  template <class T>
  std::shared_ptr<const T> mapped_sample(const BufferHandle &buffer)
  {
    if constexpr (mapped_idl<T>)
    {
      if (buffer.kind() == BufferKind::SharedMemory && buffer.size() == sizeof(T))
        return std::shared_ptr<const T>(std::make_shared<BufferHandle>(buffer),
                                        reinterpret_cast<const T *>(buffer.data()));
    }
    throw std::invalid_argument("Incompatible fixed-size IDL loan");
  }

  inline std::string unique_id()
  {
    static std::atomic<uint64_t> next{0};
    return std::to_string(getpid()) + "-" + std::to_string(std::random_device{}()) +
           "-" + std::to_string(next++);
  }

  inline sockaddr_un address(const std::string &path)
  {
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (path.size() >= sizeof(addr.sun_path)) throw std::length_error("UDS path too long");
    std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
#ifdef __ANDROID__
    // A shell process cannot bind a filesystem socket on Android. Use an
    // abstract address and advertise it in the private domain directory.
    addr.sun_path[0] = '\0';
#endif
    return addr;
  }

  inline void remove_stale_endpoint(const std::string &path)
  {
    struct stat st{};
    if (lstat(path.c_str(), &st)) return;
#ifdef __ANDROID__
    if (S_ISREG(st.st_mode)) unlink(path.c_str());
#else
    if (S_ISSOCK(st.st_mode)) unlink(path.c_str());
#endif
  }

  inline int datagram()
  {
    return checked(socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0), "socket");
  }

  // The full key is also checked on receipt. The hash only indexes discovery.
  inline std::string prefix(const std::string &key)
  {
    uint64_t hash = 14695981039346656037ULL;
    for (unsigned char c : key) hash = (hash ^ c) * 1099511628211ULL;
    return "r" + std::to_string(hash) + "-";
  }

  template<class T>
  std::string channel(const std::string &topic)
  {
    return std::string("lwrcl/1/") + typeid(T).name() + ":" + topic;
  }

  class Receiver
  {
    std::string path_;
    Fd socket_{datagram()};
    // Allocated only for readers. The subscription serializes receive calls.
    std::shared_ptr<uint8_t> scratch_;  // an array (the NDK r23c libc++ for KitKat lacks shared_ptr<T[]>)

  public:
    Receiver(std::string path, WaitSet *wait) : path_(std::move(path))
    {
      auto addr = address(path_);
      if (wait) wait->add(socket_.get());
#ifdef __ANDROID__
      // Abstract socket names have no filesystem access controls.
      int enabled = 1;
      checked(setsockopt(socket_.get(), SOL_SOCKET, SO_PASSCRED, &enabled, sizeof(enabled)), "SO_PASSCRED");
#endif
      checked(bind(socket_.get(), reinterpret_cast<sockaddr *>(&addr), sizeof(addr)), "bind");
#ifdef __ANDROID__
      Fd marker(checked(open(path_.c_str(), O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC, 0600), "IPC marker"));
#endif
    }
    ~Receiver() { unlink(path_.c_str()); }

    bool receive(Packet &packet, bool share_inline = false, bool allow_unaligned = false)
    {
      if (scratch_.use_count() != 1) scratch_.reset(new uint8_t[packet_limit], std::default_delete<uint8_t[]>());
      iovec data{scratch_.get(), packet_limit};
#ifdef __ANDROID__
      alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int)) + CMSG_SPACE(sizeof(struct ucred))]{};
      bool same_uid = false;
#else
      alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))]{};
#endif
      msghdr msg{};
      msg.msg_iov = &data;
      msg.msg_iovlen = 1;
      msg.msg_control = control;
      msg.msg_controllen = sizeof(control);
      auto count = recvmsg(socket_.get(), &msg, MSG_DONTWAIT | MSG_CMSG_CLOEXEC);
      if (count < 0)
      {
        if (errno == EAGAIN || errno == EINTR) return false;
        checked(-1, "recvmsg");
      }
      int received = -1;
      for (auto c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c))
      {
#ifdef __ANDROID__
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_CREDENTIALS &&
            c->cmsg_len == CMSG_LEN(sizeof(struct ucred)))
        {
          struct ucred sender{};
          std::memcpy(&sender, CMSG_DATA(c), sizeof(sender));
          same_uid = sender.uid == geteuid();
        }
#endif
        if (c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_RIGHTS) continue;
        auto n = (c->cmsg_len - CMSG_LEN(0)) / sizeof(int);
        auto fds = reinterpret_cast<int *>(CMSG_DATA(c));
        for (size_t i = 0; i < n; ++i)
        {
          if (received < 0) received = fds[i];
          else close(fds[i]);
        }
      }
      Fd fd(received);
#ifdef __ANDROID__
      // Consume SCM_RIGHTS first so rejected datagrams cannot leak descriptors.
      if (!same_uid) return false;
#endif
      if (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) throw std::invalid_argument("Truncated datagram");
      if (count < static_cast<ssize_t>(header_size)) throw std::invalid_argument("Short packet");
      const auto mode = scratch_.get()[0];
      uint32_t size;
      std::memcpy(&size, scratch_.get() + 1, sizeof(size));
      size_t end = static_cast<size_t>(count);
      packet.payload = {};
      if (mode == 0)
      {
        if (received >= 0 || size > end - header_size) throw std::invalid_argument("Invalid inline packet");
        if (size)
        {
          end -= size;
          if (share_inline)
          {
            // Alias the receive storage for immediate decoding. An outstanding
            // reference prevents reuse even if the decoder retains a handle.
            auto *bytes = scratch_.get() + end;
            // CDR reads 16/32-bit fields through typed pointers. The wire key
            // has variable length, so realign only packets that need it.
            packet.metadata.assign(scratch_.get() + header_size, bytes);
            if (!allow_unaligned && end % alignof(uint32_t))
            {
              std::memmove(scratch_.get(), bytes, size);
              bytes = scratch_.get();
            }
            packet.payload = BufferHandle(std::shared_ptr<const uint8_t>(scratch_, bytes), size);
            return true;
          }
          else
          {
            std::unique_ptr<uint8_t[]> copy(new uint8_t[size]);
            std::memcpy(copy.get(), scratch_.get() + end, size);
            packet.payload = BufferHandle::take(std::move(copy), size);
          }
        }
      }
      else
      {
        if (received < 0 || mode > 2) throw std::invalid_argument("Invalid descriptor packet");
        packet.payload = map_readonly(std::make_shared<Fd>(std::move(fd)), size, mode == 2);
      }
      packet.metadata.assign(scratch_.get() + header_size, scratch_.get() + end);
      return true;
    }
  };

  // One snapshot per publisher, owned independently of concurrent sends.
  struct PeerCache
  {
    uint64_t generation = 0;
    std::shared_ptr<const std::vector<std::string>> paths;
  };

  // A live-peer count (graph queries such as count_subscribers()), rescanned when the directory
  // changes or after peer_count_ttl, whichever is first. The age bound catches peers that died
  // without removing their socket (no directory event; the probe then removes it).
  struct PeerCountCache
  {
    std::mutex mutex;
    bool valid = false;
    uint64_t generation = 0;
    std::chrono::steady_clock::time_point checked{};
    size_t count = 0;
  };
  constexpr std::chrono::milliseconds peer_count_ttl{250};

  class Domain
  {
    std::string directory_;
    const std::string id_ = unique_id() + ".";
    Fd socket_{datagram()};
    mutable std::mutex discovery_mutex_;
    mutable std::unique_ptr<Fd> watch_;
    mutable uint64_t generation_ = 1;

    // Readiness is checked synchronously, including on a cached empty result.
    // Any event (including queue overflow) invalidates all topic snapshots.
    void check_changes() const
    {
      if (!watch_) return;
      alignas(inotify_event) char events[4096];
      ssize_t n;
      do n = read(watch_->get(), events, sizeof(events)); while (n < 0 && errno == EINTR);
      if (n < 0 && errno == EAGAIN) return;
      ++generation_;
      if (n <= 0) { watch_.reset(); return; }
      for (ssize_t pos = 0; pos < n;)
      {
        const auto *event = reinterpret_cast<const inotify_event *>(events + pos);
        if (event->mask & (IN_IGNORED | IN_MOVE_SELF | IN_DELETE_SELF | IN_UNMOUNT | IN_Q_OVERFLOW))
        {
          // The watch may no longer refer to the directory at this path.
          watch_.reset();
          return;
        }
        pos += sizeof(inotify_event) + event->len;
      }
    }

  public:
    mutable LoanReserve loans;
    const std::string &directory() const { return directory_; }

    explicit Domain(std::string directory) : directory_(std::move(directory))
    {
      if (directory_.empty() || directory_.front() != '/' || directory_.back() == '/' ||
          directory_.find('\0') != std::string::npos)
        throw std::invalid_argument("Use an absolute private IPC directory");
      if (mkdir(directory_.c_str(), 0700) < 0 && errno != EEXIST) checked(-1, "mkdir");
      struct stat st{};
      checked(lstat(directory_.c_str(), &st), "lstat");
      if (!S_ISDIR(st.st_mode) || st.st_uid != geteuid() || (st.st_mode & 0077))
        throw std::invalid_argument("IPC directory must be private to this user");
#if defined(__ANDROID__) && __ANDROID_API__ < 21
      // KitKat's bionic has no inotify_init1.
      Fd fd(::inotify_init());
      if (fd.get() >= 0)
      {
        checked(fcntl(fd.get(), F_SETFL, O_NONBLOCK), "nonblock");
        checked(fcntl(fd.get(), F_SETFD, FD_CLOEXEC), "cloexec");
      }
#else
      Fd fd(inotify_init1(IN_NONBLOCK | IN_CLOEXEC));
#endif
      if (fd.get() >= 0 && inotify_add_watch(fd.get(), directory_.c_str(),
          IN_CREATE | IN_DELETE | IN_MOVED_FROM | IN_MOVED_TO | IN_DELETE_SELF |
          IN_MOVE_SELF | IN_ONLYDIR | IN_DONT_FOLLOW) >= 0)
        watch_ = std::make_unique<Fd>(std::move(fd));
    }

    std::unique_ptr<Receiver> listen(const std::string &key, WaitSet *wait = nullptr) const
    {
      static std::atomic<uint64_t> next{0};
      return std::make_unique<Receiver>(directory_ + "/" + prefix(key) + id_ +
                                        std::to_string(next++), wait);
    }

    std::vector<std::string> peers(const std::string &key, bool probe = false) const
    {
      std::unique_ptr<DIR, int(*)(DIR *)> dir(opendir(directory_.c_str()), closedir);
      if (!dir) checked(-1, "opendir");
      auto name = prefix(key);
      std::vector<std::string> paths;
      for (;;)
      {
        // Never cache a partial enumeration if the filesystem reports an error.
        errno = 0;
        auto entry = readdir(dir.get());
        if (!entry)
        {
          if (errno == EINTR) continue;
          if (errno) checked(-1, "readdir");
          break;
        }
        std::string path(entry->d_name);
        if (path.compare(0, name.size(), name) || !path.compare(name.size(), id_.size(), id_)) continue;
#ifdef __ANDROID__
        if (entry->d_type != DT_REG && entry->d_type != DT_UNKNOWN) continue;
#else
        if (entry->d_type != DT_SOCK && entry->d_type != DT_UNKNOWN) continue;
#endif
        path = directory_ + "/" + path;
        // Service discovery must not count sockets left behind by dead peers.
        if (probe)
        {
          Fd test(datagram());
          auto addr = address(path);
          if (connect(test.get(), reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
          {
            if (errno == ECONNREFUSED)
            {
              remove_stale_endpoint(path);
            }
            continue;
          }
        }
        paths.push_back(std::move(path));
      }
      return paths;
    }

    std::shared_ptr<const std::vector<std::string>> destinations(
        const std::string &key, PeerCache &cache) const
    {
      std::lock_guard<std::mutex> guard(discovery_mutex_);
      check_changes();
      if (!watch_ || !cache.paths || cache.generation != generation_)
      {
        cache.paths = std::make_shared<const std::vector<std::string>>(peers(key));
        cache.generation = generation_;
      }
      return cache.paths;
    }

    // peers(key, true).size(), cached in cache (see PeerCountCache). The directory is scanned
    // without discovery_mutex_, so publishers are not held up by a scan.
    size_t live_peer_count(const std::string &key, PeerCountCache &cache) const
    {
      uint64_t generation = 0;
      bool watched = false;
      {
        std::lock_guard<std::mutex> guard(discovery_mutex_);
        check_changes();
        generation = generation_;
        watched = watch_ != nullptr;
      }
      std::lock_guard<std::mutex> lock(cache.mutex);
      const auto now = std::chrono::steady_clock::now();
      if (watched && cache.valid && cache.generation == generation && now - cache.checked < peer_count_ttl)
        return cache.count;
      cache.count = peers(key, true).size();
      cache.valid = true;
      cache.generation = generation;
      cache.checked = now;
      return cache.count;
    }

    // Prepare once for fan-out. SCM_RIGHTS transfers a reference per recipient.
    size_t send(Packet &packet, const std::vector<std::string> &paths, Route route) const
    {
      auto &payload = packet.payload;
      auto size = packet.sealed ? packet.sealed_size : payload.size();
      int fd = packet.sealed ? packet.sealed->get() : payload.descriptor();
      if (size > INT32_MAX) throw std::length_error("IPC payload too large");
      auto selected = select_route(route, size, packet.metadata.size(), fd >= 0);
      if (selected == Route::Local) return 0;
      const bool shared = selected == Route::SharedMemory;
      if (packet.sealed && !shared) throw std::logic_error("Sealed packet requires SHM");
      if (shared && fd < 0)
      {
        payload = sealed_copy(payload.data(), size);
        fd = payload.descriptor();
      }
      uint8_t header[header_size];
      header[0] = shared ? (payload.kind() == BufferKind::DmaBuf ? 2 : 1) : 0;
      const auto length = static_cast<uint32_t>(size);
      std::memcpy(header + 1, &length, sizeof(length));
      iovec data[] = {{header, sizeof(header)},
                      {packet.metadata.data(), packet.metadata.size()},
                      {const_cast<uint8_t *>(payload.data()), size}};
      msghdr msg{};
      msg.msg_iov = data;
      msg.msg_iovlen = shared ? 2 : 3;
      alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))]{};
      if (shared)
      {
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);
        auto c = CMSG_FIRSTHDR(&msg);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SCM_RIGHTS;
        c->cmsg_len = CMSG_LEN(sizeof(int));
        std::memcpy(CMSG_DATA(c), &fd, sizeof(fd));
      }
      size_t dropped = 0;
      for (const auto &path : paths)
      {
        auto addr = address(path);
        msg.msg_name = &addr;
        msg.msg_namelen = sizeof(addr);
        if (sendmsg(socket_.get(), &msg, MSG_DONTWAIT | MSG_NOSIGNAL) >= 0) continue;
        if (errno == ECONNREFUSED)
        {
          remove_stale_endpoint(path);
        }
        else if (errno != ENOENT && errno != EAGAIN && errno != ENOBUFS) checked(-1, "sendmsg");
        ++dropped;
      }
      return dropped;
    }
  };
} // namespace lwrcl::native
