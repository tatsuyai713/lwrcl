#include "core/graph.hpp"

#include <cstdlib>
#if defined(__linux__) || defined(__APPLE__)
#include <cerrno>
#include <dirent.h>
#include <fcntl.h>
#include <iomanip>
#include <sstream>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace lwrcl::core
{
  namespace
  {
#if defined(__linux__) || defined(__APPLE__)
    // A single snapshot per process and domain. Discovery never runs on the
    // message path and needs neither a background thread nor a network port.
    class DirectoryPeers final : public LocalGraph::Peers
    {
      std::string directory_;
      std::string path_;
      int lease_ = -1;
      const pid_t owner_ = getpid();
      static constexpr size_t max_size = 4 * 1024 * 1024;

      void clear()
      {
        if (lease_ < 0) return;
        if (getpid() == owner_) unlink(path_.c_str());
        close(lease_);
        lease_ = -1;
      }

      static void read_peer(const std::string &path, int fd, LocalGraph::Snapshot &result)
      {
        struct stat st{};
        if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_uid != geteuid()) return;
        // An exclusive lock succeeds only when the publisher died or retired
        // this inode. Never unlink a replacement published in the meantime.
        if (flock(fd, LOCK_EX | LOCK_NB) == 0)
        {
          struct stat current{};
          if (!lstat(path.c_str(), &current) && st.st_ino == current.st_ino && st.st_dev == current.st_dev)
            unlink(path.c_str());
          return;
        }
        if (errno != EWOULDBLOCK || st.st_size <= 0 || static_cast<size_t>(st.st_size) > max_size) return;
        std::string data(static_cast<size_t>(st.st_size), '\0');
        if (read(fd, data.data(), data.size()) != st.st_size) return;
        std::istringstream input(data);
        std::string name;
        int kind;
        while (input >> kind >> std::quoted(name))
        {
          if (kind == -1)
          {
            result.names.insert(name);
            continue;
          }
          LocalGraph::Endpoint e;
          if (kind < 0 || kind > static_cast<int>(EndpointKind::Client) ||
              !(input >> std::quoted(e.topic) >> std::quoted(e.type))) break;
          e.kind = static_cast<EndpointKind>(kind);
          e.node = name;
          result.endpoints.push_back(std::move(e));
        }
      }

    public:
      explicit DirectoryPeers(std::string directory) : directory_(std::move(directory)) {}
      ~DirectoryPeers() override { clear(); }

      void publish(const LocalGraph::Snapshot &local) override
      {
        if (owner_ != getpid()) return;
        if (local.names.empty()) return clear();
        std::ostringstream stream;
        for (const auto &name : local.names) stream << -1 << ' ' << std::quoted(name) << '\n';
        for (const auto &e : local.endpoints)
          stream << static_cast<int>(e.kind) << ' ' << std::quoted(e.node) << ' '
                 << std::quoted(e.topic) << ' ' << std::quoted(e.type) << '\n';
        const auto data = stream.str();
        if (data.size() > max_size) return clear();
        std::string tmp = directory_ + "/.tmp-XXXXXX";
        const int fd = mkstemp(tmp.data());
        if (fd == -1) return clear();
        if (path_.empty()) path_ = directory_ + "/graph-" + tmp.substr(tmp.size() - 6);
        if (fcntl(fd, F_SETFD, FD_CLOEXEC) || flock(fd, LOCK_EX | LOCK_NB) ||
            write(fd, data.data(), data.size()) != static_cast<ssize_t>(data.size()) ||
            rename(tmp.c_str(), path_.c_str()))
        {
          close(fd);
          unlink(tmp.c_str());
          return clear();
        }
        if (lease_ >= 0) close(lease_);
        lease_ = fd;
      }

      void append(LocalGraph::Snapshot &result) const override
      {
        std::unique_ptr<DIR, int(*)(DIR *)> dir(opendir(directory_.c_str()), closedir);
        if (!dir) return;
        while (auto entry = readdir(dir.get()))
        {
          std::string name(entry->d_name);
          if (name.compare(0, 6, "graph-")) continue;
          auto path = directory_ + "/" + name;
          if (path == path_) continue;
          const int fd = open(path.c_str(), O_RDWR | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC);
          if (fd < 0) continue;
          read_peer(path, fd, result);
          close(fd);
        }
      }
    };

    bool private_directory(const std::string &path)
    {
      if (path.empty() || path.front() != '/') return false;
      if (mkdir(path.c_str(), 0700) && errno != EEXIST) return false;
      struct stat st{};
      return !lstat(path.c_str(), &st) && S_ISDIR(st.st_mode) && st.st_uid == geteuid() && !(st.st_mode & 0077);
    }
#endif
  }

  std::shared_ptr<LocalGraph> LocalGraph::open(const std::string &transport, int domain,
                                                const std::string &ipc_directory)
  {
    std::string root = ipc_directory;
#if defined(__linux__) || defined(__APPLE__)
    if (transport != "native")
    {
      const char *configured = std::getenv("LWRCL_GRAPH_DIR");
      root = configured ? configured : "/tmp/lwrcl-graph-" + std::to_string(geteuid());
    }
#endif
    const auto scope = root + "/v1-" + transport + "-" + std::to_string(domain);
    static std::mutex mutex;
    static std::map<std::string, std::weak_ptr<LocalGraph>> graphs;
    std::lock_guard<std::mutex> lock(mutex);
    auto &slot = graphs[scope];
    if (auto graph = slot.lock()) return graph;
    auto graph = std::make_shared<LocalGraph>();
#if defined(__linux__) || defined(__APPLE__)
    if (private_directory(root) && private_directory(scope))
      graph->peers_ = std::make_unique<DirectoryPeers>(scope);
#endif
    slot = graph;
    return graph;
  }
}
