#pragma once

// rclcpp::Context, rclcpp::InitOptions, rclcpp::contexts::get_global_default_context(),
// rclcpp::ok/shutdown/on_shutdown with a context, init with InitOptions and SignalHandlerOptions,
// and the signal-handler functions of rclcpp/utilities.hpp.
//
// Header-only: programs built against older prebuilt liblwrcl images get it with the new headers.
//
// Semantics (Jazzy unless noted):
// - The global default context is the process-wide LWRCL state: is_valid() is rclcpp::ok().
//   rclcpp::init() (any overload) initializes it, rclcpp::shutdown() shuts it down and runs its
//   pre-shutdown and on-shutdown callbacks once per init (in registration order, outside locks).
//   Difference: LWRCL starts "ok" before rclcpp::init() (it always did); and on SIGINT/SIGTERM the
//   signal handler only stops spinning (rclcpp::ok() becomes false at once), the callbacks then run
//   in the next rclcpp::shutdown() call, not on a signal thread.
// - Other contexts (std::make_shared<rclcpp::Context>()) have their own init/shutdown state, init
//   options and callbacks. A node given one (NodeOptions().context(context)) joins the domain its
//   init options name (InitOptions::set_domain_id, else ROS_DOMAIN_ID), as one context per domain in
//   rclcpp (domain_bridge). An enclave in the context's init() arguments
//   ("--ros-args --enclave <name>") names a Native IPC graph: in a Zenoh program such nodes use
//   Native IPC instead of Zenoh (one process on both graphs, e.g. a bridge); in a Native program the
//   enclave chooses the graph. "/" is the graph the middleware configuration names (LWRCL_NATIVE_CONFIG,
//   LWRCL_IPC_DIR, as for a Native program); another name is the base path of the graph's
//   directory. Either way the directory ends in "-<domain id>". Shutting such a context down does
//   not stop its nodes' executors (rclcpp::shutdown() and Executor::cancel() do).
// - shutdown() returns false if the context was already shut down by a shutdown() call.
#include "lwrcl.hpp"
#include "core/names.hpp"
#include "rclcpp/init_options.hpp"
#include "core/context_graph.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace lwrcl
{
  void lwrcl_signal_handler(int signal);
}

namespace rclcpp
{
  class ContextAlreadyInitialized : public std::runtime_error
  {
  public:
    ContextAlreadyInitialized() : std::runtime_error("context is already initialized") {}
  };

  class ShutdownCallbackHandle
  {
  public:
    using ShutdownCallbackType = std::function<void()>;
    std::weak_ptr<ShutdownCallbackType> callback;
  };
  using OnShutdownCallbackHandle = ShutdownCallbackHandle;
  using PreShutdownCallbackHandle = ShutdownCallbackHandle;

  class Context : public std::enable_shared_from_this<Context>
  {
  public:
    using SharedPtr = std::shared_ptr<Context>;
    using ConstSharedPtr = std::shared_ptr<const Context>;
    using WeakPtr = std::weak_ptr<Context>;
    using OnShutdownCallback = OnShutdownCallbackHandle::ShutdownCallbackType;
    using PreShutdownCallback = PreShutdownCallbackHandle::ShutdownCallbackType;

    Context() = default;
    virtual ~Context() = default;
    Context(const Context &) = delete;
    Context &operator=(const Context &) = delete;

    virtual void init(int argc, char const *const *argv, const InitOptions &init_options = InitOptions())
    {
      (void)argc;
      (void)argv;
      std::lock_guard<std::mutex> lock(mutex_);
      if (valid_) throw ContextAlreadyInitialized();
      init_options_ = init_options;
      // rcl's "--ros-args --enclave <name>" / "-e <name>": kept for the nodes of this context.
      enclave_.clear();
      if (argc > 0 && argv)
      {
        std::vector<std::string> args;
        for (int i = 0; i < argc; ++i)
          if (argv[i]) args.emplace_back(argv[i]);
        enclave_ = ::lwrcl::core::parse_ros_arguments(args, true).enclave;
      }
      valid_ = true;
      shutdown_called_ = false;
      shutdown_reason_.clear();
    }

    bool is_valid() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return valid_;
    }

    const InitOptions &get_init_options() const { return init_options_; }
    InitOptions get_init_options() { return init_options_; }
    size_t get_domain_id() const { return init_options_.get_domain_id(); }

    std::string shutdown_reason() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return shutdown_reason_;
    }

    virtual bool shutdown(const std::string &reason)
    {
      std::vector<std::shared_ptr<PreShutdownCallback>> pre;
      std::vector<std::shared_ptr<OnShutdownCallback>> on;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (shutdown_called_) return false;
        shutdown_called_ = true;
        pre = pre_shutdown_callbacks_;
        on = on_shutdown_callbacks_;
      }
      for (auto &callback : pre)
        if (callback && *callback) (*callback)();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        valid_ = false;
        shutdown_reason_ = reason;
      }
      shutdown_transport();
      for (auto &callback : on)
        if (callback && *callback) (*callback)();
      interrupt_all_sleep_for();
      return true;
    }

    virtual OnShutdownCallback on_shutdown(OnShutdownCallback callback)
    {
      add_on_shutdown_callback(callback);
      return callback;
    }
    virtual OnShutdownCallbackHandle add_on_shutdown_callback(OnShutdownCallback callback)
    {
      return add(on_shutdown_callbacks_, std::move(callback));
    }
    virtual bool remove_on_shutdown_callback(const OnShutdownCallbackHandle &callback_handle)
    {
      return remove(on_shutdown_callbacks_, callback_handle);
    }
    virtual PreShutdownCallbackHandle add_pre_shutdown_callback(PreShutdownCallback callback)
    {
      return add(pre_shutdown_callbacks_, std::move(callback));
    }
    virtual bool remove_pre_shutdown_callback(const PreShutdownCallbackHandle &callback_handle)
    {
      return remove(pre_shutdown_callbacks_, callback_handle);
    }
    std::vector<OnShutdownCallback> get_on_shutdown_callbacks() const { return copy(on_shutdown_callbacks_); }
    std::vector<PreShutdownCallback> get_pre_shutdown_callbacks() const { return copy(pre_shutdown_callbacks_); }

    // Sleeps until the time has passed (true) or the context is shut down (false).
    bool sleep_for(const std::chrono::nanoseconds &nanoseconds)
    {
      std::unique_lock<std::mutex> lock(sleep_mutex_);
      const auto deadline = std::chrono::steady_clock::now() + nanoseconds;
      while (is_valid())
      {
        if (sleep_cv_.wait_until(lock, deadline) == std::cv_status::timeout) return is_valid();
        if (interrupted_)
        {
          interrupted_ = false;
          break;
        }
      }
      return false;
    }
    void interrupt_all_sleep_for()
    {
      {
        std::lock_guard<std::mutex> lock(sleep_mutex_);
        interrupted_ = true;
      }
      sleep_cv_.notify_all();
    }

    // LWRCL: what NodeOptions::context() hands to the node (see lwrcl::detail::ContextGraph).
    ::lwrcl::detail::ContextGraph lwrcl_context_graph() const;
    static std::shared_ptr<Context> lwrcl_global_default_context();

  protected:
    // The default context also stops the LWRCL runtime.
    virtual void shutdown_transport() {}
    bool valid_ = false;
    bool shutdown_called_ = false;
    mutable std::mutex mutex_;

  private:
    using Callbacks = std::vector<std::shared_ptr<std::function<void()>>>;
    ShutdownCallbackHandle add(Callbacks &list, std::function<void()> callback)
    {
      auto shared = std::make_shared<std::function<void()>>(std::move(callback));
      std::lock_guard<std::mutex> lock(mutex_);
      list.push_back(shared);
      ShutdownCallbackHandle handle;
      handle.callback = shared;
      return handle;
    }
    bool remove(Callbacks &list, const ShutdownCallbackHandle &handle)
    {
      auto target = handle.callback.lock();
      if (!target) return false;
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = std::find(list.begin(), list.end(), target);
      if (it == list.end()) return false;
      list.erase(it);
      return true;
    }
    std::vector<std::function<void()>> copy(const Callbacks &list) const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::vector<std::function<void()>> out;
      for (const auto &callback : list) out.push_back(*callback);
      return out;
    }

    InitOptions init_options_;
    std::string enclave_;
    std::string shutdown_reason_;
    Callbacks on_shutdown_callbacks_;
    Callbacks pre_shutdown_callbacks_;
    std::mutex sleep_mutex_;
    std::condition_variable sleep_cv_;
    bool interrupted_ = false;
  };
} // namespace rclcpp
