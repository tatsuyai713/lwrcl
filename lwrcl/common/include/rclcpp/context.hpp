#pragma once

#include "rclcpp/contexts/default_context.hpp"

namespace rclcpp
{
  enum class SignalHandlerOptions
  {
    All,
    SigInt,
    SigTerm,
    None,
  };

  namespace detail
  {
    inline SignalHandlerOptions &signal_handler_options()
    {
      static SignalHandlerOptions options = SignalHandlerOptions::None;
      return options;
    }
    inline bool &signal_handlers_installed()
    {
      static bool installed = false;
      return installed;
    }
    // The handlers that were in place before install_signal_handlers(), restored by uninstall.
    inline void (*&previous_handler(int signal))(int)
    {
      static void (*previous_int)(int) = SIG_DFL;
      static void (*previous_term)(int) = SIG_DFL;
      return signal == SIGINT ? previous_int : previous_term;
    }
    inline void set_handler(int signal, bool install)
    {
      if (install)
      {
        auto previous = std::signal(signal, ::lwrcl::lwrcl_signal_handler);
        if (previous != SIG_ERR && previous != ::lwrcl::lwrcl_signal_handler) previous_handler(signal) = previous;
      }
      else
      {
        auto current = std::signal(signal, previous_handler(signal));
        // Not ours (the program installed its own): leave it.
        if (current != SIG_ERR && current != ::lwrcl::lwrcl_signal_handler) std::signal(signal, current);
      }
    }
  } // namespace detail

  // Installs the handlers that make SIGINT/SIGTERM stop rclcpp::ok() (as rclcpp's, they do not
  // terminate the program). Returns false if they were already installed.
  inline bool install_signal_handlers(SignalHandlerOptions signal_handler_options = SignalHandlerOptions::All)
  {
    // As rclcpp, None also counts as installed (with no handler), until uninstall_signal_handlers().
    if (detail::signal_handlers_installed()) return false;
    using O = SignalHandlerOptions;
    const bool sigint = signal_handler_options == O::All || signal_handler_options == O::SigInt;
    const bool sigterm = signal_handler_options == O::All || signal_handler_options == O::SigTerm;
    if (sigint) detail::set_handler(SIGINT, true);
    if (sigterm) detail::set_handler(SIGTERM, true);
    detail::signal_handler_options() = signal_handler_options;
    detail::signal_handlers_installed() = true;
    return true;
  }

  inline bool signal_handlers_installed() { return detail::signal_handlers_installed(); }

  inline SignalHandlerOptions get_current_signal_handler_options() { return detail::signal_handler_options(); }

  inline bool uninstall_signal_handlers()
  {
    if (!detail::signal_handlers_installed()) return false;
    const auto options = detail::signal_handler_options();
    using O = SignalHandlerOptions;
    if (options == O::All || options == O::SigInt) detail::set_handler(SIGINT, false);
    if (options == O::All || options == O::SigTerm) detail::set_handler(SIGTERM, false);
    detail::signal_handler_options() = SignalHandlerOptions::None;
    detail::signal_handlers_installed() = false;
    return true;
  }

  inline void init(int argc, char const *const *argv, const InitOptions &init_options,
                   SignalHandlerOptions signal_handler_options = SignalHandlerOptions::All)
  {
    // lwrcl::init() installs both handlers. Keep whatever was there before for the signals the
    // options leave out, then record the requested ones as installed by rclcpp.
    const auto before_int = std::signal(SIGINT, SIG_DFL);
    std::signal(SIGINT, before_int);
    const auto before_term = std::signal(SIGTERM, SIG_DFL);
    std::signal(SIGTERM, before_term);
    contexts::get_global_default_context()->init(argc, argv, init_options);
    std::signal(SIGINT, before_int == SIG_ERR ? SIG_DFL : before_int);
    std::signal(SIGTERM, before_term == SIG_ERR ? SIG_DFL : before_term);
    detail::signal_handlers_installed() = false;
    install_signal_handlers(signal_handler_options);
  }

  // The default context (nullptr) is LWRCL's process state; other contexts their own.
  inline bool ok(Context::SharedPtr context = nullptr)
  {
    if (!context) return ::lwrcl::ok();  // hot loops call this: one atomic load, no shared_ptr copy
    if (context == contexts::get_global_default_context()) return contexts::get_global_default_context()->runtime_ok();
    return context->is_valid();
  }

  inline bool shutdown(Context::SharedPtr context = nullptr,
                       const std::string &reason = "user called rclcpp::shutdown()")
  {
    if (!context) context = contexts::get_global_default_context();
    const bool result = context->shutdown(reason);
    if (context == contexts::get_global_default_context() && !result)
      ::lwrcl::shutdown();  // a repeated call still makes sure the runtime is stopped
    return result;
  }

  inline void on_shutdown(std::function<void()> callback, Context::SharedPtr context = nullptr)
  {
    if (!context) context = contexts::get_global_default_context();
    context->on_shutdown(std::move(callback));
  }

  // As rclcpp::init(argc, argv): the default InitOptions and SIGINT/SIGTERM handlers.
  inline void init(int argc, char *argv[])
  {
    init(argc, argv, InitOptions());
  }
  inline void init(int argc, const char *const *argv)
  {
    init(argc, argv, InitOptions());
  }
  inline void init(int argc, std::nullptr_t)
  {
    init(argc, static_cast<const char *const *>(nullptr), InitOptions());
  }
} // namespace rclcpp
