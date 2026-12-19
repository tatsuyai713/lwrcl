#pragma once

#include "rclcpp/detail/context_base.hpp"

namespace rclcpp
{
  namespace contexts
  {
    // The process-wide LWRCL state as an rclcpp context.
    class DefaultContext : public rclcpp::Context
    {
    public:
      using SharedPtr = std::shared_ptr<DefaultContext>;
      DefaultContext() { valid_ = true; }  // LWRCL is usable before rclcpp::init()

      void init(int argc, char const *const *argv, const InitOptions &init_options = InitOptions()) override
      {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          valid_ = false;  // re-initialization after a shutdown is allowed, as rclcpp
        }
        Context::init(argc, argv, init_options);
        lwrcl::init(argc, const_cast<char **>(argv));
        lwrcl::core::set_global_arguments(argc, argv);
      }

      // rclcpp::ok(): the LWRCL stop flag (set by shutdown() and by SIGINT/SIGTERM).
      bool runtime_ok() const { return lwrcl::ok(); }

    protected:
      void shutdown_transport() override { lwrcl::shutdown(); }
    };

    inline DefaultContext::SharedPtr get_global_default_context()
    {
      static DefaultContext::SharedPtr context = std::make_shared<DefaultContext>();
      return context;
    }
  } // namespace contexts

  inline std::shared_ptr<Context> Context::lwrcl_global_default_context()
  {
    return contexts::get_global_default_context();
  }

  inline ::lwrcl::detail::ContextGraph Context::lwrcl_context_graph() const
  {
    ::lwrcl::detail::ContextGraph graph;
    graph.own = this != contexts::get_global_default_context().get();
    std::lock_guard<std::mutex> lock(mutex_);
    graph.valid = valid_;
    graph.domain_id = init_options_.get_domain_id();
    graph.enclave = enclave_;
    return graph;
  }
} // namespace rclcpp
