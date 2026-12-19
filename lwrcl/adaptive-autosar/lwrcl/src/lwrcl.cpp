#include "core/executor.hpp"
#include "lwrcl.hpp"
#include "../../../common/src/sim_time_support.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <unistd.h>

namespace lwrcl
{
  std::atomic_bool global_stop_flag{false};
  volatile std::sig_atomic_t s_signal_status = 0;

  namespace
  {
    // Never destroyed: ~Node() of a node that outlives main() still unregisters here.
    std::mutex &g_active_nodes_mutex = *new std::mutex();
    std::vector<Node *> &g_active_nodes = *new std::vector<Node *>();

    void register_active_node(Node *node)
    {
      std::lock_guard<std::mutex> lock(g_active_nodes_mutex);
      g_active_nodes.push_back(node);
    }

    void unregister_active_node(Node *node)
    {
      std::lock_guard<std::mutex> lock(g_active_nodes_mutex);
      g_active_nodes.erase(
          std::remove(g_active_nodes.begin(), g_active_nodes.end(), node),
          g_active_nodes.end());
    }

    void wake_all_active_nodes()
    {
      std::lock_guard<std::mutex> lock(g_active_nodes_mutex);
      for (Node *node : g_active_nodes)
      {
        if (node != nullptr)
        {
          node->stop_spin();
        }
      }
    }

    std::chrono::nanoseconds timer_wait_timeout(const std::vector<std::shared_ptr<ITimerBase>> &timers)
    {
      const auto max_wait = std::chrono::milliseconds(100);
      if (timers.empty())
      {
        return max_wait;
      }

      auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(max_wait);
      for (const auto &timer : timers)
      {
        const auto until_next = timer->time_until_next_call();
        if (until_next <= std::chrono::nanoseconds::zero())
        {
          return std::chrono::nanoseconds::zero();
        }
        if (until_next == std::chrono::nanoseconds::max())
        {
          continue;
        }
        if (until_next < timeout)
        {
          timeout = until_next;
        }
      }
      return timeout;
    }

    std::mutex g_ara_init_mutex;
    std::atomic<bool> g_ara_runtime_initialized{false};

    void deinitialize_ara_runtime()
    {
      std::lock_guard<std::mutex> lock(g_ara_init_mutex);
      if (g_ara_runtime_initialized.exchange(false))
      {
        try
        {
          ara::core::Deinitialize();
        }
        catch (const std::exception &e)
        {
          std::cerr << "[WARN] ara::core::Deinitialize() failed: " << e.what() << std::endl;
        }
        catch (...)
        {
          std::cerr << "[WARN] ara::core::Deinitialize() failed with unknown exception." << std::endl;
        }
      }
    }

    template <typename T>
    T declare_parameter_impl(
        const std::string &node_name,
        Parameters &node_params,
        std::mutex &parameters_mutex,
        const std::string &name,
        const T &default_value)
    {
      std::lock_guard<std::mutex> node_parameters_lock(node_parameters_mutex);
      std::lock_guard<std::mutex> parameters_lock(parameters_mutex);

      if constexpr (std::is_same_v<T, bool>)
      {
        // Declared by the node itself; keep the value that drives the clock.
        if (name == "use_sim_time")
        {
          auto it = node_params.find(name);
          if (it != node_params.end() && it->second.get_type() == Parameter::Type::BOOL)
          {
            return it->second.as_bool();
          }
        }
      }

      auto node_it = node_parameters.find(node_name);
      if (node_it != node_parameters.end())
      {
        auto param_it = node_it->second.find(name);
        if (param_it != node_it->second.end())
        {
          node_params[name] = param_it->second;
          try
          {
            if constexpr (std::is_same_v<T, bool>) return param_it->second.as_bool();
            else if constexpr (std::is_same_v<T, int>) return param_it->second.as_int();
            else if constexpr (std::is_same_v<T, int64_t>) return param_it->second.as_int64();
            else if constexpr (std::is_same_v<T, double>) return param_it->second.as_double();
            else if constexpr (std::is_same_v<T, std::string>) return param_it->second.as_string();
            else if constexpr (std::is_same_v<T, std::vector<bool>>) return param_it->second.as_bool_array();
            else if constexpr (std::is_same_v<T, std::vector<int>>) return param_it->second.as_int32_array();
            else if constexpr (std::is_same_v<T, std::vector<double>>) return param_it->second.as_double_array();
            else if constexpr (std::is_same_v<T, std::vector<std::string>>) return param_it->second.as_string_array();
            else if constexpr (std::is_same_v<T, std::vector<uint8_t>>) return param_it->second.as_byte_array();
          }
          catch (...)
          {
          }
        }
      }

      Parameter p(name, default_value);
      node_params[name] = p;
      node_parameters[node_name][name] = p;
      return default_value;
    }
  } // namespace

  void lwrcl_signal_handler(int signal)
  {
    if (signal == SIGINT || signal == SIGTERM)
    {
      // Quiet like rclcpp: no console line on SIGINT/SIGTERM.
      global_stop_flag.store(true);
      s_signal_status = signal;
    }
  }

  namespace executors
  {
    SingleThreadedExecutor::SingleThreadedExecutor() : stop_flag_(true) {}

    SingleThreadedExecutor::~SingleThreadedExecutor() { clear(); }

    void SingleThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr)
      {
        throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) == nodes_.end())
      {
        nodes_.emplace_back(std::move(node));
      }
    }

    void SingleThreadedExecutor::remove_node(Node::SharedPtr node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node != nullptr)
      {
        nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
      }
    }

    void SingleThreadedExecutor::clear()
    {
      std::vector<Node::SharedPtr> nodes_to_clear;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        nodes_to_clear.swap(nodes_);
        stop_flag_.store(true);
      }
      for (auto &node : nodes_to_clear)
      {
        if (node != nullptr && !node->closed_.load())
        {
          node->shutdown();
        }
      }
    }

    void SingleThreadedExecutor::cancel()
    {
      stop_flag_.store(true);
    }

    void SingleThreadedExecutor::spin()
    {
      stop_flag_.store(false);
      while (!global_stop_flag.load() && !stop_flag_.load())
      {
        bool did_work = false;
        std::vector<Node::SharedPtr> nodes_snapshot;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          nodes_snapshot = nodes_;
        }
        for (const auto &node : nodes_snapshot)
        {
          if (stop_flag_.load() || global_stop_flag.load())
          {
            break;
          }
          if (node != nullptr && !node->closed_.load())
          {
            if (node->try_spin_some())
            {
              did_work = true;
            }
          }
        }
        if (!did_work)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }

      if (global_stop_flag.load())
      {
        clear();
      }
    }

    void SingleThreadedExecutor::spin_some()
    {
      core::dispatch_nodes(mutex_, nodes_, [](const Node::SharedPtr &node) {
        if (node && !node->closed_.load(std::memory_order_acquire)) lwrcl::spin_some(node);
      });
    }

    MultiThreadedExecutor::MultiThreadedExecutor() : stop_flag_(true) {}

    MultiThreadedExecutor::~MultiThreadedExecutor() { clear(); }

    void MultiThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr)
      {
        throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) == nodes_.end())
      {
        nodes_.emplace_back(std::move(node));
      }
    }

    void MultiThreadedExecutor::remove_node(Node::SharedPtr node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node != nullptr)
      {
        nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
      }
    }

    void MultiThreadedExecutor::cancel()
    {
      std::vector<Node::SharedPtr> nodes_snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        nodes_snapshot = nodes_;
        stop_flag_.store(true);
      }
      for (const auto &node : nodes_snapshot)
      {
        if (node != nullptr && !node->closed_.load())
        {
          node->stop_spin();
        }
      }
    }

    void MultiThreadedExecutor::clear()
    {
      std::vector<Node::SharedPtr> nodes_to_clear;
      std::vector<std::thread> threads_to_join;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        nodes_to_clear.swap(nodes_);
        threads_to_join.swap(threads_);
        stop_flag_.store(true);
      }
      for (auto &node : nodes_to_clear)
      {
        if (node != nullptr && !node->closed_.load())
        {
          node->stop_spin();
        }
      }
      for (auto &t : threads_to_join)
      {
        if (t.joinable() && t.get_id() != std::this_thread::get_id())
        {
          t.join();
        }
      }
      for (auto &node : nodes_to_clear)
      {
        if (node != nullptr && !node->closed_.load())
        {
          node->shutdown();
        }
      }
    }

    void MultiThreadedExecutor::spin()
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_flag_.store(false);
        for (const auto &node : nodes_)
        {
          threads_.emplace_back([node]() {
            if (node != nullptr && !node->closed_.load())
            {
              lwrcl::spin(node);
            }
          });
        }
      }

      while (true)
      {
        std::thread thread;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (threads_.empty())
          {
            break;
          }
          thread = std::move(threads_.back());
          threads_.pop_back();
        }
        if (thread.joinable())
        {
          thread.join();
        }
      }

      if (global_stop_flag.load())
      {
        clear();
      }
    }

    void MultiThreadedExecutor::spin_some()
    {
      core::dispatch_nodes(mutex_, nodes_, [](const Node::SharedPtr &node) {
        if (node && !node->closed_.load(std::memory_order_acquire)) lwrcl::spin_some(node);
      });
    }

    int MultiThreadedExecutor::get_number_of_threads() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return static_cast<int>(threads_.size());
    }
  } // namespace executors

  Node::Node(int domain_id)
      : Node(domain_id, "lwrcl_default_node", "", NodeOptions()) {}

  Node::Node(int domain_id, const std::string &name)
      : Node(domain_id, name, "", NodeOptions()) {}

  Node::Node(int domain_id, const std::string &name, const std::string &ns)
      : Node(domain_id, name, ns, NodeOptions()) {}

  Node::Node(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options)
      : closed_(false),
        participant_(std::make_shared<AutosarDomainParticipant>(static_cast<uint32_t>(domain_id))),
        callback_mutex_(std::make_shared<std::mutex>()),
        node_cv_(std::make_shared<std::condition_variable>()),
        node_cv_mutex_(std::make_shared<std::mutex>()),
        node_data_pending_(std::make_shared<std::atomic<bool>>(false)),
        clock_(std::make_shared<Clock>(Clock::ClockType::ROS_TIME)),
        name_(name),
        namespace_(ns),
        node_options_(options),
        stop_flag_(false),
        participant_owned_(true),
        parameters_()
  {
    register_active_node(this);
    init_sim_time();
  }

  Node::Node(const std::string &name)
      : Node(get_default_domain_id(), name, "", NodeOptions()) {}

  Node::Node(const std::string &name, const std::string &ns)
      : Node(get_default_domain_id(), name, ns, NodeOptions()) {}

  Node::Node(const std::string &name, const std::string &ns, const NodeOptions &options)
      : Node(get_default_domain_id(), name, ns, options) {}

  Node::Node(std::shared_ptr<AutosarDomainParticipant> participant)
      : Node(std::move(participant), "lwrcl_default_node", "") {}

  Node::Node(std::shared_ptr<AutosarDomainParticipant> participant, const std::string &name)
      : Node(std::move(participant), name, "") {}

  Node::Node(std::shared_ptr<AutosarDomainParticipant> participant, const std::string &name, const std::string &ns)
      : closed_(false),
        participant_(std::move(participant)),
        callback_mutex_(std::make_shared<std::mutex>()),
        node_cv_(std::make_shared<std::condition_variable>()),
        node_cv_mutex_(std::make_shared<std::mutex>()),
        node_data_pending_(std::make_shared<std::atomic<bool>>(false)),
        clock_(std::make_shared<Clock>(Clock::ClockType::ROS_TIME)),
        name_(name),
        namespace_(ns),
        node_options_(),
        stop_flag_(false),
        participant_owned_(false),
        parameters_()
  {
    if (!participant_)
    {
      throw std::runtime_error("Domain participant pointer is null");
    }
    register_active_node(this);
    init_sim_time();
  }

  Node::~Node()
  {
    unregister_active_node(this);
    shutdown();
  }

  std::shared_ptr<Node> Node::make_shared(int domain_id)
  {
    return std::make_shared<Node>(domain_id);
  }

  std::shared_ptr<Node> Node::make_shared(int domain_id, const std::string &name)
  {
    return std::make_shared<Node>(domain_id, name);
  }

  std::shared_ptr<Node> Node::make_shared(const std::string &name)
  {
    return std::make_shared<Node>(name);
  }

  std::shared_ptr<Node> Node::make_shared(std::shared_ptr<AutosarDomainParticipant> participant)
  {
    return std::make_shared<Node>(std::move(participant));
  }

  std::shared_ptr<Node> Node::make_shared(
      std::shared_ptr<AutosarDomainParticipant> participant, const std::string &name)
  {
    return std::make_shared<Node>(std::move(participant), name);
  }

  std::shared_ptr<Node> Node::make_shared(int domain_id, const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(domain_id, name, ns);
  }

  std::shared_ptr<Node> Node::make_shared(
      int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options)
  {
    return std::make_shared<Node>(domain_id, name, ns, options);
  }

  std::shared_ptr<Node> Node::make_shared(const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(name, ns);
  }

  std::shared_ptr<Node> Node::make_shared(
      const std::string &name, const std::string &ns, const NodeOptions &options)
  {
    return std::make_shared<Node>(name, ns, options);
  }

  std::shared_ptr<Node> Node::make_shared(
      std::shared_ptr<AutosarDomainParticipant> participant, const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(std::move(participant), name, ns);
  }

  std::shared_ptr<AutosarDomainParticipant> Node::get_participant() const { return participant_; }
  const char *Node::get_name() const { return name_.c_str(); }
  const char *Node::get_namespace() const { return namespace_.c_str(); }

  static std::string compute_fully_qualified_name(const std::string &namespace_, const std::string &name_)
  {
    if (namespace_.empty() || namespace_ == "/")
    {
      return "/" + name_;
    }
    std::string ns = namespace_;
    if (ns.front() != '/')
    {
      ns = "/" + ns;
    }
    if (ns.back() == '/')
    {
      ns.pop_back();
    }
    return ns + "/" + name_;
  }

  const char *Node::get_fully_qualified_name() const
  {
    std::call_once(fully_qualified_name_once_,
                   [this] { fully_qualified_name_ = compute_fully_qualified_name(namespace_, name_); });
    return fully_qualified_name_.c_str();
  }

  const Node::NodeOptions &Node::get_node_options() const { return node_options_; }
  Logger Node::get_logger() const { return Logger(detail::node_logger_name(namespace_, name_)); }

  void Node::spin()
  {
    stop_flag_.store(false);

    std::vector<std::shared_ptr<ISubscription>> attached_subs;
    auto sync_subscriptions = [&]() {
      std::vector<std::shared_ptr<ISubscription>> current_subs;
      {
        std::lock_guard<std::mutex> lock(entity_list_mutex_);
        for (const auto &sub : subscription_list_)
        {
          current_subs.push_back(sub);
        }
      }
      for (const auto &sub : current_subs)
      {
        if (std::find(attached_subs.begin(), attached_subs.end(), sub) == attached_subs.end())
        {
          sub->add_to_waitset(node_cv_, node_cv_mutex_, node_data_pending_);
          attached_subs.push_back(sub);
        }
      }
    };

    std::vector<std::shared_ptr<ITimerBase>> timers;
    uint64_t synced_gen = ~uint64_t{0};
    while (!closed_.load() && !global_stop_flag.load() && !stop_flag_.load())
    {
      const uint64_t gen = entity_generation_.load(std::memory_order_acquire);
      if (gen != synced_gen)
      {
        synced_gen = gen;
        sync_subscriptions();
        timers.clear();
        std::lock_guard<std::mutex> lock(timer_list_mutex_);
        for (const auto &timer : timer_list_)
        {
          timers.push_back(timer);
        }
      }
      {
        std::unique_lock<std::mutex> lk(*node_cv_mutex_);
        node_cv_->wait_for(lk, timer_wait_timeout(timers),
                           [this, synced_gen]() {
                             return node_data_pending_->load() || closed_.load() ||
                                    global_stop_flag.load() || stop_flag_.load() ||
                                    entity_generation_.load(std::memory_order_acquire) != synced_gen;
                           });
      }
      if (stop_flag_.load() || global_stop_flag.load() || closed_.load())
      {
        break;
      }

      if (node_data_pending_->exchange(false))
      {
        for (const auto &sub : attached_subs)
        {
          try
          {
            sub->invoke_if_data();
          }
          catch (const std::exception &e)
          {
            std::cerr << "Exception in Node::spin: " << e.what() << std::endl;
          }
          catch (...)
          {
            std::cerr << "Unknown exception in Node::spin." << std::endl;
          }
        }
      }
      for (const auto &timer : timers)
      {
        try
        {
          timer->execute_if_ready();
        }
        catch (const std::exception &e)
        {
          std::cerr << "Exception in timer execution: " << e.what() << std::endl;
        }
        catch (...)
        {
          std::cerr << "Unknown exception in timer execution." << std::endl;
        }
      }
    }

    if (global_stop_flag.load())
    {
      shutdown();
    }
  }

  void Node::stop_spin()
  {
    {
      std::lock_guard<std::mutex> lk(*node_cv_mutex_);
      stop_flag_.store(true);
    }
    if (node_cv_)
    {
      node_cv_->notify_all();
    }
  }

  bool Node::try_spin_some()
  {
    bool did_work = false;
    std::vector<std::shared_ptr<ISubscription>> subs;
    {
      std::lock_guard<std::mutex> lock(entity_list_mutex_);
      for (const auto &sub : subscription_list_)
      {
        subs.push_back(sub);
      }
    }
    for (const auto &sub : subs)
    {
      if (sub->invoke_if_data())
      {
        did_work = true;
      }
    }
    std::vector<std::shared_ptr<ITimerBase>> timers;
    {
      std::lock_guard<std::mutex> lock(timer_list_mutex_);
      for (const auto &timer : timer_list_)
      {
        timers.push_back(timer);
      }
    }
    for (const auto &timer : timers)
    {
      if (timer->execute_if_ready())
      {
        did_work = true;
      }
    }
    return did_work;
  }

  void Node::spin_some()
  {
    try_spin_some();
  }

  // -------------------------------------------------------------------------
  // Simulation time (use_sim_time)
  // -------------------------------------------------------------------------
  void Node::init_sim_time()
  {
    // Re-evaluate ROS-time timers whenever simulation time moves.
    clock_->set_ros_time_update_callback([this]() { wake_for_clock_update(); });
    if (detail::is_sim_clock_node_name(name_))
    {
      return;
    }
    bool use_sim_time = false;
    Parameter override_param;
    if (find_parameter_override(
            node_options_.parameter_overrides(), get_fully_qualified_name(), name_, "use_sim_time", override_param))
    {
      (void)detail::use_sim_time_from_parameter(override_param, use_sim_time);
    }
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      parameters_["use_sim_time"] = Parameter("use_sim_time", use_sim_time);
    }
    if (use_sim_time)
    {
      apply_use_sim_time(true);
    }
  }

  void Node::apply_use_sim_time(bool enable)
  {
    std::shared_ptr<void> released;
    {
      std::lock_guard<std::mutex> lock(sim_time_mutex_);
      if (enable == static_cast<bool>(sim_time_source_))
      {
        return;
      }
      if (enable)
      {
        if (closed_.load(std::memory_order_acquire))
        {
          return;
        }
        try
        {
          sim_time_source_ = std::make_shared<detail::SimTimeSource<Node>>(
              get_participant(), name_, get_namespace(), clock_);
        }
        catch (const std::exception &e)
        {
          // Keep running on system time rather than failing the node.
          get_logger().log(WARN, "use_sim_time: cannot subscribe to /clock (%s); using system time", e.what());
        }
      }
      else
      {
        released = std::move(sim_time_source_);
      }
    }
    // The time source joins its thread on destruction: do it unlocked.
    released.reset();
  }

  void Node::on_parameter_set(const Parameter &param)
  {
    if (param.get_name() != "use_sim_time" || detail::is_sim_clock_node_name(name_))
    {
      return;
    }
    bool enable = false;
    if (detail::use_sim_time_from_parameter(param, enable))
    {
      apply_use_sim_time(enable);
    }
  }

  void Node::wake_for_clock_update()
  {
    // The spin wait only returns on pending data, so flag it.
    if (node_cv_ && node_cv_mutex_ && node_data_pending_)
    {
      {
        std::lock_guard<std::mutex> lock(*node_cv_mutex_);
        node_data_pending_->store(true, std::memory_order_release);
      }
      node_cv_->notify_all();
    }
  }

  void Node::shutdown()
  {
    if (closed_.exchange(true))
    {
      return;
    }
    clock_->set_ros_time_update_callback(nullptr);
    {
      std::shared_ptr<void> sim_time_source;
      {
        std::lock_guard<std::mutex> lock(sim_time_mutex_);
        sim_time_source = std::move(sim_time_source_);
      }
    }
    stop_spin();

    std::forward_list<std::shared_ptr<IPublisher>> pubs;
    std::forward_list<std::shared_ptr<ISubscription>> subs;
    std::forward_list<std::shared_ptr<IService>> srvs;
    std::forward_list<std::shared_ptr<IClient>> clis;
    {
      std::lock_guard<std::mutex> lock(entity_list_mutex_);
      pubs.swap(publisher_list_);
      subs.swap(subscription_list_);
      srvs.swap(service_list_);
      clis.swap(client_list_);
    }

    pubs.clear();
    for (auto &subscriber : subs)
    {
      subscriber->stop();
    }
    subs.clear();

    {
      std::lock_guard<std::mutex> lock(timer_list_mutex_);
      for (auto &timer : timer_list_)
      {
        timer->stop();
      }
      timer_list_.clear();
    }

    for (auto &service : srvs)
    {
      service->stop();
    }
    srvs.clear();
    for (auto &client : clis)
    {
      client->stop();
    }
    clis.clear();
  }

  Clock::SharedPtr Node::get_clock() { return clock_; }

  void Node::set_parameters(const std::vector<std::shared_ptr<ParameterBase>> &parameters)
  {
    for (const auto &param : parameters)
    {
      if (!param)
      {
        throw std::runtime_error("Parameter pointer is null");
      }
      auto parameter = std::dynamic_pointer_cast<Parameter>(param);
      if (!parameter)
      {
        throw std::runtime_error("Parameter type is invalid");
      }
      const std::string node_name = this->get_name();
      const std::string param_name = parameter->get_name();

      std::lock_guard<std::mutex> node_parameters_lock(node_parameters_mutex);
      std::lock_guard<std::mutex> parameters_lock(parameters_mutex_);

      if (parameters_.find(param_name) == parameters_.end() &&
          !node_options_.allow_undeclared_parameters())
      {
        throw std::runtime_error("Parameter not found: " + param_name);
      }

      parameters_[param_name] = *parameter;
      node_parameters[node_name][param_name] = *parameter;
    }
    for (const auto &param : parameters)
    {
      if (auto typed = std::dynamic_pointer_cast<Parameter>(param)) on_parameter_set(*typed);
    }
  }

  void Node::set_parameters(const std::vector<Parameter> &parameters)
  {
    std::vector<std::shared_ptr<ParameterBase>> base_params;
    base_params.reserve(parameters.size());
    for (const auto &param : parameters)
    {
      base_params.push_back(std::make_shared<Parameter>(param));
    }
    set_parameters(base_params);
    for (const auto &param : parameters) on_parameter_set(param);
  }

  bool Node::declare_parameter(const std::string &name, const bool &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  int Node::declare_parameter(const std::string &name, const int &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  int64_t Node::declare_parameter(const std::string &name, const int64_t &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  double Node::declare_parameter(const std::string &name, const double &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  std::string Node::declare_parameter(const std::string &name, const std::string &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  std::string Node::declare_parameter(const std::string &name, const char *default_value)
  {
    return declare_parameter(name, std::string(default_value ? default_value : ""));
  }

  std::vector<bool> Node::declare_parameter(const std::string &name, const std::vector<bool> &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  std::vector<int> Node::declare_parameter(const std::string &name, const std::vector<int> &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  std::vector<double> Node::declare_parameter(const std::string &name, const std::vector<double> &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  std::vector<std::string> Node::declare_parameter(const std::string &name, const std::vector<std::string> &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  std::vector<uint8_t> Node::declare_parameter(const std::string &name, const std::vector<uint8_t> &default_value)
  {
    return declare_parameter_impl(get_name(), parameters_, parameters_mutex_, name, default_value);
  }

  Parameter Node::get_parameter(const std::string &name) const
  {
    std::lock_guard<std::mutex> parameters_lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it != parameters_.end())
    {
      return it->second;
    }
    throw std::runtime_error("Parameter not found: " + name);
  }

  bool Node::get_parameter(const std::string &name, bool &bool_data) const
  {
    std::lock_guard<std::mutex> parameters_lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end())
    {
      throw std::runtime_error("Parameter not found: " + name);
    }
    bool_data = it->second.as_bool();
    return true;
  }

  bool Node::get_parameter(const std::string &name, int &int_data) const
  {
    std::lock_guard<std::mutex> parameters_lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end())
    {
      throw std::runtime_error("Parameter not found: " + name);
    }
    int_data = it->second.as_int();
    return true;
  }

  bool Node::get_parameter(const std::string &name, int64_t &int_data) const
  {
    std::lock_guard<std::mutex> parameters_lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end())
    {
      throw std::runtime_error("Parameter not found: " + name);
    }
    int_data = it->second.as_int64();
    return true;
  }

  bool Node::get_parameter(const std::string &name, double &double_data) const
  {
    std::lock_guard<std::mutex> parameters_lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end())
    {
      throw std::runtime_error("Parameter not found: " + name);
    }
    double_data = it->second.as_double();
    return true;
  }

  bool Node::get_parameter(const std::string &name, std::string &string_data) const
  {
    std::lock_guard<std::mutex> parameters_lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end())
    {
      throw std::runtime_error("Parameter not found: " + name);
    }
    string_data = it->second.as_string();
    return true;
  }

  bool Node::get_parameter(const std::string &name, Parameter &param) const
  {
    std::lock_guard<std::mutex> parameters_lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end())
    {
      return false;
    }
    param = it->second;
    return true;
  }

  void init(int argc, char *argv[])
  {
    global_stop_flag.store(false);

    const char *skip_ara_core_init = std::getenv("LWRCL_SKIP_ARA_CORE_INIT");
    const bool should_skip_ara_core_init =
        skip_ara_core_init != nullptr && std::string(skip_ara_core_init) == "1";

    if (!should_skip_ara_core_init)
    {
      std::lock_guard<std::mutex> lock(g_ara_init_mutex);
      if (!g_ara_runtime_initialized.load())
      {
        auto ara_result = ara::core::Initialize();
        if (!ara_result.HasValue())
        {
          std::cerr << "[WARN] ara::core::Initialize() failed, continuing without AUTOSAR runtime."
                    << std::endl;
        }
        else
        {
          g_ara_runtime_initialized.store(true);
          std::atexit(deinitialize_ara_runtime);
        }
      }
    }

    struct sigaction sa{};
    sa.sa_handler = lwrcl_signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    if (sigaction(SIGINT, &sa, nullptr) != 0 || sigaction(SIGTERM, &sa, nullptr) != 0)
    {
      throw std::runtime_error("Failed to set signal handler.");
    }

    std::string params_file_path = get_params_file_path(argc, argv);
    if (!params_file_path.empty())
    {
      std::cout << "Loading parameters from file: " << params_file_path << std::endl;
      load_parameters(params_file_path);
    }
    load_parameter_arguments(argc, argv);
    load_log_level_arguments(argc, argv);
  }

  bool ok() { return !global_stop_flag.load(); }

  void spin(std::shared_ptr<Node> node)
  {
    if (node == nullptr)
    {
      throw std::runtime_error("Node pointer is invalid!");
    }
    if (!node->closed_.load())
    {
      node->spin();
    }
  }

  void stop_spin()
  {
    global_stop_flag.store(true);
    wake_all_active_nodes();
  }

  void spin_some(std::shared_ptr<Node> node)
  {
    if (node == nullptr)
    {
      throw std::runtime_error("Node pointer is invalid!");
    }
    if (!node->closed_.load())
    {
      node->spin_some();
    }
  }

  void shutdown()
  {
    global_stop_flag.store(true);
    wake_all_active_nodes();
    // ara::core::Deinitialize() is deferred via std::atexit() so nodes still alive
    // at lwrcl::shutdown() can cleanly release ara::com proxies/skeletons first.
  }

} // namespace lwrcl
