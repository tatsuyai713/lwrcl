#ifndef RCLCPP__PARAMETER_CLIENT_HPP_
#define RCLCPP__PARAMETER_CLIENT_HPP_

// rclcpp::AsyncParametersClient and rclcpp::SyncParametersClient (Jazzy API) over a node's parameter
// services (<node>/get_parameters, ...), for the Zenoh and Native backends. Header-only.
//
// As rclcpp: a request to a node that does not answer yields an empty result from the synchronous
// client after its timeout. With Native the six services travel on one LWRCL service per node
// (<node>/_lwrcl_parameters), so LWRCL clients and nodes interoperate there; Native has no rmw peers. Responses arrive on Zenoh's thread (no spinning needed); with Native
// they arrive when the client's node spins (SyncParametersClient spins it while waiting, as rclcpp).
// on_parameter_event() takes the rcl_interfaces::msg::ParameterEvent type from the callback's
// parameter, so this header does not pull in the rcl_interfaces message library.

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#if defined(LWRCL_CORE_PARAMETER_TYPES_HPP_) && (defined(LWRCL_NATIVE_IPC) || defined(LWRCL_ZENOH_TYPE_HASH_HPP_))
#include "core/parameter_msg.hpp"

namespace rcl_interfaces
{
  namespace msg
  {
    class ParameterEvent;
  } // namespace msg
} // namespace rcl_interfaces

namespace lwrcl
{
  namespace parameter_client_detail
  {
    // The message type T of a callback taking std::shared_ptr<T>, std::shared_ptr<const T> or const T &.
    template <class T>
    struct message_of
    {
      using type = std::remove_cv_t<std::remove_reference_t<T>>;
    };
    template <class T>
    struct message_of<std::shared_ptr<T>>
    {
      using type = std::remove_cv_t<T>;
    };
    template <class F>
    struct first_arg : first_arg<decltype(&F::operator())>
    {
    };
    template <class R, class A, class... More>
    struct first_arg<R (*)(A, More...)>
    {
      using type = A;
    };
    template <class R, class C, class A, class... More>
    struct first_arg<R (C::*)(A, More...)>
    {
      using type = A;
    };
    template <class R, class C, class A, class... More>
    struct first_arg<R (C::*)(A, More...) const>
    {
      using type = A;
    };
    template <class R, class A>
    struct first_arg<std::function<R(A)>>
    {
      using type = A;
    };
    template <class CallbackT>
    using event_type_of = typename message_of<
        std::remove_cv_t<std::remove_reference_t<typename first_arg<std::decay_t<CallbackT>>::type>>>::type;

    template <class F>
    auto to_shared_future(F &&f)
    {
      if constexpr (std::is_same<std::decay_t<F>, std::shared_future<typename std::decay_t<F>::value_type>>::value)
        return std::forward<F>(f);
      else
        return f.share();
    }

    template <class NodeT>
    Node *node_pointer(NodeT &&node)
    {
      if constexpr (std::is_pointer<std::decay_t<NodeT>>::value) return node;
      else return &*node;
    }

    inline std::string remote_name(Node &node, const std::string &remote_node_name)
    {
      return remote_node_name.empty() ? std::string(node.get_fully_qualified_name()) : remote_node_name;
    }

    // Subscribes /parameter_events and hands each event, as EventT, to the callback.
    template <class EventT, class CallbackT, class... Options>
    auto subscribe_events(Node &node, CallbackT &&callback, const QoS &qos)
    {
#ifdef LWRCL_NATIVE_IPC
      using Callback = std::decay_t<CallbackT>;
      // Native channels are per C++ type: listen on the wire type the nodes publish.
      return node.create_subscription<parameter_wire::ParameterEvent>(
          "/parameter_events", qos,
          [cb = Callback(std::forward<CallbackT>(callback))](std::shared_ptr<const parameter_wire::ParameterEvent> wire) mutable {
            auto event = std::make_shared<EventT>(parameter_msg::convert_event<EventT>(*wire));
            if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<EventT>>) cb(event);
            else cb(*event);
          });
#else
      parameter_wire::register_type_hashes();
      return node.create_subscription<EventT>("/parameter_events", qos, std::forward<CallbackT>(callback));
#endif
    }
  } // namespace parameter_client_detail

  class AsyncParametersClient
  {
  public:
    using SharedPtr = std::shared_ptr<AsyncParametersClient>;
    using ConstSharedPtr = std::shared_ptr<const AsyncParametersClient>;
    using WeakPtr = std::weak_ptr<AsyncParametersClient>;
    using UniquePtr = std::unique_ptr<AsyncParametersClient>;

    template <class NodeT>
    explicit AsyncParametersClient(NodeT &&node, const std::string &remote_node_name = "",
                                   const QoS &qos_profile = ParametersQoS(),
                                   std::shared_ptr<CallbackGroup> group = nullptr)
        : node_(parameter_client_detail::node_pointer(std::forward<NodeT>(node)))
    {
      (void)qos_profile;
      (void)group;
      if (!node_) throw std::invalid_argument("AsyncParametersClient needs a node");
      remote_node_name_ = parameter_client_detail::remote_name(*node_, remote_node_name);
      parameter_wire::register_type_hashes();
      const std::string base = remote_node_name_ == "/" ? std::string() : remote_node_name_;
#ifdef LWRCL_NATIVE_IPC
      native_client_ = node_->template create_client<parameter_wire::NativeParameterCall>(
          base + parameter_wire::native_parameter_service_suffix());
#else
      create<parameter_wire::GetParameters>(base);
      create<parameter_wire::GetParameterTypes>(base);
      create<parameter_wire::SetParameters>(base);
      create<parameter_wire::SetParametersAtomically>(base);
      create<parameter_wire::ListParameters>(base);
      create<parameter_wire::DescribeParameters>(base);
#endif
    }

    std::shared_future<std::vector<Parameter>> get_parameters(
        const std::vector<std::string> &names,
        std::function<void(std::shared_future<std::vector<Parameter>>)> callback = nullptr)
    {
      auto request = std::make_shared<parameter_wire::GetParameters_Request>();
      request->names = names;
      return call<parameter_wire::GetParameters, std::vector<Parameter>>(request, std::move(callback),
          [names](const parameter_wire::GetParameters_Response &response) {
            std::vector<Parameter> parameters;
            for (size_t i = 0; i < response.values.size() && i < names.size(); ++i)
              parameters.push_back(parameter_msg::parameter_from_value(names[i], response.values[i]));
            return parameters;
          });
    }

    std::shared_future<std::vector<rcl_interfaces::msg::ParameterDescriptor>> describe_parameters(
        const std::vector<std::string> &names,
        std::function<void(std::shared_future<std::vector<rcl_interfaces::msg::ParameterDescriptor>>)> callback = nullptr)
    {
      auto request = std::make_shared<parameter_wire::DescribeParameters_Request>();
      request->names = names;
      return call<parameter_wire::DescribeParameters, std::vector<rcl_interfaces::msg::ParameterDescriptor>>(request,
          std::move(callback), [](const parameter_wire::DescribeParameters_Response &response) {
            std::vector<rcl_interfaces::msg::ParameterDescriptor> out;
            for (const auto &w : response.descriptors)
            {
              rcl_interfaces::msg::ParameterDescriptor d;
              d.name = w.name;
              d.type = w.type;
              d.description = w.description;
              d.additional_constraints = w.additional_constraints;
              d.read_only = w.read_only;
              d.dynamic_typing = w.dynamic_typing;
              for (const auto &r : w.floating_point_range)
              {
                rcl_interfaces::msg::FloatingPointRange range;
                range.from_value = r.from_value;
                range.to_value = r.to_value;
                range.step = r.step;
                d.floating_point_range.push_back(range);
              }
              for (const auto &r : w.integer_range)
              {
                rcl_interfaces::msg::IntegerRange range;
                range.from_value = r.from_value;
                range.to_value = r.to_value;
                range.step = r.step;
                d.integer_range.push_back(range);
              }
              out.push_back(std::move(d));
            }
            return out;
          });
    }

    std::shared_future<std::vector<ParameterType>> get_parameter_types(
        const std::vector<std::string> &names,
        std::function<void(std::shared_future<std::vector<ParameterType>>)> callback = nullptr)
    {
      auto request = std::make_shared<parameter_wire::GetParameterTypes_Request>();
      request->names = names;
      return call<parameter_wire::GetParameterTypes, std::vector<ParameterType>>(request, std::move(callback),
          [](const parameter_wire::GetParameterTypes_Response &response) {
            std::vector<ParameterType> types;
            for (auto t : response.types) types.push_back(static_cast<ParameterType>(t));
            return types;
          });
    }

    std::shared_future<std::vector<SetParametersResult>> set_parameters(
        const std::vector<Parameter> &parameters,
        std::function<void(std::shared_future<std::vector<SetParametersResult>>)> callback = nullptr)
    {
      auto request = std::make_shared<parameter_wire::SetParameters_Request>();
      for (const auto &p : parameters) request->parameters.push_back(parameter_msg::parameter_to_msg<parameter_wire::Parameter>(p));
      return call<parameter_wire::SetParameters, std::vector<SetParametersResult>>(request, std::move(callback),
          [](const parameter_wire::SetParameters_Response &response) {
            std::vector<SetParametersResult> results;
            for (const auto &r : response.results) results.push_back(result_of(r));
            return results;
          });
    }

    std::shared_future<SetParametersResult> set_parameters_atomically(
        const std::vector<Parameter> &parameters,
        std::function<void(std::shared_future<SetParametersResult>)> callback = nullptr)
    {
      auto request = std::make_shared<parameter_wire::SetParametersAtomically_Request>();
      for (const auto &p : parameters) request->parameters.push_back(parameter_msg::parameter_to_msg<parameter_wire::Parameter>(p));
      return call<parameter_wire::SetParametersAtomically, SetParametersResult>(request, std::move(callback),
          [](const parameter_wire::SetParametersAtomically_Response &response) { return result_of(response.result); });
    }

    // As rclcpp: sets each name to "not set" (only dynamically typed parameters can be deleted).
    std::shared_future<std::vector<SetParametersResult>> delete_parameters(const std::vector<std::string> &parameters_names)
    {
      std::vector<Parameter> parameters;
      for (const auto &name : parameters_names) parameters.emplace_back(name);
      return set_parameters(parameters);
    }

    // As rclcpp: the parameters of the remote node (or "/**") from a ROS 2 parameter file.
    std::shared_future<std::vector<SetParametersResult>> load_parameters(const std::string &yaml_filename)
    {
      NodeParameters parsed;
      parse_parameter_arguments({"--ros-args", "--params-file", yaml_filename}, parsed);
      std::vector<Parameter> parameters;
      std::string relative = remote_node_name_;
      if (!relative.empty() && relative.front() == '/') relative.erase(0, 1);
      for (const std::string &key : {std::string("/**"), relative, "/" + relative})
      {
        auto it = parsed.find(key);
        if (it == parsed.end()) continue;
        for (const auto &kv : it->second) parameters.push_back(kv.second);
      }
      if (parameters.empty()) throw std::runtime_error("No valid parameter");
      return set_parameters(parameters);
    }

    std::shared_future<rcl_interfaces::msg::ListParametersResult> list_parameters(
        const std::vector<std::string> &prefixes, uint64_t depth,
        std::function<void(std::shared_future<rcl_interfaces::msg::ListParametersResult>)> callback = nullptr)
    {
      auto request = std::make_shared<parameter_wire::ListParameters_Request>();
      request->prefixes = prefixes;
      request->depth = depth;
      return call<parameter_wire::ListParameters, rcl_interfaces::msg::ListParametersResult>(request, std::move(callback),
          [](const parameter_wire::ListParameters_Response &response) {
            rcl_interfaces::msg::ListParametersResult result;
            result.names = response.result.names;
            result.prefixes = response.result.prefixes;
            return result;
          });
    }

    // Subscribes /parameter_events; the callback takes std::shared_ptr<rcl_interfaces::msg::ParameterEvent>
    // (include "rcl_interfaces/msg/parameter_event.hpp" and link rcl_interfaces, as with rclcpp).
    template <class CallbackT, class... Options>
    auto on_parameter_event(CallbackT &&callback, const QoS &qos = ParameterEventsQoS(), Options &&...)
    {
      using EventT = parameter_client_detail::event_type_of<CallbackT>;
      return parameter_client_detail::subscribe_events<EventT>(*node_, std::forward<CallbackT>(callback), qos);
    }

    template <class CallbackT, class NodeT, class... Options>
    static auto on_parameter_event(NodeT &&node, CallbackT &&callback, const QoS &qos = ParameterEventsQoS(), Options &&...)
    {
      using EventT = parameter_client_detail::event_type_of<CallbackT>;
      return parameter_client_detail::subscribe_events<EventT>(
          *parameter_client_detail::node_pointer(std::forward<NodeT>(node)), std::forward<CallbackT>(callback), qos);
    }

    bool service_is_ready() const
    {
#ifdef LWRCL_NATIVE_IPC
      return native_client_->service_is_ready();
#else
      return std::get<0>(clients_)->service_is_ready() && std::get<1>(clients_)->service_is_ready() &&
             std::get<2>(clients_)->service_is_ready() && std::get<3>(clients_)->service_is_ready() &&
             std::get<4>(clients_)->service_is_ready() && std::get<5>(clients_)->service_is_ready();
#endif
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    bool wait_for_service(std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
      const auto deadline = std::chrono::steady_clock::now() + ns;
      while (!service_is_ready())
      {
        if (!ok()) return false;
        if (ns.count() >= 0 && std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      return true;
    }

    const std::string &get_remote_node_name() const { return remote_node_name_; }

  private:
    static SetParametersResult result_of(const parameter_wire::SetParametersResult &w)
    {
      SetParametersResult r;
      r.successful = w.successful;
      r.reason = w.reason;
      return r;
    }

    template <class Service, class Out, class Convert>
    std::shared_future<Out> call(std::shared_ptr<typename Service::Request> request,
                                 std::function<void(std::shared_future<Out>)> callback, Convert convert)
    {
      using Response = typename Service::Response;
      auto promise = std::make_shared<std::promise<Out>>();
      std::shared_future<Out> future = promise->get_future().share();
      auto fail = [promise, future, callback](std::exception_ptr error) {
        try { promise->set_exception(error); } catch (...) {}
        if (callback) callback(future);
      };
      auto finish = [promise, future, callback, convert, fail](const Response &response) {
        try
        {
          promise->set_value(convert(response));
        }
        catch (...)
        {
          fail(std::current_exception());
          return;
        }
        if (callback) callback(future);
      };
      try
      {
#ifdef LWRCL_NATIVE_IPC
        using Call = parameter_wire::NativeParameterCall;
        auto call = std::make_shared<Call::Request>();
        call->kind = parameter_wire::service_kind<Service>::value;
        call->payload = Serialization<typename Service::Request>::serialize_to_vector(*request);
        (void)native_client_->async_send_request(call, [finish, fail](typename Client<Call>::SharedFuture reply) {
          try
          {
            auto r = reply.get();
            Response response;
            Serialization<Response>::deserialize_from_buffer(r->payload.data(), r->payload.size(), &response);
            finish(response);
          }
          catch (...)
          {
            fail(std::current_exception());
          }
        });
#else
        (void)std::get<std::shared_ptr<Client<Service>>>(clients_)->async_send_request(
            request, [finish, fail](typename Client<Service>::SharedFuture reply) {
              try
              {
                auto r = reply.get();
                finish(*r);
              }
              catch (...)
              {
                fail(std::current_exception());
              }
            });
#endif
      }
      catch (...)
      {
        fail(std::current_exception());
      }
      return future;
    }

#ifndef LWRCL_NATIVE_IPC
    template <class Service>
    void create(const std::string &base)
    {
      std::get<std::shared_ptr<Client<Service>>>(clients_) =
          node_->template create_client<Service>(base + "/" + parameter_wire::service_kind<Service>::name);
    }
#endif

    Node *node_;
    std::string remote_node_name_;
#ifdef LWRCL_NATIVE_IPC
    std::shared_ptr<Client<parameter_wire::NativeParameterCall>> native_client_;
#else
    std::tuple<std::shared_ptr<Client<parameter_wire::GetParameters>>, std::shared_ptr<Client<parameter_wire::GetParameterTypes>>,
               std::shared_ptr<Client<parameter_wire::SetParameters>>, std::shared_ptr<Client<parameter_wire::SetParametersAtomically>>,
               std::shared_ptr<Client<parameter_wire::ListParameters>>, std::shared_ptr<Client<parameter_wire::DescribeParameters>>>
        clients_;
#endif
  };

  class SyncParametersClient
  {
  public:
    using SharedPtr = std::shared_ptr<SyncParametersClient>;
    using ConstSharedPtr = std::shared_ptr<const SyncParametersClient>;
    using WeakPtr = std::weak_ptr<SyncParametersClient>;
    using UniquePtr = std::unique_ptr<SyncParametersClient>;

    template <class NodeT>
    explicit SyncParametersClient(NodeT &&node, const std::string &remote_node_name = "",
                                  const QoS &qos_profile = ParametersQoS())
        : node_(parameter_client_detail::node_pointer(node)),
          async_parameters_client_(std::make_shared<AsyncParametersClient>(node, remote_node_name, qos_profile))
    {
    }

    template <class ExecutorT, class NodeT,
              std::enable_if_t<!std::is_convertible<NodeT, std::string>::value, int> = 0>
    SyncParametersClient(std::shared_ptr<ExecutorT> /*executor: LWRCL spins the node itself*/, NodeT &&node,
                         const std::string &remote_node_name = "", const QoS &qos_profile = ParametersQoS())
        : SyncParametersClient(std::forward<NodeT>(node), remote_node_name, qos_profile)
    {
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    std::vector<Parameter> get_parameters(const std::vector<std::string> &parameter_names,
                                          std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return wait(async_parameters_client_->get_parameters(parameter_names), timeout);
    }

    bool has_parameter(const std::string &parameter_name)
    {
      for (const auto &name : list_parameters({parameter_name}, 1).names)
        if (name == parameter_name) return true;
      return false;
    }

    template <class T>
    T get_parameter(const std::string &parameter_name, const T &default_value)
    {
      auto parameters = get_parameters({parameter_name});
      if (parameters.empty() || parameters.front().get_type() == PARAMETER_NOT_SET) return default_value;
      return static_cast<T>(parameters.front().template get_value<T>());
    }

    template <class T>
    T get_parameter(const std::string &parameter_name)
    {
      auto parameters = get_parameters({parameter_name});
      if (parameters.empty() || parameters.front().get_type() == PARAMETER_NOT_SET)
        throw std::runtime_error("Parameter '" + parameter_name + "' is not set");
      return static_cast<T>(parameters.front().template get_value<T>());
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    std::vector<rcl_interfaces::msg::ParameterDescriptor> describe_parameters(
        const std::vector<std::string> &parameter_names,
        std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return wait(async_parameters_client_->describe_parameters(parameter_names), timeout);
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    std::vector<ParameterType> get_parameter_types(const std::vector<std::string> &parameter_names,
                                                   std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return wait(async_parameters_client_->get_parameter_types(parameter_names), timeout);
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    std::vector<SetParametersResult> set_parameters(const std::vector<Parameter> &parameters,
                                                    std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return wait(async_parameters_client_->set_parameters(parameters), timeout);
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    std::vector<SetParametersResult> delete_parameters(const std::vector<std::string> &parameters_names,
                                                       std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return wait(async_parameters_client_->delete_parameters(parameters_names), timeout);
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    std::vector<SetParametersResult> load_parameters(const std::string &yaml_filename,
                                                     std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return wait(async_parameters_client_->load_parameters(yaml_filename), timeout);
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    SetParametersResult set_parameters_atomically(const std::vector<Parameter> &parameters,
                                                  std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return wait(async_parameters_client_->set_parameters_atomically(parameters), timeout);
    }

    template <class RepT = int64_t, class RatioT = std::milli>
    rcl_interfaces::msg::ListParametersResult list_parameters(const std::vector<std::string> &parameter_prefixes,
                                                              uint64_t depth,
                                                              std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return wait(async_parameters_client_->list_parameters(parameter_prefixes, depth), timeout);
    }

    template <class CallbackT>
    auto on_parameter_event(CallbackT &&callback)
    {
      return async_parameters_client_->on_parameter_event(std::forward<CallbackT>(callback));
    }

    template <class CallbackT, class NodeT>
    static auto on_parameter_event(NodeT &&node, CallbackT &&callback)
    {
      return AsyncParametersClient::on_parameter_event(std::forward<NodeT>(node), std::forward<CallbackT>(callback));
    }

    bool service_is_ready() const { return async_parameters_client_->service_is_ready(); }

    template <class RepT = int64_t, class RatioT = std::milli>
    bool wait_for_service(std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
    {
      return async_parameters_client_->wait_for_service(timeout);
    }

  private:
    // As rclcpp: an empty result when the remote node does not answer in time.
    template <class T, class RepT, class RatioT>
    T wait(const std::shared_future<T> &future, std::chrono::duration<RepT, RatioT> timeout)
    {
      const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
#ifdef LWRCL_NATIVE_IPC
      // Native replies are delivered by the client node's executor.
      auto node = node_->shared_from_this();
      if (spin_until_future_complete(node, future, ns) != FutureReturnCode::SUCCESS) return T();
#else
      if (ns.count() < 0)
      {
        while (future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
          if (!ok()) return T();
      }
      else if (future.wait_for(ns) != std::future_status::ready)
      {
        return T();
      }
#endif
      try
      {
        return future.get();
      }
      catch (const std::exception &)
      {
        return T();
      }
    }

    Node *node_;
    std::shared_ptr<AsyncParametersClient> async_parameters_client_;
  };
} // namespace lwrcl

namespace rclcpp
{
  using AsyncParametersClient = ::lwrcl::AsyncParametersClient;
  using SyncParametersClient = ::lwrcl::SyncParametersClient;
} // namespace rclcpp
#endif

#endif // RCLCPP__PARAMETER_CLIENT_HPP_
