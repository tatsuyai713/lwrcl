// rclcpp::Context / InitOptions / contexts::get_global_default_context, ok/shutdown/on_shutdown with a
// context, init with SignalHandlerOptions, the signal-handler functions, rmw_get_implementation_identifier.
#include <atomic>
#include <csignal>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "conformance.hpp"
#include "rclcpp/contexts/default_context.hpp"

int main(int argc, char **argv)
{
  using namespace std::chrono_literals;

  conformance::section("init options");
  rclcpp::InitOptions options;
  options.set_domain_id(42);
  CHECK(options.get_domain_id() == 42);
  options.auto_initialize_logging(false);
  CHECK(!options.auto_initialize_logging());
  CHECK(options.shutdown_on_signal);

  conformance::section("signal handlers chosen at init");
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  CHECK(rclcpp::ok());
  CHECK(rclcpp::signal_handlers_installed());  // as rclcpp: installed, with no handler
  CHECK(rclcpp::get_current_signal_handler_options() == rclcpp::SignalHandlerOptions::None);
  CHECK(!rclcpp::install_signal_handlers(rclcpp::SignalHandlerOptions::SigInt));
  CHECK(rclcpp::uninstall_signal_handlers());
  CHECK(rclcpp::install_signal_handlers(rclcpp::SignalHandlerOptions::SigInt));
  CHECK(rclcpp::signal_handlers_installed());
  CHECK(rclcpp::get_current_signal_handler_options() == rclcpp::SignalHandlerOptions::SigInt);
  CHECK(!rclcpp::install_signal_handlers());  // already installed
  CHECK(rclcpp::uninstall_signal_handlers());
  CHECK(!rclcpp::signal_handlers_installed());
  CHECK(!rclcpp::uninstall_signal_handlers());

  conformance::section("rmw identifier");
  const char *rmw = rmw_get_implementation_identifier();
  CHECK(rmw != nullptr && std::strncmp(rmw, "rmw_", 4) == 0);

  conformance::section("own context");
  auto context = std::make_shared<rclcpp::Context>();
  CHECK(!context->is_valid());
  rclcpp::InitOptions own;
  own.set_domain_id(7);
  context->init(0, nullptr, own);
  CHECK(context->is_valid());
  CHECK(rclcpp::ok(context));
  CHECK(context->get_domain_id() == 7);
  CHECK(context->get_init_options().get_domain_id() == 7);
  CHECK_THROWS(context->init(0, nullptr, own), rclcpp::ContextAlreadyInitialized);
  std::vector<std::string> order;
  context->add_pre_shutdown_callback([&] { order.push_back("pre"); });
  context->on_shutdown([&] { order.push_back("on"); });
  auto removed = context->add_on_shutdown_callback([&] { order.push_back("removed"); });
  CHECK(context->get_on_shutdown_callbacks().size() == 2);
  CHECK(context->remove_on_shutdown_callback(removed));
  CHECK(!context->remove_on_shutdown_callback(removed));
  CHECK(context->get_on_shutdown_callbacks().size() == 1);
  CHECK(context->get_pre_shutdown_callbacks().size() == 1);
  std::atomic<bool> slept{true};
  std::thread sleeper([&] { slept = context->sleep_for(10s); });
  std::this_thread::sleep_for(100ms);
  CHECK(context->shutdown("test done"));
  sleeper.join();
  CHECK(!slept);  // interrupted by shutdown
  CHECK(!context->is_valid());
  CHECK(!rclcpp::ok(context));
  CHECK(context->shutdown_reason() == "test done");
  CHECK((order == std::vector<std::string>{"pre", "on"}));
  CHECK(!context->shutdown("again"));
  CHECK(order.size() == 2);
  CHECK(rclcpp::ok());  // the default context is not affected

  conformance::section("default context");
  auto global = rclcpp::contexts::get_global_default_context();
  CHECK(global == rclcpp::contexts::get_global_default_context());
  CHECK(global->is_valid());
  CHECK(rclcpp::ok(global));
  int called = 0;
  rclcpp::on_shutdown([&] { ++called; });
  CHECK(rclcpp::shutdown());
  CHECK(called == 1);
  CHECK(!rclcpp::ok());
  CHECK(!global->is_valid());
  CHECK(global->shutdown_reason() == "user called rclcpp::shutdown()");
  CHECK(!rclcpp::shutdown());
  CHECK(called == 1);

  conformance::section("re-init and SIGINT");
  rclcpp::init(argc, argv);
  CHECK(rclcpp::ok());
  CHECK(rclcpp::signal_handlers_installed());
  CHECK(rclcpp::get_current_signal_handler_options() == rclcpp::SignalHandlerOptions::All);
  std::raise(SIGINT);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(10ms);
  CHECK(!rclcpp::ok());  // the handler stops rclcpp instead of ending the program
  rclcpp::shutdown();
  return conformance::finish();
}
