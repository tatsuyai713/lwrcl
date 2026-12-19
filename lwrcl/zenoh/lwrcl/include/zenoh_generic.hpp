#ifndef LWRCL_ZENOH_GENERIC_HPP_
#define LWRCL_ZENOH_GENERIC_HPP_

// Type names and RIHS01 hashes of topics whose C++ type is not known at compile time
// (rclcpp::GenericPublisher / GenericSubscription). The payload is the CDR the publisher was
// handed (rclcpp::SerializedMessage), so rmw_zenoh_cpp peers read it as their own samples.

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "serialized_message.hpp"
#include "zenoh_header.hpp"

namespace lwrcl
{
  namespace zenoh_compat
  {
    // The DDS type name and RIHS01 hash a topic is keyed with.
    struct TopicType
    {
      std::string dds_name;
      std::string hash;
    };

    // "pkg/msg/Name" or "pkg::msg::Name" -> "pkg::msg::dds_::Name_".
    inline std::string generic_dds_type_name(const std::string &ros_type)
    {
      std::string scoped;
      for (char c : ros_type)
      {
        if (c == '/') scoped += "::";
        else scoped += c;
      }
      if (scoped.find("::") == std::string::npos)
      {
        throw std::invalid_argument("Generic topic type must look like pkg/msg/Name, got '" + ros_type + "'");
      }
      return to_rmw_type_name(scoped);
    }

    // @ros2_lv/<domain>/<zid>/<nid>/<eid>/<kind>/<enclave>/<ns>/<node>/<topic>/<type>/<hash>/<qos>
    // of every endpoint of one topic and DDS type.
    inline std::string topic_type_liveliness_pattern(size_t domain_id, const std::string &fq_topic,
                                                     const std::string &dds_type)
    {
      return "@ros2_lv/" + std::to_string(domain_id) + "/*/*/*/*/*/*/*/" +
             mangle_name(normalize_fq_name(fq_topic)) + "/" + dds_type + "/*/*";
    }

    // The RIHS01 hash of an endpoint liveliness token, or "" (none, or the all-zero one).
    inline std::string hash_of_liveliness_key(const std::string &key)
    {
      // The hash is the chunk before the last (QoS) one.
      const size_t qos_sep = key.rfind('/');
      if (qos_sep == std::string::npos || qos_sep == 0) return std::string();
      const size_t hash_sep = key.rfind('/', qos_sep - 1);
      if (hash_sep == std::string::npos) return std::string();
      std::string hash = key.substr(hash_sep + 1, qos_sep - hash_sep - 1);
      if (hash.rfind("RIHS01_", 0) != 0 || hash == unknown_type_hash()) return std::string();
      return hash;
    }

    // The hash another endpoint of the graph announced for this topic and type, or "" when none
    // answered within the timeout. rmw_zenoh_cpp subscribers listen on the exact hash, so a
    // generic publisher has to use the one its peers use.
    inline std::string discover_type_hash(zenoh::Session &session, size_t domain_id,
                                          const std::string &fq_topic, const std::string &dds_type,
                                          std::chrono::milliseconds timeout)
    {
      const std::string pattern = topic_type_liveliness_pattern(domain_id, fq_topic, dds_type);
      struct State
      {
        std::mutex mtx;
        std::condition_variable cv;
        std::string hash;
        bool done = false;
      };
      auto st = std::make_shared<State>();
      try
      {
        zenoh::Session::LivelinessGetOptions options;
        options.timeout_ms = static_cast<uint64_t>(timeout.count());
        session.liveliness_get(
            zenoh::KeyExpr(pattern),
            [st](const zenoh::Reply &reply) {
              if (!reply.is_ok()) return;
              std::string hash = hash_of_liveliness_key(std::string(reply.get_ok().get_keyexpr().as_string_view()));
              if (hash.empty()) return;
              std::lock_guard<std::mutex> lock(st->mtx);
              if (st->hash.empty()) st->hash = std::move(hash);
              st->cv.notify_all();
            },
            [st]() {
              std::lock_guard<std::mutex> lock(st->mtx);
              st->done = true;
              st->cv.notify_all();
            },
            std::move(options));
      }
      catch (...)
      {
        return std::string();
      }
      std::unique_lock<std::mutex> lock(st->mtx);
      st->cv.wait_for(lock, timeout + std::chrono::milliseconds(50),
                      [&]() { return st->done || !st->hash.empty(); });
      return st->hash;
    }

    // The hash of an installed ROS 2 interface: <prefix>/share/<pkg>/<msg|srv|action>/<Name>.json
    // (rosidl_generator_type_description) under AMENT_PREFIX_PATH, or "".
    inline std::string installed_type_hash(const std::string &ros_type)
    {
      std::string rel = ros_type;
      for (size_t pos = rel.find("::"); pos != std::string::npos; pos = rel.find("::")) rel.replace(pos, 2, "/");
      const char *env = std::getenv("AMENT_PREFIX_PATH");
      if (!env || !*env) return std::string();
      std::stringstream prefixes(env);
      std::string prefix;
      while (std::getline(prefixes, prefix, ':'))
      {
        if (prefix.empty()) continue;
        std::ifstream file(prefix + "/share/" + rel + ".json");
        if (!file) continue;
        std::stringstream text;
        text << file.rdbuf();
        const std::string json = text.str();
        // The first entry of "type_hashes" is the interface itself.
        size_t pos = json.find("\"type_hashes\"");
        if (pos == std::string::npos) continue;
        pos = json.find("\"hash_string\"", pos);
        if (pos == std::string::npos) continue;
        pos = json.find("RIHS01_", pos);
        if (pos == std::string::npos) continue;
        const size_t end = json.find('"', pos);
        if (end == std::string::npos) continue;
        return json.substr(pos, end - pos);
      }
      return std::string();
    }

    // Type name and hash of a generic topic: a hash registered with register_type_hash(), else
    // the installed interface's (AMENT_PREFIX_PATH), else the one the graph's endpoints of this
    // topic announce, else the all-zero RIHS01 (LWRCL subscribers accept any hash; a generic
    // publisher then switches to the hash of the first rmw_zenoh_cpp endpoint that appears).
    inline TopicType generic_topic_type(zenoh::Session &session, size_t domain_id,
                                        const std::string &fq_topic, const std::string &ros_type)
    {
      TopicType type;
      type.dds_name = generic_dds_type_name(ros_type);
      if (type_hash_detail::find_registered(type.dds_name, type.hash)) return type;
      type.hash = installed_type_hash(ros_type);
      if (!type.hash.empty()) return type;
      type.hash = discover_type_hash(session, domain_id, fq_topic, type.dds_name, std::chrono::milliseconds(300));
      if (type.hash.empty())
      {
        type.hash = unknown_type_hash();
        type_hash_detail::warn_unknown_hash(
            type.dds_name, "generic publisher: no hash registered or installed, and no peer announced one yet; it switches to the first one announced");
      }
      return type;
    }

    // The type an endpoint of C++ type T is keyed with; generic endpoints pass theirs.
    template <typename T>
    TopicType topic_type(const TopicType *given)
    {
      if (given) return *given;
      if constexpr (std::is_same<T, SerializedMessage>::value)
      {
        throw std::invalid_argument("A SerializedMessage endpoint needs a type name (create_generic_*)");
      }
      else
      {
        return TopicType{get_dds_type_name<T>(), get_type_hash<T>()};
      }
    }
  } // namespace zenoh_compat
} // namespace lwrcl

#endif // LWRCL_ZENOH_GENERIC_HPP_
