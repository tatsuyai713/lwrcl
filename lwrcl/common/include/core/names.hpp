#pragma once

// ROS names as rcl handles them: validation of node names, namespaces and topic/service names (with
// rclcpp's exceptions), expansion of relative, private ("~/x") and substitution ("{node}", "{ns}")
// names, and the ROS arguments of rclcpp::init() and NodeOptions::arguments():
// "--ros-args -r [node:]from:=to", "-r __ns:=/ns", "-r __node:=name" (also "__name:="), "-p",
// "--params-file", "--log-level", "--enable/--disable-rosout-logs", "-e/--enclave" and the other rcl
// flags. Only remapping is applied here; parameters and log levels are read elsewhere.

#include <cctype>
#include <memory>
#include <mutex>
#include "core/platform_mutex.hpp"
#include <string>
#include <utility>
#include <vector>

#include "core/exceptions.hpp"

namespace lwrcl
{
  namespace core
  {
    struct RemapRule
    {
      enum class Kind
      {
        Name,      // topic or service
        NodeName,  // __node / __name
        Namespace  // __ns
      };
      Kind kind = Kind::Name;
      std::string node; // "node:" prefix (empty: every node)
      std::string from;
      std::string to;
    };

    struct RosArguments
    {
      std::vector<RemapRule> remaps;
      std::vector<std::pair<std::string, std::string>> parameters; // -p name:=value (value as YAML text)
      std::vector<std::string> parameter_files;                    // --params-file
      std::vector<std::string> log_levels;                         // --log-level
      std::vector<std::string> unknown;                            // unknown ROS arguments
      std::vector<std::string> non_ros;                            // arguments outside --ros-args
      std::string enclave;
      int enable_rosout = -1; // -1 not given, 0 --disable-rosout-logs, 1 --enable-rosout-logs
    };

    inline bool parse_remap_rule(const std::string &text, RemapRule &rule)
    {
      const auto sep = text.find(":=");
      if (sep == std::string::npos || sep == 0 || sep + 2 >= text.size()) return false;
      std::string from = text.substr(0, sep);
      rule.to = text.substr(sep + 2);
      // "node:from" (a ':' before ":=" that is not part of "::").
      const auto colon = from.find(':');
      if (colon != std::string::npos)
      {
        rule.node = from.substr(0, colon);
        from = from.substr(colon + 1);
        if (rule.node.empty() || from.empty()) return false;
      }
      rule.from = from;
      if (from == "__node" || from == "__name") rule.kind = RemapRule::Kind::NodeName;
      else if (from == "__ns") rule.kind = RemapRule::Kind::Namespace;
      else rule.kind = RemapRule::Kind::Name;
      return true;
    }

    // Parses rcl's command line syntax. Arguments outside "--ros-args ... [--]" are non-ROS arguments.
    // A malformed remap rule throws RCLInvalidROSArgsError, as rcl_parse_arguments() fails then.
    inline RosArguments parse_ros_arguments(const std::vector<std::string> &args, bool skip_program_name = false)
    {
      RosArguments out;
      bool in_ros = false;
      for (size_t i = skip_program_name ? 1 : 0; i < args.size(); ++i)
      {
        const std::string &a = args[i];
        if (a == "--ros-args")
        {
          in_ros = true;
          continue;
        }
        if (!in_ros)
        {
          out.non_ros.push_back(a);
          continue;
        }
        if (a == "--")
        {
          in_ros = false;
          continue;
        }
        const bool has_next = i + 1 < args.size();
        auto take = [&](std::string &value) {
          if (!has_next) return false;
          value = args[++i];
          return true;
        };
        std::string value;
        if (a == "-r" || a == "--remap")
        {
          RemapRule rule;
          if (!take(value) || !parse_remap_rule(value, rule))
            throw exceptions::RCLInvalidROSArgsError(1001, "Couldn't parse remap rule: '" + value + "'",
                                                     "failed to parse arguments");
          out.remaps.push_back(rule);
        }
        else if (a == "-p" || a == "--param")
        {
          const auto sep = take(value) ? value.find(":=") : std::string::npos;
          if (sep == std::string::npos || sep == 0)
            throw exceptions::RCLInvalidROSArgsError(1001, "Couldn't parse parameter override rule: '" + value + "'",
                                                     "failed to parse arguments");
          out.parameters.emplace_back(value.substr(0, sep), value.substr(sep + 2));
        }
        else if (a == "--params-file")
        {
          if (take(value)) out.parameter_files.push_back(value);
          else out.unknown.push_back(a);
        }
        else if (a == "--log-level")
        {
          if (take(value)) out.log_levels.push_back(value);
          else out.unknown.push_back(a);
        }
        else if (a == "-e" || a == "--enclave")
        {
          if (take(value)) out.enclave = value;
          else out.unknown.push_back(a);
        }
        else if (a == "--log-config-file" || a == "--log-file-name")
        {
          if (!take(value)) out.unknown.push_back(a);
        }
        else if (a == "--enable-rosout-logs") out.enable_rosout = 1;
        else if (a == "--disable-rosout-logs") out.enable_rosout = 0;
        else if (a == "--enable-stdout-logs" || a == "--disable-stdout-logs" || a == "--enable-external-lib-logs" ||
                 a == "--disable-external-lib-logs")
        {
        }
        else out.unknown.push_back(a);
      }
      return out;
    }

    // The arguments given to rclcpp::init() (used by nodes whose NodeOptions::use_global_arguments() is true).
    struct GlobalArguments
    {
      PlatformMutex mutex;
      std::shared_ptr<const RosArguments> args = std::make_shared<RosArguments>();
    };
    inline GlobalArguments &global_arguments_storage()
    {
      static GlobalArguments *const storage = new GlobalArguments(); // never destroyed
      return *storage;
    }
    inline std::shared_ptr<const RosArguments> global_arguments()
    {
      auto &g = global_arguments_storage();
      std::lock_guard<PlatformMutex> lock(g.mutex);
      return g.args;
    }
    inline void set_global_arguments(int argc, const char *const *argv)
    {
      std::vector<std::string> v;
      for (int i = 0; argv != nullptr && i < argc; ++i)
        if (argv[i] != nullptr) v.emplace_back(argv[i]);
      std::shared_ptr<const RosArguments> parsed;
      try
      {
        parsed = std::make_shared<RosArguments>(parse_ros_arguments(v, true));
      }
      catch (...)
      {
        parsed = std::make_shared<RosArguments>();
      }
      auto &g = global_arguments_storage();
      std::lock_guard<PlatformMutex> lock(g.mutex);
      g.args = std::move(parsed);
    }

    // ---- validation (rmw_validate_node_name / rmw_validate_namespace / rcl_validate_topic_name) ----
    inline bool name_char_ok(char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; }

    inline void validate_node_name(const std::string &name)
    {
      if (name.empty()) throw exceptions::InvalidNodeNameError(name.c_str(), "node name must not be empty", 0);
      for (size_t i = 0; i < name.size(); ++i)
      {
        if (!name_char_ok(name[i]))
          throw exceptions::InvalidNodeNameError(
              name.c_str(), "node name must not contain characters other than alphanumerics or '_'", i);
      }
      if (std::isdigit(static_cast<unsigned char>(name[0])))
        throw exceptions::InvalidNodeNameError(name.c_str(), "node name must not start with a number", 0);
      if (name.size() > 255)
        throw exceptions::InvalidNodeNameError(name.c_str(), "node name length should not exceed '255'", 254);
    }

    inline void validate_namespace(const std::string &ns)
    {
      auto fail = [&](const char *msg, size_t i) { throw exceptions::InvalidNamespaceError(ns.c_str(), msg, i); };
      if (ns.empty()) fail("namespace must not be empty", 0);
      if (ns[0] != '/') fail("namespace must be absolute, it must lead with a '/'", 0);
      if (ns.size() > 1 && ns.back() == '/') fail("namespace must not end with a '/', unless only a '/'", ns.size() - 1);
      for (size_t i = 0; i < ns.size(); ++i)
      {
        const char c = ns[i];
        if (c != '/' && !name_char_ok(c))
          fail("namespace must not contain characters other than alphanumerics, '_', or '/'", i);
        if (c == '/' && i + 1 < ns.size() && ns[i + 1] == '/') fail("namespace must not contain repeated '/'", i + 1);
        if (c == '/' && i + 1 < ns.size() && std::isdigit(static_cast<unsigned char>(ns[i + 1])))
          fail("namespace must not have a token that starts with a number", i + 1);
      }
      if (ns.size() > 244) fail("namespace should not exceed '244' characters", 243);
    }

    // A topic or service name as given by the user (before expansion).
    inline void validate_topic_name(const std::string &name, bool is_service)
    {
      auto fail = [&](const std::string &msg, size_t i) {
        if (is_service) throw exceptions::InvalidServiceNameError(name.c_str(), msg.c_str(), i);
        throw exceptions::InvalidTopicNameError(name.c_str(), msg.c_str(), i);
      };
      const std::string what = is_service ? "service name" : "topic name";
      if (name.empty()) fail(what + " must not be empty", 0);
      if (name.back() == '/') fail(what + " must not end with a forward slash", name.size() - 1);
      bool in_braces = false;
      size_t brace_start = 0;
      for (size_t i = 0; i < name.size(); ++i)
      {
        const char c = name[i];
        if (c == '~')
        {
          if (i != 0) fail("'~' must be the first character of the " + what, i);
          if (name.size() > 1 && name[1] != '/') fail("'~' must be followed by a forward slash", 1);
          continue;
        }
        if (c == '{')
        {
          if (in_braces) fail("substitutions must not be nested", i);
          in_braces = true;
          brace_start = i;
          continue;
        }
        if (c == '}')
        {
          if (!in_braces) fail("unbalanced curly braces", i);
          in_braces = false;
          continue;
        }
        if (c == '/')
        {
          if (in_braces) fail("substitutions must not contain a forward slash", i);
          if (i + 1 < name.size() && name[i + 1] == '/') fail(what + " must not contain repeated forward slashes", i + 1);
          if (i + 1 < name.size() && std::isdigit(static_cast<unsigned char>(name[i + 1])))
            fail(what + " token must not start with a number", i + 1);
          continue;
        }
        if (!name_char_ok(c))
          fail(what + " must not contain characters other than alphanumerics, '_', '~', '{', or '}'", i);
      }
      if (in_braces) fail("unbalanced curly braces", brace_start);
      if (std::isdigit(static_cast<unsigned char>(name[0]))) fail(what + " token must not start with a number", 0);
    }

    // ---- expansion and remapping ----
    inline std::string join_namespace(const std::string &ns, const std::string &relative)
    {
      if (ns.empty() || ns == "/") return "/" + relative;
      return ns + "/" + relative;
    }

    // rcl_expand_topic_name: "~" -> node FQN, {node}/{ns}/{namespace} substitutions, relative -> ns.
    inline std::string expand_topic_name(const std::string &name, const std::string &node_name,
                                         const std::string &node_namespace, bool is_service)
    {
      validate_topic_name(name, is_service);
      std::string out;
      const std::string fqn = join_namespace(node_namespace, node_name);
      if (name[0] == '~') out = fqn + name.substr(1);
      else out = name;
      for (size_t pos = out.find('{'); pos != std::string::npos; pos = out.find('{', pos))
      {
        const size_t end = out.find('}', pos);
        const std::string key = out.substr(pos + 1, end - pos - 1);
        std::string value;
        if (key == "node") value = node_name;
        else if (key == "ns" || key == "namespace") value = node_namespace == "/" ? "" : node_namespace.substr(1);
        else
        {
          const std::string msg = "unknown substitution: " + key;
          if (is_service) throw exceptions::InvalidServiceNameError(name.c_str(), msg.c_str(), pos);
          throw exceptions::InvalidTopicNameError(name.c_str(), msg.c_str(), pos);
        }
        out.replace(pos, end - pos + 1, value);
        pos += value.size();
      }
      if (out.empty() || out[0] != '/') out = join_namespace(node_namespace, out);
      // Collapse what an empty {ns} substitution may leave ("//x").
      for (size_t p = out.find("//"); p != std::string::npos; p = out.find("//")) out.erase(p, 1);
      if (out.size() > 1 && out.back() == '/') out.pop_back();
      return out;
    }

    inline std::string absolute_namespace(const std::string &ns)
    {
      return ns.empty() || ns.front() != '/' ? "/" + ns : ns;
    }

    // The node identity after "__node:=" / "__ns:=" remapping (local arguments first, then the
    // global ones), validated as rclcpp's NodeBase does (an empty namespace is "/", a relative one
    // becomes absolute).
    inline void resolve_node_identity(std::string &name, std::string &ns, const RosArguments *local,
                                      const RosArguments *global)
    {
      const std::string original_name = name;
      bool name_done = false;
      bool ns_done = false;
      for (const RosArguments *set : {local, global})
      {
        if (set == nullptr) continue;
        for (const auto &rule : set->remaps)
        {
          if (!rule.node.empty() && rule.node != original_name) continue;
          if (rule.kind == RemapRule::Kind::NodeName && !name_done)
          {
            name = rule.to;
            name_done = true;
          }
          else if (rule.kind == RemapRule::Kind::Namespace && !ns_done)
          {
            ns = rule.to;
            ns_done = true;
          }
        }
      }
      ns = absolute_namespace(ns);
      validate_node_name(name);
      validate_namespace(ns);
    }

    // rclcpp's NodeBase::resolve_topic_or_service_name(): expansion, then (unless only_expand) the
    // first matching remap rule of the local arguments, then of the global ones.
    inline std::string resolve_topic_or_service_name(const std::string &name, bool is_service, bool only_expand,
                                                     const std::string &node_name, const std::string &node_namespace,
                                                     const RosArguments *local, const RosArguments *global)
    {
      std::string expanded = expand_topic_name(name, node_name, node_namespace, is_service);
      if (only_expand) return expanded;
      for (const RosArguments *set : {local, global})
      {
        if (set == nullptr) continue;
        for (const auto &rule : set->remaps)
        {
          if (rule.kind != RemapRule::Kind::Name) continue;
          if (!rule.node.empty() && rule.node != node_name) continue;
          std::string from;
          try
          {
            from = expand_topic_name(rule.from, node_name, node_namespace, is_service);
          }
          catch (const std::invalid_argument &)
          {
            continue;
          }
          if (from == expanded) return expand_topic_name(rule.to, node_name, node_namespace, is_service);
        }
      }
      return expanded;
    }

    // rclcpp's sub-node rule: a relative name gets the sub-namespace in front.
    inline std::string extend_name_with_sub_namespace(const std::string &name, const std::string &sub_namespace)
    {
      if (sub_namespace.empty() || name.empty() || name[0] == '/' || name[0] == '~') return name;
      return sub_namespace + "/" + name;
    }
  } // namespace core
} // namespace lwrcl
