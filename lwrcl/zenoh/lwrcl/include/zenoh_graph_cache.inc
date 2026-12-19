    // Every @ros2_lv liveliness token of one domain: the ROS graph as rmw_zenoh_cpp nodes (and
    // LWRCL) announce it, local entities included.
    class GraphCache
    {
    public:
      struct Entity
      {
        std::string zid;
        std::string kind; // NN node, MP publisher, MS subscription, SS service, SC client
        std::string node; // fully qualified node name
        std::string topic;
        std::string type; // pkg/msg/Name
        // The other fields of the token (rclcpp's graph API reports them).
        std::string nid;
        std::string eid;
        std::string node_namespace; // "/" or "/ns"
        std::string node_name;
        std::string type_hash; // "RIHS01_<hex>"
        std::string qos;       // rmw_zenoh_cpp's compact QoS string
      };

      // Declares the subscriber and starts the query for the current graph; does not wait for it
      // (see wait_initial()).
      GraphCache(zenoh::Session &session, size_t domain_id) : state_(std::make_shared<State>())
      {
        const std::string pattern = "@ros2_lv/" + std::to_string(domain_id) + "/**";
        auto st = state_;
        try
        {
          sub_.emplace(session.liveliness_declare_subscriber(
              zenoh::KeyExpr(pattern),
              [st](const zenoh::Sample &sample) {
                std::lock_guard<std::mutex> lock(st->mtx);
                std::string key(sample.get_keyexpr().as_string_view());
                if (sample.get_kind() == Z_SAMPLE_KIND_PUT)
                {
                  st->removed.erase(key);
                  st->tokens.insert(std::move(key));
                }
                else
                {
                  st->tokens.erase(key);
                  // Only a reply of the initial query still in flight can bring it back.
                  if (!st->initial_done) st->removed.insert(std::move(key));
                }
              },
              zenoh::closures::none));
        }
        catch (const std::exception &e)
        {
          st->failure = std::string("liveliness subscriber: ") + e.what();
        }
        catch (...)
        {
          st->failure = "liveliness subscriber failed";
        }
        if (!sub_)
        {
          st->initial_done = true;
          return;
        }
        try
        {
          zenoh::Session::LivelinessGetOptions options;
          options.timeout_ms = kInitialQueryMs;
          session.liveliness_get(
              zenoh::KeyExpr(pattern),
              [st](const zenoh::Reply &reply) {
                if (!reply.is_ok()) return;
                std::lock_guard<std::mutex> lock(st->mtx);
                std::string key(reply.get_ok().get_keyexpr().as_string_view());
                if (!st->removed.count(key)) st->tokens.insert(std::move(key));
              },
              [st]() {
                std::lock_guard<std::mutex> lock(st->mtx);
                st->initial_done = true;
                st->removed.clear();
                st->cv.notify_all();
              },
              std::move(options));
        }
        catch (...)
        {
          // Graph changes still arrive through the subscriber; only the initial state is missing.
          std::lock_guard<std::mutex> lock(st->mtx);
          st->initial_done = true;
          st->removed.clear();
        }
      }

      // Waits, at most until deadline, for the reply to the initial query, so the first answer is
      // the graph as it is and not an empty cache. Called without any participant lock.
      void wait_initial(std::chrono::steady_clock::time_point deadline) const
      {
        std::unique_lock<std::mutex> lock(state_->mtx);
        state_->cv.wait_until(lock, deadline, [this]() { return state_->initial_done; });
      }

      // Why the graph cannot be discovered (empty when it can): counts then read 0.
      std::string failure() const
      {
        std::lock_guard<std::mutex> lock(state_->mtx);
        return state_->failure;
      }

      static constexpr int kInitialQueryMs = 1000;

      ~GraphCache() { release(sub_); }
      GraphCache(const GraphCache &) = delete;
      GraphCache &operator=(const GraphCache &) = delete;

      std::vector<Entity> entities() const
      {
        std::vector<std::string> keys;
        {
          std::lock_guard<std::mutex> lock(state_->mtx);
          keys.assign(state_->tokens.begin(), state_->tokens.end());
        }
        std::vector<Entity> result;
        result.reserve(keys.size());
        for (const auto &key : keys)
        {
          Entity e;
          if (parse(key, e)) result.push_back(std::move(e));
        }
        return result;
      }

      static std::string unmangle(std::string name)
      {
        for (char &c : name)
        {
          if (c == '%') c = '/';
        }
        return name;
      }

    private:
      // @ros2_lv/<domain>/<zid>/<nid>/<eid>/<kind>/<enclave>/<ns>/<node>[/<topic>/<type>/<hash>/<qos>]
      static bool parse(const std::string &key, Entity &e)
      {
        std::vector<std::string> parts;
        size_t start = 0;
        while (true)
        {
          const size_t slash = key.find('/', start);
          parts.push_back(key.substr(start, slash == std::string::npos ? std::string::npos : slash - start));
          if (slash == std::string::npos) break;
          start = slash + 1;
        }
        if (parts.size() < 9 || parts[0] != "@ros2_lv") return false;
        e.zid = parts[2];
        e.nid = parts[3];
        e.eid = parts[4];
        e.kind = parts[5];
        std::string ns = unmangle(parts[7]);
        if (ns.empty() || ns.front() != '/') ns.insert(0, "/");
        e.node = (ns == "/" ? "" : ns) + "/" + parts[8];
        e.node_namespace = ns;
        e.node_name = parts[8];
        if (parts.size() >= 11)
        {
          e.topic = unmangle(parts[9]);
          e.type = core::ros_type_name_from_cpp(parts[10]);
        }
        if (parts.size() >= 12) e.type_hash = parts[11];
        if (parts.size() >= 13) e.qos = parts[12];
        return true;
      }

      struct State
      {
        std::mutex mtx;
        std::condition_variable cv;
        bool initial_done = false;
        std::string failure;
        std::set<std::string> tokens;
        std::set<std::string> removed; // deleted while the initial query runs; cleared after it
      };
      std::shared_ptr<State> state_;
      std::optional<zenoh::Subscriber<void>> sub_;
    };


    template <class Node>
    class Discovery : public core::GraphObserver<Node>
    {
      using core::GraphObserver<Node>::owner;

    public:
      // Graph queries over the domain's liveliness tokens (all processes, as rmw_zenoh_cpp).
      size_t count_publishers(const std::string &topic_name) const
      {
        return count_graph_entities("MP", owner().lwrcl_resolve_name(topic_name, false));
      }
      size_t count_subscribers(const std::string &topic_name) const
      {
        return count_graph_entities("MS", owner().lwrcl_resolve_name(topic_name, false));
      }
      size_t count_services(const std::string &service_name) const
      {
        return count_graph_entities("SS", owner().lwrcl_resolve_name(service_name, true));
      }
      size_t count_clients(const std::string &service_name) const
      {
        return count_graph_entities("SC", owner().lwrcl_resolve_name(service_name, true));
      }
      std::map<std::string, std::vector<std::string>> get_topic_names_and_types() const
      {
        return names_and_types(owner().get_participant(), "MP", "MS");
      }

      std::map<std::string, std::vector<std::string>> get_service_names_and_types() const
      {
        return names_and_types(owner().get_participant(), "SS", "SC");
      }

      std::vector<std::string> get_node_names() const
      {
        std::set<std::string> names;
        auto participant = owner().get_participant();
        if (participant)
        {
          for (const auto &e : participant->graph()->entities())
          {
            if (e.kind == "NN") names.insert(e.node);
          }
        }
        return std::vector<std::string>(names.begin(), names.end());
      }

      std::vector<core::GraphEntry> lwrcl_graph_entries() const
      {
        std::vector<core::GraphEntry> out;
        auto participant = owner().get_participant();
        if (!participant) return out;
        for (const auto &e : participant->graph()->entities())
        {
          core::GraphEntry g;
          g.kind = e.kind;
          g.node_name = e.node_name;
          g.node_namespace = e.node_namespace;
          g.topic = e.topic;
          g.type = e.type;
          g.type_hash = e.type_hash;
          if (!e.qos.empty()) g.qos = qos_from_zenoh_keyexpr(e.qos);
          g.gid = gid_from_zid_text(e.zid, e.eid);
          out.push_back(std::move(g));
        }
        return out;
      }

    private:
      size_t count_graph_entities(const char *kind, const std::string &name) const
      {
        auto participant = owner().get_participant();
        if (!participant) return 0;
        size_t count = 0;
        for (const auto &e : participant->graph()->entities())
        {
          if (e.kind == kind && e.topic == name) ++count;
        }
        return count;
      }

      template <class Participant>
      static std::map<std::string, std::vector<std::string>> names_and_types(
          const std::shared_ptr<Participant> &participant, const char *kind_a, const char *kind_b)
      {
        std::map<std::string, std::set<std::string>> found;
        if (participant)
        {
          for (const auto &e : participant->graph()->entities())
          {
            if ((e.kind == kind_a || e.kind == kind_b) && !e.topic.empty()) found[e.topic].insert(e.type);
          }
        }
        std::map<std::string, std::vector<std::string>> result;
        for (const auto &kv : found) result[kv.first].assign(kv.second.begin(), kv.second.end());
        return result;
      }

      // rmw_zenoh_cpp's compact QoS string:
      // <rel>:<dur>:<hist>,<depth>:<deadline s>,<ns>:<lifespan s>,<ns>:<liveliness>,<lease s>,<ns>
      // Empty fields have rmw_zenoh_cpp's defaults (reliable, volatile, keep last 10, infinite).
      static QoS qos_from_zenoh_keyexpr(const std::string &text)
      {
        std::vector<std::string> f;
        size_t start = 0;
        while (true)
        {
          const size_t sep = text.find_first_of(":,", start);
          f.push_back(text.substr(start, sep == std::string::npos ? std::string::npos : sep - start));
          if (sep == std::string::npos) break;
          start = sep + 1;
        }
        auto num = [&](size_t i, int64_t dflt) -> int64_t {
          if (i >= f.size() || f[i].empty()) return dflt;
          try
          {
            return std::stoll(f[i]);
          }
          catch (...)
          {
            return dflt;
          }
        };
        QoS qos(static_cast<size_t>(num(3, 10)));
        qos.reliability(num(0, 1) == 2 ? QoS::ReliabilityPolicy::BEST_EFFORT : QoS::ReliabilityPolicy::RELIABLE);
        qos.durability(num(1, 2) == 1 ? QoS::DurabilityPolicy::TRANSIENT_LOCAL : QoS::DurabilityPolicy::VOLATILE);
        if (num(2, 1) == 2) qos.keep_all();
        auto duration = [&](size_t i) {
          if (i + 1 >= f.size() || (f[i].empty() && f[i + 1].empty())) return RMWDuration::infinite();
          return RMWDuration(num(i, 0), static_cast<uint32_t>(num(i + 1, 0)));
        };
        qos.deadline(duration(4));
        qos.lifespan(duration(6));
        if (num(8, 1) == 3) qos.liveliness(QoS::LivelinessPolicy::MANUAL_BY_TOPIC);
        qos.liveliness_lease_duration(duration(9));
        return qos;
      }

      // LWRCL's entity GID (zenoh_compat::make_entity_gid) from the session id text of a token.
      static std::array<uint8_t, 16> gid_from_zid_text(const std::string &zid, const std::string &eid)
      {
        std::array<uint8_t, 16> gid{};
        std::string hex = zid.size() > 32 ? zid.substr(zid.size() - 32) : zid;
        hex.insert(0, 32 - hex.size(), '0');
        // zenoh::Id prints its bytes as a little-endian number: the last byte first.
        for (size_t i = 0; i < 16; ++i)
        {
          const unsigned v = static_cast<unsigned>(std::strtoul(hex.substr(i * 2, 2).c_str(), nullptr, 16));
          gid[15 - i] = static_cast<uint8_t>(v);
        }
        uint32_t id = 0;
        try
        {
          id = static_cast<uint32_t>(std::stoul(eid));
        }
        catch (...)
        {
        }
        gid[12] ^= static_cast<uint8_t>(id & 0xFFu);
        gid[13] ^= static_cast<uint8_t>((id >> 8) & 0xFFu);
        gid[14] ^= static_cast<uint8_t>((id >> 16) & 0xFFu);
        gid[15] ^= static_cast<uint8_t>((id >> 24) & 0xFFu);
        return gid;
      }
    };
