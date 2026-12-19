      // rclcpp::NodeOptions builders (inside struct NodeOptions). What LWRCL does with them:
      //  arguments / use_global_arguments (declared in node_options.inc): ROS arguments of this node ("--ros-args -r from:=to",
      //    "-r __ns:=", "-r __node:=" are applied to the node's identity and to topic and service names;
      //    an unknown ROS argument makes the node constructor throw UnknownROSArgsError, as rclcpp);
      //  clock_type: the type of the node clock (get_clock());
      //  enable_rosout, rosout_qos, enable_topic_statistics, clock_qos, use_clock_thread,
      //    enable_logger_service: stored and returned; LWRCL publishes no /rosout, has no topic
      //    statistics or logger services, and always receives /clock on a thread of its own.
      NodeOptions &enable_rosout(bool value) { lwrcl_enable_rosout_ = value; return *this; }
      bool enable_rosout() const { return lwrcl_enable_rosout_; }

      NodeOptions &enable_topic_statistics(bool value) { lwrcl_enable_topic_statistics_ = value; return *this; }
      bool enable_topic_statistics() const { return lwrcl_enable_topic_statistics_; }

      NodeOptions &clock_type(::lwrcl::ClockType value) { lwrcl_clock_type_ = value; return *this; }
      ::lwrcl::ClockType clock_type() const { return lwrcl_clock_type_; }

      NodeOptions &clock_qos(const ::lwrcl::QoS &value) { lwrcl_clock_qos_ = value; return *this; }
      const ::lwrcl::QoS &clock_qos() const { return lwrcl_clock_qos_; }

      NodeOptions &use_clock_thread(bool value) { lwrcl_use_clock_thread_ = value; return *this; }
      bool use_clock_thread() const { return lwrcl_use_clock_thread_; }

      NodeOptions &rosout_qos(const ::lwrcl::QoS &value) { lwrcl_rosout_qos_ = value; return *this; }
      const ::lwrcl::QoS &rosout_qos() const { return lwrcl_rosout_qos_; }

      NodeOptions &enable_logger_service(bool value) { lwrcl_enable_logger_service_ = value; return *this; }
      bool enable_logger_service() const { return lwrcl_enable_logger_service_; }

    private:
      bool lwrcl_enable_rosout_ = true;
      bool lwrcl_enable_topic_statistics_ = false;
      ::lwrcl::ClockType lwrcl_clock_type_ = ::lwrcl::ClockType::ROS_TIME;
      ::lwrcl::QoS lwrcl_clock_qos_ = ::lwrcl::ClockQoS();
      bool lwrcl_use_clock_thread_ = true;
      ::lwrcl::QoS lwrcl_rosout_qos_ = ::lwrcl::RosoutQoS();
      bool lwrcl_enable_logger_service_ = false;

    public:
