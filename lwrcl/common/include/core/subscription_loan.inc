  template <typename T>
  class LoanedSubscriptionMessage
  {
  public:
    struct SampleInfo
    {
      bool valid_data = false;
    };

    LoanedSubscriptionMessage() = default;

    explicit LoanedSubscriptionMessage(std::shared_ptr<T> shared_message)
        : shared_message_(std::move(shared_message)),
          is_valid_(shared_message_ != nullptr)
    {
    }

    ~LoanedSubscriptionMessage() = default;

    LoanedSubscriptionMessage(const LoanedSubscriptionMessage &) = delete;
    LoanedSubscriptionMessage &operator=(const LoanedSubscriptionMessage &) = delete;

    LoanedSubscriptionMessage(LoanedSubscriptionMessage &&other) noexcept
        : shared_message_(std::move(other.shared_message_)),
          is_valid_(other.is_valid_)
    {
      other.is_valid_ = false;
    }

    LoanedSubscriptionMessage &operator=(LoanedSubscriptionMessage &&other) noexcept
    {
      if (this != &other)
      {
        shared_message_ = std::move(other.shared_message_);
        is_valid_ = other.is_valid_;
        other.is_valid_ = false;
      }
      return *this;
    }

    bool is_valid() const { return is_valid_ && shared_message_ != nullptr; }
    explicit operator bool() const { return is_valid(); }

    T &get()
    {
      if (!is_valid()) throw std::runtime_error("Attempting to access invalid loaned message");
      return *shared_message_;
    }

    const T &get() const
    {
      if (!is_valid()) throw std::runtime_error("Attempting to access invalid loaned message");
      return *shared_message_;
    }

    T *operator->() { return &get(); }
    const T *operator->() const { return &get(); }
    T &operator*() { return get(); }
    const T &operator*() const { return get(); }

    SampleInfo get_sample_info() const
    {
      if (!is_valid()) throw std::runtime_error("Attempting to access sample info of invalid loaned message");
      return SampleInfo{true};
    }

    void assign_copy(std::shared_ptr<T> value)
    {
      shared_message_ = std::move(value);
      is_valid_ = bool(shared_message_);
    }

    void release()
    {
      shared_message_.reset();
      is_valid_ = false;
    }

  private:
    std::shared_ptr<T> shared_message_;
    bool is_valid_ = false;
  };

  struct SubscriptionHolder
  {
    const void *id = nullptr;
    std::function<bool()> has_message;
    std::function<bool(void *, MessageInfo &)> take;
  };
