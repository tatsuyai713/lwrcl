#pragma once

#include <functional>
#include <future>
#include <utility>

namespace lwrcl::core
{
  // Complete the future and invoke the optional callback on the existing
  // reply path. No polling thread or worker is needed per request.
  template<class Response>
  class ResponsePromise
  {
  public:
    using Future = std::shared_future<Response>;
    using Callback = std::function<void(Future)>;

    explicit ResponsePromise(Callback callback)
      : future_(promise_.get_future().share()), callback_(std::move(callback)) {}
    Future future() const { return future_; }

    void set_value(Response response)
    {
      promise_.set_value(std::move(response));
      if (callback_) callback_(future_);
    }

    void set_exception(std::exception_ptr error)
    {
      promise_.set_exception(error);
      if (callback_) callback_(future_);
    }

  private:
    std::promise<Response> promise_;
    Future future_;
    Callback callback_;
  };
}
