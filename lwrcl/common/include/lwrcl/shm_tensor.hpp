#pragma once
// Fixed float tensors for intra-host inference pipelines. Never accept a copied transport.
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#ifdef LWRCL_NATIVE_IPC
#include <transport/native.hpp>
#else
#include <lwrcl/shm_image.hpp>
#endif

namespace lwrcl::shm {
enum class Direction { Publish, Subscribe };

template<size_t N> struct Tensor {
    int64_t stamp_ns{};
    uint64_t schema{};
    std::array<float,N> data{};
};
}
#ifdef LWRCL_NATIVE_IPC
namespace lwrcl::native {
template<size_t N> struct Codec<shm::Tensor<N>> {
    static constexpr bool mapped=true;
    static void encode(Packet&,const shm::Tensor<N>&) { throw std::logic_error("SHM loan required"); }
    static shm::Tensor<N> decode(Reader&,const BufferHandle&) { throw std::logic_error("SHM loan required"); }
};
}
#endif

namespace lwrcl::shm {
template<size_t N> class TensorChannel {
    using T=Tensor<N>;
    static_assert(N>0 && N<=UINT32_MAX/4 && sizeof(float)==4);
    static_assert(std::is_trivially_copyable_v<T> && sizeof(T)==16+N*4,
                  "Use an even number of float32 channels for a padding-free loan");
    const uint64_t schema_;
    std::mutex mutex_;
    std::shared_ptr<const T> last_;
#ifdef LWRCL_NATIVE_IPC
    std::shared_ptr<native::Node> local_;
    std::shared_ptr<inprocess::Publisher<T>> pub_;
#else
    std::unique_ptr<ImagePublisher> pub_;
#endif
    std::shared_ptr<void> sub_;
    void receive(std::shared_ptr<const T> value) {
        if(value->schema!=schema_) return;
        std::lock_guard<std::mutex> lock(mutex_);
        last_=std::move(value);
    }
public:
    TensorChannel(rclcpp::Node& node,const std::string& topic,Direction direction,
                  uint64_t schema,const std::string& directory=""):schema_(schema) {
        if(topic.empty() || topic.front()!='/') throw std::invalid_argument("Absolute tensor topic required");
#ifdef LWRCL_NATIVE_IPC
        if(directory.empty()) throw std::invalid_argument("Missing Native IPC directory");
        auto ctx=std::make_shared<native::Context>(directory);
        ctx->set_route(topic,native::Route::SharedMemory);
        local_=std::make_shared<native::Node>(ctx);
        if(direction==Direction::Publish) {
            pub_=local_->create_publisher<T>(topic,1);
            if(!pub_->can_loan_messages()) throw std::runtime_error("SHM loan unavailable");
        } else {
            sub_=local_->create_subscription<T>(topic,1,
                [this](std::shared_ptr<const T> sample,const MessageInfo& info) {
                    if(info.delivery_path==DeliveryPath::SharedMemory) receive(std::move(sample));
                });
        }
#else
        if(direction==Direction::Publish) {
            pub_=std::make_unique<ImagePublisher>(node,topic,rclcpp::QoS(1));
        } else {
            sub_=std::make_shared<ImageSubscription>(node,topic,rclcpp::QoS(1),
                [this](ImageView view) {
                    const auto& m=view.info;
                    if(!view.shared() || m.encoding!="32FC1" || m.height!=1 || m.width!=N ||
                       m.step!=N*4 || m.is_bigendian || m.header.stamp.nanosec>=1000000000 ||
                       m.header.frame_id!=std::to_string(schema_) || view.size!=N*4) return;
                    auto sample=std::make_shared<T>();
                    sample->stamp_ns=int64_t(m.header.stamp.sec)*1000000000+m.header.stamp.nanosec;
                    sample->schema=schema_;
                    std::memcpy(sample->data.data(),view.pixels,N*4);
                    receive(std::move(sample));
                });
        }
#endif
    }
    static constexpr const char* transport() {
#ifdef LWRCL_NATIVE_IPC
        return "Native-SHM";
#else
        return "Zenoh-SHM";
#endif
    }
    std::shared_ptr<const T> latest() {
        if(!sub_) throw std::logic_error("Not a tensor subscriber");
#ifdef LWRCL_NATIVE_IPC
        local_->spin_some();
#endif
        std::lock_guard<std::mutex> lock(mutex_);
        return last_;
    }
    bool publish(int64_t stamp,const std::array<float,N>& data) {
        if(!pub_) throw std::logic_error("Not a tensor publisher");
        if(stamp<=0 || stamp/1000000000>INT32_MAX) return false;
#ifdef LWRCL_NATIVE_IPC
        auto loan=pub_->borrow_loaned_message();
        loan.get()={stamp,schema_,data};
        pub_->publish(std::move(loan));
#else
        Image info;
        info.header.stamp.sec=stamp/1000000000;
        info.header.stamp.nanosec=stamp%1000000000;
        info.header.frame_id=std::to_string(schema_);
        info.height=1; info.width=N; info.encoding="32FC1"; info.step=N*4;
        auto loan=pub_->loan(info,N*4,true);
        if(!loan.shared()) return false;
        std::memcpy(loan.pixels(),data.data(),N*4);
        pub_->publish(std::move(loan));
#endif
        return true;
    }
};
}
