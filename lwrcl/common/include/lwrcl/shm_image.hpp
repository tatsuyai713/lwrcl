#pragma once
// sensor_msgs/Image over Zenoh shared memory without intermediate copies.
// ImagePublisher lends the CDR message itself, ImageSubscription reads it in
// place. Both look like normal LWRCL endpoints to LWRCL and rmw_zenoh_cpp.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <condition_variable>
#include <thread>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>

namespace lwrcl::shm {
static_assert(__BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__);
using Image=sensor_msgs::msg::Image;

namespace detail {
namespace compat=lwrcl::zenoh_compat;

// CDR1 little endian. The 4-byte encapsulation header keeps 4-byte alignment
// identical for offsets from the start of the buffer.
class Writer {
    uint8_t* out;
    size_t at=4;
    void put(const void* source,size_t size) {
        if(out && size) std::memcpy(out+at,source,size);
        at+=size;
    }
public:
    explicit Writer(uint8_t* buffer):out(buffer) { // nullptr only measures
        if(out) { const uint8_t kind[]={0,1,0,0}; std::memcpy(out,kind,4); }
    }
    void byte(uint8_t value) { put(&value,1); }
    void word(uint32_t value) {
        const uint32_t zero=0;
        put(&zero,-at&3);
        put(&value,4);
    }
    void text(const std::string& value) {
        word(value.size()+1);
        put(value.c_str(),value.size()+1);
    }
    size_t size() const { return at; }
};

// Everything before the pixels. Returns their offset.
inline size_t write(uint8_t* out,const Image& info,size_t pixels) {
    Writer cdr(out);
    cdr.word(info.header.stamp.sec);
    cdr.word(info.header.stamp.nanosec);
    cdr.text(info.header.frame_id);
    cdr.word(info.height);
    cdr.word(info.width);
    cdr.text(info.encoding);
    cdr.byte(info.is_bigendian);
    cdr.word(info.step);
    cdr.word(pixels);
    return cdr.size();
}

class Reader {
    const uint8_t* in;
    size_t size,at=4;
    const uint8_t* take(size_t count) {
        if(count>size-at) throw std::runtime_error("truncated image");
        auto p=in+at;
        at+=count;
        return p;
    }
public:
    Reader(const uint8_t* data,size_t length):in(data),size(length) {
        if(size<4 || in[0]!=0 || in[1]!=1) throw std::runtime_error("expected little endian CDR1");
    }
    uint8_t byte() { return *take(1); }
    uint32_t word() {
        uint32_t value;
        take(-at&3);
        std::memcpy(&value,take(4),4);
        return value;
    }
    std::string text() {
        const auto count=word();
        auto p=reinterpret_cast<const char*>(take(count));
        return count ? std::string(p,count-1) : std::string();
    }
    const uint8_t* bytes(size_t count) { return take(count); }
};

// The node ID is private in LWRCL, but its own liveliness token carries it.
inline size_t node_id(rclcpp::Node& node) {
    auto& peer=*node.get_participant();
    auto result=std::make_shared<std::promise<size_t>>();
    auto done=std::make_shared<std::once_flag>();
    auto found=result->get_future();
    const auto key="@ros2_lv/"+std::to_string(peer.domain_id())+"/"+peer.zid_str()+"/*/*/NN/%/"+
        compat::mangle_name(node.get_namespace())+"/"+node.get_name();
    peer.session().liveliness_get(zenoh::KeyExpr(key),[=](const zenoh::Reply& reply) {
        if(!reply.is_ok()) return;
        std::string token(reply.get_ok().get_keyexpr().as_string_view());
        size_t at=0;
        for(int i=0;i<3;++i) at=token.find('/',at)+1;
        const auto id=std::strtoul(token.c_str()+at,nullptr,10);
        std::call_once(*done,[&]{ result->set_value(id); });
    },[=]{ std::call_once(*done,[&]{ result->set_value(0); }); });
    // 0 is LWRCL's own default: data still flows, only the graph lists the node twice.
    return found.wait_for(std::chrono::seconds(2))==std::future_status::ready ? found.get() : 0;
}

inline std::string resolve(rclcpp::Node& node,const std::string& topic) {
    if(!topic.empty() && topic.front()=='/') return topic;
    const auto& ns=node.get_namespace();
    return (ns.empty() || ns=="/" ? "/" : ns+"/")+topic;
}

// ROS graph presence of one publisher ("MP") or subscription ("MS").
struct Endpoint {
    std::shared_ptr<lwrcl::ZenohParticipant> peer;
    std::string topic,type=compat::get_dds_type_name<Image>(),hash=compat::get_type_hash<Image>();
    uint32_t id;
    std::optional<zenoh::LivelinessToken> token;
    std::unique_ptr<compat::LivelinessCounter> matched;

    Endpoint(rclcpp::Node& node,const std::string& name):
        peer(node.get_participant()),topic(resolve(node,name)),id(peer->next_entity_id()) {}
    void announce(rclcpp::Node& node,const rclcpp::QoS& qos,const std::string& kind) {
        const auto domain=peer->domain_id();
        token.emplace(peer->session().liveliness_declare_token(zenoh::KeyExpr(
            compat::make_liveliness_keyexpr(domain,peer->zid_str(),node_id(node),id,kind,node.get_namespace(),
                node.get_name(),topic,type,hash,compat::qos_to_keyexpr(qos)))));
        matched=std::make_unique<compat::LivelinessCounter>(peer->session(),
            "@ros2_lv/"+std::to_string(domain)+"/*/*/*/"+(kind=="MP"?"MS":"MP")+"/*/*/*/"+
            compat::mangle_name(compat::normalize_fq_name(topic))+"/**");
    }
};

inline void require_volatile(const rclcpp::QoS& qos) {
    if(qos.get_durability()==rclcpp::QoS::DurabilityPolicy::TRANSIENT_LOCAL)
        throw std::invalid_argument("zero_copy supports volatile durability only");
}
}

// One message being written. Fill pixels() completely, then publish it.
class Loan {
    friend class ImagePublisher;
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
    std::optional<zenoh::ZShmMut> shm;
#endif
    std::unique_ptr<uint8_t[]> heap;
    uint8_t* data=nullptr;
    size_t size=0,offset=0;
    Loan()=default;
public:
    uint8_t* pixels() { return data+offset; }
    bool shared() const { return data && !heap; }
};

class ImagePublisher {
    detail::Endpoint end;
    std::array<uint8_t,lwrcl::zenoh_compat::RMW_GID_SIZE> gid;
    std::optional<zenoh::Publisher> pub;
    std::atomic<int64_t> seq{0};
public:
    ImagePublisher(rclcpp::Node& node,const std::string& topic,const rclcpp::QoS& qos):
        end(node,topic),gid(lwrcl::zenoh_compat::make_entity_gid(end.peer->zid(),end.id)) {
        detail::require_volatile(qos);
        // Same mapping as LWRCL: only RELIABLE with KEEP_ALL may block the writer.
        const bool reliable=qos.get_reliability()!=rclcpp::QoS::ReliabilityPolicy::BEST_EFFORT;
        const bool all=qos.get_history()==rclcpp::QoS::HistoryPolicy::KEEP_ALL;
        zenoh::Session::PublisherOptions opts;
        opts.congestion_control=reliable && all ? Z_CONGESTION_CONTROL_BLOCK : Z_CONGESTION_CONTROL_DROP;
#if defined(Z_FEATURE_UNSTABLE_API)
        opts.reliability=reliable ? Z_RELIABILITY_RELIABLE : Z_RELIABILITY_BEST_EFFORT;
#endif
        pub.emplace(end.peer->session().declare_publisher(zenoh::KeyExpr(detail::compat::make_topic_keyexpr(
            end.peer->domain_id(),end.topic,end.type,end.hash)),std::move(opts)));
        end.announce(node,qos,"MP");
    }
    int32_t get_subscription_count() const { return end.matched->count(); }

    // info.data is ignored. Never blocks: without free shared memory (disabled,
    // still starting or pool full) the message is built on the heap instead.
    Loan loan(const Image& info,size_t pixels,bool require_shm=false) {
        Loan out;
        out.offset=detail::write(nullptr,info,pixels);
        out.size=out.offset+pixels;
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
        auto state=end.peer->session().obtain_shm_provider(false);
        if(auto* provider=std::get_if<zenoh::SharedShmProvider>(&state)) {
            // Exact size: receivers always get the whole buffer.
            auto result=provider->shm_provider().alloc_gc_defrag(out.size);
            auto* buffer=std::get_if<zenoh::ZShmMut>(&result);
            if(buffer && buffer->len()==out.size) {
                out.shm.emplace(std::move(*buffer));
                out.data=out.shm->data();
            }
        }
#endif
        if(!out.data) {
            if(require_shm) return out;
            out.heap.reset(new uint8_t[out.size]);
            out.data=out.heap.get();
        }
        detail::write(out.data,info,pixels);
        return out;
    }
    void publish(Loan&& message) {
        if(!message.data) throw std::invalid_argument("image was already published");
        zenoh::Publisher::PutOptions opts;
        opts.attachment=detail::compat::AttachmentData(seq++,detail::compat::now_ns(),gid).serialize_to_zbytes();
        message.data=nullptr;
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
        if(message.shm) {
            pub->put(zenoh::Bytes(std::move(*message.shm)),std::move(opts));
            message.shm.reset();
            return;
        }
#endif
        pub->put(zenoh::Bytes(message.heap.release(),message.size,[](uint8_t* p){ delete[] p; }),std::move(opts));
    }
};

// Read-only image in the received buffer. Holding it keeps that part of the
// sender's pool occupied, so release it before several more frames arrive.
class ImageView {
    zenoh::Bytes payload;
public:
    Image info; // every field except data
    const uint8_t* pixels=nullptr;
    size_t size=0;

    explicit ImageView(const zenoh::Bytes& received):payload(received.clone()) {
        auto contiguous=[this]() -> std::optional<zenoh::Slice> {
            auto slices=payload.slice_iter();
            auto first=slices.next();
            if(!first || slices.next()) return std::nullopt;
            return first;
        };
        auto slice=contiguous();
        if(!slice) { // fragmented by a network transport
            payload=zenoh::Bytes(payload.as_vector());
            slice=contiguous();
            if(!slice) throw std::runtime_error("empty image");
        }
        detail::Reader cdr(slice->data,slice->len);
        info.header.stamp.sec=cdr.word();
        info.header.stamp.nanosec=cdr.word();
        info.header.frame_id=cdr.text();
        info.height=cdr.word();
        info.width=cdr.word();
        info.encoding=cdr.text();
        info.is_bigendian=cdr.byte();
        info.step=cdr.word();
        size=cdr.word();
        pixels=cdr.bytes(size);
    }
    bool shared() const {
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
        return payload.as_shm().has_value();
#else
        return false;
#endif
    }
};

// The callback runs on a Zenoh thread, not in rclcpp::spin(). Keep it short.
// Do not destroy the subscription from its own callback.
class ImageSubscription {
    struct Handler {
        std::mutex lock;
        std::function<void(ImageView)> call;
    };
    detail::Endpoint end;
    std::shared_ptr<Handler> handler=std::make_shared<Handler>();
    std::optional<zenoh::Subscriber<void>> sub;
public:
    ImageSubscription(rclcpp::Node& node,const std::string& topic,const rclcpp::QoS& qos,
                      std::function<void(ImageView)> callback):end(node,topic) {
        detail::require_volatile(qos);
        handler->call=std::move(callback);
        sub.emplace(end.peer->session().declare_subscriber(zenoh::KeyExpr(detail::compat::make_topic_sub_keyexpr(
            end.peer->domain_id(),end.topic,end.type)),[handler=handler](const zenoh::Sample& sample) {
            std::lock_guard<std::mutex> lock(handler->lock);
            if(!handler->call) return;
            try { handler->call(ImageView(sample.get_payload())); }
            catch(const std::exception& e) { std::cerr<<"Image dropped: "<<e.what()<<std::endl; }
        },zenoh::closures::none));
        end.announce(node,qos,"MS");
    }
    ~ImageSubscription() {
        std::lock_guard<std::mutex> lock(handler->lock);
        handler->call=nullptr;
    }
    ImageSubscription(const ImageSubscription&)=delete;
    ImageSubscription& operator=(const ImageSubscription&)=delete;
    int32_t get_publisher_count() const { return end.matched->count(); }
};

// Keep only the newest shared loan while the consumer is busy. Destroy
// outside the callback. The consumer must release its loan promptly.
class LatestImageSubscription {
    std::mutex mutex_;
    std::condition_variable ready_;
    std::optional<ImageView> next_;
    bool stopping_=false;
    ImageSubscription input_;
    std::thread worker_;
public:
    LatestImageSubscription(rclcpp::Node& node,const std::string& topic,const rclcpp::QoS& qos,
                            std::function<void(ImageView)> callback)
        :input_(node,topic,qos,[this](ImageView frame) {
            if(!frame.shared()) return;
            {
                std::lock_guard<std::mutex> guard(mutex_);
                if(stopping_) return;
                next_.emplace(std::move(frame));
            }
            ready_.notify_one();
        }),worker_([this,call=std::move(callback)] {
            for(;;) {
                std::unique_lock<std::mutex> guard(mutex_);
                ready_.wait(guard,[this]{return stopping_ || next_.has_value();});
                if(stopping_) return;
                ImageView frame(std::move(*next_));
                next_.reset();
                guard.unlock();
                try { call(std::move(frame)); }
                catch(const std::exception& e) { std::cerr<<"Image dropped: "<<e.what()<<std::endl; }
            }
        }) {}
    ~LatestImageSubscription() {
        {
            std::lock_guard<std::mutex> guard(mutex_);
            stopping_=true;
        }
        ready_.notify_one();
        worker_.join();
    }
};
}
