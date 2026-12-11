#include "android_platform.hpp"

#include <android/log.h>
#include <android/native_activity.h>
#include <sys/system_properties.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

namespace lwrcl_android
{
namespace
{
constexpr const char *kTag = "lwrcl-android";

void set_env_from_property(const char *property, const char *env_name)
{
  char value[PROP_VALUE_MAX] = {};
  if (__system_property_get(property, value) > 0)
  {
    setenv(env_name, value, 1);
    __android_log_print(ANDROID_LOG_INFO, kTag, "%s=%s (from %s)", env_name, value, property);
  }
}

// Attach the calling thread to the JVM for the lifetime of the object.
class ScopedJniEnv
{
public:
  explicit ScopedJniEnv(JavaVM *vm) : vm_(vm)
  {
    if (vm_->GetEnv(reinterpret_cast<void **>(&env_), JNI_VERSION_1_6) == JNI_EDETACHED)
    {
      if (vm_->AttachCurrentThread(&env_, nullptr) == JNI_OK)
      {
        attached_ = true;
      }
      else
      {
        env_ = nullptr;
      }
    }
  }
  ~ScopedJniEnv()
  {
    if (attached_)
    {
      vm_->DetachCurrentThread();
    }
  }
  JNIEnv *get() const { return env_; }

private:
  JavaVM *vm_;
  JNIEnv *env_ = nullptr;
  bool attached_ = false;
};

bool clear_exception(JNIEnv *env, const char *what)
{
  if (env->ExceptionCheck())
  {
    env->ExceptionDescribe();
    env->ExceptionClear();
    __android_log_print(ANDROID_LOG_WARN, kTag, "JNI exception while %s", what);
    return true;
  }
  return false;
}
}  // namespace

void configure_environment(ANativeActivity *activity)
{
  if (activity != nullptr && activity->internalDataPath != nullptr)
  {
    setenv("TMPDIR", activity->internalDataPath, 1);
    setenv("HOME", activity->internalDataPath, 1);
  }
  set_env_from_property("debug.lwrcl.domain_id", "ROS_DOMAIN_ID");
  set_env_from_property("debug.lwrcl.zenoh_router", "ZENOH_ROUTER");
  set_env_from_property("debug.lwrcl.zenoh_config_override", "ZENOH_CONFIG_OVERRIDE");
}

void redirect_stderr_to_logcat()
{
  static bool started = false;
  if (started)
  {
    return;
  }
  started = true;

  int pipe_fds[2];
  if (pipe(pipe_fds) != 0)
  {
    return;
  }
  setvbuf(stderr, nullptr, _IONBF, 0);
  dup2(pipe_fds[1], STDERR_FILENO);
  close(pipe_fds[1]);

  const int read_fd = pipe_fds[0];
  std::thread([read_fd]() {
    std::string line;
    char buf[512];
    ssize_t n;
    while ((n = read(read_fd, buf, sizeof(buf))) > 0)
    {
      for (ssize_t i = 0; i < n; ++i)
      {
        if (buf[i] == '\n')
        {
          __android_log_write(ANDROID_LOG_INFO, "lwrcl-stderr", line.c_str());
          line.clear();
        }
        else
        {
          line.push_back(buf[i]);
        }
      }
    }
  }).detach();
}

MulticastLock::MulticastLock(ANativeActivity *activity) : activity_(activity)
{
  if (activity_ == nullptr)
  {
    return;
  }
  ScopedJniEnv scoped(activity_->vm);
  JNIEnv *env = scoped.get();
  if (env == nullptr)
  {
    return;
  }

  jobject context = activity_->clazz;
  jclass context_class = env->GetObjectClass(context);
  jmethodID get_system_service = env->GetMethodID(
      context_class, "getSystemService", "(Ljava/lang/String;)Ljava/lang/Object;");
  jstring wifi_name = env->NewStringUTF("wifi");
  jobject wifi_manager = env->CallObjectMethod(context, get_system_service, wifi_name);
  env->DeleteLocalRef(wifi_name);
  env->DeleteLocalRef(context_class);
  if (clear_exception(env, "getting WifiManager") || wifi_manager == nullptr)
  {
    return;
  }

  jclass wifi_manager_class = env->GetObjectClass(wifi_manager);
  jmethodID create_lock = env->GetMethodID(
      wifi_manager_class, "createMulticastLock",
      "(Ljava/lang/String;)Landroid/net/wifi/WifiManager$MulticastLock;");
  jstring lock_name = env->NewStringUTF("lwrcl");
  jobject lock = env->CallObjectMethod(wifi_manager, create_lock, lock_name);
  env->DeleteLocalRef(lock_name);
  env->DeleteLocalRef(wifi_manager_class);
  env->DeleteLocalRef(wifi_manager);
  if (clear_exception(env, "creating MulticastLock") || lock == nullptr)
  {
    return;
  }

  jclass lock_class = env->GetObjectClass(lock);
  jmethodID set_ref_counted = env->GetMethodID(lock_class, "setReferenceCounted", "(Z)V");
  jmethodID acquire = env->GetMethodID(lock_class, "acquire", "()V");
  env->CallVoidMethod(lock, set_ref_counted, JNI_FALSE);
  env->CallVoidMethod(lock, acquire);
  env->DeleteLocalRef(lock_class);
  if (clear_exception(env, "acquiring MulticastLock"))
  {
    env->DeleteLocalRef(lock);
    return;
  }

  lock_ = env->NewGlobalRef(lock);
  env->DeleteLocalRef(lock);
  __android_log_print(ANDROID_LOG_INFO, kTag, "Wi-Fi multicast lock acquired");
}

MulticastLock::~MulticastLock()
{
  if (lock_ == nullptr)
  {
    return;
  }
  ScopedJniEnv scoped(activity_->vm);
  JNIEnv *env = scoped.get();
  if (env == nullptr)
  {
    return;
  }
  jclass lock_class = env->GetObjectClass(lock_);
  jmethodID release = env->GetMethodID(lock_class, "release", "()V");
  env->CallVoidMethod(lock_, release);
  clear_exception(env, "releasing MulticastLock");
  env->DeleteLocalRef(lock_class);
  env->DeleteGlobalRef(lock_);
  lock_ = nullptr;
}

}  // namespace lwrcl_android
