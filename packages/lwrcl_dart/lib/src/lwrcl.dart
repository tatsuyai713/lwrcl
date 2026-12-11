import 'dart:ffi';

import 'package:ffi/ffi.dart';

import 'bindings.dart';

final LwrclBindings bindings = LwrclBindings(openLwrclLibrary());

class LwrclException implements Exception {
  LwrclException(this.message);
  final String message;

  @override
  String toString() => 'LwrclException: $message';
}

void throwIfLastError(String fallbackMessage) {
  final message = bindings.readLastError();
  if (message != null && message.isNotEmpty) {
    throw LwrclException(message);
  }
}

Never throwWithFallback(String fallbackMessage) {
  final message = bindings.readLastError();
  if (message != null && message.isNotEmpty) {
    throw LwrclException(message);
  }
  throw LwrclException(fallbackMessage);
}

enum LogLevel {
  debug(0),
  info(1),
  warn(2),
  error(3),
  fatal(4);

  const LogLevel(this.value);
  final int value;
}

enum FutureReturnCode {
  success(0),
  interrupted(1),
  timeout(2);

  const FutureReturnCode(this.value);
  final int value;

  static FutureReturnCode fromCode(int code) {
    switch (code) {
      case 0:
        return FutureReturnCode.success;
      case 1:
        return FutureReturnCode.interrupted;
      case 2:
        return FutureReturnCode.timeout;
      default:
        throwWithFallback('Future wait failed (code $code)');
    }
  }
}

class MessageType {
  const MessageType(this.package, this.name);

  final String package;
  final String name;

  String get suffix => '${package}__msg__$name';
}

class ServiceType {
  const ServiceType(this.package, this.name);

  final String package;
  final String name;

  String get suffix => '${package}__srv__$name';
}

class MessageBase {
  MessageBase(this._handle, this._destroy) : _ownsHandle = true;

  MessageBase.fromHandle(this._handle, this._destroy) : _ownsHandle = true;

  final Pointer<Void> _handle;
  final void Function(Pointer<Void>) _destroy;
  bool _ownsHandle;
  bool _disposed = false;

  Pointer<Void> get handle {
    if (_disposed) {
      throw StateError('$runtimeType has been disposed');
    }
    return _handle;
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    if (_ownsHandle) {
      _destroy(_handle);
      final error = bindings.readLastError();
      if (error != null && error.isNotEmpty) {
        throw LwrclException(error);
      }
      _ownsHandle = false;
    }
  }
}

class Lwrcl {
  static void init({List<String> args = const []}) {
    if (args.isEmpty) {
      bindings.lwrclInit();
      final error = bindings.readLastError();
      if (error != null && error.isNotEmpty) {
        throw LwrclException(error);
      }
      return;
    }

    final argv = calloc<Pointer<Utf8>>(args.length);
    try {
      for (var i = 0; i < args.length; i++) {
        argv[i] = args[i].toNativeUtf8();
      }
      bindings.lwrclInitArgs(args.length, argv);
      final error = bindings.readLastError();
      if (error != null && error.isNotEmpty) {
        throw LwrclException(error);
      }
    } finally {
      for (var i = 0; i < args.length; i++) {
        malloc.free(argv[i]);
      }
      calloc.free(argv);
    }
  }

  static void shutdown() {
    bindings.lwrclShutdown();
    final error = bindings.readLastError();
    if (error != null && error.isNotEmpty) {
      throw LwrclException(error);
    }
  }

  static bool ok() {
    final result = bindings.lwrclOk();
    final error = bindings.readLastError();
    if (error != null && error.isNotEmpty) {
      throw LwrclException(error);
    }
    return result == 1;
  }

  static void sleep(Duration duration) {
    final ms = duration.inMilliseconds;
    if (ms > 0) {
      bindings.sleepMs(ms);
    }
  }

  static void sleepMs(int milliseconds) {
    if (milliseconds > 0) {
      bindings.sleepMs(milliseconds);
    }
  }
}

class QoS {
  QoS._(this._handle);

  factory QoS(int depth) {
    final handle = bindings.qosCreate(depth);
    if (handle.address == 0) {
      throwWithFallback('QoS.create failed');
    }
    return QoS._(handle);
  }

  factory QoS.defaultProfile() {
    final handle = bindings.qosCreateDefault();
    if (handle.address == 0) {
      throwWithFallback('QoS.defaultProfile failed');
    }
    return QoS._(handle);
  }

  factory QoS.sensorData() {
    final handle = bindings.qosCreateSensorData();
    if (handle.address == 0) {
      throwWithFallback('QoS.sensorData failed');
    }
    return QoS._(handle);
  }

  factory QoS.servicesDefault() {
    final handle = bindings.qosCreateServicesDefault();
    if (handle.address == 0) {
      throwWithFallback('QoS.servicesDefault failed');
    }
    return QoS._(handle);
  }

  factory QoS.parameters() {
    final handle = bindings.qosCreateParameters();
    if (handle.address == 0) {
      throwWithFallback('QoS.parameters failed');
    }
    return QoS._(handle);
  }

  factory QoS.parameterEvents() {
    final handle = bindings.qosCreateParameterEvents();
    if (handle.address == 0) {
      throwWithFallback('QoS.parameterEvents failed');
    }
    return QoS._(handle);
  }

  final Pointer<Void> _handle;
  bool _disposed = false;

  Pointer<Void> get handle {
    _ensureNotDisposed();
    return _handle;
  }

  void _ensureNotDisposed() {
    if (_disposed) {
      throw StateError('QoS has been disposed');
    }
  }

  QoS reliable() {
    _ensureNotDisposed();
    bindings.qosSetReliable(_handle);
    throwIfLastError('qosSetReliable');
    return this;
  }

  QoS bestEffort() {
    _ensureNotDisposed();
    bindings.qosSetBestEffort(_handle);
    throwIfLastError('qosSetBestEffort');
    return this;
  }

  QoS volatile() {
    _ensureNotDisposed();
    bindings.qosSetVolatile(_handle);
    throwIfLastError('qosSetVolatile');
    return this;
  }

  QoS transientLocal() {
    _ensureNotDisposed();
    bindings.qosSetTransientLocal(_handle);
    throwIfLastError('qosSetTransientLocal');
    return this;
  }

  QoS keepLast(int depth) {
    _ensureNotDisposed();
    bindings.qosSetKeepLast(_handle, depth);
    throwIfLastError('qosSetKeepLast');
    return this;
  }

  QoS keepAll() {
    _ensureNotDisposed();
    bindings.qosSetKeepAll(_handle);
    throwIfLastError('qosSetKeepAll');
    return this;
  }

  QoS deadline(Duration duration) {
    _ensureNotDisposed();
    bindings.qosSetDeadlineNs(_handle, duration.inMicroseconds * 1000);
    throwIfLastError('qosSetDeadlineNs');
    return this;
  }

  QoS lifespan(Duration duration) {
    _ensureNotDisposed();
    bindings.qosSetLifespanNs(_handle, duration.inMicroseconds * 1000);
    throwIfLastError('qosSetLifespanNs');
    return this;
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    bindings.qosDestroy(_handle);
    throwIfLastError('qosDestroy');
  }
}

class LwrclTimer {
  LwrclTimer._(this._handle, this._callable);

  final Pointer<Void> _handle;
  final NativeCallable<TimerNativeCallback> _callable;
  bool _disposed = false;

  void _ensureNotDisposed() {
    if (_disposed) {
      throw StateError('LwrclTimer has been disposed');
    }
  }

  void cancel() {
    _ensureNotDisposed();
    bindings.timerCancel(_handle);
    throwIfLastError('timerCancel');
  }

  void reset() {
    _ensureNotDisposed();
    bindings.timerReset(_handle);
    throwIfLastError('timerReset');
  }

  bool get isCanceled {
    _ensureNotDisposed();
    final res = bindings.timerIsCanceled(_handle);
    if (res < 0) {
      throwWithFallback('timerIsCanceled failed');
    }
    return res == 1;
  }

  bool get isReady {
    _ensureNotDisposed();
    final res = bindings.timerIsReady(_handle);
    if (res < 0) {
      throwWithFallback('timerIsReady failed');
    }
    return res == 1;
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    bindings.timerDestroy(_handle);
    _callable.close();
    throwIfLastError('timerDestroy');
  }
}

class Executor {
  Executor._(this._handle);

  factory Executor.singleThreaded() {
    final handle = bindings.executorSingleThreadedCreate();
    if (handle.address == 0) {
      throwWithFallback('Executor.singleThreaded failed');
    }
    return Executor._(handle);
  }

  factory Executor.multiThreaded() {
    final handle = bindings.executorMultiThreadedCreate();
    if (handle.address == 0) {
      throwWithFallback('Executor.multiThreaded failed');
    }
    return Executor._(handle);
  }

  final Pointer<Void> _handle;
  bool _disposed = false;

  void _ensureNotDisposed() {
    if (_disposed) {
      throw StateError('Executor has been disposed');
    }
  }

  bool addNode(Node node) {
    _ensureNotDisposed();
    final res = bindings.executorAddNode(_handle, node.handle);
    if (res < 0) {
      throwWithFallback('executorAddNode failed');
    }
    return res == 0;
  }

  bool removeNode(Node node) {
    _ensureNotDisposed();
    final res = bindings.executorRemoveNode(_handle, node.handle);
    if (res < 0) {
      throwWithFallback('executorRemoveNode failed');
    }
    return res == 0;
  }

  void spin() {
    _ensureNotDisposed();
    bindings.executorSpin(_handle);
    throwIfLastError('executorSpin');
  }

  void spinSome() {
    _ensureNotDisposed();
    bindings.executorSpinSome(_handle);
    throwIfLastError('executorSpinSome');
  }

  void cancel() {
    _ensureNotDisposed();
    bindings.executorCancel(_handle);
    throwIfLastError('executorCancel');
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    bindings.executorDestroy(_handle);
    throwIfLastError('executorDestroy');
  }
}

class Node {
  Node._(this._handle);

  final Pointer<Void> _handle;
  bool _disposed = false;

  Pointer<Void> get handle {
    _ensureNotDisposed();
    return _handle;
  }

  void _ensureNotDisposed() {
    if (_disposed) {
      throw StateError('Node has been disposed');
    }
  }

  static Node create(String name, {String? namespace}) {
    final namePtr = name.toNativeUtf8();
    final nsPtr = (namespace == null || namespace.isEmpty)
        ? Pointer<Utf8>.fromAddress(0)
        : namespace.toNativeUtf8();
    try {
      final handle = bindings.nodeCreate(namePtr, nsPtr);
      if (handle.address == 0) {
        throwWithFallback('Node.create failed');
      }
      return Node._(handle);
    } finally {
      malloc.free(namePtr);
      if (nsPtr.address != 0) {
        malloc.free(nsPtr);
      }
    }
  }

  static Node createWithDomain(int domainId, String name, {String? namespace}) {
    final namePtr = name.toNativeUtf8();
    final nsPtr = (namespace == null || namespace.isEmpty)
        ? Pointer<Utf8>.fromAddress(0)
        : namespace.toNativeUtf8();
    try {
      final handle = bindings.nodeCreateWithDomain(domainId, namePtr, nsPtr);
      if (handle.address == 0) {
        throwWithFallback('Node.createWithDomain failed');
      }
      return Node._(handle);
    } finally {
      malloc.free(namePtr);
      if (nsPtr.address != 0) {
        malloc.free(nsPtr);
      }
    }
  }

  String get name {
    _ensureNotDisposed();
    final ptr = bindings.nodeGetName(_handle);
    if (ptr.address == 0) {
      throwWithFallback('Node.name failed');
    }
    return ptr.toDartString();
  }

  String get namespace {
    _ensureNotDisposed();
    final ptr = bindings.nodeGetNamespace(_handle);
    if (ptr.address == 0) {
      throwWithFallback('Node.namespace failed');
    }
    return ptr.toDartString();
  }

  String get fullyQualifiedName {
    _ensureNotDisposed();
    final outData = calloc<Pointer<Utf8>>();
    final outLen = calloc<Size>();
    try {
      final rc = bindings.nodeGetFullyQualifiedName(_handle, outData, outLen);
      if (rc < 0) {
        throwWithFallback('Node.fullyQualifiedName failed');
      }
      final ptr = outData.value;
      if (ptr.address == 0) {
        return '';
      }
      try {
        return ptr.toDartString(length: outLen.value);
      } finally {
        bindings.stringFree(ptr);
      }
    } finally {
      calloc.free(outData);
      calloc.free(outLen);
    }
  }

  int get nowNs {
    _ensureNotDisposed();
    final ns = bindings.nodeNowNs(_handle);
    throwIfLastError('Node.nowNs');
    return ns;
  }

  void spin() {
    _ensureNotDisposed();
    bindings.spin(_handle);
    throwIfLastError('Node.spin');
  }

  void spinSome() {
    _ensureNotDisposed();
    bindings.spinSome(_handle);
    throwIfLastError('Node.spinSome');
  }

  bool trySpinSome() {
    _ensureNotDisposed();
    final res = bindings.trySpinSome(_handle);
    if (res < 0) {
      throwWithFallback('Node.trySpinSome failed');
    }
    return res == 1;
  }

  void stopSpin() {
    _ensureNotDisposed();
    bindings.stopSpin(_handle);
    throwIfLastError('Node.stopSpin');
  }

  void shutdown() {
    _ensureNotDisposed();
    bindings.nodeShutdown(_handle);
    throwIfLastError('Node.shutdown');
  }

  void log(LogLevel level, String message) {
    _ensureNotDisposed();
    final msgPtr = message.toNativeUtf8();
    try {
      bindings.log(_handle, level.value, msgPtr);
      throwIfLastError('Node.log');
    } finally {
      malloc.free(msgPtr);
    }
  }

  void logDebug(String message) => log(LogLevel.debug, message);
  void logInfo(String message) => log(LogLevel.info, message);
  void logWarn(String message) => log(LogLevel.warn, message);
  void logError(String message) => log(LogLevel.error, message);
  void logFatal(String message) => log(LogLevel.fatal, message);

  bool declareParameterBool(String name, bool defaultValue) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    try {
      final res = bindings.nodeDeclareParameterBool(
          _handle, namePtr, defaultValue ? 1 : 0);
      if (res < 0) {
        throwWithFallback('declareParameterBool failed');
      }
      return res == 1;
    } finally {
      malloc.free(namePtr);
    }
  }

  int declareParameterInt(String name, int defaultValue) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    try {
      final res =
          bindings.nodeDeclareParameterInt(_handle, namePtr, defaultValue);
      throwIfLastError('declareParameterInt');
      return res;
    } finally {
      malloc.free(namePtr);
    }
  }

  double declareParameterDouble(String name, double defaultValue) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    try {
      final res =
          bindings.nodeDeclareParameterDouble(_handle, namePtr, defaultValue);
      throwIfLastError('declareParameterDouble');
      return res;
    } finally {
      malloc.free(namePtr);
    }
  }

  String declareParameterString(String name, String defaultValue) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    final defPtr = defaultValue.toNativeUtf8();
    final outData = calloc<Pointer<Utf8>>();
    final outLen = calloc<Size>();
    try {
      final rc = bindings.nodeDeclareParameterString(
          _handle, namePtr, defPtr, outData, outLen);
      if (rc < 0) {
        throwWithFallback('declareParameterString failed');
      }
      final ptr = outData.value;
      if (ptr.address == 0) {
        return '';
      }
      try {
        return ptr.toDartString(length: outLen.value);
      } finally {
        bindings.stringFree(ptr);
      }
    } finally {
      malloc.free(namePtr);
      malloc.free(defPtr);
      calloc.free(outData);
      calloc.free(outLen);
    }
  }

  bool getParameterBool(String name) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    final outVal = calloc<Int32>();
    try {
      final rc = bindings.nodeGetParameterBool(_handle, namePtr, outVal);
      if (rc != 0) {
        throwWithFallback('getParameterBool failed');
      }
      return outVal.value != 0;
    } finally {
      malloc.free(namePtr);
      calloc.free(outVal);
    }
  }

  int getParameterInt(String name) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    final outVal = calloc<Int64>();
    try {
      final rc = bindings.nodeGetParameterInt(_handle, namePtr, outVal);
      if (rc != 0) {
        throwWithFallback('getParameterInt failed');
      }
      return outVal.value;
    } finally {
      malloc.free(namePtr);
      calloc.free(outVal);
    }
  }

  double getParameterDouble(String name) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    final outVal = calloc<Double>();
    try {
      final rc = bindings.nodeGetParameterDouble(_handle, namePtr, outVal);
      if (rc != 0) {
        throwWithFallback('getParameterDouble failed');
      }
      return outVal.value;
    } finally {
      malloc.free(namePtr);
      calloc.free(outVal);
    }
  }

  String getParameterString(String name) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    final outData = calloc<Pointer<Utf8>>();
    final outLen = calloc<Size>();
    try {
      final rc =
          bindings.nodeGetParameterString(_handle, namePtr, outData, outLen);
      if (rc < 0) {
        throwWithFallback('getParameterString failed');
      }
      final ptr = outData.value;
      if (ptr.address == 0) {
        return '';
      }
      try {
        return ptr.toDartString(length: outLen.value);
      } finally {
        bindings.stringFree(ptr);
      }
    } finally {
      malloc.free(namePtr);
      calloc.free(outData);
      calloc.free(outLen);
    }
  }

  bool setParameterBool(String name, bool value) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    try {
      final res =
          bindings.nodeSetParameterBool(_handle, namePtr, value ? 1 : 0);
      if (res < 0) {
        throwWithFallback('setParameterBool failed');
      }
      return res == 1;
    } finally {
      malloc.free(namePtr);
    }
  }

  bool setParameterInt(String name, int value) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    try {
      final res = bindings.nodeSetParameterInt(_handle, namePtr, value);
      if (res < 0) {
        throwWithFallback('setParameterInt failed');
      }
      return res == 1;
    } finally {
      malloc.free(namePtr);
    }
  }

  bool setParameterDouble(String name, double value) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    try {
      final res = bindings.nodeSetParameterDouble(_handle, namePtr, value);
      if (res < 0) {
        throwWithFallback('setParameterDouble failed');
      }
      return res == 1;
    } finally {
      malloc.free(namePtr);
    }
  }

  bool setParameterString(String name, String value) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    final valPtr = value.toNativeUtf8();
    try {
      final res = bindings.nodeSetParameterString(_handle, namePtr, valPtr);
      if (res < 0) {
        throwWithFallback('setParameterString failed');
      }
      return res == 1;
    } finally {
      malloc.free(namePtr);
      malloc.free(valPtr);
    }
  }

  bool hasParameter(String name) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    try {
      final res = bindings.nodeHasParameter(_handle, namePtr);
      if (res < 0) {
        throwWithFallback('hasParameter failed');
      }
      return res == 1;
    } finally {
      malloc.free(namePtr);
    }
  }

  bool undeclareParameter(String name) {
    _ensureNotDisposed();
    final namePtr = name.toNativeUtf8();
    try {
      final res = bindings.nodeUndeclareParameter(_handle, namePtr);
      if (res < 0) {
        throwWithFallback('undeclareParameter failed');
      }
      return res == 1;
    } finally {
      malloc.free(namePtr);
    }
  }

  LwrclTimer createTimer(Duration period, void Function() callback) {
    _ensureNotDisposed();
    final callable = NativeCallable<TimerNativeCallback>.listener(
      (Pointer<Void> _) => callback(),
    );
    final handle = bindings.timerCreate(
      _handle,
      period.inMicroseconds * 1000,
      callable.nativeFunction,
      Pointer<Void>.fromAddress(0),
    );
    if (handle.address == 0) {
      callable.close();
      throwWithFallback('createTimer failed');
    }
    return LwrclTimer._(handle, callable);
  }

  LwrclTimer createWallTimer(Duration period, void Function() callback) {
    _ensureNotDisposed();
    final callable = NativeCallable<TimerNativeCallback>.listener(
      (Pointer<Void> _) => callback(),
    );
    final handle = bindings.wallTimerCreate(
      _handle,
      period.inMicroseconds * 1000,
      callable.nativeFunction,
      Pointer<Void>.fromAddress(0),
    );
    if (handle.address == 0) {
      callable.close();
      throwWithFallback('createWallTimer failed');
    }
    return LwrclTimer._(handle, callable);
  }

  Publisher<T> createPublisher<T extends MessageBase>(
      MessageType type, String topic,
      {int depth = 10, QoS? qos}) {
    _ensureNotDisposed();
    final topicPtr = topic.toNativeUtf8();
    try {
      final publishSymbol = 'lwrcl_ffi_publisher_publish__${type.suffix}';
      final destroySymbol = 'lwrcl_ffi_publisher_destroy__${type.suffix}';
      final subCountSymbol =
          'lwrcl_ffi_publisher_get_subscriber_count__${type.suffix}';

      final Pointer<Void> handle;
      if (qos != null) {
        final createQosSymbol =
            'lwrcl_ffi_publisher_create_with_qos__${type.suffix}';
        final createWithQos =
            bindings.lookupPublisherCreateWithQos(createQosSymbol);
        handle = createWithQos(_handle, topicPtr, qos.handle);
      } else {
        final createSymbol = 'lwrcl_ffi_publisher_create__${type.suffix}';
        final create = bindings.lookupPublisherCreate(createSymbol);
        handle = create(_handle, topicPtr, depth);
      }

      if (handle.address == 0) {
        throwWithFallback('createPublisher failed');
      }

      return Publisher._(
        handle,
        bindings.lookupPublisherPublish(publishSymbol),
        bindings.lookupPublisherDestroy(destroySymbol),
        bindings.lookupPublisherGetSubscriberCount(subCountSymbol),
      );
    } finally {
      malloc.free(topicPtr);
    }
  }

  Subscription<T> createSubscription<T extends MessageBase>(
      MessageType type, T Function() factory, String topic,
      {int depth = 10, QoS? qos}) {
    _ensureNotDisposed();
    final topicPtr = topic.toNativeUtf8();
    try {
      final destroySymbol = 'lwrcl_ffi_subscription_destroy__${type.suffix}';
      final hasSymbol = 'lwrcl_ffi_subscription_has_message__${type.suffix}';
      final takeSymbol = 'lwrcl_ffi_subscription_take__${type.suffix}';
      final pubCountSymbol =
          'lwrcl_ffi_subscription_get_publisher_count__${type.suffix}';
      final msgCountSymbol =
          'lwrcl_ffi_subscription_get_message_count__${type.suffix}';

      final Pointer<Void> handle;
      if (qos != null) {
        final createQosSymbol =
            'lwrcl_ffi_subscription_create_with_qos__${type.suffix}';
        final createWithQos =
            bindings.lookupSubscriptionCreateWithQos(createQosSymbol);
        handle = createWithQos(_handle, topicPtr, qos.handle);
      } else {
        final createSymbol = 'lwrcl_ffi_subscription_create__${type.suffix}';
        final create = bindings.lookupSubscriptionCreate(createSymbol);
        handle = create(_handle, topicPtr, depth);
      }

      if (handle.address == 0) {
        throwWithFallback('createSubscription failed');
      }

      return Subscription._(
        handle,
        factory,
        bindings.lookupSubscriptionHasMessage(hasSymbol),
        bindings.lookupSubscriptionTake(takeSymbol),
        bindings.lookupSubscriptionDestroy(destroySymbol),
        bindings.lookupSubscriptionGetPublisherCount(pubCountSymbol),
        bindings.lookupSubscriptionGetMessageCount(msgCountSymbol),
      );
    } finally {
      malloc.free(topicPtr);
    }
  }

  ServiceClient<Req, Resp>
      createClient<Req extends MessageBase, Resp extends MessageBase>(
          ServiceType type, Resp Function() responseFactory, String serviceName) {
    _ensureNotDisposed();
    final namePtr = serviceName.toNativeUtf8();
    try {
      final createSymbol = 'lwrcl_ffi_client_create__${type.suffix}';
      final destroySymbol = 'lwrcl_ffi_client_destroy__${type.suffix}';
      final waitSymbol = 'lwrcl_ffi_client_wait_for_service__${type.suffix}';
      final readySymbol = 'lwrcl_ffi_client_service_is_ready__${type.suffix}';
      final sendSymbol = 'lwrcl_ffi_client_async_send_request__${type.suffix}';
      final futureWaitSymbol = 'lwrcl_ffi_future_wait_ms__${type.suffix}';
      final futureGetSymbol = 'lwrcl_ffi_future_get__${type.suffix}';
      final futureDestroySymbol = 'lwrcl_ffi_future_destroy__${type.suffix}';

      final create = bindings.lookupClientCreate(createSymbol);
      final handle = create(_handle, namePtr);
      if (handle.address == 0) {
        throwWithFallback('createClient failed');
      }

      return ServiceClient._(
        handle,
        responseFactory,
        bindings.lookupClientDestroy(destroySymbol),
        bindings.lookupClientWaitForService(waitSymbol),
        bindings.lookupClientServiceIsReady(readySymbol),
        bindings.lookupClientAsyncSendRequest(sendSymbol),
        bindings.lookupFutureWaitMs(futureWaitSymbol),
        bindings.lookupFutureGet(futureGetSymbol),
        bindings.lookupFutureDestroy(futureDestroySymbol),
      );
    } finally {
      malloc.free(namePtr);
    }
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    bindings.nodeDestroy(_handle);
    final error = bindings.readLastError();
    if (error != null && error.isNotEmpty) {
      throw LwrclException(error);
    }
  }
}

class Publisher<T extends MessageBase> {
  Publisher._(
      this._handle, this._publish, this._destroy, this._getSubscriberCount);

  final Pointer<Void> _handle;
  final int Function(Pointer<Void>, Pointer<Void>) _publish;
  final void Function(Pointer<Void>) _destroy;
  final int Function(Pointer<Void>) _getSubscriberCount;
  bool _disposed = false;

  void _ensureNotDisposed() {
    if (_disposed) {
      throw StateError('Publisher has been disposed');
    }
  }

  void publish(T msg) {
    _ensureNotDisposed();
    final result = _publish(_handle, msg.handle);
    if (result != 0) {
      throwWithFallback('publish failed');
    }
  }

  int get subscriberCount {
    _ensureNotDisposed();
    final count = _getSubscriberCount(_handle);
    if (count < 0) {
      throwWithFallback('subscriberCount failed');
    }
    return count;
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    _destroy(_handle);
    final error = bindings.readLastError();
    if (error != null && error.isNotEmpty) {
      throw LwrclException(error);
    }
  }
}

class Subscription<T extends MessageBase> {
  Subscription._(
    this._handle,
    this._factory,
    this._hasMessage,
    this._take,
    this._destroy,
    this._getPublisherCount,
    this._getMessageCount,
  );

  final Pointer<Void> _handle;
  final T Function() _factory;
  final int Function(Pointer<Void>) _hasMessage;
  final int Function(Pointer<Void>, Pointer<Void>) _take;
  final void Function(Pointer<Void>) _destroy;
  final int Function(Pointer<Void>) _getPublisherCount;
  final int Function(Pointer<Void>) _getMessageCount;
  bool _disposed = false;

  void _ensureNotDisposed() {
    if (_disposed) {
      throw StateError('Subscription has been disposed');
    }
  }

  bool hasMessage() {
    _ensureNotDisposed();
    final result = _hasMessage(_handle);
    final error = bindings.readLastError();
    if (error != null && error.isNotEmpty) {
      throw LwrclException(error);
    }
    return result == 1;
  }

  T? take() {
    _ensureNotDisposed();
    final msg = _factory();
    final result = _take(_handle, msg.handle);
    if (result == 0) {
      msg.dispose();
      return null;
    }
    if (result < 0) {
      msg.dispose();
      throwWithFallback('take failed');
    }
    return msg;
  }

  int get publisherCount {
    _ensureNotDisposed();
    final count = _getPublisherCount(_handle);
    if (count < 0) {
      throwWithFallback('publisherCount failed');
    }
    return count;
  }

  int get messageCount {
    _ensureNotDisposed();
    final count = _getMessageCount(_handle);
    throwIfLastError('messageCount');
    return count;
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    _destroy(_handle);
    final error = bindings.readLastError();
    if (error != null && error.isNotEmpty) {
      throw LwrclException(error);
    }
  }
}

class ServiceClient<Req extends MessageBase, Resp extends MessageBase> {
  ServiceClient._(
    this._handle,
    this._responseFactory,
    this._destroy,
    this._waitForService,
    this._serviceIsReady,
    this._asyncSendRequest,
    this._futureWaitMs,
    this._futureGet,
    this._futureDestroy,
  );

  final Pointer<Void> _handle;
  final Resp Function() _responseFactory;
  final void Function(Pointer<Void>) _destroy;
  final int Function(Pointer<Void>, int) _waitForService;
  final int Function(Pointer<Void>) _serviceIsReady;
  final Pointer<Void> Function(Pointer<Void>, Pointer<Void>) _asyncSendRequest;
  final int Function(Pointer<Void>, Pointer<Void>, int) _futureWaitMs;
  final int Function(Pointer<Void>, Pointer<Void>) _futureGet;
  final void Function(Pointer<Void>) _futureDestroy;
  bool _disposed = false;

  void _ensureNotDisposed() {
    if (_disposed) {
      throw StateError('ServiceClient has been disposed');
    }
  }

  bool waitForService(Duration timeout) {
    _ensureNotDisposed();
    final res = _waitForService(_handle, timeout.inMilliseconds);
    if (res < 0) {
      throwWithFallback('waitForService failed');
    }
    return res == 1;
  }

  bool get isServiceReady {
    _ensureNotDisposed();
    final res = _serviceIsReady(_handle);
    if (res < 0) {
      throwWithFallback('isServiceReady failed');
    }
    return res == 1;
  }

  ServiceFuture<Resp> asyncSendRequest(Req request) {
    _ensureNotDisposed();
    final futureHandle = _asyncSendRequest(_handle, request.handle);
    if (futureHandle.address == 0) {
      throwWithFallback('asyncSendRequest failed');
    }
    return ServiceFuture._(
      _handle,
      futureHandle,
      _responseFactory,
      _futureWaitMs,
      _futureGet,
      _futureDestroy,
    );
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    _destroy(_handle);
    throwIfLastError('clientDestroy');
  }
}

class ServiceFuture<Resp extends MessageBase> {
  ServiceFuture._(
    this._clientHandle,
    this._futureHandle,
    this._responseFactory,
    this._futureWaitMs,
    this._futureGet,
    this._futureDestroy,
  );

  final Pointer<Void> _clientHandle;
  final Pointer<Void> _futureHandle;
  final Resp Function() _responseFactory;
  final int Function(Pointer<Void>, Pointer<Void>, int) _futureWaitMs;
  final int Function(Pointer<Void>, Pointer<Void>) _futureGet;
  final void Function(Pointer<Void>) _futureDestroy;
  bool _disposed = false;

  void _ensureNotDisposed() {
    if (_disposed) {
      throw StateError('ServiceFuture has been disposed');
    }
  }

  FutureReturnCode wait(Duration timeout) {
    _ensureNotDisposed();
    final code =
        _futureWaitMs(_clientHandle, _futureHandle, timeout.inMilliseconds);
    return FutureReturnCode.fromCode(code);
  }

  Resp? get() {
    _ensureNotDisposed();
    final resp = _responseFactory();
    final rc = _futureGet(_futureHandle, resp.handle);
    if (rc != 0) {
      resp.dispose();
      if (rc < 0) {
        throwWithFallback('ServiceFuture.get failed');
      }
      return null;
    }
    return resp;
  }

  void dispose() {
    if (_disposed) return;
    _disposed = true;
    _futureDestroy(_futureHandle);
    throwIfLastError('futureDestroy');
  }
}
