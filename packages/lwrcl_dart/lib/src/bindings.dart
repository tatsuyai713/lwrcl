import 'dart:ffi';
import 'dart:io';

import 'package:ffi/ffi.dart';

typedef TimerNativeCallback = Void Function(Pointer<Void>);

DynamicLibrary openLwrclLibrary({String? overridePath}) {
  if (overridePath != null && overridePath.isNotEmpty) {
    return DynamicLibrary.open(overridePath);
  }
  final envPath = Platform.environment['LWRCL_FFI_LIB'];
  if (envPath != null && envPath.isNotEmpty) {
    return DynamicLibrary.open(envPath);
  }

  if (Platform.isMacOS) {
    return DynamicLibrary.open('liblwrcl_ffi.dylib');
  }
  if (Platform.isWindows) {
    return DynamicLibrary.open('lwrcl_ffi.dll');
  }
  return DynamicLibrary.open('liblwrcl_ffi.so');
}

class LwrclBindings {
  LwrclBindings(DynamicLibrary library)
      : _library = library,
        lwrclInit = library.lookupFunction<Void Function(), void Function()>(
          'lwrcl_ffi_init',
        ),
        lwrclInitArgs = library.lookupFunction<
            Void Function(Int32, Pointer<Pointer<Utf8>>),
            void Function(int, Pointer<Pointer<Utf8>>)>(
          'lwrcl_ffi_init_args',
        ),
        lwrclShutdown = library.lookupFunction<Void Function(), void Function()>(
          'lwrcl_ffi_shutdown',
        ),
        lwrclOk = library.lookupFunction<Int32 Function(), int Function()>(
          'lwrcl_ffi_ok',
        ),
        sleepMs = library.lookupFunction<Void Function(Uint64), void Function(int)>(
          'lwrcl_ffi_sleep_ms',
        ),
        bytesFree = library.lookupFunction<Void Function(Pointer<Uint8>),
            void Function(Pointer<Uint8>)>(
          'lwrcl_ffi_bytes_free',
        ),
        stringFree = library.lookupFunction<Void Function(Pointer<Utf8>),
            void Function(Pointer<Utf8>)>(
          'lwrcl_ffi_string_free',
        ),
        lastError = library.lookupFunction<Pointer<Utf8> Function(),
            Pointer<Utf8> Function()>(
          'lwrcl_ffi_last_error',
        ),
        nodeCreate = library.lookupFunction<
            Pointer<Void> Function(Pointer<Utf8>, Pointer<Utf8>),
            Pointer<Void> Function(Pointer<Utf8>, Pointer<Utf8>)>(
          'lwrcl_ffi_node_create',
        ),
        nodeCreateWithDomain = library.lookupFunction<
            Pointer<Void> Function(Int32, Pointer<Utf8>, Pointer<Utf8>),
            Pointer<Void> Function(int, Pointer<Utf8>, Pointer<Utf8>)>(
          'lwrcl_ffi_node_create_with_domain',
        ),
        nodeDestroy = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_node_destroy',
        ),
        nodeShutdown = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_node_shutdown',
        ),
        nodeGetName = library.lookupFunction<
            Pointer<Utf8> Function(Pointer<Void>),
            Pointer<Utf8> Function(Pointer<Void>)>(
          'lwrcl_ffi_node_get_name',
        ),
        nodeGetNamespace = library.lookupFunction<
            Pointer<Utf8> Function(Pointer<Void>),
            Pointer<Utf8> Function(Pointer<Void>)>(
          'lwrcl_ffi_node_get_namespace',
        ),
        nodeGetFullyQualifiedName = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Pointer<Utf8>>, Pointer<Size>),
            int Function(Pointer<Void>, Pointer<Pointer<Utf8>>, Pointer<Size>)>(
          'lwrcl_ffi_node_get_fully_qualified_name',
        ),
        nodeNowNs = library.lookupFunction<Int64 Function(Pointer<Void>),
            int Function(Pointer<Void>)>(
          'lwrcl_ffi_node_now_ns',
        ),
        spin = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_spin',
        ),
        spinSome = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_spin_some',
        ),
        trySpinSome = library.lookupFunction<Int32 Function(Pointer<Void>),
            int Function(Pointer<Void>)>(
          'lwrcl_ffi_try_spin_some',
        ),
        stopSpin = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_stop_spin',
        ),
        log = library.lookupFunction<
            Void Function(Pointer<Void>, Int32, Pointer<Utf8>),
            void Function(Pointer<Void>, int, Pointer<Utf8>)>(
          'lwrcl_ffi_log',
        ),
        nodeDeclareParameterBool = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Int32),
            int Function(Pointer<Void>, Pointer<Utf8>, int)>(
          'lwrcl_ffi_node_declare_parameter_bool',
        ),
        nodeDeclareParameterInt = library.lookupFunction<
            Int64 Function(Pointer<Void>, Pointer<Utf8>, Int64),
            int Function(Pointer<Void>, Pointer<Utf8>, int)>(
          'lwrcl_ffi_node_declare_parameter_int',
        ),
        nodeDeclareParameterDouble = library.lookupFunction<
            Double Function(Pointer<Void>, Pointer<Utf8>, Double),
            double Function(Pointer<Void>, Pointer<Utf8>, double)>(
          'lwrcl_ffi_node_declare_parameter_double',
        ),
        nodeDeclareParameterString = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Pointer<Utf8>,
                Pointer<Pointer<Utf8>>, Pointer<Size>),
            int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Utf8>,
                Pointer<Pointer<Utf8>>, Pointer<Size>)>(
          'lwrcl_ffi_node_declare_parameter_string',
        ),
        nodeGetParameterBool = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Pointer<Int32>),
            int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Int32>)>(
          'lwrcl_ffi_node_get_parameter_bool',
        ),
        nodeGetParameterInt = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Pointer<Int64>),
            int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Int64>)>(
          'lwrcl_ffi_node_get_parameter_int',
        ),
        nodeGetParameterDouble = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Pointer<Double>),
            int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Double>)>(
          'lwrcl_ffi_node_get_parameter_double',
        ),
        nodeGetParameterString = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Pointer<Pointer<Utf8>>,
                Pointer<Size>),
            int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Pointer<Utf8>>,
                Pointer<Size>)>(
          'lwrcl_ffi_node_get_parameter_string',
        ),
        nodeSetParameterBool = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Int32),
            int Function(Pointer<Void>, Pointer<Utf8>, int)>(
          'lwrcl_ffi_node_set_parameter_bool',
        ),
        nodeSetParameterInt = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Int64),
            int Function(Pointer<Void>, Pointer<Utf8>, int)>(
          'lwrcl_ffi_node_set_parameter_int',
        ),
        nodeSetParameterDouble = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Double),
            int Function(Pointer<Void>, Pointer<Utf8>, double)>(
          'lwrcl_ffi_node_set_parameter_double',
        ),
        nodeSetParameterString = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>, Pointer<Utf8>),
            int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Utf8>)>(
          'lwrcl_ffi_node_set_parameter_string',
        ),
        nodeHasParameter = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>),
            int Function(Pointer<Void>, Pointer<Utf8>)>(
          'lwrcl_ffi_node_has_parameter',
        ),
        nodeUndeclareParameter = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Utf8>),
            int Function(Pointer<Void>, Pointer<Utf8>)>(
          'lwrcl_ffi_node_undeclare_parameter',
        ),
        qosCreate = library.lookupFunction<Pointer<Void> Function(Uint32),
            Pointer<Void> Function(int)>(
          'lwrcl_ffi_qos_create',
        ),
        qosCreateDefault = library.lookupFunction<Pointer<Void> Function(),
            Pointer<Void> Function()>(
          'lwrcl_ffi_qos_create_default',
        ),
        qosCreateSensorData = library.lookupFunction<Pointer<Void> Function(),
            Pointer<Void> Function()>(
          'lwrcl_ffi_qos_create_sensor_data',
        ),
        qosCreateServicesDefault = library.lookupFunction<
            Pointer<Void> Function(), Pointer<Void> Function()>(
          'lwrcl_ffi_qos_create_services_default',
        ),
        qosCreateParameters = library.lookupFunction<Pointer<Void> Function(),
            Pointer<Void> Function()>(
          'lwrcl_ffi_qos_create_parameters',
        ),
        qosCreateParameterEvents = library.lookupFunction<
            Pointer<Void> Function(), Pointer<Void> Function()>(
          'lwrcl_ffi_qos_create_parameter_events',
        ),
        qosDestroy = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_qos_destroy',
        ),
        qosSetReliable = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_qos_set_reliable',
        ),
        qosSetBestEffort = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_qos_set_best_effort',
        ),
        qosSetVolatile = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_qos_set_volatile',
        ),
        qosSetTransientLocal = library.lookupFunction<
            Void Function(Pointer<Void>), void Function(Pointer<Void>)>(
          'lwrcl_ffi_qos_set_transient_local',
        ),
        qosSetKeepLast = library.lookupFunction<
            Void Function(Pointer<Void>, Uint32),
            void Function(Pointer<Void>, int)>(
          'lwrcl_ffi_qos_set_keep_last',
        ),
        qosSetKeepAll = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_qos_set_keep_all',
        ),
        qosSetDeadlineNs = library.lookupFunction<
            Void Function(Pointer<Void>, Int64),
            void Function(Pointer<Void>, int)>(
          'lwrcl_ffi_qos_set_deadline_ns',
        ),
        qosSetLifespanNs = library.lookupFunction<
            Void Function(Pointer<Void>, Int64),
            void Function(Pointer<Void>, int)>(
          'lwrcl_ffi_qos_set_lifespan_ns',
        ),
        timerCreate = library.lookupFunction<
            Pointer<Void> Function(Pointer<Void>, Int64,
                Pointer<NativeFunction<TimerNativeCallback>>, Pointer<Void>),
            Pointer<Void> Function(Pointer<Void>, int,
                Pointer<NativeFunction<TimerNativeCallback>>, Pointer<Void>)>(
          'lwrcl_ffi_timer_create',
        ),
        wallTimerCreate = library.lookupFunction<
            Pointer<Void> Function(Pointer<Void>, Int64,
                Pointer<NativeFunction<TimerNativeCallback>>, Pointer<Void>),
            Pointer<Void> Function(Pointer<Void>, int,
                Pointer<NativeFunction<TimerNativeCallback>>, Pointer<Void>)>(
          'lwrcl_ffi_wall_timer_create',
        ),
        timerDestroy = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_timer_destroy',
        ),
        timerCancel = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_timer_cancel',
        ),
        timerReset = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_timer_reset',
        ),
        timerIsCanceled = library.lookupFunction<Int32 Function(Pointer<Void>),
            int Function(Pointer<Void>)>(
          'lwrcl_ffi_timer_is_canceled',
        ),
        timerIsReady = library.lookupFunction<Int32 Function(Pointer<Void>),
            int Function(Pointer<Void>)>(
          'lwrcl_ffi_timer_is_ready',
        ),
        executorSingleThreadedCreate = library.lookupFunction<
            Pointer<Void> Function(), Pointer<Void> Function()>(
          'lwrcl_ffi_executor_single_threaded_create',
        ),
        executorMultiThreadedCreate = library.lookupFunction<
            Pointer<Void> Function(), Pointer<Void> Function()>(
          'lwrcl_ffi_executor_multi_threaded_create',
        ),
        executorDestroy = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_executor_destroy',
        ),
        executorAddNode = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Void>),
            int Function(Pointer<Void>, Pointer<Void>)>(
          'lwrcl_ffi_executor_add_node',
        ),
        executorRemoveNode = library.lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<Void>),
            int Function(Pointer<Void>, Pointer<Void>)>(
          'lwrcl_ffi_executor_remove_node',
        ),
        executorSpin = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_executor_spin',
        ),
        executorSpinSome = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_executor_spin_some',
        ),
        executorCancel = library.lookupFunction<Void Function(Pointer<Void>),
            void Function(Pointer<Void>)>(
          'lwrcl_ffi_executor_cancel',
        );

  final DynamicLibrary _library;

  final void Function() lwrclInit;
  final void Function(int, Pointer<Pointer<Utf8>>) lwrclInitArgs;
  final void Function() lwrclShutdown;
  final int Function() lwrclOk;
  final void Function(int) sleepMs;
  final void Function(Pointer<Uint8>) bytesFree;
  final void Function(Pointer<Utf8>) stringFree;
  final Pointer<Utf8> Function() lastError;

  final Pointer<Void> Function(Pointer<Utf8>, Pointer<Utf8>) nodeCreate;
  final Pointer<Void> Function(int, Pointer<Utf8>, Pointer<Utf8>)
      nodeCreateWithDomain;
  final void Function(Pointer<Void>) nodeDestroy;
  final void Function(Pointer<Void>) nodeShutdown;
  final Pointer<Utf8> Function(Pointer<Void>) nodeGetName;
  final Pointer<Utf8> Function(Pointer<Void>) nodeGetNamespace;
  final int Function(Pointer<Void>, Pointer<Pointer<Utf8>>, Pointer<Size>)
      nodeGetFullyQualifiedName;
  final int Function(Pointer<Void>) nodeNowNs;

  final void Function(Pointer<Void>) spin;
  final void Function(Pointer<Void>) spinSome;
  final int Function(Pointer<Void>) trySpinSome;
  final void Function(Pointer<Void>) stopSpin;
  final void Function(Pointer<Void>, int, Pointer<Utf8>) log;

  final int Function(Pointer<Void>, Pointer<Utf8>, int) nodeDeclareParameterBool;
  final int Function(Pointer<Void>, Pointer<Utf8>, int) nodeDeclareParameterInt;
  final double Function(Pointer<Void>, Pointer<Utf8>, double)
      nodeDeclareParameterDouble;
  final int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Utf8>,
      Pointer<Pointer<Utf8>>, Pointer<Size>) nodeDeclareParameterString;

  final int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Int32>)
      nodeGetParameterBool;
  final int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Int64>)
      nodeGetParameterInt;
  final int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Double>)
      nodeGetParameterDouble;
  final int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Pointer<Utf8>>,
      Pointer<Size>) nodeGetParameterString;

  final int Function(Pointer<Void>, Pointer<Utf8>, int) nodeSetParameterBool;
  final int Function(Pointer<Void>, Pointer<Utf8>, int) nodeSetParameterInt;
  final int Function(Pointer<Void>, Pointer<Utf8>, double)
      nodeSetParameterDouble;
  final int Function(Pointer<Void>, Pointer<Utf8>, Pointer<Utf8>)
      nodeSetParameterString;
  final int Function(Pointer<Void>, Pointer<Utf8>) nodeHasParameter;
  final int Function(Pointer<Void>, Pointer<Utf8>) nodeUndeclareParameter;

  final Pointer<Void> Function(int) qosCreate;
  final Pointer<Void> Function() qosCreateDefault;
  final Pointer<Void> Function() qosCreateSensorData;
  final Pointer<Void> Function() qosCreateServicesDefault;
  final Pointer<Void> Function() qosCreateParameters;
  final Pointer<Void> Function() qosCreateParameterEvents;
  final void Function(Pointer<Void>) qosDestroy;
  final void Function(Pointer<Void>) qosSetReliable;
  final void Function(Pointer<Void>) qosSetBestEffort;
  final void Function(Pointer<Void>) qosSetVolatile;
  final void Function(Pointer<Void>) qosSetTransientLocal;
  final void Function(Pointer<Void>, int) qosSetKeepLast;
  final void Function(Pointer<Void>) qosSetKeepAll;
  final void Function(Pointer<Void>, int) qosSetDeadlineNs;
  final void Function(Pointer<Void>, int) qosSetLifespanNs;

  final Pointer<Void> Function(Pointer<Void>, int,
      Pointer<NativeFunction<TimerNativeCallback>>, Pointer<Void>) timerCreate;
  final Pointer<Void> Function(
      Pointer<Void>,
      int,
      Pointer<NativeFunction<TimerNativeCallback>>,
      Pointer<Void>) wallTimerCreate;
  final void Function(Pointer<Void>) timerDestroy;
  final void Function(Pointer<Void>) timerCancel;
  final void Function(Pointer<Void>) timerReset;
  final int Function(Pointer<Void>) timerIsCanceled;
  final int Function(Pointer<Void>) timerIsReady;

  final Pointer<Void> Function() executorSingleThreadedCreate;
  final Pointer<Void> Function() executorMultiThreadedCreate;
  final void Function(Pointer<Void>) executorDestroy;
  final int Function(Pointer<Void>, Pointer<Void>) executorAddNode;
  final int Function(Pointer<Void>, Pointer<Void>) executorRemoveNode;
  final void Function(Pointer<Void>) executorSpin;
  final void Function(Pointer<Void>) executorSpinSome;
  final void Function(Pointer<Void>) executorCancel;

  final Map<String, Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, int)>
      _publisherCreateCache = {};
  final Map<String,
          Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, Pointer<Void>)>
      _publisherCreateWithQosCache = {};
  final Map<String, void Function(Pointer<Void>)> _publisherDestroyCache = {};
  final Map<String, int Function(Pointer<Void>, Pointer<Void>)>
      _publisherPublishCache = {};
  final Map<String, int Function(Pointer<Void>)>
      _publisherGetSubscriberCountCache = {};

  final Map<String, Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, int)>
      _subscriptionCreateCache = {};
  final Map<String,
          Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, Pointer<Void>)>
      _subscriptionCreateWithQosCache = {};
  final Map<String, void Function(Pointer<Void>)> _subscriptionDestroyCache =
      {};
  final Map<String, int Function(Pointer<Void>)> _subscriptionHasMessageCache =
      {};
  final Map<String, int Function(Pointer<Void>, Pointer<Void>)>
      _subscriptionTakeCache = {};
  final Map<String, int Function(Pointer<Void>)>
      _subscriptionGetPublisherCountCache = {};
  final Map<String, int Function(Pointer<Void>)>
      _subscriptionGetMessageCountCache = {};

  final Map<String, Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>)>
      _clientCreateCache = {};
  final Map<String, void Function(Pointer<Void>)> _clientDestroyCache = {};
  final Map<String, int Function(Pointer<Void>, int)>
      _clientWaitForServiceCache = {};
  final Map<String, int Function(Pointer<Void>)> _clientServiceIsReadyCache =
      {};
  final Map<String, Pointer<Void> Function(Pointer<Void>, Pointer<Void>)>
      _clientAsyncSendRequestCache = {};
  final Map<String, int Function(Pointer<Void>, Pointer<Void>, int)>
      _futureWaitMsCache = {};
  final Map<String, int Function(Pointer<Void>, Pointer<Void>)>
      _futureGetCache = {};
  final Map<String, void Function(Pointer<Void>)> _futureDestroyCache = {};
  final Map<String, void Function(Pointer<Void>)> _serviceDestroyCache = {};

  Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, int)
      lookupPublisherCreate(String symbol) {
    return _publisherCreateCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, Uint16),
                Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, int)>(
              symbol,
            ));
  }

  Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, Pointer<Void>)
      lookupPublisherCreateWithQos(String symbol) {
    return _publisherCreateWithQosCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Pointer<Void> Function(
                    Pointer<Void>, Pointer<Utf8>, Pointer<Void>),
                Pointer<Void> Function(
                    Pointer<Void>, Pointer<Utf8>, Pointer<Void>)>(
              symbol,
            ));
  }

  void Function(Pointer<Void>) lookupPublisherDestroy(String symbol) {
    return _publisherDestroyCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Void Function(Pointer<Void>),
                void Function(Pointer<Void>)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>, Pointer<Void>) lookupPublisherPublish(
      String symbol) {
    return _publisherPublishCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Int32 Function(Pointer<Void>, Pointer<Void>),
                int Function(Pointer<Void>, Pointer<Void>)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>) lookupPublisherGetSubscriberCount(String symbol) {
    return _publisherGetSubscriberCountCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Int32 Function(Pointer<Void>),
                int Function(Pointer<Void>)>(
              symbol,
            ));
  }

  Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, int)
      lookupSubscriptionCreate(String symbol) {
    return _subscriptionCreateCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, Uint16),
                Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, int)>(
              symbol,
            ));
  }

  Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>, Pointer<Void>)
      lookupSubscriptionCreateWithQos(String symbol) {
    return _subscriptionCreateWithQosCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Pointer<Void> Function(
                    Pointer<Void>, Pointer<Utf8>, Pointer<Void>),
                Pointer<Void> Function(
                    Pointer<Void>, Pointer<Utf8>, Pointer<Void>)>(
              symbol,
            ));
  }

  void Function(Pointer<Void>) lookupSubscriptionDestroy(String symbol) {
    return _subscriptionDestroyCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Void Function(Pointer<Void>),
                void Function(Pointer<Void>)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>) lookupSubscriptionHasMessage(String symbol) {
    return _subscriptionHasMessageCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Int32 Function(Pointer<Void>),
                int Function(Pointer<Void>)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>, Pointer<Void>) lookupSubscriptionTake(
      String symbol) {
    return _subscriptionTakeCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Int32 Function(Pointer<Void>, Pointer<Void>),
                int Function(Pointer<Void>, Pointer<Void>)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>) lookupSubscriptionGetPublisherCount(
      String symbol) {
    return _subscriptionGetPublisherCountCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Int32 Function(Pointer<Void>),
                int Function(Pointer<Void>)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>) lookupSubscriptionGetMessageCount(String symbol) {
    return _subscriptionGetMessageCountCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Size Function(Pointer<Void>),
                int Function(Pointer<Void>)>(
              symbol,
            ));
  }

  Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>) lookupClientCreate(
      String symbol) {
    return _clientCreateCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>),
                Pointer<Void> Function(Pointer<Void>, Pointer<Utf8>)>(
              symbol,
            ));
  }

  void Function(Pointer<Void>) lookupClientDestroy(String symbol) {
    return _clientDestroyCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Void Function(Pointer<Void>),
                void Function(Pointer<Void>)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>, int) lookupClientWaitForService(String symbol) {
    return _clientWaitForServiceCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Int32 Function(Pointer<Void>, Int64),
                int Function(Pointer<Void>, int)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>) lookupClientServiceIsReady(String symbol) {
    return _clientServiceIsReadyCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Int32 Function(Pointer<Void>),
                int Function(Pointer<Void>)>(
              symbol,
            ));
  }

  Pointer<Void> Function(Pointer<Void>, Pointer<Void>)
      lookupClientAsyncSendRequest(String symbol) {
    return _clientAsyncSendRequestCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Pointer<Void> Function(Pointer<Void>, Pointer<Void>),
                Pointer<Void> Function(Pointer<Void>, Pointer<Void>)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>, Pointer<Void>, int) lookupFutureWaitMs(
      String symbol) {
    return _futureWaitMsCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Int32 Function(Pointer<Void>, Pointer<Void>, Int64),
                int Function(Pointer<Void>, Pointer<Void>, int)>(
              symbol,
            ));
  }

  int Function(Pointer<Void>, Pointer<Void>) lookupFutureGet(String symbol) {
    return _futureGetCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<
                Int32 Function(Pointer<Void>, Pointer<Void>),
                int Function(Pointer<Void>, Pointer<Void>)>(
              symbol,
            ));
  }

  void Function(Pointer<Void>) lookupFutureDestroy(String symbol) {
    return _futureDestroyCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Void Function(Pointer<Void>),
                void Function(Pointer<Void>)>(
              symbol,
            ));
  }

  void Function(Pointer<Void>) lookupServiceDestroy(String symbol) {
    return _serviceDestroyCache.putIfAbsent(
        symbol,
        () => _library.lookupFunction<Void Function(Pointer<Void>),
                void Function(Pointer<Void>)>(
              symbol,
            ));
  }

  T lookupFunction<T extends Function, F extends Function>(String symbol) {
    return _library.lookupFunction<F, T>(symbol);
  }

  String? readLastError() {
    final ptr = lastError();
    if (ptr.address == 0) {
      return null;
    }
    return ptr.toDartString();
  }
}
