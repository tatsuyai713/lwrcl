#pragma once

namespace lwrcl::node_interfaces
{
  class NodeInterfaceBase;
  template <class... Interfaces>
  class NodeInterfaces;
  class NodeClockInterface;
  class NodeGraphInterface;
  class NodeLoggingInterface;
  class NodeTimersInterface;
  class NodeTopicsInterface;
  class NodeServicesInterface;
  class NodeParametersInterface;
  class NodeTimeSourceInterface;
  class NodeWaitablesInterface;
  class NodeTypeDescriptionsInterface;
} // namespace lwrcl::node_interfaces
