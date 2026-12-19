#pragma once

#include "action_msgs/srv/cancel_goal.hpp"

template <class T> struct ParentTypeTraits;

// fastddsgen puts these types in a single IDL. Register the individual
// endpoints used by an action after including its generated header.
#define LWRCL_FASTDDS_ACTION_ENDPOINT(T) \
  template<> struct ParentTypeTraits<T> { using Type = T##PubSubType; }
#define LWRCL_FASTDDS_REGISTER_ACTION(T) \
  LWRCL_FASTDDS_ACTION_ENDPOINT(T##_SendGoal_Request); \
  LWRCL_FASTDDS_ACTION_ENDPOINT(T##_SendGoal_Response); \
  LWRCL_FASTDDS_ACTION_ENDPOINT(T##_GetResult_Request); \
  LWRCL_FASTDDS_ACTION_ENDPOINT(T##_GetResult_Response); \
  LWRCL_FASTDDS_ACTION_ENDPOINT(T##_FeedbackMessage)

LWRCL_FASTDDS_ACTION_ENDPOINT(action_msgs::srv::CancelGoal_Request);
LWRCL_FASTDDS_ACTION_ENDPOINT(action_msgs::srv::CancelGoal_Response);
