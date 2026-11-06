#ifndef NAV2_SOCIAL_MPC_CONTROLLER__PEOPLE_HPP_
#define NAV2_SOCIAL_MPC_CONTROLLER__PEOPLE_HPP_

#include <cstdint>
#include <mutex>
#include <string>

#include "people_msgs/msg/people.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace nav2_social_mpc_controller
{

class PeopleInterface
{
public:
  PeopleInterface(rclcpp_lifecycle::LifecycleNode::WeakPtr parent);
  ~PeopleInterface();

  // One atomic read: the People message, its identity and the counters are
  // captured under a single lock, so a control cycle cannot pair a People body
  // with the identity of a different callback.
  struct PeopleSnapshot
  {
    people_msgs::msg::People people;
    uint64_t callback_count{0};
    uint64_t received_people_count{0};
    uint64_t content_digest{0};
    int32_t stamp_sec{0};
    uint32_t stamp_nanosec{0};
    std::string frame_id;
  };

  PeopleSnapshot getSnapshot();

  void people_callback(const people_msgs::msg::People::SharedPtr people);

  // Canonical byte string used by the FNV-1a content digest.  Any observer that
  // compares the digest must reproduce this exact byte sequence.
  static std::string canonicalContent(const people_msgs::msg::People & people);
  static uint64_t contentDigest(const people_msgs::msg::People & people);

private:
  rclcpp::Subscription<people_msgs::msg::People>::SharedPtr people_sub_;
  people_msgs::msg::People people_;
  std::mutex mutex_;
  uint64_t callback_count_{0};
  uint64_t received_people_count_{0};
  uint64_t content_digest_{0};
  int32_t stamp_sec_{0};
  uint32_t stamp_nanosec_{0};
  std::string frame_id_;
};
}  // namespace nav2_social_mpc_controller

#endif
