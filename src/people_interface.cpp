#include "nav2_social_mpc_controller/people_interface.hpp"

namespace nav2_social_mpc_controller
{

PeopleInterface::PeopleInterface(rclcpp_lifecycle::LifecycleNode::WeakPtr parent)
{
  auto node = parent.lock();
  people_sub_ = node->create_subscription<people_msgs::msg::People>(
    "/people", rclcpp::SensorDataQoS(),
    std::bind(&PeopleInterface::people_callback, this, std::placeholders::_1));
}

PeopleInterface::~PeopleInterface() {}

namespace
{
uint64_t fnv1a64(uint64_t hash, const std::string & text)
{
  for (const char ch : text) {
    hash ^= static_cast<uint64_t>(static_cast<unsigned char>(ch));
    hash *= 1099511628211ULL;
  }
  return hash;
}
}  // namespace

void PeopleInterface::people_callback(const people_msgs::msg::People::SharedPtr people)
{
  mutex_.lock();
  people_ = *people;
  callback_count_ += 1;
  received_people_count_ += people->people.size();
  stamp_sec_ = people->header.stamp.sec;
  stamp_nanosec_ = people->header.stamp.nanosec;
  frame_id_ = people->header.frame_id;
  uint64_t digest = 1469598103934665603ULL;
  for (const auto & person : people->people) {
    digest = fnv1a64(digest, person.name);
    digest = fnv1a64(digest, std::to_string(person.position.x));
    digest = fnv1a64(digest, std::to_string(person.position.y));
    digest = fnv1a64(digest, std::to_string(person.velocity.x));
    digest = fnv1a64(digest, std::to_string(person.velocity.y));
  }
  content_digest_ = digest;
  mutex_.unlock();
}

PeopleInterface::PeopleSnapshot PeopleInterface::getSnapshot()
{
  mutex_.lock();
  PeopleSnapshot snapshot;
  snapshot.people = people_;
  snapshot.callback_count = callback_count_;
  snapshot.received_people_count = received_people_count_;
  snapshot.content_digest = content_digest_;
  snapshot.stamp_sec = stamp_sec_;
  snapshot.stamp_nanosec = stamp_nanosec_;
  snapshot.frame_id = frame_id_;
  mutex_.unlock();
  return snapshot;
}

people_msgs::msg::People PeopleInterface::getPeople()
{
  mutex_.lock();
  people_msgs::msg::People p = people_;
  mutex_.unlock();
  return p;
}

}  // namespace nav2_social_mpc_controller
