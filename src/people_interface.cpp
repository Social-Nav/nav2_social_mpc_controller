#include "nav2_social_mpc_controller/people_interface.hpp"

#include <iomanip>
#include <sstream>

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

std::string fixed6(double value)
{
  // std::to_string(double) is equivalent to "%f" with six decimals; keep the
  // same fixed formatting here so a Python observer can reproduce the bytes.
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(6) << value;
  return stream.str();
}
}  // namespace

std::string PeopleInterface::canonicalContent(const people_msgs::msg::People & people)
{
  // Canonical layout (must match the Python observer byte for byte):
  //   header frame_id, 0x1f, sec, 0x1f, nanosec
  //   then for each person: 0x1e, name, 0x1f, px, 0x1f, py, 0x1f, pz,
  //                        0x1f, vx, 0x1f, vy, 0x1f, vz, 0x1f, reliability
  std::string out;
  out += people.header.frame_id;
  out += '\x1f';
  out += std::to_string(people.header.stamp.sec);
  out += '\x1f';
  out += std::to_string(people.header.stamp.nanosec);
  for (const auto & person : people.people) {
    out += '\x1e';
    out += person.name;
    out += '\x1f';
    out += fixed6(person.position.x);
    out += '\x1f';
    out += fixed6(person.position.y);
    out += '\x1f';
    out += fixed6(person.position.z);
    out += '\x1f';
    out += fixed6(person.velocity.x);
    out += '\x1f';
    out += fixed6(person.velocity.y);
    out += '\x1f';
    out += fixed6(person.velocity.z);
    out += '\x1f';
    out += fixed6(person.reliability);
  }
  return out;
}

uint64_t PeopleInterface::contentDigest(const people_msgs::msg::People & people)
{
  uint64_t digest = 1469598103934665603ULL;
  digest = fnv1a64(digest, canonicalContent(people));
  return digest;
}

void PeopleInterface::people_callback(const people_msgs::msg::People::SharedPtr people)
{
  mutex_.lock();
  people_ = *people;
  callback_count_ += 1;
  received_people_count_ += people->people.size();
  stamp_sec_ = people->header.stamp.sec;
  stamp_nanosec_ = people->header.stamp.nanosec;
  frame_id_ = people->header.frame_id;
  content_digest_ = contentDigest(*people);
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

}  // namespace nav2_social_mpc_controller
