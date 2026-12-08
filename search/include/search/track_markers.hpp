#pragma once

#include <visualization_msgs/msg/marker.hpp>

#include <array>
#include <cstddef>

namespace warehouse_search
{

inline std::array<visualization_msgs::msg::Marker, 2> track_delete_markers(
  std::size_t id, const builtin_interfaces::msg::Time & stamp)
{
  using visualization_msgs::msg::Marker;
  Marker sphere;
  sphere.header.stamp = stamp;
  sphere.header.frame_id = "map";
  sphere.ns = "people";
  sphere.id = static_cast<int>(id * 2);
  sphere.action = Marker::DELETE;
  Marker label = sphere;
  label.ns = "people_labels";
  ++label.id;
  return {sphere, label};
}

}  // namespace warehouse_search
