// Copyright 2026 — dự án XeTuHanh. MIT License.
// Nav2 Humble costmap layer: vùng cấm / vùng chi phí từ form WKT.
//
// Khác bản upstream:
//  * transform TF MỘT LẦN cho mỗi shape mỗi chu kỳ (không gọi theo từng ô);
//  * raster theo bbox, lock một lần, ghi thẳng char_map;
//  * validate cost 1..254 và ID duy nhất;
//  * POLYGON mở tôn trọng THICKNESS;
//  * hỗ trợ circle/line/polyline nhiều điểm;
//  * service reload_shapes / clear_all; file YAML và tham số forms.
#include "mecanum_virtual_layer/virtual_geometry.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace mecanum_virtual_layer
{

class VirtualGeometryLayer : public nav2_costmap_2d::Layer
{
public:
  VirtualGeometryLayer() = default;

  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("VirtualGeometryLayer: node đã mất");
    }
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("forms_file", rclcpp::ParameterValue(std::string("")));
    declareParameter("forms", rclcpp::ParameterValue(std::vector<std::string>{}));
    declareParameter("map_frame", rclcpp::ParameterValue(std::string("map")));
    declareParameter("enable_services", rclcpp::ParameterValue(true));

    node->get_parameter(getFullName("enabled"), enabled_);
    node->get_parameter(getFullName("forms_file"), forms_file_);
    node->get_parameter(getFullName("forms"), forms_param_);
    node->get_parameter(getFullName("map_frame"), map_frame_);
    bool services = true;
    node->get_parameter(getFullName("enable_services"), services);

    try {
      loadShapes();
    } catch (const std::exception & exc) {
      RCLCPP_ERROR(
        node->get_logger(), "VirtualGeometryLayer: không nạp được form: %s", exc.what());
      shapes_.clear();
    }

    if (services) {
      reload_service_ = node->create_service<std_srvs::srv::Trigger>(
        name_ + "/reload_shapes",
        [this](
          const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
          try {
            const std::size_t count = loadShapes();
            response->success = true;
            response->message = "Đã nạp " + std::to_string(count) + " hình học ảo";
          } catch (const std::exception & exc) {
            response->success = false;
            response->message = std::string("Lỗi nạp form: ") + exc.what();
          }
        });
      clear_service_ = node->create_service<std_srvs::srv::Trigger>(
        name_ + "/clear_all",
        [this](
          const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
          std::lock_guard<std::mutex> lock(mutex_);
          shapes_.clear();
          transformed_.clear();
          response->success = true;
          response->message = "Đã xoá toàn bộ hình học ảo";
        });
    }
    RCLCPP_INFO(
      node->get_logger(), "VirtualGeometryLayer '%s': enabled=%s, %zu hình, frame map='%s'",
      name_.c_str(), enabled_ ? "true" : "false", shapes_.size(), map_frame_.c_str());
  }

  void updateBounds(
    double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
    double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    if (!enabled_) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (shapes_.empty()) {
      return;
    }
    if (!layered_costmap_) {
      return;
    }
    transformShapes();
    if (transformed_.empty()) {
      return;
    }
    const auto * costmap = layered_costmap_->getCostmap();
    const double resolution = costmap->getResolution();
    const double origin_x = costmap->getOriginX();
    const double origin_y = costmap->getOriginY();
    const int size_x = static_cast<int>(costmap->getSizeInCellsX());
    const int size_y = static_cast<int>(costmap->getSizeInCellsY());

    double gx0 = std::numeric_limits<double>::infinity();
    double gy0 = std::numeric_limits<double>::infinity();
    double gx1 = -std::numeric_limits<double>::infinity();
    double gy1 = -std::numeric_limits<double>::infinity();
    const double now = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - loaded_at_).count();
    for (const auto & shape : transformed_) {
      if (shape.duration > 0.0 && now > shape.duration) {
        continue;
      }
      const double pad = shape.type == ShapeType::CIRCLE ? shape.radius : shape.thickness;
      for (const auto & point : shape.points) {
        gx0 = std::min(gx0, point.x - pad);
        gy0 = std::min(gy0, point.y - pad);
        gx1 = std::max(gx1, point.x + pad);
        gy1 = std::max(gy1, point.y + pad);
      }
    }
    if (!std::isfinite(gx0) || !std::isfinite(gy0)) {
      return;
    }
    int i0 = static_cast<int>(std::floor((gx0 - origin_x) / resolution));
    int j0 = static_cast<int>(std::floor((gy0 - origin_y) / resolution));
    int i1 = static_cast<int>(std::ceil((gx1 - origin_x) / resolution));
    int j1 = static_cast<int>(std::ceil((gy1 - origin_y) / resolution));
    i0 = std::max(0, std::min(size_x - 1, i0));
    j0 = std::max(0, std::min(size_y - 1, j0));
    i1 = std::max(0, std::min(size_x - 1, i1));
    j1 = std::max(0, std::min(size_y - 1, j1));
    if (i1 < i0 || j1 < j0) {
      return;
    }
    *min_x = std::min(*min_x, origin_x + i0 * resolution);
    *min_y = std::min(*min_y, origin_y + j0 * resolution);
    *max_x = std::max(*max_x, origin_x + (i1 + 1) * resolution);
    *max_y = std::max(*max_y, origin_y + (j1 + 1) * resolution);
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (transformed_.empty()) {
      return;
    }
    unsigned char * master = master_grid.getCharMap();
    const int size_x = static_cast<int>(master_grid.getSizeInCellsX());
    const int size_y = static_cast<int>(master_grid.getSizeInCellsY());
    const double resolution = master_grid.getResolution();
    const double origin_x = master_grid.getOriginX();
    const double origin_y = master_grid.getOriginY();
    const double now = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - loaded_at_).count();
    for (const auto & shape : transformed_) {
      if (shape.duration > 0.0 && now > shape.duration) {
        continue;
      }
      const double pad = shape.type == ShapeType::CIRCLE ? shape.radius : shape.thickness;
      double gx0 = std::numeric_limits<double>::infinity();
      double gy0 = std::numeric_limits<double>::infinity();
      double gx1 = -std::numeric_limits<double>::infinity();
      double gy1 = -std::numeric_limits<double>::infinity();
      for (const auto & point : shape.points) {
        gx0 = std::min(gx0, point.x - pad);
        gy0 = std::min(gy0, point.y - pad);
        gx1 = std::max(gx1, point.x + pad);
        gy1 = std::max(gy1, point.y + pad);
      }
      int i0 = std::max(min_i, static_cast<int>(std::floor((gx0 - origin_x) / resolution)));
      int j0 = std::max(min_j, static_cast<int>(std::floor((gy0 - origin_y) / resolution)));
      int i1 = std::min(max_i, static_cast<int>(std::ceil((gx1 - origin_x) / resolution)));
      int j1 = std::min(max_j, static_cast<int>(std::ceil((gy1 - origin_y) / resolution)));
      i0 = std::max(0, std::min(size_x - 1, i0));
      j0 = std::max(0, std::min(size_y - 1, j0));
      i1 = std::max(0, std::min(size_x - 1, i1));
      j1 = std::max(0, std::min(size_y - 1, j1));
      for (int j = j0; j <= j1; ++j) {
        const double wy = origin_y + (j + 0.5) * resolution;
        for (int i = i0; i <= i1; ++i) {
          const double wx = origin_x + (i + 0.5) * resolution;
          bool inside = false;
          if (shape.type == ShapeType::CIRCLE) {
            const double dx = wx - shape.points[0].x;
            const double dy = wy - shape.points[0].y;
            inside = dx * dx + dy * dy <= shape.radius * shape.radius;
          } else if (shape.type == ShapeType::POLYGON && shape.closed) {
            inside = pointInPolygon(wx, wy, shape.points);
          } else {
            for (std::size_t k = 0; k + 1 < shape.points.size(); ++k) {
              if (distancePointSegment(
                  wx, wy, shape.points[k].x, shape.points[k].y,
                  shape.points[k + 1].x, shape.points[k + 1].y) <= shape.thickness)
              {
                inside = true;
                break;
              }
            }
          }
          if (!inside) {
            continue;
          }
          const int index = j * size_x + i;
          const unsigned char current = master[index];
          // Cost mềm không được biến "chưa biết" thành vùng đi được.
          if (current == nav2_costmap_2d::NO_INFORMATION && shape.cost < 253) {
            continue;
          }
          if (shape.cost > current) {
            master[index] = static_cast<unsigned char>(shape.cost);
          }
        }
      }
    }
  }

  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    transformed_.clear();
  }

  bool isClearable() override { return false; }

private:
  std::size_t loadShapes()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!forms_file_.empty()) {
      shapes_ = parseFormsFile(forms_file_);
    } else {
      shapes_ = parseForms(forms_param_);
    }
    transformed_.clear();
    loaded_at_ = std::chrono::steady_clock::now();
    return shapes_.size();
  }

  void transformShapes()
  {
    transformed_.clear();
    if (shapes_.empty()) {
      return;
    }
    if (!layered_costmap_) {
      return;
    }
    const std::string target = layered_costmap_->getGlobalFrameID();
    if (map_frame_.empty() || map_frame_ == target) {
      transformed_ = shapes_;
      return;
    }
    auto node = node_.lock();
    if (!node || !tf_) {
      return;
    }
    for (const auto & shape : shapes_) {
      Shape converted = shape;
      converted.points.clear();
      bool ok = true;
      for (const auto & point : shape.points) {
        geometry_msgs::msg::PointStamped input;
        input.header.frame_id = map_frame_;
        input.header.stamp = rclcpp::Time(0);
        input.point.x = point.x;
        input.point.y = point.y;
        input.point.z = 0.0;
        try {
          const auto output = tf_->transform(input, target, tf2::durationFromSec(0.05));
          converted.points.push_back({output.point.x, output.point.y});
        } catch (const tf2::TransformException & exc) {
          RCLCPP_WARN(
            node->get_logger(),
            "VirtualGeometryLayer: không đổi được %s→%s: %s",
            map_frame_.c_str(), target.c_str(), exc.what());
          ok = false;
          break;
        }
      }
      if (ok) {
        transformed_.push_back(converted);
      }
    }
  }

  bool enabled_{true};
  std::string forms_file_;
  std::string map_frame_{"map"};
  std::vector<std::string> forms_param_;
  std::vector<Shape> shapes_;
  std::vector<Shape> transformed_;
  std::chrono::steady_clock::time_point loaded_at_{std::chrono::steady_clock::now()};
  std::mutex mutex_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_service_;
};

}  // namespace mecanum_virtual_layer

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  mecanum_virtual_layer::VirtualGeometryLayer, nav2_costmap_2d::Layer)
