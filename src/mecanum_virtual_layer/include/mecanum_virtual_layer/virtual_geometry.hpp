// Copyright 2026 — dự án XeTuHanh. MIT License.
// Định dạng form tương thích nav2_virtual_layer (WKT + tag).
#ifndef MECANUM_VIRTUAL_LAYER__VIRTUAL_GEOMETRY_HPP_
#define MECANUM_VIRTUAL_LAYER__VIRTUAL_GEOMETRY_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace mecanum_virtual_layer
{

struct Point
{
  double x{0.0};
  double y{0.0};
};

enum class ShapeType
{
  CIRCLE,
  LINE,
  POLYGON,
};

struct Shape
{
  int id{0};
  ShapeType type{ShapeType::POLYGON};
  std::vector<Point> points;
  double radius{0.0};       // circle
  double thickness{0.05};   // line / polygon mở — BÁN KÍNH (nửa bề rộng)
  int cost{254};
  bool closed{true};        // polygon kín = tô đầy
  double duration{0.0};     // 0 = vĩnh viễn
};

// Parse một form; ném std::runtime_error nếu sai.
Shape parseForm(const std::string & text, int fallback_id = 0);

// Parse danh sách; tự gán ID cho form thiếu, chặn ID trùng.
std::vector<Shape> parseForms(const std::vector<std::string> & forms);

// Đọc file YAML dạng:
//   forms:
//     - 'CIRCLE(...) [COST:254] [ID:1]'
// Bỏ qua dòng comment/rỗng; không cần yaml-cpp.
std::vector<Shape> parseFormsFile(const std::string & path);

bool pointInPolygon(double x, double y, const std::vector<Point> & polygon);
double distancePointSegment(
  double px, double py, double x1, double y1, double x2, double y2);

}  // namespace mecanum_virtual_layer

#endif  // MECANUM_VIRTUAL_LAYER__VIRTUAL_GEOMETRY_HPP_
