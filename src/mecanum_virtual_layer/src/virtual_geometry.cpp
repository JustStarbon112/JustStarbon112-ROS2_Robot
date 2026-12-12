// Copyright 2026 — dự án XeTuHanh. MIT License.
#include "mecanum_virtual_layer/virtual_geometry.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace mecanum_virtual_layer
{
namespace
{

std::string trim(const std::string & input)
{
  const auto first = input.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = input.find_last_not_of(" \t\r\n");
  return input.substr(first, last - first + 1);
}

std::string upper(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  return value;
}

std::vector<double> numbers(const std::string & text)
{
  std::vector<double> out;
  std::string clean = text;
  std::replace(clean.begin(), clean.end(), ',', ' ');
  std::istringstream stream(clean);
  double value = 0.0;
  while (stream >> value) {
    out.push_back(value);
  }
  if (!stream.eof()) {
    throw std::runtime_error("Số không hợp lệ trong: " + text);
  }
  return out;
}

std::vector<std::string> split(const std::string & text, char delimiter)
{
  std::vector<std::string> parts;
  std::string part;
  std::istringstream stream(text);
  while (std::getline(stream, part, delimiter)) {
    parts.push_back(part);
  }
  return parts;
}

struct ParsedText
{
  std::string body;
  std::map<std::string, std::string> tags;
};

ParsedText stripTags(const std::string & raw)
{
  ParsedText parsed;
  std::string body;
  for (std::size_t i = 0; i < raw.size(); ++i) {
    if (raw[i] == '[') {
      const auto close = raw.find(']', i + 1);
      if (close == std::string::npos) {
        throw std::runtime_error("Thiếu dấu ] trong tag: " + raw);
      }
      const std::string tag = raw.substr(i + 1, close - i - 1);
      const auto colon = tag.find(':');
      if (colon == std::string::npos) {
        throw std::runtime_error("Tag phải có dạng KEY:VALUE: [" + tag + "]");
      }
      parsed.tags[upper(trim(tag.substr(0, colon)))] = trim(tag.substr(colon + 1));
      i = close;
    } else {
      body.push_back(raw[i]);
    }
  }
  parsed.body = trim(body);
  return parsed;
}

int parseCost(const ParsedText & parsed)
{
  const auto it = parsed.tags.find("COST");
  if (it == parsed.tags.end()) {
    return 254;
  }
  const int cost = std::stoi(it->second);
  if (cost < 1 || cost > 254) {
    throw std::runtime_error("COST phải trong 1..254; nhận " + std::to_string(cost));
  }
  return cost;
}

}  // namespace

Shape parseForm(const std::string & text, int fallback_id)
{
  const std::string raw = trim(text);
  if (raw.empty() || raw[0] == '#') {
    throw std::runtime_error("Form rỗng");
  }
  const ParsedText parsed = stripTags(raw);
  const auto open = parsed.body.find('(');
  const auto close = parsed.body.rfind(')');
  if (open == std::string::npos || close == std::string::npos || close <= open) {
    throw std::runtime_error("Form không đúng cú pháp WKT: " + raw);
  }
  const std::string kind = upper(trim(parsed.body.substr(0, open)));
  const std::string content = parsed.body.substr(open + 1, close - open - 1);

  Shape shape;
  shape.cost = parseCost(parsed);
  if (parsed.tags.count("ID")) {
    shape.id = std::stoi(parsed.tags.at("ID"));
  } else {
    shape.id = fallback_id;
  }
  if (parsed.tags.count("THICKNESS")) {
    shape.thickness = std::stod(parsed.tags.at("THICKNESS"));
    if (shape.thickness < 0.005 || shape.thickness > 10.0) {
      throw std::runtime_error("THICKNESS phải trong 0.005..10 m");
    }
  }
  if (parsed.tags.count("DURATION")) {
    shape.duration = std::stod(parsed.tags.at("DURATION"));
    if (shape.duration <= 0.0) {
      throw std::runtime_error("DURATION phải > 0 giây");
    }
  }

  if (kind == "CIRCLE") {
    const auto values = numbers(content);
    if (values.size() != 3) {
      throw std::runtime_error("CIRCLE cần x y r");
    }
    shape.type = ShapeType::CIRCLE;
    shape.points = {{values[0], values[1]}};
    shape.radius = values[2];
    shape.closed = true;
    if (shape.radius < 0.01 || shape.radius > 100.0) {
      throw std::runtime_error("Bán kính CIRCLE phải trong 0.01..100 m");
    }
  } else if (kind == "LINESTRING") {
    shape.type = ShapeType::LINE;
    for (const auto & part : split(content, ',')) {
      const auto values = numbers(part);
      if (values.size() != 2) {
        throw std::runtime_error("Mỗi điểm LINESTRING cần x y");
      }
      shape.points.push_back({values[0], values[1]});
    }
    if (shape.points.size() < 2) {
      throw std::runtime_error("LINESTRING cần ít nhất 2 điểm");
    }
    shape.closed = false;
  } else if (kind == "POLYGON") {
    std::string body = trim(content);
    shape.type = ShapeType::POLYGON;
    shape.closed = !body.empty() && body.front() == '(';
    // Cú pháp gốc nav2-virtual-layer: POLYGON((), x1 y1, ...) — "()" đầu = đa giác kín.
    const auto empty_open = body.find_first_not_of(" \t", 1);
    if (shape.closed && empty_open != std::string::npos && body[empty_open] == ')') {
      const auto comma = body.find(',', empty_open);
      body = comma == std::string::npos ? std::string() : trim(body.substr(comma + 1));
    } else if (shape.closed) {
      if (body.size() < 2 || body.back() != ')') {
        throw std::runtime_error("POLYGON kín thiếu ngoặc");
      }
      body = body.substr(1, body.size() - 2);
    }
    for (const auto & part : split(body, ',')) {
      const auto values = numbers(part);
      if (values.size() != 2) {
        throw std::runtime_error("Mỗi đỉnh POLYGON cần x y");
      }
      shape.points.push_back({values[0], values[1]});
    }
    if (shape.closed && shape.points.size() < 3) {
      throw std::runtime_error("POLYGON kín cần ít nhất 3 đỉnh");
    }
    if (!shape.closed && shape.points.size() < 2) {
      throw std::runtime_error("POLYGON mở cần ít nhất 2 đỉnh");
    }
  } else {
    throw std::runtime_error("Loại hình học không hỗ trợ: " + kind);
  }
  return shape;
}

std::vector<Shape> parseForms(const std::vector<std::string> & forms)
{
  std::vector<Shape> shapes;
  std::set<int> used;
  int next_id = 1;
  for (const auto & form : forms) {
    if (trim(form).empty()) {
      continue;
    }
    Shape shape = parseForm(form, 0);
    if (shape.id <= 0) {
      while (used.count(next_id)) {
        ++next_id;
      }
      shape.id = next_id;
    }
    if (used.count(shape.id)) {
      throw std::runtime_error("ID bị trùng: " + std::to_string(shape.id));
    }
    used.insert(shape.id);
    next_id = std::max(next_id, shape.id + 1);
    shapes.push_back(shape);
  }
  return shapes;
}

std::vector<Shape> parseFormsFile(const std::string & path)
{
  std::ifstream stream(path);
  if (!stream) {
    throw std::runtime_error("Không mở được forms_file: " + path);
  }
  std::vector<std::string> forms;
  bool in_forms = true;  // chấp nhận file chỉ có danh sách '- "..."'
  std::string line;
  while (std::getline(stream, line)) {
    const std::string text = trim(line);
    if (text.empty() || text[0] == '#') {
      continue;
    }
    if (text.rfind("forms:", 0) == 0) {
      in_forms = true;
      continue;
    }
    if (!in_forms) {
      continue;
    }
    if (text[0] != '-') {
      // khóa YAML khác ở cấp ngoài ⇒ dừng
      if (text.find(':') != std::string::npos && text.front() != '-') {
        in_forms = false;
      }
      continue;
    }
    std::string value = trim(text.substr(1));
    if (value.size() >= 2 &&
      ((value.front() == '\'' && value.back() == '\'') ||
      (value.front() == '"' && value.back() == '"')))
    {
      value = value.substr(1, value.size() - 2);
    }
    // YAML escape '' ⇒ '
    std::string unescaped;
    for (std::size_t i = 0; i < value.size(); ++i) {
      if (value[i] == '\'' && i + 1 < value.size() && value[i + 1] == '\'') {
        unescaped.push_back('\'');
        ++i;
      } else {
        unescaped.push_back(value[i]);
      }
    }
    if (!unescaped.empty()) {
      forms.push_back(unescaped);
    }
  }
  return parseForms(forms);
}

bool pointInPolygon(double x, double y, const std::vector<Point> & polygon)
{
  bool inside = false;
  const std::size_t n = polygon.size();
  if (n < 3) {
    return false;
  }
  for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = polygon[i].x, yi = polygon[i].y;
    const double xj = polygon[j].x, yj = polygon[j].y;
    if (((yi > y) != (yj > y)) &&
      (x < (xj - xi) * (y - yi) / ((yj - yi) == 0.0 ? 1e-12 : (yj - yi)) + xi))
    {
      inside = !inside;
    }
  }
  return inside;
}

double distancePointSegment(
  double px, double py, double x1, double y1, double x2, double y2)
{
  const double dx = x2 - x1;
  const double dy = y2 - y1;
  const double length2 = dx * dx + dy * dy;
  if (length2 <= 1e-18) {
    return std::hypot(px - x1, py - y1);
  }
  double t = ((px - x1) * dx + (py - y1) * dy) / length2;
  t = std::max(0.0, std::min(1.0, t));
  return std::hypot(px - (x1 + t * dx), py - (y1 + t * dy));
}

}  // namespace mecanum_virtual_layer
