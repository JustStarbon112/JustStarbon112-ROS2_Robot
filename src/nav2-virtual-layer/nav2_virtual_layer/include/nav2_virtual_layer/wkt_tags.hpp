#ifndef NAV2_VIRTUAL_LAYER__WKT_TAGS_HPP_
#define NAV2_VIRTUAL_LAYER__WKT_TAGS_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

namespace nav2_virtual_layer
{

inline constexpr double kWktDefaultThicknessM = 0.05;
inline constexpr double kWktMinThicknessM = 0.001;
inline constexpr double kWktMaxThicknessM = 10.0;

inline std::string trim_wkt_tag(std::string value)
{
  auto not_space = [](unsigned char ch) { return !std::isspace(ch); };
  value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
  value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(), value.end());
  return value;
}

inline std::optional<std::string> extract_wkt_tag(const std::string & wkt, const std::string & tag)
{
  size_t pos = wkt.find(tag);
  if (pos == std::string::npos) {
    return std::nullopt;
  }
  size_t end = wkt.find("]", pos);
  if (end == std::string::npos) {
    return std::nullopt;
  }
  return trim_wkt_tag(wkt.substr(pos + tag.size(), end - pos - tag.size()));
}

struct ThicknessParseResult
{
  double value = kWktDefaultThicknessM;
  bool tag_present = false;
  bool valid = true;
  bool clamped = false;
};

inline ThicknessParseResult resolve_wkt_thickness(const std::string & wkt, bool is_filled_polygon)
{
  ThicknessParseResult result;
  if (is_filled_polygon) {
    result.value = 0.0;
    result.tag_present = extract_wkt_tag(wkt, "[THICKNESS:").has_value();
    return result;
  }
  auto val = extract_wkt_tag(wkt, "[THICKNESS:");
  if (!val.has_value()) {
    return result;
  }
  result.tag_present = true;
  try {
    double parsed = std::stod(*val);
    if (!std::isfinite(parsed) || parsed <= 0.0) {
      result.valid = false;
      result.value = kWktDefaultThicknessM;
      return result;
    }
    result.value = std::clamp(parsed, kWktMinThicknessM, kWktMaxThicknessM);
    result.clamped = std::abs(result.value - parsed) > 1e-9;
  } catch (...) {
    result.valid = false;
    result.value = kWktDefaultThicknessM;
  }
  return result;
}

}  // namespace nav2_virtual_layer

#endif  // NAV2_VIRTUAL_LAYER__WKT_TAGS_HPP_
