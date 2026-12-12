#include <gtest/gtest.h>

#include "nav2_virtual_layer/wkt_tags.hpp"

using nav2_virtual_layer::extract_wkt_tag;
using nav2_virtual_layer::resolve_wkt_thickness;
using nav2_virtual_layer::kWktDefaultThicknessM;

TEST(WktTags, MissingThicknessUsesDefault)
{
  auto r = resolve_wkt_thickness("LINESTRING(0 0, 1 1) [COST:200]", false);
  EXPECT_FALSE(r.tag_present);
  EXPECT_TRUE(r.valid);
  EXPECT_NEAR(r.value, kWktDefaultThicknessM, 1e-9);
}

TEST(WktTags, FilledPolygonIgnoresThickness)
{
  auto r = resolve_wkt_thickness("POLYGON((), 0 0, 1 0, 1 1) [THICKNESS:0.2]", true);
  EXPECT_TRUE(r.tag_present);
  EXPECT_NEAR(r.value, 0.0, 1e-9);
}

TEST(WktTags, ExplicitThicknessIsUsed)
{
  auto r = resolve_wkt_thickness("LINESTRING(0 0, 1 1) [THICKNESS:0.2]", false);
  EXPECT_TRUE(r.tag_present);
  EXPECT_TRUE(r.valid);
  EXPECT_NEAR(r.value, 0.2, 1e-9);
}

TEST(WktTags, InvalidZeroNegativeThicknessFallsBack)
{
  auto zero = resolve_wkt_thickness("LINESTRING(0 0, 1 1) [THICKNESS:0]", false);
  EXPECT_TRUE(zero.tag_present);
  EXPECT_FALSE(zero.valid);
  EXPECT_NEAR(zero.value, kWktDefaultThicknessM, 1e-9);

  auto neg = resolve_wkt_thickness("LINESTRING(0 0, 1 1) [THICKNESS:-1]", false);
  EXPECT_FALSE(neg.valid);
  EXPECT_NEAR(neg.value, kWktDefaultThicknessM, 1e-9);

  auto bad = resolve_wkt_thickness("LINESTRING(0 0, 1 1) [THICKNESS:abc]", false);
  EXPECT_FALSE(bad.valid);
  EXPECT_NEAR(bad.value, kWktDefaultThicknessM, 1e-9);
}

TEST(WktTags, ExtractTagReadsCostIdDuration)
{
  std::string wkt = "POLYGON((), 0 0, 1 0, 1 1) [COST:200] [ID:7] [DURATION:12.5]";
  ASSERT_TRUE(extract_wkt_tag(wkt, "[COST:").has_value());
  EXPECT_EQ(*extract_wkt_tag(wkt, "[COST:"), "200");
  EXPECT_EQ(*extract_wkt_tag(wkt, "[ID:"), "7");
  EXPECT_EQ(*extract_wkt_tag(wkt, "[DURATION:"), "12.5");
}
