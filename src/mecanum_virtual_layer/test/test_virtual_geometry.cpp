#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "mecanum_virtual_layer/virtual_geometry.hpp"

using mecanum_virtual_layer::parseForm;
using mecanum_virtual_layer::parseForms;
using mecanum_virtual_layer::pointInPolygon;
using mecanum_virtual_layer::ShapeType;

TEST(VirtualGeometry, ParsesCircleWithTags)
{
  const auto shape = parseForm("CIRCLE(1.5 -2 0.4) [COST:254] [ID:7]");
  EXPECT_EQ(shape.type, ShapeType::CIRCLE);
  EXPECT_EQ(shape.id, 7);
  EXPECT_EQ(shape.cost, 254);
  EXPECT_DOUBLE_EQ(shape.radius, 0.4);
  ASSERT_EQ(shape.points.size(), 1u);
  EXPECT_DOUBLE_EQ(shape.points[0].x, 1.5);
  EXPECT_DOUBLE_EQ(shape.points[0].y, -2.0);
}

TEST(VirtualGeometry, ParsesPolylineAndThickness)
{
  const auto shape = parseForm("LINESTRING(0 0, 1 0, 1 1) [COST:200] [THICKNESS:0.08] [ID:2]");
  EXPECT_EQ(shape.type, ShapeType::LINE);
  EXPECT_EQ(shape.points.size(), 3u);
  EXPECT_DOUBLE_EQ(shape.thickness, 0.08);
  EXPECT_EQ(shape.cost, 200);
}

TEST(VirtualGeometry, ClosedAndOpenPolygon)
{
  const auto closed = parseForm("POLYGON((0 0, 1 0, 1 1)) [COST:254] [ID:3]");
  EXPECT_EQ(closed.type, ShapeType::POLYGON);
  EXPECT_TRUE(closed.closed);
  EXPECT_EQ(closed.points.size(), 3u);

  const auto open = parseForm("POLYGON(0 0, 1 0, 1 1) [COST:128] [THICKNESS:0.05] [ID:4]");
  EXPECT_FALSE(open.closed);
  EXPECT_DOUBLE_EQ(open.thickness, 0.05);
}

TEST(VirtualGeometry, RejectsInvalidCostAndDuplicateIds)
{
  EXPECT_THROW(parseForm("CIRCLE(0 0 0.2) [COST:0] [ID:1]"), std::runtime_error);
  EXPECT_THROW(parseForm("CIRCLE(0 0 0.2) [COST:255] [ID:1]"), std::runtime_error);
  EXPECT_THROW(
    parseForms({"CIRCLE(0 0 0.2) [COST:254] [ID:1]",
      "CIRCLE(1 1 0.2) [COST:254] [ID:1]"}),
    std::runtime_error);
}

TEST(VirtualGeometry, AssignsMissingIds)
{
  const auto shapes = parseForms({
    "CIRCLE(0 0 0.2) [COST:254]",
    "CIRCLE(1 1 0.2) [COST:254]"});
  ASSERT_EQ(shapes.size(), 2u);
  EXPECT_EQ(shapes[0].id, 1);
  EXPECT_EQ(shapes[1].id, 2);
}

TEST(VirtualGeometry, GeometryHelpers)
{
  const std::vector<mecanum_virtual_layer::Point> square{
    {0, 0}, {1, 0}, {1, 1}, {0, 1}};
  EXPECT_TRUE(pointInPolygon(0.5, 0.5, square));
  EXPECT_FALSE(pointInPolygon(1.5, 0.5, square));
  EXPECT_DOUBLE_EQ(
    mecanum_virtual_layer::distancePointSegment(0.5, 0.2, 0, 0, 1, 0), 0.2);
}

TEST(VirtualGeometry, ParsesUpstreamFilledPolygonSyntax)
{
  // ADR-051: đúng cú pháp nav2-virtual-layer: "()" đầu = đa giác kín.
  const auto filled = parseForm("POLYGON((), 0 0, 4 0, 4 3, 0 3) [COST:254] [ID:20]");
  EXPECT_TRUE(filled.closed);
  ASSERT_EQ(filled.points.size(), 4u);
  EXPECT_DOUBLE_EQ(filled.points[2].x, 4.0);
  const auto open = parseForm("POLYGON(6 0, 8 0, 8 4, 6 4) [COST:200] [ID:30]");
  EXPECT_FALSE(open.closed);
  EXPECT_EQ(open.points.size(), 4u);
  const auto legacy = parseForm("POLYGON((0 0, 1 0, 1 1)) [COST:254] [ID:3]");
  EXPECT_TRUE(legacy.closed);
  EXPECT_EQ(legacy.points.size(), 3u);
}
