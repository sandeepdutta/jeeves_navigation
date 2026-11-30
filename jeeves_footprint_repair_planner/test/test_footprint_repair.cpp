// Footprint repair on synthetic scenes (Jeeves footprint: base_link near the front, 0.37 m behind).

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "jeeves_footprint_repair_planner/footprint_repair.hpp"

using namespace jeeves_footprint_repair_planner;

namespace
{

const std::vector<Point2> kFootprint{{0.111, 0.21}, {0.111, -0.21}, {-0.37, -0.21}, {-0.37, 0.21}};

struct Scene
{
  Grid g;
  Scene(double x0, double y0, double x1, double y1, double res = 0.025)
  {
    g.resolution = res;
    g.origin_x = x0;
    g.origin_y = y0;
    g.width = static_cast<int>(std::round((x1 - x0) / res));
    g.height = static_cast<int>(std::round((y1 - y0) / res));
    g.lethal.assign(static_cast<size_t>(g.width) * g.height, 0);
  }
  void box(double x0, double y0, double x1, double y1)
  {
    for (int j = 0; j < g.height; ++j) {
      for (int i = 0; i < g.width; ++i) {
        const double x = g.origin_x + (i + 0.5) * g.resolution, y = g.origin_y + (j + 0.5) * g.resolution;
        if (x >= x0 && x <= x1 && y >= y0 && y <= y1) {g.lethal[static_cast<size_t>(j) * g.width + i] = 1;}
      }
    }
  }
};

std::vector<PathPose> polyline(const std::vector<Point2> & corners, double step = 0.025)
{
  std::vector<PathPose> p;
  for (size_t k = 0; k + 1 < corners.size(); ++k) {
    const Point2 a = corners[k], b = corners[k + 1];
    const double len = std::hypot(b.x - a.x, b.y - a.y), yaw = std::atan2(b.y - a.y, b.x - a.x);
    const int n = static_cast<int>(std::ceil(len / step));
    for (int q = 0; q < n; ++q) {p.push_back({a.x + (b.x - a.x) * q / n, a.y + (b.y - a.y) * q / n, yaw, false});}
  }
  p.push_back({corners.back().x, corners.back().y, p.back().yaw, false});
  return p;
}

// The 2026-11-24 dog bowl gap in local coordinates: driving south (-y) through a 0.56 m gap between a
// long wall on the west (x <= -0.27, down to y -0.97) and a chair on the east (x >= 0.29, y -0.67..0),
// then the plan bends east right after the chair.
Scene chairScene()
{
  Scene s(-1.5, -2.5, 2.5, 1.5);
  s.box(-1.5, -0.97, -0.27, 1.5);   // west side (oven), ends at y -0.97
  s.box(0.29, -0.67, 0.80, 0.0);    // chair
  s.box(-1.5, -2.5, 2.5, -1.80);    // south wall, far
  return s;
}

std::vector<PathPose> chairPlan()
{
  // straight south to y -0.85, then a tight arc (r 0.25) to east, then east
  std::vector<Point2> c{{0.0, 0.8}, {0.0, -0.85}};
  for (int k = 1; k <= 9; ++k) {
    const double a = M_PI - k * (M_PI / 2) / 9;   // centre (0.25, -0.85), from west point round to south
    c.push_back({0.25 + 0.25 * std::cos(a), -0.85 - 0.25 * std::sin(a)});
  }
  c.push_back({1.8, -1.10});
  return polyline(c);
}

double worst(const FootprintRepair & fr, const Grid & g, const std::vector<PathPose> & p, bool reverse)
{
  fr.prepare(g);
  std::vector<Point2> pts;
  for (const auto & q : p) {pts.push_back({q.x, q.y});}
  const std::vector<double> c = fr.clearances(pts, reverse);
  double w = 1e9;
  for (double v : c) {w = std::min(w, v);}
  return w;
}

}  // namespace

TEST(FootprintRepair, ClearanceMatchesGeometry)
{
  Scene s(-1.0, -1.0, 1.0, 1.0);
  s.box(0.40, -1.0, 1.0, 1.0);   // wall from x 0.40 (cells from 0.4125)
  FootprintRepair fr(RepairParams(), kFootprint);
  fr.prepare(s.g);
  // facing +x: front edge at x 0.111 -> about 0.29 m to the wall
  EXPECT_NEAR(fr.clearance(0.0, 0.0, 0.0), 0.29, 0.03);
  // facing +y: the side faces the wall, half-width 0.21 -> about 0.19 m
  EXPECT_NEAR(fr.clearance(0.0, 0.0, M_PI / 2), 0.19, 0.03);
  // facing -x: the long rear points at the wall: 0.37 -> about 0.03 m
  EXPECT_NEAR(fr.clearance(0.0, 0.0, M_PI), 0.03, 0.03);
  // overlap: negative
  EXPECT_LT(fr.clearance(0.10, 0.0, M_PI), 0.0);
}

TEST(FootprintRepair, ObstacleInsideFootprintIsFound)
{
  Scene s(-1.0, -1.0, 1.0, 1.0);
  s.box(-0.13, -0.02, -0.10, 0.02);   // a small post under the robot's middle, off the perimeter
  FootprintRepair fr(RepairParams(), kFootprint);
  fr.prepare(s.g);
  EXPECT_LT(fr.clearance(0.0, 0.0, 0.0), -0.1);
}

TEST(FootprintRepair, GapExitBendIsDelayed)
{
  Scene s = chairScene();
  const std::vector<PathPose> plan = chairPlan();
  FootprintRepair fr(RepairParams(), kFootprint);
  ASSERT_LT(worst(fr, s.g, plan, false), 0.0) << "the test plan should overlap the west side";
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, -M_PI / 2, &st);
  EXPECT_FALSE(st.reverse);
  EXPECT_GE(st.repaired, 1);
  EXPECT_EQ(st.kept, 0);
  EXPECT_GE(st.worst_after, 0.0);
  EXPECT_GE(worst(fr, s.g, out, false), 0.0);
  // start and goal untouched
  EXPECT_DOUBLE_EQ(out.front().x, plan.front().x);
  EXPECT_DOUBLE_EQ(out.back().x, plan.back().x);
  EXPECT_DOUBLE_EQ(out.back().y, plan.back().y);
  // the repaired path is still a path: no jumps
  for (size_t k = 1; k < out.size(); ++k) {
    EXPECT_LT(std::hypot(out[k].x - out[k - 1].x, out[k].y - out[k - 1].y), 0.06);
  }
}

TEST(FootprintRepair, MinClearanceAboveReachableStillRemovesOverlap)
{
  // Asking for more clearance than the gap allows must not leave the overlap in place: the best
  // overlap-free curve is still taken.
  Scene s = chairScene();
  const std::vector<PathPose> plan = chairPlan();
  RepairParams p;
  p.min_clearance = 0.20;   // more than this 0.56 m gap can give a 0.42 m wide robot
  FootprintRepair fr(p, kFootprint);
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, -M_PI / 2, &st);
  EXPECT_GE(st.repaired, 1);
  RepairParams p0;
  FootprintRepair f0(p0, kFootprint);
  EXPECT_GE(worst(f0, s.g, out, false), 0.0);
}

TEST(FootprintRepair, RequiredBendIsKept)
{
  // An L corridor 1.2 m wide: east, then north. The bend is required (a wall straight ahead) and the
  // footprint clears it: nothing to repair, the plan comes back unchanged.
  Scene s(-1.0, -1.0, 3.0, 3.0);
  s.box(-1.0, -1.0, 3.0, -0.6);    // south wall
  s.box(-1.0, 0.6, 1.0, 3.0);      // north wall of the east leg
  s.box(2.2, -1.0, 3.0, 3.0);      // east wall (straight ahead)
  const std::vector<PathPose> plan = polyline({{-0.5, 0.0}, {1.6, 0.0}, {1.6, 2.5}});
  FootprintRepair fr(RepairParams(), kFootprint);
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, 0.0, &st);
  EXPECT_EQ(st.bad_stretches, 0);
  ASSERT_EQ(out.size(), plan.size());
  for (size_t k = 0; k < out.size(); ++k) {EXPECT_DOUBLE_EQ(out[k].x, plan[k].x);}
}

TEST(FootprintRepair, ObstacleOnThePathIsKeptAsPlanned)
{
  // A post on the path itself: no curve between plan points clears it within the search, the
  // plan is left alone (the planner's business, not a footprint question).
  Scene s(-1.0, -2.0, 3.0, 2.0);
  s.box(-1.0, -2.0, 3.0, -0.35);
  s.box(-1.0, 0.35, 3.0, 2.0);      // 0.70 m corridor
  s.box(1.0, -0.35, 1.1, 0.35);     // blocked across
  const std::vector<PathPose> plan = polyline({{-0.5, 0.0}, {2.5, 0.0}});
  FootprintRepair fr(RepairParams(), kFootprint);
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, 0.0, &st);
  EXPECT_GE(st.bad_stretches, 1);
  EXPECT_EQ(st.repaired, 0);
  EXPECT_GE(st.kept, 1);
  EXPECT_EQ(out.size(), plan.size());
}

TEST(FootprintRepair, TimeBudgetStopsTheSearch)
{
  Scene s(-1.0, -2.0, 3.0, 2.0);
  s.box(-1.0, -2.0, 3.0, -0.35);
  s.box(-1.0, 0.35, 3.0, 2.0);
  s.box(1.0, -0.35, 1.1, 0.35);
  const std::vector<PathPose> plan = polyline({{-0.5, 0.0}, {2.5, 0.0}});
  RepairParams p;
  p.max_time_ms = 5.0;
  FootprintRepair fr(p, kFootprint);
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, 0.0, &st);
  EXPECT_TRUE(st.out_of_time);
  EXPECT_EQ(out.size(), plan.size());
}

TEST(FootprintRepair, ReverseIsDetectedAndUsesTheTurnedFootprint)
{
  Scene s = chairScene();
  const std::vector<PathPose> plan = chairPlan();
  FootprintRepair fr(RepairParams(), kFootprint);
  RepairStats st;
  fr.repair(s.g, plan, M_PI / 2, &st);   // robot facing north, plan going south: reversing
  EXPECT_TRUE(st.reverse);
  RepairParams fwd;
  fwd.direction = Direction::kForward;
  FootprintRepair ff(fwd, kFootprint);
  ff.repair(s.g, plan, M_PI / 2, &st);
  EXPECT_FALSE(st.reverse);
}

TEST(FootprintRepair, ClearPlanIsUntouched)
{
  Scene s(-1.0, -1.0, 4.0, 4.0);
  const std::vector<PathPose> plan = polyline({{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}});
  FootprintRepair fr(RepairParams(), kFootprint);
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, 0.0, &st);
  EXPECT_EQ(st.bad_stretches, 0);
  EXPECT_EQ(out.size(), plan.size());
}

// Desk-left case (2026-11-30): something stands at the goal end of a plan the robot reverses in on.
// The plan must end before the footprint reaches it, at a pose with stop_clearance.
TEST(FootprintRepair, BlockedGoalApproachStopsShort)
{
  Scene s(-1.0, -1.0, 3.0, 2.0);
  s.box(1.55, -0.40, 1.75, 0.40);   // object at the goal end (goal at x 1.8)
  const std::vector<PathPose> plan = polyline({{0.6, 0.0}, {1.8, 0.0}});   // a replan near the goal
  RepairParams p;
  p.min_clearance = 0.06;
  p.target_clearance = 0.08;
  p.stop_clearance = 0.06;
  FootprintRepair fr(p, kFootprint);
  RepairStats st;
  // reversing in: the long rear (0.37 m) leads
  const std::vector<PathPose> out = fr.repair(s.g, plan, M_PI, &st);
  EXPECT_TRUE(st.reverse);
  EXPECT_GT(st.stopped_short, 0.0);
  ASSERT_GE(out.size(), 2u);
  EXPECT_LT(out.back().x, 1.55 - 0.37);           // the rear stays before the object
  fr.prepare(s.g);
  EXPECT_GE(fr.clearance(out.back().x, out.back().y, out.back().yaw + M_PI), 0.06 - 0.03);
  // driving in forwards the short front leads: it may get closer
  RepairStats sf;
  const std::vector<PathPose> fwd = fr.repair(s.g, plan, 0.0, &sf);
  EXPECT_FALSE(sf.reverse);
  EXPECT_GT(fwd.back().x, out.back().x);
}

TEST(FootprintRepair, ObstacleAtTheGoalItselfStopsShort)
{
  // The goal cell itself is occupied: the last 0.15 m are not judged by the repair, but the
  // blocked-approach check looks at them.
  Scene s(-1.0, -1.0, 3.0, 2.0);
  s.box(1.70, -0.10, 1.90, 0.10);
  const std::vector<PathPose> plan = polyline({{0.0, 0.0}, {1.8, 0.0}});
  FootprintRepair fr(RepairParams(), kFootprint);
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, 0.0, &st);
  EXPECT_GT(st.stopped_short, 0.0);
  EXPECT_LT(out.back().x, 1.70 - 0.111);
}

TEST(FootprintRepair, ClearGoalIsNotShortened)
{
  Scene s(-1.0, -1.0, 3.0, 2.0);
  s.box(2.40, -1.0, 3.0, 2.0);     // wall well beyond the goal
  const std::vector<PathPose> plan = polyline({{0.0, 0.0}, {1.8, 0.0}});
  FootprintRepair fr(RepairParams(), kFootprint);
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, 0.0, &st);
  EXPECT_EQ(st.stopped_short, 0.0);
  EXPECT_EQ(out.size(), plan.size());
}

TEST(FootprintRepair, StopCanBeTurnedOff)
{
  Scene s(-1.0, -1.0, 3.0, 2.0);
  s.box(1.70, -0.10, 1.90, 0.10);
  const std::vector<PathPose> plan = polyline({{0.0, 0.0}, {1.8, 0.0}});
  RepairParams p;
  p.stop_before_overlap = false;
  FootprintRepair fr(p, kFootprint);
  RepairStats st;
  const std::vector<PathPose> out = fr.repair(s.g, plan, 0.0, &st);
  EXPECT_EQ(st.stopped_short, 0.0);
  EXPECT_EQ(out.size(), plan.size());
}

TEST(FootprintRepair, ShallowOverlapAtTheGoalIsNotBlocked)
{
  // The footprint at the goal touches a wall by ~2 cm (map noise at a tight parking spot): below
  // stop_overlap, the goal is not shortened.
  Scene s(-1.0, -1.0, 3.0, 2.0);
  s.box(1.90, -1.0, 3.0, 2.0);   // front at 1.8 + 0.111 = 1.911: ~2 cm in (cells from 1.9125)
  const std::vector<PathPose> plan = polyline({{0.0, 0.0}, {1.8, 0.0}});
  FootprintRepair fr(RepairParams(), kFootprint);
  RepairStats st;
  fr.repair(s.g, plan, 0.0, &st);
  EXPECT_EQ(st.stopped_short, 0.0);
  // the same wall reversing in (the rear, 0.37 m, leads) on a short replan is a real block
  RepairStats sr;
  fr.repair(s.g, polyline({{0.8, 0.0}, {1.8, 0.0}}), M_PI, &sr);
  EXPECT_GT(sr.stopped_short, 0.0);
}

TEST(FootprintRepair, LongPlanNeedsTheBlockEitherWayRound)
{
  // A wall 0.30 m beyond the goal blocks a robot reversing in (rear 0.37 m) but not one driving in
  // forwards (front 0.111 m). On a 1.8 m plan the robot may still turn round: not shortened. On a
  // short replan from just before the goal, reversing is what it will do: shortened.
  Scene s(-1.0, -1.0, 3.0, 2.0);
  s.box(2.10, -1.0, 3.0, 2.0);
  FootprintRepair fr(RepairParams(), kFootprint);
  RepairStats lng;
  fr.repair(s.g, polyline({{0.0, 0.0}, {1.8, 0.0}}), M_PI, &lng);
  EXPECT_TRUE(lng.reverse);
  EXPECT_EQ(lng.stopped_short, 0.0);
  RepairStats sht;
  fr.repair(s.g, polyline({{1.0, 0.0}, {1.8, 0.0}}), M_PI, &sht);
  EXPECT_TRUE(sht.reverse);
  EXPECT_GT(sht.stopped_short, 0.0);
}
