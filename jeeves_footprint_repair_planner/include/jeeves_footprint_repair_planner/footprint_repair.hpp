// Footprint repair of a global plan: the point planner (SmacPlanner2D) plans for the robot's centre,
// so where the plan turns the robot's real footprint, turned along the path, can overlap obstacles
// (on Jeeves base_link sits near the front and 0.37 m of robot trails behind it). This finds the poses
// where the footprint along the path is too close to lethal cells and replaces that stretch with the
// smallest smooth curve (cubic Hermite between two plan points, same tangents) along which the
// footprint stays clear. A bend an obstacle requires stays: a curve that would hit something fails
// its own check. If nothing clears, the plan is kept as it is.
//
// Plain C++ (no ROS), shared by the Nav2 planner plugin, the offline tool and the unit tests.

#ifndef JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_HPP_
#define JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_HPP_

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace jeeves_footprint_repair_planner
{

struct Point2
{
  double x;
  double y;
};

struct PathPose
{
  double x;
  double y;
  double yaw;
  bool repaired;  ///< true for poses written by a repair (their yaw is the path tangent)
};

/// Lethal mask of a map window: cell (i, j) covers x ox + i * res .. + res, y likewise.
struct Grid
{
  int width = 0;
  int height = 0;
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<uint8_t> lethal;  ///< width * height, row-major (j * width + i), 1 = lethal
};

enum class Direction { kAuto, kForward, kReverse };

struct RepairParams
{
  /// A pose is bad when the footprint's clearance there is below this (m; 0 = overlap only). A
  /// curve that reaches it is taken; one that only removes every overlap (>= 0) is taken when it
  /// improves the stretch, so a passage where min_clearance cannot be reached still loses its overlap.
  double min_clearance = 0.0;
  /// A repair whose clearance reaches this everywhere is taken as soon as the smallest is found.
  double target_clearance = 0.03;
  /// Path tangent from the points this far (m, along the path) either side.
  double heading_window = 0.05;
  /// Poses this close to the start (m) are not judged: the robot is there, turning in place.
  double skip_start = 0.15;
  /// Poses this close to the goal (m, along the path) are not judged either: the robot turns to the
  /// goal heading there, not along the path.
  double skip_goal = 0.15;
  /// Bad poses closer than this (m) form one stretch.
  double merge_gap = 0.10;
  /// How far before the first bad pose (m) a repair may start, and past the last one end.
  std::vector<double> back_steps{0.0, 0.05, 0.1, 0.2, 0.3, 0.45, 0.6};
  std::vector<double> ahead_steps{0.05, 0.1, 0.2, 0.3, 0.45, 0.6, 0.8, 1.0, 1.3};
  /// Hermite tangent lengths as multiples of the chord (large at the start = straight on longer).
  std::vector<double> tangent_scales{0.5, 1.0, 1.5, 2.0, 2.5};
  /// Spacing of repaired poses (m).
  double sample_step = 0.025;
  int max_repairs = 10;
  /// Also take a curve that only reduces an overlap (still below min_clearance). Off: where even
  /// the best curve overlaps (a passage narrower than the footprint) the plan is left as planned.
  bool accept_partial = false;
  /// Search time budget per plan (ms): when it runs out the best curve found so far is used (only
  /// if it clears), the remaining stretches are kept as planned.
  double max_time_ms = 150.0;
  /// Blocked goal approach: when, after the repairs, the footprint (along its direction of travel)
  /// still reaches at least stop_overlap (m) into a lethal cell within stop_window (m, along the
  /// path) of the end - the goal or the last stretch to it is occupied - the plan ends at the last
  /// pose before that with at least stop_clearance (m). The robot then stops short instead of
  /// pressing into the obstacle (the controller judges arrival against the end of the plan it
  /// gets). Poses near the goal are judged here too. stop_overlap keeps shallow overlaps at tight
  /// parking spots (map noise, a guessed direction of travel) from shortening ordinary goals.
  bool stop_before_overlap = true;
  double stop_window = 0.6;
  double stop_overlap = 0.05;
  /// Plans up to this long (m) trust the direction of travel guessed from the robot's heading;
  /// on longer ones the robot may turn round, and the overlap must hold either way round.
  double stop_direction_length = 1.5;
  double stop_clearance = 0.0;
  /// Which way the robot drives along the plan (its footprint is turned by pi when reversing).
  /// kAuto: forwards unless the start heading is more than 90 deg off the path's first 0.3 m.
  Direction direction = Direction::kAuto;
};

struct RepairStats
{
  int bad_stretches = 0;  ///< stretches with clearance below min_clearance
  int repaired = 0;       ///< of them, cleared of any overlap (>= 0, or >= min_clearance if negative)
  int improved = 0;       ///< improved but still overlapping (accept_partial)
  int kept = 0;           ///< no better curve found: left as planned
  bool out_of_time = false;  ///< max_time_ms ran out
  double stopped_short = 0.0;  ///< m removed from the end (blocked goal approach), 0 = none
  double worst_before = 1e9;  ///< lowest judged clearance on the input plan (m)
  double worst_after = 1e9;   ///< ... on the output plan
  bool reverse = false;
  std::string log;  ///< one line per stretch
};

/// A worst clearance for the log: "0.038 m", or "none judged" when every pose lay within
/// skip_start / skip_goal (a short plan, e.g. one cut short of a blocked goal) and it kept 1e9.
inline std::string clearanceText(double c)
{
  if (c >= 1e8) {return "none judged";}
  char b[32];
  std::snprintf(b, sizeof(b), "%.3f m", c);
  return b;
}

class FootprintRepair
{
public:
  /// footprint: polygon in the robot frame (x forwards), padding already applied.
  FootprintRepair(const RepairParams & params, const std::vector<Point2> & footprint);

  /// path: the planner's poses (yaw of the last one is kept as the goal heading); start_yaw: the
  /// robot's heading (for Direction::kAuto). Returns the repaired path.
  std::vector<PathPose> repair(
    const Grid & grid, const std::vector<PathPose> & path, double start_yaw,
    RepairStats * stats = nullptr) const;

  /// Clearance (m) of the footprint at (x, y) heading yaw to the nearest lethal cell; negative =
  /// overlap (depth). Needs prepare(grid) first.
  double clearance(double x, double y, double yaw) const;

  /// Distance field of the grid's lethal cells (exact Euclidean, cell centres).
  void prepare(const Grid & grid) const;

  /// Per pose clearance of a path as the repair judges it (footprint along the path tangent, turned
  /// by pi when reverse); poses within skip_start of the start or skip_goal of the end get +1e9. Needs prepare(grid).
  std::vector<double> clearances(const std::vector<Point2> & pts, bool reverse) const;

private:
  std::vector<double> headings(const std::vector<Point2> & pts) const;
  double evalCurve(
    const std::vector<Point2> & pts, size_t first, size_t last, double arc_offset,
    double arc_to_goal, bool reverse, double give_up_below) const;
  void stopBeforeOverlap(std::vector<PathPose> & cur, bool reverse, RepairStats & st) const;
  bool sampleHermite(
    const Point2 & p0, double t0, const Point2 & p1, double t1, double a, double b,
    std::vector<Point2> & out) const;

  RepairParams p_;
  std::vector<Point2> footprint_;
  std::vector<Point2> perimeter_;  ///< perimeter samples, robot frame
  double interior_trigger_;        ///< check for cells inside the polygon below this clearance
  double radius_;                  ///< circumscribed radius

  // distance field (mutable: prepared per plan)
  mutable Grid grid_;
  mutable std::vector<float> dist_;  ///< m to the nearest lethal cell centre
};

}  // namespace jeeves_footprint_repair_planner

#endif  // JEEVES_FOOTPRINT_REPAIR_PLANNER__FOOTPRINT_REPAIR_HPP_
