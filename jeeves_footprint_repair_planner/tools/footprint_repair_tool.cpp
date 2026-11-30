// Offline footprint repair of one plan (no ROS): for tests and for repairing recorded plans.
//   footprint_repair_tool MAP.txt PATH.txt [key=value ...] > OUT.txt
// MAP.txt:  "W H res ox oy" then W*H OccupancyGrid values (row-major); lethal >= lethal_value (100).
// PATH.txt: "start_yaw" then "N" then N lines "x y yaw".
// OUT.txt:  "N" then N lines "x y yaw repaired(0/1)"; statistics on stderr.
// Keys: min_clearance, target_clearance, skip_start, skip_goal, accept_partial=0|1, max_time_ms, stop_before_overlap=0|1, stop_window, stop_overlap, stop_direction_length, stop_clearance, heading_window, lethal_value,
// direction=auto|forward|reverse, footprint="x,y;x,y;..." (robot frame, padding included; default
// the Jeeves local costmap footprint padded by 0.01), profile=1 prints per pose clearances.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "jeeves_footprint_repair_planner/footprint_repair.hpp"

using jeeves_footprint_repair_planner::Direction;
using jeeves_footprint_repair_planner::FootprintRepair;
using jeeves_footprint_repair_planner::Grid;
using jeeves_footprint_repair_planner::PathPose;
using jeeves_footprint_repair_planner::Point2;
using jeeves_footprint_repair_planner::clearanceText;
using jeeves_footprint_repair_planner::RepairParams;
using jeeves_footprint_repair_planner::RepairStats;

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: footprint_repair_tool MAP.txt PATH.txt [key=value ...]\n";
    return 1;
  }
  RepairParams p;
  std::vector<Point2> fp{{0.111, 0.21}, {0.111, -0.21}, {-0.37, -0.21}, {-0.37, 0.21}};
  int lethal_value = 100;
  bool profile = false;
  for (int k = 3; k < argc; ++k) {
    std::string kv(argv[k]);
    const size_t eq = kv.find('=');
    if (eq == std::string::npos) {continue;}
    const std::string key = kv.substr(0, eq), val = kv.substr(eq + 1);
    if (key == "min_clearance") {p.min_clearance = std::stod(val);}
    else if (key == "target_clearance") {p.target_clearance = std::stod(val);}
    else if (key == "skip_start") {p.skip_start = std::stod(val);}
    else if (key == "skip_goal") {p.skip_goal = std::stod(val);}
    else if (key == "accept_partial") {p.accept_partial = val == "1";}
    else if (key == "max_time_ms") {p.max_time_ms = std::stod(val);}
    else if (key == "stop_before_overlap") {p.stop_before_overlap = val == "1";}
    else if (key == "stop_window") {p.stop_window = std::stod(val);}
    else if (key == "stop_overlap") {p.stop_overlap = std::stod(val);}
    else if (key == "stop_direction_length") {p.stop_direction_length = std::stod(val);}
    else if (key == "stop_clearance") {p.stop_clearance = std::stod(val);}
    else if (key == "heading_window") {p.heading_window = std::stod(val);}
    else if (key == "lethal_value") {lethal_value = std::stoi(val);}
    else if (key == "profile") {profile = val == "1";}
    else if (key == "direction") {
      p.direction = val == "forward" ? Direction::kForward :
        val == "reverse" ? Direction::kReverse : Direction::kAuto;
    } else if (key == "footprint") {
      fp.clear();
      std::stringstream ss(val);
      std::string pt;
      while (std::getline(ss, pt, ';')) {
        const size_t c = pt.find(',');
        fp.push_back({std::stod(pt.substr(0, c)), std::stod(pt.substr(c + 1))});
      }
    } else {
      std::cerr << "unknown key " << key << "\n";
      return 1;
    }
  }
  Grid g;
  {
    std::ifstream f(argv[1]);
    f >> g.width >> g.height >> g.resolution >> g.origin_x >> g.origin_y;
    g.lethal.resize(static_cast<size_t>(g.width) * g.height);
    for (auto & c : g.lethal) {
      int v;
      f >> v;
      c = v >= lethal_value ? 1 : 0;
    }
    if (!f) {std::cerr << "cannot read map " << argv[1] << "\n"; return 1;}
  }
  std::vector<PathPose> path;
  double start_yaw = 0.0;
  {
    std::ifstream f(argv[2]);
    size_t n;
    f >> start_yaw >> n;
    path.resize(n);
    for (auto & q : path) {f >> q.x >> q.y >> q.yaw; q.repaired = false;}
    if (!f) {std::cerr << "cannot read path " << argv[2] << "\n"; return 1;}
  }
  FootprintRepair fr(p, fp);
  RepairStats st;
  const auto t0 = std::chrono::steady_clock::now();
  const std::vector<PathPose> out = fr.repair(g, path, start_yaw, &st);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::fprintf(
    stderr, "%zu -> %zu poses, %s, bad stretches %d: repaired %d, improved %d, kept %d%s; stopped short %.2f m; worst clearance %s -> %s; %.1f ms\n%s",
    path.size(), out.size(), st.reverse ? "reverse" : "forward", st.bad_stretches, st.repaired, st.improved,
    st.kept, st.out_of_time ? " (out of time)" : "", st.stopped_short, clearanceText(st.worst_before).c_str(), clearanceText(st.worst_after).c_str(), ms, st.log.c_str());
  if (profile) {
    const std::vector<const std::vector<PathPose> *> both{&path, &out};
    for (const std::vector<PathPose> * pp : both) {
      std::vector<Point2> pts;
      for (const auto & q : *pp) {pts.push_back({q.x, q.y});}
      fr.prepare(g);
      const std::vector<double> c = fr.clearances(pts, st.reverse);
      std::fprintf(stderr, "%s:\n", pp == &path ? "input" : "output");
      for (size_t k = 0; k < pts.size(); ++k) {
        if (c[k] < 0.05) {std::fprintf(stderr, "  (%.3f,%.3f) %.3f\n", pts[k].x, pts[k].y, c[k]);}
      }
    }
  }
  std::printf("%zu\n", out.size());
  for (const auto & q : out) {std::printf("%.4f %.4f %.5f %d\n", q.x, q.y, q.yaw, q.repaired ? 1 : 0);}
  return 0;
}
