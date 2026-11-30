#include "jeeves_footprint_repair_planner/footprint_repair.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <tuple>

namespace jeeves_footprint_repair_planner
{

namespace
{

constexpr double kFar = 1e3;

double wrap(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a < -M_PI) {a += 2.0 * M_PI;}
  return a;
}

// Felzenszwalb & Huttenlocher squared distance transform of one row / column.
void edt1d(const double * f, int n, double * d, int * v, double * z)
{
  int k = 0;
  v[0] = 0;
  z[0] = -std::numeric_limits<double>::infinity();
  z[1] = std::numeric_limits<double>::infinity();
  for (int q = 1; q < n; ++q) {
    double s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k]);
    while (s <= z[k]) {
      --k;
      s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k]);
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = std::numeric_limits<double>::infinity();
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {++k;}
    d[q] = (q - v[k]) * double(q - v[k]) + f[v[k]];
  }
}

bool insidePolygon(const std::vector<Point2> & poly, double x, double y)
{
  bool in = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Point2 & a = poly[i];
    const Point2 & b = poly[j];
    if (((a.y > y) != (b.y > y)) && (x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x)) {in = !in;}
  }
  return in;
}

double segmentDistance(const Point2 & a, const Point2 & b, double x, double y)
{
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double l2 = dx * dx + dy * dy;
  double u = l2 > 0.0 ? ((x - a.x) * dx + (y - a.y) * dy) / l2 : 0.0;
  u = std::clamp(u, 0.0, 1.0);
  return std::hypot(x - a.x - u * dx, y - a.y - u * dy);
}

std::vector<double> arcLengths(const std::vector<Point2> & pts)
{
  std::vector<double> s(pts.size(), 0.0);
  for (size_t k = 1; k < pts.size(); ++k) {
    s[k] = s[k - 1] + std::hypot(pts[k].x - pts[k - 1].x, pts[k].y - pts[k - 1].y);
  }
  return s;
}

}  // namespace

FootprintRepair::FootprintRepair(const RepairParams & params, const std::vector<Point2> & footprint)
: p_(params), footprint_(footprint)
{
  double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
  radius_ = 0.0;
  for (size_t i = 0; i < footprint_.size(); ++i) {
    const Point2 & a = footprint_[i];
    const Point2 & b = footprint_[(i + 1) % footprint_.size()];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    const int n = std::max(1, static_cast<int>(std::ceil(len / 0.01)));
    for (int k = 0; k < n; ++k) {
      perimeter_.push_back({a.x + (b.x - a.x) * k / n, a.y + (b.y - a.y) * k / n});
    }
    xmin = std::min(xmin, a.x); xmax = std::max(xmax, a.x);
    ymin = std::min(ymin, a.y); ymax = std::max(ymax, a.y);
    radius_ = std::max(radius_, std::hypot(a.x, a.y));
  }
  // An obstacle inside the polygon is at most half its smaller extent from the perimeter.
  interior_trigger_ = 0.5 * std::min(xmax - xmin, ymax - ymin) + 0.03;
}

void FootprintRepair::prepare(const Grid & grid) const
{
  grid_ = grid;
  const int w = grid.width, h = grid.height;
  const double inf = 1e20;
  std::vector<double> g(static_cast<size_t>(w) * h);
  for (size_t k = 0; k < g.size(); ++k) {g[k] = grid.lethal[k] ? 0.0 : inf;}
  const int n = std::max(w, h);
  std::vector<double> f(n), d(n), z(n + 1);
  std::vector<int> v(n);
  for (int i = 0; i < w; ++i) {   // columns
    for (int j = 0; j < h; ++j) {f[j] = g[static_cast<size_t>(j) * w + i];}
    edt1d(f.data(), h, d.data(), v.data(), z.data());
    for (int j = 0; j < h; ++j) {g[static_cast<size_t>(j) * w + i] = d[j];}
  }
  for (int j = 0; j < h; ++j) {   // rows
    for (int i = 0; i < w; ++i) {f[i] = g[static_cast<size_t>(j) * w + i];}
    edt1d(f.data(), w, d.data(), v.data(), z.data());
    for (int i = 0; i < w; ++i) {g[static_cast<size_t>(j) * w + i] = d[i];}
  }
  dist_.resize(g.size());
  for (size_t k = 0; k < g.size(); ++k) {
    dist_[k] = g[k] >= inf * 0.5 ? static_cast<float>(kFar) :
      static_cast<float>(std::sqrt(g[k]) * grid.resolution);
  }
}

double FootprintRepair::clearance(double x, double y, double yaw) const
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double res = grid_.resolution;
  double dmin = kFar;
  for (const Point2 & p : perimeter_) {
    const double wx = x + c * p.x - s * p.y, wy = y + s * p.x + c * p.y;
    const int i = static_cast<int>(std::floor((wx - grid_.origin_x) / res));
    const int j = static_cast<int>(std::floor((wy - grid_.origin_y) / res));
    if (i < 0 || j < 0 || i >= grid_.width || j >= grid_.height) {continue;}
    dmin = std::min(dmin, static_cast<double>(dist_[static_cast<size_t>(j) * grid_.width + i]));
  }
  const double edge = dmin - 0.5 * res;
  if (edge >= interior_trigger_) {return edge;}
  // A lethal cell may lie inside the footprint without touching the perimeter samples.
  double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
  for (const Point2 & p : footprint_) {
    const double wx = x + c * p.x - s * p.y, wy = y + s * p.x + c * p.y;
    xmin = std::min(xmin, wx); xmax = std::max(xmax, wx);
    ymin = std::min(ymin, wy); ymax = std::max(ymax, wy);
  }
  const int i0 = std::max(0, static_cast<int>(std::floor((xmin - grid_.origin_x) / res)));
  const int i1 = std::min(grid_.width - 1, static_cast<int>(std::floor((xmax - grid_.origin_x) / res)));
  const int j0 = std::max(0, static_cast<int>(std::floor((ymin - grid_.origin_y) / res)));
  const int j1 = std::min(grid_.height - 1, static_cast<int>(std::floor((ymax - grid_.origin_y) / res)));
  double depth = -1.0;
  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) {
      if (!grid_.lethal[static_cast<size_t>(j) * grid_.width + i]) {continue;}
      const double dx = grid_.origin_x + (i + 0.5) * res - x;
      const double dy = grid_.origin_y + (j + 0.5) * res - y;
      const double rx = c * dx + s * dy, ry = -s * dx + c * dy;
      if (!insidePolygon(footprint_, rx, ry)) {continue;}
      double e = 1e9;
      for (size_t k = 0; k < footprint_.size(); ++k) {
        e = std::min(e, segmentDistance(footprint_[k], footprint_[(k + 1) % footprint_.size()], rx, ry));
      }
      depth = std::max(depth, e);
    }
  }
  return depth >= 0.0 ? -(depth + 0.5 * res) : edge;
}

std::vector<double> FootprintRepair::headings(const std::vector<Point2> & pts) const
{
  const size_t n = pts.size();
  std::vector<double> h(n, 0.0);
  if (n < 2) {return h;}
  const std::vector<double> s = arcLengths(pts);
  size_t kb = 0, kf = 0;
  for (size_t k = 0; k < n; ++k) {
    while (kb + 1 < n && s[kb + 1] <= s[k] - p_.heading_window) {++kb;}
    if (kf < k) {kf = k;}
    while (kf + 1 < n && s[kf] < s[k] + p_.heading_window) {++kf;}
    const Point2 & a = pts[std::min(kb, k)];
    const Point2 & b = pts[kf];
    if (std::hypot(b.x - a.x, b.y - a.y) > 1e-6) {
      h[k] = std::atan2(b.y - a.y, b.x - a.x);
    } else {
      h[k] = k > 0 ? h[k - 1] : 0.0;
    }
  }
  return h;
}

std::vector<double> FootprintRepair::clearances(const std::vector<Point2> & pts, bool reverse) const
{
  const std::vector<double> h = headings(pts);
  const std::vector<double> s = arcLengths(pts);
  std::vector<double> c(pts.size(), 1e9);
  for (size_t k = 0; k < pts.size(); ++k) {
    if (s[k] < p_.skip_start || s.back() - s[k] < p_.skip_goal) {continue;}
    c[k] = clearance(pts[k].x, pts[k].y, h[k] + (reverse ? M_PI : 0.0));
  }
  return c;
}

double FootprintRepair::evalCurve(
  const std::vector<Point2> & pts, size_t first, size_t last, double arc_offset, double arc_to_goal,
  bool reverse, double give_up_below) const
{
  const std::vector<double> h = headings(pts);
  const std::vector<double> s = arcLengths(pts);
  double cmin = 1e9;
  for (size_t k = first; k <= last; ++k) {
    if (arc_offset + s[k] < p_.skip_start || arc_to_goal - (s[k] - s[last]) < p_.skip_goal) {continue;}
    cmin = std::min(cmin, clearance(pts[k].x, pts[k].y, h[k] + (reverse ? M_PI : 0.0)));
    if (cmin < give_up_below) {return cmin;}
  }
  return cmin;
}

bool FootprintRepair::sampleHermite(
  const Point2 & p0, double t0, const Point2 & p1, double t1, double a, double b,
  std::vector<Point2> & out) const
{
  const double L = std::hypot(p1.x - p0.x, p1.y - p0.y);
  const double m0x = a * L * std::cos(t0), m0y = a * L * std::sin(t0);
  const double m1x = b * L * std::cos(t1), m1y = b * L * std::sin(t1);
  const int N = 400;
  std::vector<Point2> fine(N + 1);
  for (int k = 0; k <= N; ++k) {
    const double u = static_cast<double>(k) / N, u2 = u * u, u3 = u2 * u;
    const double h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u, h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
    fine[k] = {h00 * p0.x + h10 * m0x + h01 * p1.x + h11 * m1x,
      h00 * p0.y + h10 * m0y + h01 * p1.y + h11 * m1y};
  }
  const std::vector<double> s = arcLengths(fine);
  const double total = s.back();
  if (total < 1e-6) {return false;}
  const int n = std::max(2, static_cast<int>(std::ceil(total / p_.sample_step)));
  out.clear();
  size_t k = 0;
  for (int q = 0; q <= n; ++q) {
    const double target = total * q / n;
    while (k + 1 < fine.size() && s[k + 1] < target) {++k;}
    const size_t k1 = std::min(k + 1, fine.size() - 1);
    const double seg = s[k1] - s[k];
    const double u = seg > 1e-12 ? (target - s[k]) / seg : 0.0;
    out.push_back({fine[k].x + u * (fine[k1].x - fine[k].x), fine[k].y + u * (fine[k1].y - fine[k].y)});
  }
  out.front() = p0;
  out.back() = p1;
  // No loops or kinks: total turning at most the net turn plus 90 deg, no step over ~57 deg.
  double turning = 0.0, prev = 0.0;
  for (size_t q = 1; q < out.size(); ++q) {
    const double hq = std::atan2(out[q].y - out[q - 1].y, out[q].x - out[q - 1].x);
    if (q > 1) {
      const double dq = std::fabs(wrap(hq - prev));
      if (dq > 1.0) {return false;}
      turning += dq;
    }
    prev = hq;
  }
  return turning <= std::fabs(wrap(t1 - t0)) + M_PI / 2;
}

std::vector<PathPose> FootprintRepair::repair(
  const Grid & grid, const std::vector<PathPose> & path, double start_yaw, RepairStats * stats) const
{
  RepairStats local;
  RepairStats & st = stats ? *stats : local;
  st = RepairStats();
  std::vector<PathPose> cur = path;
  if (cur.size() < 3 || footprint_.size() < 3) {return cur;}
  prepare(grid);

  auto xy = [](const std::vector<PathPose> & p) {
      std::vector<Point2> pts(p.size());
      for (size_t k = 0; k < p.size(); ++k) {pts[k] = {p[k].x, p[k].y};}
      return pts;
    };

  // Direction of travel along the plan.
  bool reverse = p_.direction == Direction::kReverse;
  if (p_.direction == Direction::kAuto) {
    std::vector<Point2> pts = xy(cur);
    std::vector<double> s = arcLengths(pts);
    size_t k = 1;
    while (k + 1 < pts.size() && s[k] < 0.3) {++k;}
    const double t = std::atan2(pts[k].y - pts[0].y, pts[k].x - pts[0].x);
    reverse = std::fabs(wrap(start_yaw - t)) > M_PI / 2;
  }
  st.reverse = reverse;

  size_t from = 0;
  char line[256];
  const auto t_start = std::chrono::steady_clock::now();
  auto out_of_time = [&]() {
      return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count() >
             p_.max_time_ms;
    };
  for (int it = 0; it < p_.max_repairs && !st.out_of_time; ++it) {
    const std::vector<Point2> pts = xy(cur);
    const std::vector<double> s = arcLengths(pts);
    const std::vector<double> c = clearances(pts, reverse);
    if (it == 0) {st.worst_before = *std::min_element(c.begin(), c.end());}
    size_t a = from;
    while (a < c.size() && c[a] >= p_.min_clearance) {++a;}
    if (a >= c.size()) {break;}
    size_t b = a;
    for (size_t k = a + 1; k < c.size() && s[k] - s[b] <= p_.merge_gap; ++k) {
      if (c[k] < p_.min_clearance) {b = k;}
    }
    const double worst = *std::min_element(c.begin() + a, c.begin() + b + 1);
    ++st.bad_stretches;
    const std::vector<double> hd = headings(pts);

    // Candidate (start, end) index pairs around the stretch, smallest span first.
    std::vector<std::tuple<double, size_t, size_t>> pairs;
    for (double back : p_.back_steps) {
      size_t si = a;
      while (si > from && s[si] > s[a] - back) {--si;}
      for (double ahead : p_.ahead_steps) {
        size_t ei = b;
        while (ei + 1 < pts.size() && s[ei] < s[b] + ahead) {++ei;}
        if (ei <= si + 1) {continue;}
        pairs.emplace_back(s[ei] - s[si], si, ei);
      }
    }
    std::sort(pairs.begin(), pairs.end());
    pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());

    struct Choice
    {
      double cmin = -1e9;
      size_t si = 0, ei = 0;
      std::vector<Point2> curve;
      double dev = 1e9;
    };
    Choice best, qualified;
    bool found = false;
    std::vector<Point2> curve, eval;
    for (const auto & [span, si, ei] : pairs) {
      (void)span;
      if (out_of_time()) {
        st.out_of_time = true;
        break;
      }
      Choice pair_best;
      bool pair_ok = false;
      size_t lo = si;
      while (lo > 0 && s[lo] > s[si] - p_.heading_window - 1e-9) {--lo;}
      size_t hi = ei;
      while (hi + 1 < pts.size() && s[hi] < s[ei] + p_.heading_window) {++hi;}
      for (double ta : p_.tangent_scales) {
        for (double tb : p_.tangent_scales) {
          if (!sampleHermite(pts[si], hd[si], pts[ei], hd[ei], ta, tb, curve)) {continue;}
          eval.assign(pts.begin() + lo, pts.begin() + si);
          const size_t first = eval.size();
          eval.insert(eval.end(), curve.begin(), curve.end());
          const size_t last = eval.size() - 1;
          eval.insert(eval.end(), pts.begin() + ei + 1, pts.begin() + hi + 1);
          const double give_up = pair_ok ? p_.target_clearance :
            std::min(p_.target_clearance, best.cmin);
          // arc from the curve's end to the goal along the unchanged rest of the plan
          const double to_goal = s.back() - s[ei];
          const double cm = evalCurve(eval, first, last, s[lo], to_goal, reverse, give_up);
          const double dev = std::fabs(ta - 1.0) + std::fabs(tb - 1.0);
          if (cm >= p_.target_clearance) {
            if (!pair_ok || dev < pair_best.dev) {
              pair_best = {cm, si, ei, curve, dev};
              pair_ok = true;
            }
          } else if (cm > best.cmin + 1e-9) {
            best = {cm, si, ei, curve, dev};
          }
        }
      }
      if (pair_ok) {
        qualified = pair_best;
        found = true;
        break;
      }
    }
    const Choice & pick = found ? qualified : best;
    // Taken when it reaches min_clearance; or, short of that, when it removes every overlap and
    // improves the stretch (min_clearance is what to aim for, 0 the hard floor); or, with
    // accept_partial, whenever it improves the stretch at all.
    const bool improves = pick.cmin > worst + 0.005;
    const bool take = !pick.curve.empty() &&
      (pick.cmin >= p_.min_clearance || (pick.cmin >= 0.0 && improves) ||
      (p_.accept_partial && improves));
    if (take) {
      std::vector<PathPose> next(cur.begin(), cur.begin() + pick.si + 1);
      const std::vector<double> ch = headings(pick.curve);
      for (size_t q = 1; q + 1 < pick.curve.size(); ++q) {
        next.push_back({pick.curve[q].x, pick.curve[q].y, ch[q], true});
      }
      const size_t end_index = next.size();
      next.insert(next.end(), cur.begin() + pick.ei, cur.end());
      if (pick.cmin >= std::min(p_.min_clearance, 0.0)) {++st.repaired;} else {++st.improved;}
      std::snprintf(
        line, sizeof(line),
        "stretch (%.2f,%.2f)-(%.2f,%.2f) clearance %.3f -> %.3f m, replaced (%.2f,%.2f)-(%.2f,%.2f) %.2f m%s\n",
        pts[a].x, pts[a].y, pts[b].x, pts[b].y, worst, pick.cmin, pts[pick.si].x, pts[pick.si].y,
        pts[pick.ei].x, pts[pick.ei].y, s[pick.ei] - s[pick.si],
        pick.cmin >= p_.min_clearance ? "" : " (still below min_clearance)");
      st.log += line;
      cur.swap(next);
      from = end_index;
    } else {
      ++st.kept;
      std::snprintf(
        line, sizeof(line),
        "stretch (%.2f,%.2f)-(%.2f,%.2f) clearance %.3f m: best curve %.3f m, kept as planned\n",
        pts[a].x, pts[a].y, pts[b].x, pts[b].y, worst, pick.curve.empty() ? worst : pick.cmin);
      st.log += line;
      from = b + 1;
    }
  }
  if (p_.stop_before_overlap) {stopBeforeOverlap(cur, reverse, st);}
  const std::vector<double> c = clearances(xy(cur), reverse);
  st.worst_after = *std::min_element(c.begin(), c.end());
  return cur;
}

void FootprintRepair::stopBeforeOverlap(
  std::vector<PathPose> & cur, bool reverse, RepairStats & st) const
{
  std::vector<Point2> pts(cur.size());
  for (size_t k = 0; k < cur.size(); ++k) {pts[k] = {cur[k].x, cur[k].y};}
  const std::vector<double> s = arcLengths(pts);
  const std::vector<double> hd = headings(pts);
  const double total = s.back();
  const double flip = reverse ? M_PI : 0.0;
  // First pose in the last stop_window (the goal end included) where the footprint, along its
  // direction of travel, reaches at least stop_overlap into a lethal cell.
  // The direction of travel guessed from the robot's heading holds for a short plan (a replan just
  // before the goal); on a longer one the robot may turn round on the way, so the overlap has to
  // be there with the footprint either way round.
  const bool direction_known = total <= p_.stop_direction_length;
  size_t first_bad = cur.size();
  double depth = 0.0;
  for (size_t k = 0; k < cur.size(); ++k) {
    if (s[k] < p_.skip_start || total - s[k] > p_.stop_window) {continue;}
    double c = clearance(pts[k].x, pts[k].y, hd[k] + flip);
    if (!direction_known) {c = std::max(c, clearance(pts[k].x, pts[k].y, hd[k] + flip + M_PI));}
    if (c <= -p_.stop_overlap) {
      first_bad = k;
      depth = -c;
      break;
    }
  }
  if (first_bad == cur.size()) {return;}
  // Last pose before it with stop_clearance, at most stop_window further back; the robot's own
  // start area counts as clear (it is standing there).
  size_t keep = cur.size();
  for (size_t k = first_bad; k-- > 0; ) {
    if (s[first_bad] - s[k] > p_.stop_window) {break;}
    if (s[k] < p_.skip_start || clearance(pts[k].x, pts[k].y, hd[k] + flip) >= p_.stop_clearance) {
      keep = k;
      break;
    }
  }
  char line[256];
  if (keep == cur.size()) {
    std::snprintf(
      line, sizeof(line), "goal approach blocked at (%.2f,%.2f) (overlap %.3f m), %.2f m before the end: "
      "no clear pose to stop at, kept as planned\n", pts[first_bad].x, pts[first_bad].y, depth,
      total - s[first_bad]);
    st.log += line;
    return;
  }
  keep = std::max<size_t>(keep, 1);  // a plan needs two poses
  st.stopped_short = total - s[keep];
  std::snprintf(
    line, sizeof(line), "goal approach blocked at (%.2f,%.2f) (overlap %.3f m), %.2f m before the end: "
    "plan ends at (%.2f,%.2f), %.2f m short\n", pts[first_bad].x, pts[first_bad].y, depth,
    total - s[first_bad], pts[keep].x, pts[keep].y, st.stopped_short);
  st.log += line;
  cur.resize(keep + 1);
  cur.back().yaw = hd[keep];  // the path's heading (the goal checker's yaw test is symmetric)
  cur.back().repaired = true;
}

}  // namespace jeeves_footprint_repair_planner
