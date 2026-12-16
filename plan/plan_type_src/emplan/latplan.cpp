#include "emplan/latplan.h"
#include "parallel.h"
#include <string_view>

namespace {
using frenet_change::SLBoundary;
constexpr double kEpsilon = 1e-6;
constexpr double kClearance = 0.1;  // 与车道边界检查一致，车身两侧各预留 0.1 m。
constexpr double kInfinity = std::numeric_limits<double>::infinity();

struct Interval {
    double lower;
    double upper;
};

struct StaticBox {
    SLBoundary box;
    ObsStatus side;
    std::string_view id;
};

bool ValidConfig(const EmPlanConfig& config)
{
    const auto& dp = config.lat.dp;
    const auto& qp = config.lat.qp;
    if (dp.rows < 1 || dp.cols < 1 || qp.size < 2 || dp.sample_s <= 0 ||
        dp.sample_l <= 0 || config.vehicle.width <= 0 || config.vehicle.length <= 0) {
        return false;
    }
    for (double value : {dp.sample_s, dp.sample_l, dp.w_cost_dl, dp.w_cost_ddl, dp.w_cost_dddl,
                         dp.w_cost_ref, dp.w_cost_obs, qp.w_cost_dl, qp.w_cost_ddl, qp.w_cost_dddl,
                         qp.w_cost_ref, qp.w_cost_center, qp.w_cost_end_l, qp.w_cost_end_dl,
                         qp.w_cost_end_ddl, config.vehicle.length, config.vehicle.width, qp.dl_max,
                         qp.ddl_max, qp.delta_dl_max, qp.delta_ddl_max}) {
        if (!std::isfinite(value) || value < 0.0) return false;
    }
    return true;
}

// 左右边界与参考线可以有不同的采样密度、起点和方向。
LocalTrajectory ProjectEdge(const LocalTrajectory& edge, const LocalTrajectory& reference)
{
    LocalTrajectory result;
    result.reserve(edge.size());
    for (const auto& point : edge) {
        Position sl{};
        if (!frenet_change::ProjectToSL(point.x, point.y, reference, sl.s, sl.l)) return {};
        result.push_back(sl);
    }
    std::sort(result.begin(), result.end(), [](const auto& a, const auto& b) { return a.s < b.s; });
    if (result.size() < 2 || result.back().s - result.front().s < kEpsilon) return {};
    return result;
}

double OffsetAt(const LocalTrajectory& path, double s)
{
    const auto it = std::lower_bound(path.begin(), path.end(), s,
                                     [](const auto& point, double s) { return point.s < s; });
    if (it == path.begin()) return it->l;
    if (it == path.end()) return path.back().l;
    const auto& prev = *(it - 1);
    return prev.l + (it->l - prev.l) * (s - prev.s) / (it->s - prev.s);
}

struct Road {
    LocalTrajectory left;
    LocalTrajectory right;
    double half_width;

    Interval Bounds(double s) const
    {
        return {OffsetAt(right, s) + half_width, OffsetAt(left, s) - half_width};
    }
};

QuinticPolynomial Connect(const Position& a, const Position& b)
{
    // 每段以自身起点为原点，避免较大绝对 s 的高次项影响求解精度。
    return QuinticPolynomial(a.l, a.l_ds, a.l_dds, b.l, b.l_ds, b.l_dds, 0, b.s - a.s);
}

double TransitionCost(const Position& a, const Position& b, const Road& road,
                      const std::vector<StaticBox>& boxes, const DPConfig& dp)
{
    auto curve = Connect(a, b);
    double cost = 0;
    const int count = std::max(10, static_cast<int>(std::ceil(b.s - a.s)));
    for (int i = 1; i <= count; ++i) {
        const double u = (b.s - a.s) * i / count;
        const double s = a.s + u;
        const double l = curve.CalcPoint(u);
        const auto bounds = road.Bounds(s);
        if (l < bounds.lower || l > bounds.upper) return kInfinity;

        const double dl = curve.CalcFirstDerivative(u);
        const double ddl = curve.CalcSecondDerivative(u);
        const double dddl = curve.CalcThirdDerivative(u);
        cost += dp.w_cost_ref * l * l + dp.w_cost_dl * dl * dl +
                dp.w_cost_ddl * ddl * ddl + dp.w_cost_dddl * dddl * dddl;
        for (const auto& obstacle : boxes) {
            const auto& box = obstacle.box;
            const double ds = s - std::clamp(s, box.min_s, box.max_s);
            const double gap = std::abs(l - std::clamp(l, box.min_l, box.max_l)) - road.half_width;
            const double dist2 = ds * ds + std::max(0.0, gap) * std::max(0.0, gap);
            if (dist2 == 0) cost += dp.w_cost_obs;
            else if (dist2 < 16) cost += 1000.0 / (1.0 + dist2);
        }
    }
    return cost;
}

LocalTrajectory SearchPath(const Position& start, double end_s, const Road& road,
                           const std::vector<StaticBox>& boxes, const DPConfig& dp, std::string& failure)
{
    struct Node {
        Position point{};
        double cost = kInfinity;
        int parent = -1;
    };
    std::vector<std::vector<Node>> grid(1);
    grid.front().push_back({start, 0.0, -1});
    for (int col = 1; col <= dp.cols; ++col) {
        const double s = std::min(end_s, start.s + col * dp.sample_s);
        const auto limits = road.Bounds(s);
        // 同列各行只读上一列。独立写入后按行号压缩，保持等代价时的选路顺序。
        std::vector<Node> next(dp.rows);
        auto evaluate_row = [&](int row) {
            auto& node = next[row];
            node.point.s = s;
            node.point.l = (dp.rows / 2 - row) * dp.sample_l;
            if (node.point.l < limits.lower || node.point.l > limits.upper) return;
            const auto& prev = grid.back();
            for (std::size_t k = 0; k < prev.size(); ++k) {
                const double cost = prev[k].cost +
                    TransitionCost(prev[k].point, node.point, road, boxes, dp);
                if (cost < node.cost) {
                    node.cost = cost;
                    node.parent = static_cast<int>(k);
                }
            }
        };
        if (dp.rows * grid.back().size() >= 16) {
            emplan_detail::ParallelFor(dp.rows, evaluate_row);
        } else {
            for (int row = 0; row < dp.rows; ++row) evaluate_row(row);
        }
        next.erase(std::remove_if(next.begin(), next.end(),
                                  [](const Node& node) { return node.parent < 0; }), next.end());
        if (next.empty()) {
            failure = fmt::format("lat.dp no reachable row col={} s={:.3f} bounds=[{:.3f},{:.3f}] parents={} rows={}",
                                  col, s, limits.lower, limits.upper, grid.back().size(), dp.rows);
            return {};
        }
        grid.push_back(std::move(next));
        if (s >= end_s - kEpsilon) break;
    }

    const auto& last = grid.back();
    auto best = std::min_element(last.begin(), last.end(),
                                 [](const Node& a, const Node& b) { return a.cost < b.cost; });
    int index = static_cast<int>(best - last.begin());
    LocalTrajectory path(grid.size());
    for (int i = static_cast<int>(grid.size()) - 1; i >= 0; --i) {
        const auto& node = grid[i][index];
        path[i] = node.point;
        index = node.parent;
    }
    return path;
}

// 在 QP 网格上插值 DP 结果，保留起点与实际可用路段的终点。
LocalTrajectory Interpolate(const LocalTrajectory& path, int count)
{
    LocalTrajectory result(count);
    const double step = (path.back().s - path.front().s) / (count - 1);
    std::size_t segment = 0;
    auto curve = Connect(path[0], path[1]);
    for (int i = 0; i < count; ++i) {
        auto& p = result[i];
        p.s = i == count - 1 ? path.back().s : path.front().s + i * step;
        while (segment + 2 < path.size() && p.s > path[segment + 1].s) {
            ++segment;
            curve = Connect(path[segment], path[segment + 1]);
        }
        const double u = p.s - path[segment].s;
        p.l = curve.CalcPoint(u);
        p.l_ds = curve.CalcFirstDerivative(u);
        p.l_dds = curve.CalcSecondDerivative(u);
    }
    result.front() = path.front();
    result.back() = path.back();
    return result;
}

// 每个障碍物仅决定一次绕行方向，整个车身经过它时保持同一侧。
bool BuildCorridor(const LocalTrajectory& dp_path, const Road& road,
                   std::vector<StaticBox>& boxes, std::string& failure)
{
    for (auto& obstacle : boxes) {
        const auto& box = obstacle.box;
        const double mid = (box.min_s + box.max_s) * 0.5;
        const auto bounds = road.Bounds(mid);
        const bool left = box.max_l + road.half_width <= bounds.upper;
        const bool right = box.min_l - road.half_width >= bounds.lower;
        if (!left && !right) {
            failure = fmt::format("lat.corridor blocked obs={} s=[{:.3f},{:.3f}] l=[{:.3f},{:.3f}] "
                                  "road_l=[{:.3f},{:.3f}] half_width={:.3f}", obstacle.id,
                                  box.min_s, box.max_s, box.min_l, box.max_l,
                                  bounds.lower, bounds.upper, road.half_width);
            return false;
        }
        if (obstacle.side != handled_left && obstacle.side != handled_right) {
            const bool prefer_left = OffsetAt(dp_path, mid) >= (box.min_l + box.max_l) * 0.5;
            obstacle.side = left && (!right || prefer_left) ? handled_left : handled_right;
        }
    }
    return true;
}

Interval CorridorAt(double s, double before, double after, const Road& road,
                    const std::vector<StaticBox>& boxes)
{
    auto bounds = road.Bounds(s);
    for (const auto& obstacle : boxes) {
        const auto& box = obstacle.box;
        if (s + after < box.min_s || s - before > box.max_s) continue;
        if (obstacle.side == handled_left) {
            bounds.lower = std::max(bounds.lower, box.max_l + road.half_width);
        } else {
            bounds.upper = std::min(bounds.upper, box.min_l - road.half_width);
        }
    }
    return bounds;
}

bool Optimize(LocalTrajectory& path, const Road& road, const std::vector<StaticBox>& boxes,
              const QPConfig& qp, const VehicleParam& vehicle, std::string& failure)
{
    const int n = static_cast<int>(path.size());
    const double ds = (path.back().s - path.front().s) / (n - 1);
    // 每个节点的变量依次为 l、dl/ds、d²l/ds²。相邻节点之间假设三阶导数为常量。
    const int vars = 3 * n;
    const int rows = 5 * n + 4 * (n - 1) + 3;
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(vars, vars);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(vars);
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(rows, vars);
    Eigen::VectorXd lower(rows), upper(rows);
    int row = 0;
    auto constrain = [&](double lo, double hi) {
        lower[row] = lo;
        upper[row] = hi;
        ++row;
    };
    for (double value : {path.front().l, path.front().l_ds, path.front().l_dds}) {
        A(row, row) = 1;
        constrain(value, value);
    }

    for (int i = 0; i < n; ++i) {
        const int k = 3 * i;
        const double s = path[i].s;
        const auto center = CorridorAt(s, vehicle.rearExtent(), vehicle.frontExtent(), road, boxes);
        H(k,k) += 2 * (qp.w_cost_ref + qp.w_cost_center);
        H(k+1,k+1) += 2 * qp.w_cost_dl;
        H(k+2,k+2) += 2 * qp.w_cost_ddl;
        g(k) = -qp.w_cost_center * (center.lower + center.upper);

        // 车辆参考点、车头、车尾的横向包络。将位于两个网格点间的窄障碍物也纳入约束。
        for (double offset : {0.0, vehicle.frontExtent(), -vehicle.rearExtent()}) {
            const double half_step = i == 0 ? 0 : ds/2;
            const auto interval = CorridorAt(s + offset, half_step, half_step, road, boxes);
            if (interval.lower > interval.upper) {
                failure = fmt::format("lat.qp empty corridor node={} s={:.3f} offset={:.3f} lower={} upper={}",
                                      i, s, offset, interval.lower, interval.upper);
                return false;
            }
            A(row,k) = 1;
            A(row,k+1) = offset;
            constrain(interval.lower, interval.upper);
        }
        A(row,k+1) = 1;
        constrain(-qp.dl_max, qp.dl_max);
        A(row,k+2) = 1;
        constrain(-qp.ddl_max, qp.ddl_max);
        if (i == n - 1) break;

        const double w = 2 * qp.w_cost_dddl / (ds * ds);
        H(k+2,k+2) += w;
        H(k+5,k+5) += w;
        H(k+2,k+5) = H(k+5,k+2) = -w;
        A.block<1,6>(row,k) << 1, ds, ds*ds/3, -1, 0, ds*ds/6;
        constrain(0, 0);
        A.block<1,6>(row,k) << 0, 1, ds/2, 0, -1, ds/2;
        constrain(0, 0);
        A(row,k+1) = -1;
        A(row,k+4) = 1;
        constrain(-qp.delta_dl_max, qp.delta_dl_max);
        A(row,k+2) = -1;
        A(row,k+5) = 1;
        constrain(-qp.delta_ddl_max, qp.delta_ddl_max);
    }
    H(vars-3,vars-3) += 2 * qp.w_cost_end_l;
    H(vars-2,vars-2) += 2 * qp.w_cost_end_dl;
    H(vars-1,vars-1) += 2 * qp.w_cost_end_ddl;
    QpSolve solver;
    if (!solver.run(std::move(H), std::move(g), A, lower, upper)) {
        const auto& p = path.front();
        failure = fmt::format("lat.qp {} start_sl=({:.4f},{:.4f}) dl={:.4f} ddl={:.4f}",
                              solver.failure_reason, p.s, p.l, p.l_ds, p.l_dds);
        // 起点被等式锁定。若它与车辆包络约束冲突，后续节点无法消除这项冲突。
        for (double offset : {0.0, vehicle.frontExtent(), -vehicle.rearExtent()}) {
            const auto bounds = CorridorAt(p.s + offset, 0, 0, road, boxes);
            const double value = p.l + offset * p.l_ds;
            if (value < bounds.lower || value > bounds.upper) {
                const char* part = offset == 0 ? "reference" : offset > 0 ? "front" : "rear";
                failure += fmt::format(" start_conflict={} value={} bounds=[{},{}]",
                                       part, value, bounds.lower, bounds.upper);
            }
        }
        return false;
    }
    const auto& x = solver.osqp_solution;
    const Eigen::VectorXd actual = A * x;
    Eigen::Index worst;
    if ((lower - actual).cwiseMax(actual - upper).maxCoeff(&worst) > 1e-4) {
        failure = fmt::format("lat.qp constraint violation row={} value={} bounds=[{},{}]",
                              worst, actual[worst], lower[worst], upper[worst]);
        return false;
    }
    for (int i = 1; i < n; ++i) {
        path[i].l = x[3*i];
        path[i].l_ds = x[3*i+1];
        path[i].l_dds = x[3*i+2];
    }
    return true;
}

bool ToCartesian(Position& point, Spline2D& spline)
{
    const auto xy = spline.CalcPosition(point.s);
    const double yaw = spline.CalcYaw(point.s);
    const double kappa = spline.CalcCurvature(point.s);
    const double scale = 1 - kappa * point.l;
    if (!(scale > kEpsilon)) return false;
    const double delta = std::atan2(point.l_ds, scale);
    const double c = std::cos(delta);
    point.x = xy.first - point.l * std::sin(yaw);
    point.y = xy.second + point.l * std::cos(yaw);
    point.yaw = std::remainder(yaw + delta, 2 * M_PI);
    // 与公共 Frenet 转换保持一致，忽略参考线曲率变化率。
    point.cur = ((point.l_dds + kappa * point.l_ds * std::tan(delta)) * c*c / scale + kappa) * c / scale;
    return std::isfinite(point.x) && std::isfinite(point.y) &&
           std::isfinite(point.yaw) && std::isfinite(point.cur);
}
}  // namespace

LocalTrajectory LatPlan::Run(const Position& start_point, const LocalTrajectory& ref_line,
                             const LocalTrajectory& left_bound, const LocalTrajectory& right_bound,
                             const ObstacleGroup& obstacles, EmPlanDiagnostics* diagnostics) const
{
    EmPlanDiagnostics local;
    auto& stats = diagnostics ? *diagnostics : local;
    stats.lat = {};
    stats.corridor_ms = -1;
    stats.static_kept = 0;
    stats.failure.clear();
    PlanTimer total(stats.lat.total_ms);
    PlanTimer stage(stats.lat.prepare_ms);
    if (!ValidConfig(config_)) return stats.Fail("lat.input invalid config");
    if (!std::isfinite(start_point.x) || !std::isfinite(start_point.y) ||
        !std::isfinite(start_point.yaw)) return stats.Fail("lat.input non-finite start pose");
    const auto& dp = config_.lat.dp;
    const auto& qp = config_.lat.qp;
    const auto& vehicle = config_.vehicle;
    std::vector<double> x, y;
    for (const auto& p : ref_line) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return stats.Fail("lat.input non-finite reference");
        if (!x.empty() && std::hypot(p.x - x.back(), p.y - y.back()) < kEpsilon) continue;
        x.push_back(p.x);
        y.push_back(p.y);
    }
    if (x.size() < 2) return stats.Fail("lat.input fewer than two distinct reference points");
    Spline2D spline(x, y);
    const auto reference = frenet_change::SampleReference(spline);
    // 与样条共用 s，不对平滑后的离散点再次累加弦长。
    std::vector<double> stations;
    for (const auto& point : reference) stations.push_back(point.s);
    int match = 0;
    bool new_path = true;
    match = frenet_change::AcquireMatchIdx(start_point.x, start_point.y, reference, match, new_path);
    if (match < 0) return stats.Fail("lat.match no reference point");
    auto start = frenet_change::Cartesian2Frenet(start_point, reference, match, stations);
    if (!std::isfinite(start.s) || !std::isfinite(start.l) || !std::isfinite(start.l_ds) ||
        !std::isfinite(start.l_dds) || start.s < -kEpsilon) {
        return stats.Fail(fmt::format("lat.match invalid s={} l={} dl={} ddl={}",
                                      start.s, start.l, start.l_ds, start.l_dds));
    }
    start.s = std::max(0.0, start.s);

    stage.Next(stats.lat.obstacles_ms);
    // 左右边界和各静态障碍物的投影互不依赖。按输入下标存放结果，避免并发追加。
    Road road{{}, {}, vehicle.width * 0.5 + kClearance};
    std::vector<SLBoundary> projected(obstacles.size());
    std::vector<char> valid(obstacles.size(), false);
    emplan_detail::ParallelFor(obstacles.size() + 2, [&](std::size_t task) {
        if (task == 0) {
            road.left = ProjectEdge(left_bound, reference);
        } else if (task == 1) {
            road.right = ProjectEdge(right_bound, reference);
        } else {
            const auto i = task - 2;
            const auto& box = obstacles[i];
            if (box.type == dynamic_obs) return;
            if (!std::isfinite(box.halfExtents.x) || !std::isfinite(box.halfExtents.y) ||
                !std::isfinite(box.rotation) || box.halfExtents.x <= 0 || box.halfExtents.y <= 0) return;
            valid[i] = frenet_change::BoxSLBoundary(box, reference, projected[i]);
        }
    });
    if (road.left.empty() || road.right.empty()) {
        return stats.Fail(fmt::format("lat.projection invalid boundaries left={} right={}",
                                      road.left.size(), road.right.size()));
    }

    const double end = std::min({spline.s.back(), road.left.back().s, road.right.back().s,
                                 start.s + dp.cols * dp.sample_s});
    if (end - start.s < kEpsilon) {
        return stats.Fail(fmt::format("lat.match no remaining road start_s={} end_s={}", start.s, end));
    }
    std::vector<StaticBox> boxes;
    boxes.reserve(obstacles.size());
    for (std::size_t i = 0; i < obstacles.size(); ++i) {
        const auto& box = obstacles[i];
        if (box.type == dynamic_obs) continue;
        if (!valid[i]) {
            return stats.Fail(fmt::format("lat.projection invalid obstacle index={} id={} xy=({},{}) half=({},{})",
                                          i, box.id, box.center.x, box.center.y, box.halfExtents.x, box.halfExtents.y));
        }
        const auto& sl = projected[i];
        if (sl.max_s < start.s - vehicle.rearExtent() || sl.min_s > end + vehicle.frontExtent()) continue;
        boxes.push_back({sl, box.obs_status, box.id});
    }

    stats.static_kept = boxes.size();
    stage.Next(stats.lat.dp_ms);
    const auto coarse = SearchPath(start, end, road, boxes, dp, stats.failure);
    if (coarse.empty()) return {};
    stage.Next(stats.corridor_ms);
    const int count = std::min(qp.size, static_cast<int>(std::ceil(end - start.s)) + 1);
    auto path = Interpolate(coarse, count);
    if (!BuildCorridor(path, road, boxes, stats.failure)) return {};
    stage.Next(stats.lat.qp_ms);
    if (!Optimize(path, road, boxes, qp, vehicle, stats.failure)) return {};
    stage.Next(stats.lat.output_ms);
    for (auto& p : path) {
        if (!ToCartesian(p, spline)) {
            return stats.Fail(fmt::format("lat.output invalid Cartesian point s={} l={}", p.s, p.l));
        }
    }
    return path;
}
