#include "emplan/lonplan.h"
#include "parallel.h"

namespace {
constexpr double kEps = 1e-8;
constexpr double kPositionTolerance = 2e-3;  // 纵向位置约束和插值容差，2 mm。
constexpr double kMotionTolerance = 1e-4;    // 速度、加速度和 jerk 的校验容差。
constexpr double kGap = 1e-3;  // 占用边界也视为碰撞，留出求解器误差。

struct State {
    double s;
    double v;
    double a;
};

enum class Decision { Yield, Pass, Collision };

// 第 i 列到第 i+1 列之间的一块禁行区域，时间相对第 i 列。
struct STBlock {
    double begin;
    double end;
    double min_s;
    double max_s;
    Decision side = Decision::Collision;  // DP 回溯后，给 QP 的占用块标记让行或先行。
};
using STGraph = std::vector<std::vector<STBlock>>;

bool ValidConfig(const LonPlanConfig& c, const VehicleParam& car)
{
    for (double value : {c.dt, c.control_cycle, c.max_speed, c.max_accel, c.max_decel,
                         c.max_jerk, c.sample_s, c.sample_v, c.sample_a, car.length, car.width}) {
        if (!std::isfinite(value) || value <= 0) return false;
    }
    for (double value : {c.buffer_s, c.buffer_l, c.target_speed,
                         c.dp_w_speed, c.dp_w_accel, c.dp_w_jerk, c.qp_w_s, c.qp_w_speed,
                         c.qp_w_accel, c.qp_w_jerk}) {
        if (!std::isfinite(value) || value < 0) return false;
    }
    return c.steps > 0 && c.obstacle_substeps > 0 && c.qp_point_size > 0 && c.target_speed <= c.max_speed &&
           c.control_cycle >= 1e-6 && c.control_cycle <= c.dt;
}

// 匀速平移时，每个时间片扫过的范围形状相同。用障碍物自身坐标系下的
// 半段位移扩大半长、半宽，后续只需把这个包围盒移到各时间片的中点。
bool MakeSweptBox(const Obstacle& obs, double dt, Obstacle& box)
{
    if (!std::isfinite(obs.center.x) || !std::isfinite(obs.center.y) ||
        !std::isfinite(obs.rotation) || !obs.velocity.allFinite() ||
        !std::isfinite(obs.halfExtents.x) || !std::isfinite(obs.halfExtents.y)) return false;
    const double hx = obs.halfExtents.x;
    const double hy = obs.halfExtents.y;
    if (hx <= 0 || hy <= 0) return false;

    const double cs = std::cos(obs.rotation), sn = std::sin(obs.rotation);
    const double vx = obs.velocity.x(), vy = obs.velocity.y();
    box.rotation = obs.rotation;
    box.halfExtents.x = hx + std::abs(vx * cs + vy * sn) * dt * 0.5;
    box.halfExtents.y = hy + std::abs(vy * cs - vx * sn) * dt * 0.5;
    return true;
}

// 同一时间片只合并相交的 S 区间，保留不同障碍物之间可通行的空隙。
void MergeOccupancy(std::vector<STBlock>& column)
{
    std::sort(column.begin(), column.end(), [](const STBlock& a, const STBlock& b) {
        return a.begin == b.begin ? a.min_s < b.min_s : a.begin < b.begin;
    });
    std::vector<STBlock> merged;
    for (const auto& block : column) {
        if (!merged.empty() && merged.back().begin == block.begin &&
            block.min_s <= merged.back().max_s + kEps) {
            merged.back().max_s = std::max(merged.back().max_s, block.max_s);
        } else {
            merged.push_back(block);
        }
    }
    column.swap(merged);
}

bool BuildSTGraph(const LocalTrajectory& path, const ObstacleGroup& obstacles,
                  std::uint64_t start_time, const EmPlanConfig& config, STGraph& graph, std::string& failure)
{
    const auto& c = config.lon;
    const auto& car = config.vehicle;
    const double step = c.dt / c.obstacle_substeps;
    const double half_width = car.width * 0.5 + c.buffer_l;
    const double front = car.frontExtent() + c.buffer_s;
    const double rear = car.rearExtent() + c.buffer_s;
    graph.assign(c.steps, {});

    struct Prediction {
        const Obstacle& obs;
        Obstacle swept;
        double age;
    };
    std::vector<Prediction> predictions;
    predictions.reserve(obstacles.size());
    for (const auto& obs : obstacles) {
        if (obs.type != dynamic_obs) continue;
        Obstacle box{};
        if (!MakeSweptBox(obs, step, box)) {
            failure = fmt::format("lon.st invalid obstacle id={} xy=({},{}) half=({},{}) velocity=({},{})",
                                  obs.id, obs.center.x, obs.center.y, obs.halfExtents.x, obs.halfExtents.y,
                                  obs.velocity.x(), obs.velocity.y());
            return false;
        }
        const double age = obs.observation_time
            ? (static_cast<double>(start_time) - static_cast<double>(*obs.observation_time)) * 1e-6
            : 0.0;
        predictions.push_back({obs, std::move(box), age});
    }
    if (predictions.empty()) return true;

    // 按时间列并行，即使只有一个动态障碍物也能分摊投影开销。每列由一个任务独占。
    std::vector<std::string> errors(c.steps);
    emplan_detail::ParallelFor(c.steps, [&](int col) {
        auto& column = graph[col];
        for (const auto& [obs, swept, age] : predictions) {
            auto box = swept;
            for (int sub = 0; sub < c.obstacle_substeps; ++sub) {
                const int i = col * c.obstacle_substeps + sub;
                // 1. 预测。将观测时刻对齐到规划起点，再匀速预测到时间片中点。
                const double t = age + (i + 0.5) * step;
                box.center.x = obs.center.x + obs.velocity.x() * t;
                box.center.y = obs.center.y + obs.velocity.y() * t;

                // 2. 投影。以横向规划给出的路径为基准，得到该时间片的 SL 包围盒。
                frenet_change::SLBoundary sl;
                if (!frenet_change::BoxSLBoundary(box, path, sl)) {
                    errors[col] = fmt::format("lon.st projection failed id={} col={} sub={} age_s={}",
                                              obs.id, col, sub, age);
                    return;
                }

                // 3. 筛选。自车沿 L=0 行驶，只保留与自车横向范围相交的时间片。
                if (sl.min_l > half_width || sl.max_l < -half_width) continue;

                // 4. 提取。将障碍物的 S 范围扩展为自车参考点的禁行区间。
                const double min_s = std::max(0.0, sl.min_s - front);
                const double max_s = std::min(path.back().s, sl.max_s + rear);
                if (min_s > max_s) continue;

                // 5. 建图。每列默认 0.5 s，块的起止时间相对本列起点。
                column.push_back({sub * step, (sub + 1) * step, min_s, max_s});
            }
        }
        MergeOccupancy(column);
    });
    for (const auto& error : errors) {
        if (!error.empty()) {
            failure = error;
            return false;
        }
    }
    return true;
}

// DP、QP 和最终插值共用分段恒定的 jerk，加速度在相邻两列间线性变化。
State Evaluate(const State& p, double jerk, double t)
{
    return {p.s + t * (p.v + t * (p.a / 2 + t * jerk / 6)),
            p.v + t * (p.a + t * jerk / 2), p.a + t * jerk};
}

// v(t) 非负，故让行只需约束时间片末端，先行只需约束时间片起点。
Decision Classify(const State& p, double jerk, const STBlock& b, double gap)
{
    if (Evaluate(p, jerk, b.end).s <= b.min_s - gap) return Decision::Yield;
    if (Evaluate(p, jerk, b.begin).s >= b.max_s + gap) return Decision::Pass;
    return Decision::Collision;
}

// 统计每条候选边遇到的首个不可行原因，线程之间不共享计数器。
struct Rejections {
    std::size_t distance = 0, kinematics = 0, collision = 0;
};

bool Feasible(const State& p, const State& q, const std::vector<STBlock>& blocks,
              double length, const LonPlanConfig& c, double position_tolerance,
              double motion_tolerance, Rejections& rejected)
{
    const double jerk = (q.a - p.a) / c.dt;
    // 二次速度曲线的三个 Bernstein 控制值为 v0、v0 + a0*dt/2、v1。
    // 同时限制它们，避免两节点之间出现倒车或超速。
    const double middle = p.v + p.a * c.dt / 2;
    if (q.s > length + position_tolerance || q.s < p.s - position_tolerance) {
        ++rejected.distance;
        return false;
    }
    if (std::min({p.v, middle, q.v}) < -motion_tolerance ||
        std::max({p.v, middle, q.v}) > c.max_speed + motion_tolerance ||
        q.a < -c.max_decel - motion_tolerance || q.a > c.max_accel + motion_tolerance ||
        std::abs(jerk) > c.max_jerk + motion_tolerance) {
        ++rejected.kinematics;
        return false;
    }
    // 位置误差最多消耗求解器预留量，不能越过 ST 占用边界。
    const double gap = std::max(kEps, kGap - position_tolerance);
    for (const auto& b : blocks) {
        if (Classify(p, jerk, b, gap) == Decision::Collision) {
            ++rejected.collision;
            return false;
        }
    }
    return true;
}

// 同一位置可能有不同的制动距离，按 (s, v, a) 共同分箱。
// 常规配置直接用三维下标寻址。网格过大或舍入越界时使用稀疏索引。
class StateBins {
public:
    StateBins(double length, const LonPlanConfig& config) : c(config)
    {
        const double ns = std::ceil(length / c.sample_s) + 1;
        const double nv = std::ceil(c.max_speed / c.sample_v) + 2;
        const double decel = std::ceil(c.max_decel / c.sample_a);
        const double na = decel + std::ceil(c.max_accel / c.sample_a) + 1;
        if (ns * nv * na > 1'000'000) return;  // 稠密索引最多分配约 8 MiB
        s_count = static_cast<long>(ns);
        v_count = static_cast<long>(nv);
        a_count = static_cast<long>(na);
        zero_a = static_cast<long>(decel);
        bins.resize(s_count * v_count * a_count);
    }

    void Reset()
    {
        std::fill(bins.begin(), bins.end(), 0);
        sparse.clear();
    }

    // 扩展父节点时并行计算下标，不读写箱内的候选。
    std::size_t Index(const State& point) const
    {
        const auto [s, v, a] = Key(point);
        if (s < 0 || s >= s_count || v < -1 || v >= v_count - 1 ||
            a < -zero_a || a >= a_count - zero_a) return bins.size();
        return (s * v_count + v + 1) * a_count + a + zero_a;
    }

    // 只在串行合并时更新。0 表示空箱，其他值为下一列节点下标加一。
    std::size_t& Slot(std::size_t index, const State& point)
    {
        return index < bins.size() ? bins[index] : sparse[Key(point)];
    }

private:
    std::tuple<long, long, long> Key(const State& point) const
    {
        // 停稳状态独占速度第 0 格，防止被同一分箱内的低速候选覆盖。
        const bool stopped = point.v < kEps && std::abs(point.a) < kEps;
        return {std::lround(point.s / c.sample_s), stopped ? -1L : std::lround(point.v / c.sample_v),
                std::lround(point.a / c.sample_a)};
    }

    const LonPlanConfig& c;
    long s_count = 0, v_count = 0, a_count = 0, zero_a = 0;
    std::vector<std::size_t> bins;
    std::map<std::tuple<long, long, long>, std::size_t> sparse;
};

// ST 速度规划的动态规划阶段。时间按 dt 分列，每列的可达位置由运动学方程生成。
// 从当前状态 (s_i, v_i, a_i) 出发，采样下一列的加速度 a_{i+1}。
// 假设列间 jerk 恒定，与后续 QP 使用同一模型，回溯得到的粗路径供 QP 选取先行或让行约束。
std::vector<State> SearchST(const State& start, double length, const STGraph& graph,
                            const LonPlanConfig& c, std::string& failure)
{
    struct Node {
        State point;         // 当前时刻的实际状态 (s, v, a)，保留未取整的数值
        double cost;         // 从起点到该节点的累计代价
        std::size_t parent;  // 上一列中生成该节点的父节点下标
    };

    struct Candidate {
        Node node;
        std::size_t bin;
    };

    StateBins bins(length, c);
    constexpr std::size_t kBlockSize = 128;
    struct Block {
        std::vector<Candidate> candidates;
        Rejections rejected;
    };
    std::vector<Block> blocks;

    // 1. 起点单独占第 0 列。layers[i] 是 t=i*dt 时的候选，graph[i] 是到下一列之间的禁行区域。
    std::vector<std::vector<Node>> layers(c.steps + 1);
    layers.front().push_back({start, 0.0, 0});
    for (int i = 0; i < c.steps; ++i) {
        auto& next = layers[i+1];
        const auto& current = layers[i];
        next.reserve(current.size());
        bins.Reset();
        auto merge = [&](const Candidate& candidate) {
            const auto& node = candidate.node;
            auto& slot = bins.Slot(candidate.bin, node.point);
            if (!slot) {
                next.push_back(node);
                slot = next.size();
            } else if (node.cost < next[slot - 1].cost) {
                next[slot - 1] = node;
            }
        };

        Rejections rejected;
        auto expand_parent = [&](std::size_t k, Rejections& counts, const auto& emit) {
            const auto& prev = current[k];
            const auto& p = prev.point;

            // 2. 一步内加速度最多变化 max_jerk * dt，再与车辆允许的加减速范围取交集。
            const double lo = std::max(-c.max_decel, p.a - c.max_jerk * c.dt);
            const double hi = std::min(c.max_accel, p.a + c.max_jerk * c.dt);

            // 3. 尝试一条从 p 到下一列的连接。参数 a 是下一列的加速度。
            auto expand = [&](double a) {
                if (a < lo - kEps || a > hi + kEps) return;
                // 加速度线性变化，积分得到 v 和 s。整段曲线都要满足运动学限制并避开 ST 占用块。
                const double jerk = (a - p.a) / c.dt;
                const State q = Evaluate(p, jerk, c.dt);
                if (!Feasible(p, q, graph[i], length, c, kEps, kEps, counts)) return;

                // 在父节点代价上累加本段的速度跟踪误差、加速度和 jerk 惩罚。
                const double dv = q.v - c.target_speed;
                const double cost = prev.cost + c.dt * (c.dp_w_speed * dv * dv +
                    c.dp_w_accel * a * a + c.dp_w_jerk * jerk * jerk);

                // 4. sample_s、sample_v 只决定合并精度，sample_a 还决定加速度的采样间隔。
                emit(Candidate{{q, cost, k}, bins.Index(q)});
            };

            // 枚举 [lo, hi] 内 sample_a 的整数倍，并补上可能落在采样网格之外的两个端点。
            expand(lo);
            for (int j = static_cast<int>(std::floor(lo / c.sample_a)) + 1; j * c.sample_a < hi; ++j) {
                expand(j * c.sample_a);
            }
            expand(hi);
            // 补充巡航和停车候选。若第二步末加速度为 0，两步的速度增量为
            // Δv = (p.a + a)*dt/2 + (a + 0)*dt/2，由此反解第一步末加速度 a。
            // 这里只扩展第一步，第二步能否到达目标仍由下一轮的可行性检查决定。
            expand((c.target_speed - p.v) / c.dt - p.a / 2);
            expand(-p.v / c.dt - p.a / 2);
        };

        // 列间有递推依赖。列内按连续的父节点分块，各任务只写自己的候选缓冲区。
        // 汇合时严格按父节点和采样顺序取每箱最低代价，等代价仍保留原来的第一条边。
        if (current.size() < 2 * kBlockSize) {
            for (std::size_t k = 0; k < current.size(); ++k) expand_parent(k, rejected, merge);
        } else {
            // 分批汇合，限制暂存的候选数，不随整列父节点数量增长。
            constexpr std::size_t kBatchSize = 16 * kBlockSize;
            for (std::size_t base = 0; base < current.size(); base += kBatchSize) {
                const auto size = std::min(current.size() - base, kBatchSize);
                const auto count = (size + kBlockSize - 1) / kBlockSize;
                if (blocks.size() < count) blocks.resize(count);
                emplan_detail::ParallelFor(count, [&](std::size_t block) {
                    auto& buffer = blocks[block].candidates;
                    Rejections counts;
                    buffer.reserve(kBlockSize * 6);
                    buffer.clear();
                    const auto end = std::min(current.size(), base + (block + 1) * kBlockSize);
                    for (auto k = base + block * kBlockSize; k < end; ++k) {
                        expand_parent(k, counts, [&](const Candidate& entry) { buffer.push_back(entry); });
                    }
                    blocks[block].rejected = counts;
                });
                for (std::size_t block = 0; block < count; ++block) {
                    const auto& counts = blocks[block].rejected;
                    rejected.distance += counts.distance;
                    rejected.kinematics += counts.kinematics;
                    rejected.collision += counts.collision;
                    for (const auto& entry : blocks[block].candidates) merge(entry);
                }
            }
        }
        // 所有父节点都无法到达下一列，当前采样下没有覆盖整个规划时域的可行路径。
        if (next.empty()) {
            failure = fmt::format("lon.dp no reachable state col={} t_s={:.3f} path_m={:.3f} parents={} "
                                  "st_blocks={} rejected_distance={} rejected_kinematics={} rejected_collision={}",
                                  i + 1, (i + 1) * c.dt, length, current.size(), graph[i].size(),
                                  rejected.distance, rejected.kinematics, rejected.collision);
            return {};
        }
    }

    // 5. 在最后一列选累计代价最低的节点，沿 parent 逐列回溯，按时间正序写入粗路径。
    const auto& last = layers.back();
    const auto best = std::min_element(last.begin(), last.end(),
                                       [](const Node& a, const Node& b) { return a.cost < b.cost; });
    std::size_t k = best - last.begin();
    std::vector<State> coarse(layers.size());
    for (int i = c.steps; i >= 0; --i) {
        coarse[i] = layers[i][k].point;
        k = layers[i][k].parent;
    }
    return coarse;
}

// 在 DP 每段的恒定 jerk 曲线上插值 s、v、a。6 s 时域默认生成起点和 60 个未来点。
std::vector<State> InterpolateST(const std::vector<State>& coarse, const STGraph& graph,
                                 const LonPlanConfig& dp, const LonPlanConfig& qp,
                                 STGraph& qp_graph, std::string& failure)
{
    std::vector<State> reference(qp.steps + 1);
    for (int i = 0; i < qp.steps; ++i) {
        // 用整数确定所在的 DP 列，避免列边界因浮点舍入落入上一段。
        const auto index = static_cast<std::int64_t>(i) * dp.steps;
        const int col = index / qp.steps;
        const double u = (index % qp.steps) * dp.dt / qp.steps;
        const double jerk = (coarse[col+1].a - coarse[col].a) / dp.dt;
        reference[i] = Evaluate(coarse[col], jerk, u);
    }
    reference.back() = coarse.back();

    // 用原 DP 曲线确定通行侧，再把每个占用块裁到相交的 QP 区间。
    // 即使障碍物时间片与 QP 步长不同，也保持原始占用时间和先行/让行决策。
    qp_graph.assign(qp.steps, {});
    for (int col = 0; col < dp.steps; ++col) {
        const double jerk = (coarse[col+1].a - coarse[col].a) / dp.dt;
        for (const auto& b : graph[col]) {
            const auto side = Classify(coarse[col], jerk, b, kGap - kEps);
            const double begin = col * dp.dt + b.begin;
            const double end = col * dp.dt + b.end;
            if (side == Decision::Collision) {
                failure = fmt::format("lon.qp coarse ST collision col={} time_s=[{},{}] s=[{},{}]",
                                      col, begin, end, b.min_s, b.max_s);
                return {};
            }
            for (int i = static_cast<int>(begin / qp.dt); i < qp.steps && i * qp.dt < end; ++i) {
                const double t = i * qp.dt;
                const double lo = std::max(0.0, begin - t);
                const double hi = std::min(qp.dt, end - t);
                if (hi - lo > kEps) qp_graph[i].push_back({lo, hi, b.min_s, b.max_s, side});
            }
        }
    }
    return reference;
}

// 对整条插值参考曲线一次求解，变量依次为 [s0, v0, a0, s1, v1, a1, ...]。
std::vector<State> OptimizeST(const std::vector<State>& reference, double length,
                              const STGraph& graph, const LonPlanConfig& c, std::string& failure)
{
    const int n = c.steps + 1;
    const int vars = 3 * n;
    int rows = 3 + 3 * n + 4 * c.steps;
    for (const auto& column : graph) rows += static_cast<int>(column.size());
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(vars, vars);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(vars);
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(rows, vars);
    Eigen::VectorXd lower(rows), upper(rows), tolerance(rows);
    int row = 0;
    auto constrain = [&](double lo, double hi, double tol = kMotionTolerance) {
        lower[row] = lo;
        upper[row] = hi;
        tolerance[row] = tol;
        ++row;
    };
    for (double value : {reference.front().s, reference.front().v, reference.front().a}) {
        A(row, row) = 1;
        constrain(value, value, row == 0 ? kPositionTolerance : kMotionTolerance);
    }

    const double dt = c.dt;
    for (int i = 0; i < n; ++i) {
        const int k = 3 * i;
        H(k,k) = 2 * c.qp_w_s;
        g[k] = -2 * c.qp_w_s * reference[i].s;
        H(k+1,k+1) = 2 * c.qp_w_speed;
        g[k+1] = -2 * c.qp_w_speed * c.target_speed;
        H(k+2,k+2) += 2 * c.qp_w_accel;
        A(row,k) = 1;
        constrain(0, length, kPositionTolerance);
        A(row,k+1) = 1;
        constrain(0, c.max_speed);
        A(row,k+2) = 1;
        constrain(-c.max_decel, c.max_accel);
        if (i == n - 1) break;

        const double w = 2 * c.qp_w_jerk / (dt * dt);
        H(k+2,k+2) += w;
        H(k+5,k+5) += w;
        H(k+2,k+5) = H(k+5,k+2) = -w;
        // 位置、速度连续，限制区间内的速度与加加速度。
        A.block<1,6>(row,k) << 1, dt, dt*dt/3, -1, 0, dt*dt/6;
        constrain(0, 0, kPositionTolerance);
        A.block<1,6>(row,k) << 0, 1, dt/2, 0, -1, dt/2;
        constrain(0, 0);
        A(row,k+1) = 1;
        A(row,k+2) = dt/2;
        constrain(0, c.max_speed);
        // 直接约束 jerk，使求解器和后验检查的误差单位一致。
        A(row,k+2) = -1 / dt;
        A(row,k+5) = 1 / dt;
        constrain(-c.max_jerk, c.max_jerk);

        // s(u) = s_i + v_i*u + a_i*u²/2 + (a_{i+1}-a_i)*u³/(6*dt)。
        // 在占用时间片的边界直接约束三次曲线，不把障碍物吸附到最近的整列。
        for (const auto& b : graph[i]) {
            const bool yield = b.side == Decision::Yield;
            const double u = yield ? b.end : b.begin;
            const double f = u*u*u / (6 * dt);
            A.block<1,6>(row,k) << 1, u, u*u/2 - f, 0, 0, f;
            if (yield) constrain(0, b.min_s - kGap, kPositionTolerance);
            else constrain(b.max_s + kGap, length, kPositionTolerance);
        }
    }

    // 按时间步长积分各项代价，避免加密后整体目标的尺度随点数增大。
    H *= dt;
    g *= dt;
    QpSolve solver;
    if (!solver.run(std::move(H), std::move(g), A, lower, upper)) {
        failure = fmt::format("lon.qp {} path_m={:.3f} dp_end_s={:.3f} dp_end_v={:.3f}",
                              solver.failure_reason, length, reference.back().s, reference.back().v);
        return {};
    }
    const auto& x = solver.osqp_solution;
    const Eigen::VectorXd actual = A * x;
    Eigen::Index worst;
    if (((lower - actual).cwiseMax(actual - upper) - tolerance).maxCoeff(&worst) > 0) {
        failure = fmt::format("lon.qp constraint violation row={} value={} bounds=[{},{}] tolerance={}",
                              worst, actual[worst], lower[worst], upper[worst], tolerance[worst]);
        return {};
    }
    std::vector<State> result{reference.front()};
    for (int i = 1; i < n; ++i) {
        const State q{x[3*i], x[3*i+1], x[3*i+2]};
        Rejections rejected;
        if (!Feasible(result.back(), q, graph[i-1], length, c,
                      kPositionTolerance, kMotionTolerance, rejected)) {
            failure = fmt::format("lon.qp postcheck {} col={} s={} v={} a={}",
                                  rejected.collision ? "ST collision" : rejected.distance ? "distance" : "kinematics",
                                  i, q.s, q.v, q.a);
            return {};
        }
        result.push_back(q);
    }
    return result;
}

// 按控制周期将 s(t) 映射回同一条路径。停车时保留位置相同、时间递增的点。
LocalTrajectory SampleTrajectory(Spline2D& spline, const std::vector<State>& speed,
                                 std::uint64_t start_time, const LonPlanConfig& c, EmPlanDiagnostics& stats)
{
    LocalTrajectory result;
    const double horizon = c.steps * c.dt;
    for (std::size_t i = 0; ; ++i) {
        const double t = std::min(i * c.control_cycle, horizon);
        // 例如 0.3 / 0.1 可能略小于 3，节点时刻应取新一段的 jerk。
        const int col = std::min(static_cast<int>(t / c.dt + kEps), c.steps - 1);
        const double jerk = (speed[col+1].a - speed[col].a) / c.dt;
        const auto state = t >= horizon ? speed.back() :
            Evaluate(speed[col], jerk, std::max(0.0, t - col * c.dt));
        const double prev_s = result.empty() ? 0.0 : result.back().s;
        if (state.s < prev_s - kPositionTolerance || state.s > spline.s.back() + kPositionTolerance ||
            state.v < -kMotionTolerance || state.v > c.max_speed + kMotionTolerance) {
            return stats.Fail(fmt::format("lon.output invalid sample t_s={} prev_s={} s={} v={} path_m={}",
                                          t, prev_s, state.s, state.v, spline.s.back()));
        }
        const auto us = static_cast<std::uint64_t>(std::llround(t * 1e6));
        if (us > std::numeric_limits<std::uint64_t>::max() - start_time) {
            return stats.Fail("lon.output timestamp overflow");
        }
        if (!result.empty() && result.back().time == start_time + us) break;
        auto& p = result.emplace_back();
        p.time = start_time + us;
        p.s = std::clamp(state.s, prev_s, spline.s.back());
        p.v = p.s_d = std::clamp(state.v, 0.0, c.max_speed);
        p.a = p.s_dd = state.a;
        p.s_ddd = jerk;
        const auto xy = spline.CalcPosition(p.s);
        p.x = xy.first;
        p.y = xy.second;
        p.yaw = spline.CalcYaw(p.s);
        p.cur = spline.CalcCurvature(p.s);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
            !std::isfinite(p.yaw) || !std::isfinite(p.cur)) {
            return stats.Fail(fmt::format("lon.output invalid Cartesian point t_s={} s={}", t, p.s));
        }
        const double cs = std::cos(p.yaw), sn = std::sin(p.yaw);
        p.dot_yaw = p.cur * p.v;
        p.vx = p.v * cs;
        p.vy = p.v * sn;
        p.ax = p.a * cs - p.v * p.dot_yaw * sn;
        p.ay = p.a * sn + p.v * p.dot_yaw * cs;
        if (t >= horizon) break;
    }
    return result;
}
}  // namespace

LocalTrajectory LonPlan::Run(const LocalTrajectory& path, const ObstacleGroup& obstacles,
                             EmPlanDiagnostics* diagnostics) const
{
    EmPlanDiagnostics local;
    auto& stats = diagnostics ? *diagnostics : local;
    stats.lon = {};
    stats.st_blocks = 0;
    stats.failure.clear();
    PlanTimer total(stats.lon.total_ms);
    PlanTimer stage(stats.lon.prepare_ms);
    const auto& c = config_.lon;
    if (path.size() < 2) return stats.Fail("lon.input path too short");
    if (!ValidConfig(c, config_.vehicle)) return stats.Fail("lon.input invalid config");
    const auto& start = path.front();
    if (!std::isfinite(start.v) || !std::isfinite(start.a) ||
        start.v < 0 || start.v > c.max_speed ||
        start.a < -c.max_decel || start.a > c.max_accel) {
        return stats.Fail(fmt::format("lon.input invalid v={} a={} v_limits=[0,{}] a_limits=[{},{}]",
                                      start.v, start.a, c.max_speed, -c.max_decel, c.max_accel));
    }

    // 横向规划输出的 s 属于原道路中心线，ST 原点为本次传入路径的首点。
    std::vector<double> x, y;
    for (const auto& p : path) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return stats.Fail("lon.input non-finite path");
        if (!x.empty() && std::hypot(p.x - x.back(), p.y - y.back()) < 1e-6) continue;
        x.push_back(p.x);
        y.push_back(p.y);
    }
    if (x.size() < 2) return stats.Fail("lon.input fewer than two distinct path points");
    Spline2D spline(x, y);
    const double length = spline.s.back();
    if (!std::isfinite(length) || length <= 0) return stats.Fail("lon.input invalid spline length");
    const auto reference = frenet_change::SampleReference(spline);
    stage.Next(stats.lon.obstacles_ms);
    STGraph graph;
    if (!BuildSTGraph(reference, obstacles, start.time, config_, graph, stats.failure)) return {};
    for (const auto& column : graph) stats.st_blocks += column.size();
    stage.Next(stats.lon.dp_ms);
    const auto coarse = SearchST({0, start.v, start.a}, length, graph, c, stats.failure);
    if (coarse.empty()) return {};
    stage.Next(stats.lon.qp_ms);
    auto qp = c;
    qp.steps = c.qp_point_size;
    qp.dt = c.steps * c.dt / qp.steps;
    STGraph qp_graph;
    const auto qp_reference = InterpolateST(coarse, graph, c, qp, qp_graph, stats.failure);
    if (qp_reference.empty()) return {};
    const auto speed = OptimizeST(qp_reference, length, qp_graph, qp, stats.failure);
    if (speed.empty()) return {};
    stage.Next(stats.lon.output_ms);
    return SampleTrajectory(spline, speed, start.time, qp, stats);
}
