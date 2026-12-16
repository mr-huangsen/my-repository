#include "plan.h"
#include <algorithm>
#include <limits>
#include <utility>

namespace {

using Clock = std::chrono::steady_clock;

double Milliseconds(Clock::time_point begin, Clock::time_point end)
{
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

std::string EmTiming(const EmPlanDiagnostics& d)
{
    // 横向边界和静态障碍物并行投影，共用 lat_project_filter_ms 这段墙钟时间。
    return fmt::format(" static={} dynamic={} static_kept={} st_blocks={} classify_ms={:.3f}"
                       " lat_ms={:.3f} lat_prepare_ms={:.3f} lat_project_filter_ms={:.3f} lat_dp_ms={:.3f}"
                       " lat_corridor_ms={:.3f} lat_qp_ms={:.3f} lat_output_ms={:.3f}"
                       " lon_ms={:.3f} lon_prepare_ms={:.3f} lon_st_graph_ms={:.3f} lon_dp_ms={:.3f}"
                       " lon_qp_ms={:.3f} lon_sample_ms={:.3f}",
                       d.static_count, d.dynamic_count, d.static_kept, d.st_blocks, d.classify_ms,
                       d.lat.total_ms, d.lat.prepare_ms, d.lat.obstacles_ms, d.lat.dp_ms,
                       d.corridor_ms, d.lat.qp_ms, d.lat.output_ms,
                       d.lon.total_ms, d.lon.prepare_ms, d.lon.obstacles_ms, d.lon.dp_ms,
                       d.lon.qp_ms, d.lon.output_ms);
}

double SquaredDistance(const Position& a, const Position& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return dx * dx + dy * dy;
}

int FindClosestLinePoint(const LocalTrajectory& path, const Position& position,
                         bool is_new_line, int last_match_index)
{
    if (path.empty()) {
        return -1;
    }

    std::size_t begin = 0;
    std::size_t end = path.size();
    if (!is_new_line && last_match_index >= 0 &&
        static_cast<std::size_t>(last_match_index) < path.size()) {
        constexpr std::size_t search_radius = 20;
        const auto previous = static_cast<std::size_t>(last_match_index);
        begin = previous > search_radius ? previous - search_radius : 0;
        end = previous + std::min(search_radius + 1, path.size() - previous);
    }

    int closest = -1;
    double min_squared_distance = std::numeric_limits<double>::infinity();
    const auto search = [&](std::size_t first, std::size_t last) {
        for (auto i = first; i < last; ++i) {
            const double distance = SquaredDistance(path[i], position);
            if (distance < min_squared_distance) {
                min_squared_distance = distance;
                closest = static_cast<int>(i);
            }
        }
    };
    search(begin, end);

    // 局部最优点落在搜索窗口边缘时，车辆可能已超出窗口，重新全局匹配。
    if (closest < 0 || (begin > 0 && static_cast<std::size_t>(closest) == begin) ||
        (end < path.size() && static_cast<std::size_t>(closest) == end - 1)) {
        closest = -1;
        min_squared_distance = std::numeric_limits<double>::infinity();
        search(0, path.size());
    }
    return closest;
}

} // namespace

Plan::Plan(rclcpp::Node::SharedPtr nh):nh(nh)
{    
    auto* pool = DataPool::getInstance();
    if (pool->plan_type == 3) {
        emplan_ptr = std::make_unique<EmPlanner>(pool->get_emplan_config());
    }
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(DataPool::getInstance()->run_dt));
    run_timer = rclcpp::create_timer(nh, nh->get_clock(), period,
                                   std::bind(&Plan::run, this));
    trajectory_path_pub = nh->create_publisher<igv_msgs::msg::LocalTrajectory>("/trajectory_path",5);
    start_point_pub = nh->create_publisher<geometry_msgs::msg::PoseStamped>("/plan_start_point",5);
    path_pub_ptr = nh->create_publisher<nav_msgs::msg::Path>("/visualized_trajectory_path",5);
    smooth_path_ptr = nh->create_publisher<nav_msgs::msg::Path>("/smooth_path",5);
}
void Plan::run()
{
    const auto cycle_start = Clock::now();
    const auto frame = ++plan_frame_;
    auto* pool = DataPool::getInstance();
    const int type = pool->plan_type;
    auto m_left_bound = pool->get_left_bound();
    auto m_right_bound = pool->get_right_bound();
    auto m_obstacle_group = pool->get_obstacle_group();
    auto m_ref_line = pool->get_ref_line();
    auto m_occupancy_grid = pool->get_occupancy_grid();
    auto m_current_position = pool->get_currect_position();

    // 消息新鲜度继续使用 ROS 时间，计算耗时使用不受仿真时钟暂停影响的 steady_clock。
    const double age = nh->now().seconds() - pool->location_receive_time.seconds();
    const char* input_error = nullptr;
    if (age > 0.2) input_error = "stale location";
    else if (m_ref_line.empty()) input_error = "missing reference";
    else if (m_left_bound.empty()) input_error = "missing left bound";
    else if (m_right_bound.empty()) input_error = "missing right bound";
    if (input_error) {
        LOG_ERROR("plan_failed frame={} type={} reason=input.{} location_age_s={:.4f} "
                  "ref={} left={} right={} cycle_ms={:.3f}",
                  frame, type, input_error, age, m_ref_line.size(), m_left_bound.size(),
                  m_right_bound.size(), Milliseconds(cycle_start, Clock::now()));
        return;
    }

    //判断是否到达目标点    
    if(is_arrive(m_current_position,m_ref_line))
    {
        trajectory_path.flag_stop = 2;
        trajectory_path.waypoint.clear();
        VisualizationPath();
        LOG_INFO("plan_timing frame={} type={} status=arrived cycle_ms={:.3f}",
                 frame, type, Milliseconds(cycle_start, Clock::now()));
        return;
    }

    //获取当前规划所需的路段中心线与边界
    auto line_section = GetLineSection(m_ref_line, m_left_bound, m_right_bound, m_current_position);
    const auto& ref_line_section = std::get<0>(line_section);
    const auto& left_bound_section = std::get<1>(line_section);
    const auto& right_bound_section = std::get<2>(line_section);
    
    // 获取规划的起始点、待拼接轨迹
    start_plan_point = GetStartPlanPoint(m_current_position, last_local_trajectory, DataPool::getInstance()->run_dt);
    LOG_INFO("plan_start frame={} x={} y={} yaw={} v={} a={}", frame, start_plan_point.x,
             start_plan_point.y, start_plan_point.yaw, start_plan_point.v, start_plan_point.a);

    //规划局部路径
    EmPlanDiagnostics diagnostics;
    const auto plan_start = Clock::now();
    if(type == 1)//（lattic plan）
    {
        plan_result = lattic_plan_ptr->run(start_plan_point, ref_line_section, left_bound_section, right_bound_section, m_obstacle_group);
        smooth_path = lattic_plan_ptr->smooth_path;
    }else if(type == 2)// ilqr plan
    {
        Eigen::Vector4d x0 = {start_plan_point.x, start_plan_point.y, start_plan_point.v, start_plan_point.yaw};
        
        ReferenceLine ref_waypoints(ref_line_section);
        double target_v = DataPool::getInstance()->get_ilqr_config().target_velocity;
        std::vector<RoutingLine> obs_preds;
        obs_preds.clear();
        Eigen::Vector2d road_boaders = {10,-10};
        const auto cilqr_start_time = Clock::now();
        auto[u_new,x_new] = cilqr_ptr->solve(x0, ref_waypoints, target_v, obs_preds, road_boaders);
        LOG_INFO("ilqr frame={} solve_ms={:.3f}", frame, Milliseconds(cilqr_start_time, Clock::now()));
        plan_result = PathTransform(start_plan_point,x_new);
    }else if(type == 3)// em plan
    {
        constexpr bool iteration_mode = true; // true:迭代模式，false:非迭代模式
        plan_result = emplan_ptr->run(start_plan_point, ref_line_section, left_bound_section,
                                      right_bound_section, m_obstacle_group, last_local_trajectory,
                                      &diagnostics, iteration_mode);
    } else {
        plan_result.clear();
        diagnostics.failure = "unsupported plan_type";
    }
    const auto plan_end = Clock::now();
    if (plan_result.empty()) {
        if (diagnostics.failure.empty()) {
            diagnostics.failure = type == 1 ? "lattice no valid path" :
                                  type == 2 ? "ilqr empty solution" : "em empty trajectory";
        }
        LOG_ERROR("plan_failed frame={} type={} reason={} start_us={} x={:.4f} y={:.4f} yaw={:.4f} "
                  "v={:.4f} a={:.4f} ref={} left={} right={} obstacles={} plan_ms={:.3f}",
                  frame, type, diagnostics.failure, start_plan_point.time, start_plan_point.x,
                  start_plan_point.y, start_plan_point.yaw, start_plan_point.v, start_plan_point.a,
                  ref_line_section.size(), left_bound_section.size(), right_bound_section.size(),
                  m_obstacle_group.size(), Milliseconds(plan_start, plan_end));
    }

    //拼接轨迹
    if(!plan_result.empty())
    {
        toll_trajectory = stitch_trajectory;
        toll_trajectory.insert(toll_trajectory.end(), plan_result.begin(), plan_result.begin() + plan_result.size());
        // CalcOnlyKappa(toll_trajectory,stitch_trajectory.size());
    }
    else
    {
        stitch_trajectory.clear();
        toll_trajectory.clear();
        last_local_trajectory.clear();
    }

    LOG_INFO("plan_stitch frame={} previous={} planned={} total={}",
             frame, stitch_trajectory.size(), plan_result.size(), toll_trajectory.size());
    
    //将所有轨迹点拼成一条日志，一次性打印
    std::string trajectory_log;
    for(std::size_t i = 0; i < toll_trajectory.size(); ++i)
    {
        trajectory_log += fmt::format("\n{}, {}, {}, {}, {}, {}, {}",
            i,
            toll_trajectory[i].x,
            toll_trajectory[i].y,
            toll_trajectory[i].yaw  * 180 / 3.14159,
            toll_trajectory[i].cur,
            toll_trajectory[i].v,
            toll_trajectory[i].a);
    }
    LOG_INFO("toll_trajectory ({} points), i,x,y,yaw(deg),cur,v,a:{}", toll_trajectory.size(), trajectory_log);
    
    //给予通讯topic轨迹
    LocalTrajectoryToTestPath(toll_trajectory,trajectory_path);
    last_local_trajectory = toll_trajectory;
    
    //可视化轨迹
    VisualizationPath();

    const auto cycle_end = Clock::now();
    LOG_INFO("plan_timing frame={} type={} status={} points={} cycle_ms={:.3f} prepare_ms={:.3f} "
             "plan_ms={:.3f} post_ms={:.3f}{}",
             frame, type, plan_result.empty() ? "failed" : "ok", plan_result.size(),
             Milliseconds(cycle_start, cycle_end), Milliseconds(cycle_start, plan_start),
             Milliseconds(plan_start, plan_end), Milliseconds(plan_end, cycle_end),
             type == 3 ? EmTiming(diagnostics) : std::string{});
}

LocalTrajectory Plan::PathTransform(Position ego_state, Eigen::MatrixX4d path)
{
    LocalTrajectory local_path;
    Position temp_position;
    for(int i = 0;i<path.rows();i++)
    {
        temp_position.x = path(i,0);
        temp_position.y = path(i,1);
        temp_position.v = path(i,2);
        temp_position.yaw = path(i,3);
        temp_position.time = DataPool::getInstance()->run_dt * i * 1e6 + ego_state.time;
        local_path.emplace_back(temp_position);
    }
    return local_path;
}

bool Plan::is_arrive(Position m_current_position, LocalTrajectory m_ref_line)
{
    auto the_last_point = m_ref_line.back();
    double dist = std::hypot(m_current_position.x - the_last_point.x,m_current_position.y - the_last_point.y);
    double d_phi = fabs(m_current_position.yaw - the_last_point.yaw);
    if(dist <2.0 && d_phi < 1.0)
    {
        return true;
    }
    else
    {
        return false;
    }
}

void Plan::VisualizationPath()
{
    //可视化的路径
    geometry_msgs::msg::PoseStamped temp_point;
    temp_point.header.stamp = nh->now();
    temp_point.header.frame_id = "map";
    temp_point.pose.position.x = start_plan_point.x;
    temp_point.pose.position.y = start_plan_point.y;
    temp_point.pose.orientation = createQuaternionMsgFromYaw(start_plan_point.yaw);
    start_point_pub->publish(temp_point);
    trajectory_path_pub->publish(trajectory_path);
    pub_path(toll_trajectory,path_pub_ptr);
    if(!smooth_path.empty())
        pub_path(smooth_path, smooth_path_ptr);
}
void Plan::LocalTrajectoryToTestPath(LocalTrajectory trajectory, Trajectory &trajectory_path)
{
    if(trajectory.empty())
    {
        trajectory_path.waypoint.clear();
        trajectory_path.flag_stop = 2;
    }
    else
    {
        trajectory_path.waypoint.clear();
        trajectory_path.flag_stop = 0;
        igv_msgs::msg::Position temp_point;
        for(int i = 0; i < trajectory.size(); i++)
        {
            temp_point.timestamp = trajectory[i].time;
            temp_point.x = trajectory[i].x;
            temp_point.y = trajectory[i].y;
            temp_point.phi = trajectory[i].yaw;
            temp_point.v = trajectory[i].v;
            temp_point.a = trajectory[i].a;
            temp_point.kappa = trajectory[i].cur;
            trajectory_path.waypoint.emplace_back(temp_point);          
        }
        
    }
}

 void Plan::pub_path(const LocalTrajectory path, rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub)
{   
    nav_msgs::msg::Path temp_path;
    temp_path.header.stamp = nh->now();
    temp_path.header.frame_id = "map";
    geometry_msgs::msg::PoseStamped temp_point;
    for(int i = 0;i < path.size();i++)
    {
        temp_point.pose.position.x = path[i].x;
        temp_point.pose.position.y = path[i].y;
        temp_point.pose.orientation = createQuaternionMsgFromYaw(path[i].yaw);
        temp_path.poses.push_back(temp_point);
    }
    pub->publish(temp_path);
    //可视化的路径
 }
  
Position Plan::GetStartPlanPoint(Position current_position,LocalTrajectory last_local_trajectory,double dt)
{
    stitch_trajectory.clear(); 
    // 节点时钟由 use_sim_time 选择时间源，消息时间戳保持微秒。
    current_position.time = nh->now().nanoseconds() / 1000;

    if(DataPool::getInstance()->is_new_task)
    {             
        current_position.time += 100'000;
        DataPool::getInstance()->is_new_task = false;
        return current_position;
    }
    else
    {
        Position new_position;
        if(last_local_trajectory.empty())
        {
            LOG_ERROR("last_local_trajectory is empty !");
            current_position.time += 100'000;
            return current_position;
        }
        auto desire_position_index = FindPointByTime(last_local_trajectory,dt);
        auto desire_position = last_local_trajectory[desire_position_index];  

        LOG_INFO("desire_position_index: {}", desire_position_index);  

        if(ControlWeak(desire_position,current_position))
        {
            new_position = desire_position;  
            LOG_INFO("desire_position, x,y,v,yaw,cur: {}, {}, {}, {}, {}",
                desire_position.x,
                desire_position.y,
                desire_position.v,
                desire_position.yaw,
                desire_position.cur);
            // desire_position_index = desire_position_index-1;    
            if(desire_position_index >= 20)
            {
                std::copy(last_local_trajectory.begin() + desire_position_index - 20, last_local_trajectory.begin() + desire_position_index, std::back_inserter(stitch_trajectory));
            }else{
                std::copy(last_local_trajectory.begin(), last_local_trajectory.begin() + desire_position_index, std::back_inserter(stitch_trajectory));
            }                
        }
        else
        {
            new_position.x = current_position.x + current_position.v * cos(current_position.yaw) * dt;
            new_position.y = current_position.y + current_position.v * sin(current_position.yaw) * dt;
            new_position.yaw = current_position.yaw + current_position.dot_yaw * dt;
            new_position.v = current_position.v;
            new_position.vx = current_position.vx;
            new_position.vy = current_position.vy;
            new_position.vz = current_position.vz;
            new_position.a = current_position.a;
            new_position.ax = current_position.ax;
            new_position.ay = current_position.ay;
            new_position.dot_yaw = current_position.dot_yaw;  
            new_position.cur = 0.0; 
            new_position.time = nh->now().nanoseconds() / 1000 + 100'000;
            LOG_INFO("control weak,location point is the start point.");              
        }
        return new_position;
    }
}


bool Plan::ControlWeak(Position desire_position, Position current_position)
{
    double error_d = std::hypot(desire_position.x - current_position.x,desire_position.y - current_position.y);
    double error_p = fabs(desire_position.yaw - current_position.yaw);
    if((error_d < 5.0) && (error_p < 30.0 / 180.0 * 3.14159) && (fabs(desire_position.v - current_position.v) < 5.0))
    {
        return true;//控住了
    }
    else
    {
        return false;//没控住
    }
}
int Plan::FindPointByTime(LocalTrajectory local_trajectory, double dt)
{
    const uint64_t now_time = nh->now().nanoseconds() / 1000;
    for(int i = 0;i<local_trajectory.size()-1;i++)
    {        
        if((now_time * 1.0 / 1e6 + dt  >= local_trajectory[i].time  * 1.0 / 1e6) && (now_time  * 1.0 / 1e6 + dt < local_trajectory[i+1].time  * 1.0 / 1e6))
        {
            return i;
        }
    }
    return 0;
}

std::tuple<LocalTrajectory, LocalTrajectory, LocalTrajectory> Plan::GetLineSection(
    const LocalTrajectory& m_ref_line, const LocalTrajectory& m_left_bound,
    const LocalTrajectory& m_right_bound, const Position& m_current_position)
{
    // 根据当前车辆位置，分别截取参考线及左右边界，优先保留前方路径点。
    auto* pool = DataPool::getInstance();
    const bool is_new_line = pool->is_new_road_info;
    auto ref_line_section = get_line_part(m_ref_line, m_current_position, is_new_line,
                                          last_ref_line_match_point_index, point_number);
    auto left_bound_section = get_line_part(m_left_bound, m_current_position, is_new_line,
                                            last_left_bound_match_point_index, point_number);
    auto right_bound_section = get_line_part(m_right_bound, m_current_position, is_new_line,
                                             last_right_bound_match_point_index, point_number);
    pool->is_new_road_info = false;
    return std::make_tuple(std::move(ref_line_section), std::move(left_bound_section),
                           std::move(right_bound_section));
}

LocalTrajectory Plan::get_line_part(const LocalTrajectory& path, const Position& m_current_position,
                                    bool is_new_line, int& last_match_point_index, int waypoint_number)
{
    if (waypoint_number <= 0) {
        last_match_point_index = -1;
        return {};
    }
    last_match_point_index = FindClosestLinePoint(path, m_current_position, is_new_line,
                                                 last_match_point_index);
    if (last_match_point_index < 0) {
        return {};
    }

    const auto count = std::min(path.size(), static_cast<std::size_t>(waypoint_number));
    // 保持约 2/3 前向、1/3 后向的点数分配；少量点时也包含匹配点。
    const auto backward_count = std::min(count - count * 2 / 3, count - 1);
    const auto index = static_cast<std::size_t>(last_match_point_index);
    const auto start = std::min(index > backward_count ? index - backward_count : 0,
                                path.size() - count);
    return LocalTrajectory(path.begin() + start, path.begin() + start + count);
}

LocalTrajectory Plan::get_line_part(const LocalTrajectory& path, const Position& m_current_position,
                                    bool is_new_line, int& last_match_point_index)
{
    last_match_point_index = FindClosestLinePoint(path, m_current_position, is_new_line,
                                                 last_match_point_index);
    if (last_match_point_index < 0) {
        return {};
    }

    const auto* pool = DataPool::getInstance();
    const auto index = static_cast<std::size_t>(last_match_point_index);
    auto start = index;
    auto end = index;
    // 保留原有语义：距离是到匹配点的直线距离，不是路径累计弧长。
    if (pool->distance_back > 0.0) {
        const double limit = pool->distance_back * pool->distance_back;
        while (start > 0 && SquaredDistance(path[start], path[index]) < limit) {
            --start;
        }
    }
    if (pool->distance_forward > 0.0) {
        const double limit = pool->distance_forward * pool->distance_forward;
        while (end + 1 < path.size() && SquaredDistance(path[end], path[index]) < limit) {
            ++end;
        }
    }
    return LocalTrajectory(path.begin() + start, path.begin() + end + 1);
}

void Plan::CalcYawAndKappa(LocalTrajectory &local_trajectory)
{
    //使用中值欧拉计算
    std::vector<double> dx;
    std::vector<double> dy;
    dx.resize(local_trajectory.size()-1,0);
    dy.resize(local_trajectory.size()-1,0);
    for(int i = 0;i<local_trajectory.size()-1;i++)
    {
        dx[i] = local_trajectory[i+1].x - local_trajectory[i].x;
        dy[i] = local_trajectory[i+1].y - local_trajectory[i].y;
    }
    std::vector<double> dx_1 = dx;
    std::vector<double> dx_2 = dx;
    std::vector<double> dy_1 = dy;
    std::vector<double> dy_2 = dy;
    dx_1.insert(dx_1.begin(), dx.front());
    dx_2.push_back(dx.back());
    dy_1.insert(dy_1.begin(), dy.front());
    dy_2.push_back(dy.back());    
    std::vector<double> ds;
    double dx_f,dy_f;
    for(int i = 0;i<local_trajectory.size();i++)
    {
        dx_f = (dx_1[i] + dx_2[i])/2;
        dy_f = (dy_1[i] + dy_2[i])/2;        
        ds.push_back(std::hypot(dx_f,dy_f));
        local_trajectory[i].yaw = atan2(dy_f,dx_f);
    }
    
    std::vector<double> dphi;

    for(int i = 0;i<local_trajectory.size()-1;i++)
    {
        dphi.push_back(local_trajectory[i+1].yaw - local_trajectory[i].yaw);
    }
    std::vector<double> dphi_1 = dphi;
    std::vector<double> dphi_2 = dphi;
    dphi_1.insert(dphi_1.begin(),dphi.front());
    dphi_2.push_back(dphi.back());
    double dphi_f;
    for(int i = 0;i<local_trajectory.size();i++)
    {
        dphi_f = (dphi_1[i] + dphi_2[i]) / 2;
        local_trajectory[i].cur = sin(dphi_f) / ds[i];
    }
}
void Plan::CalcOnlyKappa(LocalTrajectory &local_trajectory, const int start_index)
{
    const std::size_t point_count = local_trajectory.size();
    if (point_count == 0)
    {
        return;
    }
    if (point_count == 1)
    {
        local_trajectory.front().cur = 0.0;
        return;
    }

    constexpr double kMinDistance = 1e-8;
    for (std::size_t i = 0; i < point_count; ++i)
    {
        const std::size_t left_begin = (i == 0) ? 0 : i - 1;
        const std::size_t left_end = (i == 0) ? 1 : i;
        const std::size_t right_begin = (i + 1 == point_count) ? i - 1 : i;
        const std::size_t right_end = (i + 1 == point_count) ? i : i + 1;

        const auto &left_p0 = local_trajectory[left_begin];
        const auto &left_p1 = local_trajectory[left_end];
        const auto &right_p0 = local_trajectory[right_begin];
        const auto &right_p1 = local_trajectory[right_end];

        const double dx = 0.5 * ((left_p1.x - left_p0.x) +
                                 (right_p1.x - right_p0.x));
        const double dy = 0.5 * ((left_p1.y - left_p0.y) +
                                 (right_p1.y - right_p0.y));
        const double dphi = 0.5 * ((left_p1.yaw - left_p0.yaw) +
                                   (right_p1.yaw - right_p0.yaw));
        const double ds = std::hypot(dx, dy);

        local_trajectory[i].cur =
            (ds > kMinDistance) ? std::sin(dphi) / ds : 0.0;
    }
}
geometry_msgs::msg::Quaternion Plan::createQuaternionMsgFromYaw(double yaw)
{
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    return tf2::toMsg(q);   
}
