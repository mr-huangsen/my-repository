#include "datapool.h"
DataPool* DataPool::instance = nullptr;
std::mutex DataPool::mtx;

DataPool::DataPool(rclcpp::Node::SharedPtr nh):nh(nh){
   
    plan_type = nh->declare_parameter<int>("plan_type", 1);
    LOG_INFO("plan_type = {}", plan_type);
    L = nh->declare_parameter<double>("L", 1.45);
    LOG_INFO("L = {}", L);
    currect_position.l = nh->declare_parameter<double>("l", 2.0);
    LOG_INFO("l = {}", currect_position.l);
    currect_position.w = nh->declare_parameter<double>("w", 1.0);
    LOG_INFO("w = {}", currect_position.w);
    currect_position.h = nh->declare_parameter<double>("h", 1.8);
    LOG_INFO("h = {}", currect_position.h);
    distance_forward = nh->declare_parameter<double>("distance_forward", 30.0);
    LOG_INFO("distance_forward = {}", distance_forward);
    distance_back = nh->declare_parameter<double>("distance_back", 15.0);
    LOG_INFO("distance_back = {}", distance_back);
    sample_point_number = nh->declare_parameter<int>("sample_point_number", 150);
    LOG_INFO("sample_point_number = {}", sample_point_number);
    control_cycle = nh->declare_parameter<double>("control_cycle", 0.02);
    LOG_INFO("control_cycle = {}", control_cycle);
    //lattic
    lattic_config.sample_type = nh->declare_parameter<int>("sample_type", 0);
    LOG_INFO("lattic sample_type = {}", lattic_config.sample_type);
    lattic_config.MAX_SPEED = nh->declare_parameter<double>("MAX_SPEED", 12.5);
    LOG_INFO("lattic MAX_SPEED = {}", lattic_config.MAX_SPEED);
    lattic_config.MAX_SPEED_LAT = nh->declare_parameter<double>("MAX_SPEED_LAT", 100.0);
    LOG_INFO("lattic MAX_SPEED_LAT = {}", lattic_config.MAX_SPEED_LAT);
    lattic_config.MAX_ACCEL = nh->declare_parameter<double>("MAX_ACCEL", 10.0);
    LOG_INFO("lattic MAX_ACCEL = {}", lattic_config.MAX_ACCEL);
    lattic_config.MAX_CURVATURE = nh->declare_parameter<double>("MAX_CURVATURE", 0.4);
    LOG_INFO("lattic MAX_CURVATURE = {}", lattic_config.MAX_CURVATURE);
    lattic_config.MAX_ROAD_WIDTH = nh->declare_parameter<double>("MAX_ROAD_WIDTH", 5.0);
    LOG_INFO("lattic MAX_ROAD_WIDTH = {}", lattic_config.MAX_ROAD_WIDTH);
    lattic_config.D_ROAD_W = nh->declare_parameter<double>("D_ROAD_W", 1.0);
    LOG_INFO("lattic D_ROAD_W = {}", lattic_config.D_ROAD_W);
    lattic_config.DT = nh->declare_parameter<double>("DT", 0.1);
    LOG_INFO("lattic DT = {}", lattic_config.DT);
    lattic_config.MAXT = nh->declare_parameter<double>("MAXT", 15.0);
    LOG_INFO("lattic MAXT = {}", lattic_config.MAXT);
    lattic_config.MINT = nh->declare_parameter<double>("MINT", 1.0);
    LOG_INFO("lattic MINT = {}", lattic_config.MINT);
    lattic_config.DTIME = nh->declare_parameter<double>("DTIME", 1.0);
    LOG_INFO("lattic DTIME = {}", lattic_config.DTIME);
    lattic_config.TARGET_SPEED = nh->declare_parameter<double>("TARGET_SPEED", 1.5);
    LOG_INFO("lattic TARGET_SPEED = {}", lattic_config.TARGET_SPEED);
    lattic_config.D_T_S = nh->declare_parameter<double>("D_T_S", 0.3);
    LOG_INFO("lattic D_T_S = {}", lattic_config.D_T_S);
    lattic_config.SMALL_SPEED = nh->declare_parameter<double>("SMALL_SPEED", 0.3);
    LOG_INFO("lattic SMALL_SPEED = {}", lattic_config.SMALL_SPEED);
    lattic_config.DS = nh->declare_parameter<double>("DS", 5.0);
    LOG_INFO("lattic DS = {}", lattic_config.DS);
    lattic_config.MAXS = nh->declare_parameter<double>("MAXS", 15.0);
    LOG_INFO("lattic MAXS = {}", lattic_config.MAXS);
    lattic_config.MINS = nh->declare_parameter<double>("MINS", 5.0);
    LOG_INFO("lattic MINS = {}", lattic_config.MINS);
    lattic_config.KJ = nh->declare_parameter<double>("KJ", 0.1);
    LOG_INFO("lattic KJ = {}", lattic_config.KJ);
    lattic_config.KT = nh->declare_parameter<double>("KT", 0.1);
    LOG_INFO("lattic KT = {}", lattic_config.KT);
    lattic_config.KJD = nh->declare_parameter<double>("KJD", 2.0);
    LOG_INFO("lattic KJD = {}", lattic_config.KJD);
    lattic_config.KD = nh->declare_parameter<double>("KD", 20.0);
    LOG_INFO("lattic KD = {}", lattic_config.KD);
    lattic_config.KLAT = nh->declare_parameter<double>("KLAT", 1.0);
    LOG_INFO("lattic KLAT = {}", lattic_config.KLAT);
    lattic_config.KLON = nh->declare_parameter<double>("KLON", 1.0);
    LOG_INFO("lattic KLON = {}", lattic_config.KLON);
    lattic_config.KCAC = nh->declare_parameter<double>("KCAC", 0.0);
    LOG_INFO("lattic KCAC = {}", lattic_config.KCAC);
    lattic_config.KEFF = nh->declare_parameter<double>("KEFF", 0.0);
    LOG_INFO("lattic KEFF = {}", lattic_config.KEFF);

    //ilqr
    cilqr_config.dt = nh->declare_parameter<double>("delta_t", 0.1);
    LOG_INFO("ilqr delta_t = {}", cilqr_config.dt);
    cilqr_config.N = nh->declare_parameter<int>("N", 30);
    LOG_INFO("ilqr N = {}", cilqr_config.N);
    cilqr_config.nx = nh->declare_parameter<int>("nx", 4);
    LOG_INFO("ilqr nx = {}", cilqr_config.nx);
    cilqr_config.nu = nh->declare_parameter<int>("nu", 2);
    LOG_INFO("ilqr nu = {}", cilqr_config.nu);
    cilqr_config.w_pos = nh->declare_parameter<double>("w_pos", 1.0);
    LOG_INFO("ilqr w_pos = {}", cilqr_config.w_pos);
    cilqr_config.w_vel = nh->declare_parameter<double>("w_vel", 1.0);
    LOG_INFO("ilqr w_vel = {}", cilqr_config.w_vel);
    cilqr_config.w_yaw = nh->declare_parameter<double>("w_yaw", 20.0);
    LOG_INFO("ilqr w_yaw = {}", cilqr_config.w_yaw);
    cilqr_config.w_acc = nh->declare_parameter<double>("w_acc", 0.5);
    LOG_INFO("ilqr w_acc = {}", cilqr_config.w_acc);
    cilqr_config.w_stl = nh->declare_parameter<double>("w_stl", 20.0);
    LOG_INFO("ilqr w_stl = {}", cilqr_config.w_stl);
    cilqr_config.use_last_solution = nh->declare_parameter<bool>("use_last_solution", false);
    LOG_INFO("ilqr use_last_solution = {}", cilqr_config.use_last_solution);
    cilqr_config.solve_type_str = nh->declare_parameter<std::string>("solve_type", "barrier");
    LOG_INFO("ilqr solve_type = {}", cilqr_config.solve_type_str);
    cilqr_config.obstacle_exp_q1 = nh->declare_parameter<double>("obstacle_exp_q1", 5.5);
    LOG_INFO("ilqr obstacle_exp_q1 = {}", cilqr_config.obstacle_exp_q1);
    cilqr_config.obstacle_exp_q2 = nh->declare_parameter<double>("obstacle_exp_q2", 5.75);
    LOG_INFO("ilqr obstacle_exp_q2 = {}", cilqr_config.obstacle_exp_q2);
    cilqr_config.state_exp_q1 = nh->declare_parameter<double>("state_exp_q1", 3.0);
    LOG_INFO("ilqr state_exp_q1 = {}", cilqr_config.state_exp_q1);
    cilqr_config.state_exp_q2 = nh->declare_parameter<double>("state_exp_q2", 3.5);
    LOG_INFO("ilqr state_exp_q2 = {}", cilqr_config.state_exp_q2);
    cilqr_config.alm_rho_init = nh->declare_parameter<double>("alm_rho_init", 20.0);
    LOG_INFO("ilqr alm_rho_init = {}", cilqr_config.alm_rho_init);
    cilqr_config.alm_gamma = nh->declare_parameter<double>("alm_gamma", 0.0);
    LOG_INFO("ilqr alm_gamma = {}", cilqr_config.alm_gamma);
    cilqr_config.max_rho = nh->declare_parameter<double>("max_rho", 20.0);
    LOG_INFO("ilqr max_rho = {}", cilqr_config.max_rho);
    cilqr_config.max_mu = nh->declare_parameter<double>("max_mu", 120.0);
    LOG_INFO("ilqr max_mu = {}", cilqr_config.max_mu);
    

    cilqr_config.max_iter = nh->declare_parameter<int>("max_iter", 100);
    LOG_INFO("ilqr max_iter = {}", cilqr_config.max_iter);
    cilqr_config.init_lamb = nh->declare_parameter<double>("init_lamb", 0.0);
    LOG_INFO("ilqr init_lamb = {}", cilqr_config.init_lamb);
    cilqr_config.lamb_decay = nh->declare_parameter<double>("lamb_decay", 0.5);
    LOG_INFO("ilqr lamb_decay = {}", cilqr_config.lamb_decay);
    cilqr_config.lamb_amplify = nh->declare_parameter<double>("lamb_amplify", 2.0);
    LOG_INFO("ilqr lamb_amplify = {}", cilqr_config.lamb_amplify);
    cilqr_config.max_lamb = nh->declare_parameter<double>("max_lamb", 1000.0);
    LOG_INFO("ilqr max_lamb = {}", cilqr_config.max_lamb);
    cilqr_config.convergence_threshold = nh->declare_parameter<double>("convergence_threshold", 0.01);
    LOG_INFO("ilqr convergence_threshold = {}", cilqr_config.convergence_threshold);
    cilqr_config.accept_step_threshold = nh->declare_parameter<double>("accept_step_threshold", 0.5);
    LOG_INFO("ilqr accept_step_threshold = {}", cilqr_config.accept_step_threshold);

    cilqr_config.wheelbase = nh->declare_parameter<double>("wheelbase", 1.198);
    LOG_INFO("ilqr wheelbase = {}", cilqr_config.wheelbase);
    cilqr_config.width = nh->declare_parameter<double>("width", 1.8);
    LOG_INFO("ilqr width = {}", cilqr_config.width);
    cilqr_config.length = nh->declare_parameter<double>("length", 2.5);
    LOG_INFO("ilqr length = {}", cilqr_config.length);
    cilqr_config.velo_max = nh->declare_parameter<double>("velo_max", 1.5);
    LOG_INFO("ilqr velo_max = {}", cilqr_config.velo_max);
    cilqr_config.velo_min = nh->declare_parameter<double>("velo_min", 0.0);
    LOG_INFO("ilqr velo_min = {}", cilqr_config.velo_min);
    cilqr_config.yaw_lim = nh->declare_parameter<double>("yaw_lim", 1.57);
    LOG_INFO("ilqr yaw_lim = {}", cilqr_config.yaw_lim);
    cilqr_config.acc_max = nh->declare_parameter<double>("acc_max", 3.0);
    LOG_INFO("ilqr acc_max = {}", cilqr_config.acc_max);
    cilqr_config.acc_min = nh->declare_parameter<double>("acc_min", -3.0);
    LOG_INFO("ilqr acc_min = {}", cilqr_config.acc_min);
    cilqr_config.stl_lim = nh->declare_parameter<double>("stl_lim", 0.4);
    LOG_INFO("ilqr stl_lim = {}", cilqr_config.stl_lim);
    cilqr_config.d_safe = nh->declare_parameter<double>("d_safe", 1.0);
    LOG_INFO("ilqr d_safe = {}", cilqr_config.d_safe);
    cilqr_config.reference_point = nh->declare_parameter<std::string>("reference_point", "rear_center");
    LOG_INFO("ilqr reference_point = {}", cilqr_config.reference_point);
    cilqr_config.target_velocity = nh->declare_parameter<double>("target_velocity", 1.5);
    LOG_INFO("ilqr target_velocity = {}", cilqr_config.target_velocity);

    run_dt = 0.1;
    currect_position.x = 0.0;
    currect_position.y = 0.0;   
    currect_position.z = 0.0;   
    currect_position.yaw = 0.0;
    currect_position.v = 0.0;    
    currect_position.dot_yaw = 0.0;  
    is_new_task = true;   
    is_new_road_info = true;
    odom_sub = nh->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&DataPool::receive_odom_data, this, std::placeholders::_1));
    location_sub = nh->create_subscription<igv_msgs::msg::Location>("/localization", 10, std::bind(&DataPool::receive_location_data, this, std::placeholders::_1));
    occupancy_grid_sub = nh->create_subscription<nav_msgs::msg::OccupancyGrid>("/local_costmap", 10, std::bind(&DataPool::receive_occupancy_grid, this, std::placeholders::_1));
    obstacle_boxes_sub = nh->create_subscription<igv_msgs::msg::ObstacleBoxArray>(
        "/obstacles/boxes", 5,
        std::bind(&DataPool::receive_obstacle_boxes, this, std::placeholders::_1));
    ref_line_sub = nh->create_subscription<nav_msgs::msg::Path>("/road_info/reference_line", 10, std::bind(&DataPool::receive_ref_line, this, std::placeholders::_1));
    left_bound_sub = nh->create_subscription<nav_msgs::msg::Path>("/road_info/left_bound", 10, std::bind(&DataPool::receive_left_bound, this, std::placeholders::_1));
    right_bound_sub = nh->create_subscription<nav_msgs::msg::Path>("/road_info/right_bound", 10, std::bind(&DataPool::receive_right_bound, this, std::placeholders::_1));
}
void DataPool::receive_odom_data(const nav_msgs::msg::Odometry::SharedPtr msg)
{    
    std::unique_lock<std::mutex> lock(mutexodomdata);
    
    currect_position.v =  msg->twist.twist.linear.x;
    currect_position.dot_yaw = msg->twist.twist.angular.z;
    LOG_INFO("receive odom data, v: {}, dot_yaw: {}", currect_position.v, currect_position.dot_yaw);
}
void DataPool::receive_left_bound(const nav_msgs::msg::Path::SharedPtr msg)
{
    std::unique_lock<std::mutex> lock(mutexleftbound);    
    left_bound.clear();
    if(!msg->poses.empty()){
        Position temp_point;
        for(auto point:msg->poses)
        {
            temp_point.x = point.pose.position.x;
            temp_point.y = point.pose.position.y;            
            left_bound.emplace_back(temp_point);
        }
        LOG_INFO("receive left bound!!!!");
    }

}
void DataPool::receive_right_bound(const nav_msgs::msg::Path::SharedPtr msg)
{
    std::unique_lock<std::mutex> lock(mutexrightbound);    
    right_bound.clear();
    if(!msg->poses.empty()){
        Position temp_point;
        for(auto point:msg->poses)
        {
            temp_point.x = point.pose.position.x;
            temp_point.y = point.pose.position.y;            
            right_bound.emplace_back(temp_point);
        }
        LOG_INFO("receive right bound!!!!");
    }
}


void DataPool::receive_ref_line(const nav_msgs::msg::Path::SharedPtr msg)
{
    std::unique_lock<std::mutex> lock(mutexrefline);      
    ref_line.clear();
    is_new_road_info = true;
    Position t_point;
    if(!msg->poses.empty()){   
        //在最前方添加一个点，保证车辆在参考线的前方
        auto fist_point = msg->poses.front();
        auto secend_point = msg->poses[1];
        double k_theta = atan2(secend_point.pose.position.y - fist_point.pose.position.y, secend_point.pose.position.x - fist_point.pose.position.x);
        double dd = std::hypot(secend_point.pose.position.x - fist_point.pose.position.x, secend_point.pose.position.y - fist_point.pose.position.y);
        t_point.x = fist_point.pose.position.x - dd * cos(k_theta);
        t_point.y = fist_point.pose.position.y - dd * sin(k_theta);
        ref_line.emplace_back(t_point);
        for(auto point:msg->poses)
        {            
            t_point.x = point.pose.position.x;
            t_point.y = point.pose.position.y;        
            
            ref_line.emplace_back(t_point);
            
              
        }
        LOG_INFO("receive ref line!!!!");  
    }    
}

void DataPool::receive_occupancy_grid(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    std::unique_lock<std::mutex> lock(mutexoccupancygrid);
    occupancy_grid.data.clear();
    occupancy_grid.header =  msg->header;
    occupancy_grid.info = msg->info;
    occupancy_grid.data = msg->data;    
}

void DataPool::receive_obstacle_boxes(const igv_msgs::msg::ObstacleBoxArray::ConstSharedPtr& msg)
{
    if (msg->header.frame_id != "map") {
        LOG_WARN("忽略障碍物：需要 map 坐标系，收到 {}", msg->header.frame_id);
        return;
    }
    ObstacleGroup received;
    received.reserve(msg->boxes.size());
    for (const auto& box : msg->boxes) {
        const auto& p = box.pose.position;
        const auto& q = box.pose.orientation;
        const auto& size = box.size;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w) ||
            !std::isfinite(size.x) || !std::isfinite(size.y) || !std::isfinite(size.z) ||
            size.x <= 0.0 || size.y <= 0.0 || size.z <= 0.0) {
            LOG_WARN("忽略无效障碍物 box: {}", box.id);
            continue;
        }
        tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
        if (orientation.length2() < 1e-12) {
            LOG_WARN("忽略姿态无效的障碍物 box: {}", box.id);
            continue;
        }
        orientation.normalize();
        const double yaw = tf2::getYaw(orientation);
        const tf2::Matrix3x3 rotation(orientation);
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double half_sizes[] = {size.x / 2, size.y / 2, size.z / 2};
        Obstacle obstacle{};
        obstacle.obs_status = untreated;
        obstacle.center.x = p.x;
        obstacle.center.y = p.y;
        obstacle.center.z = p.z;
        obstacle.rotation = yaw;
        // 三维箱体投影为二维 OBB；箱体倾斜时仍保守包含其地面投影。
        obstacle.halfExtents.x = 0.0;
        obstacle.halfExtents.y = 0.0;
        obstacle.halfExtents.z = size.z / 2;
        for (int axis = 0; axis < 3; ++axis) {
            obstacle.halfExtents.x += half_sizes[axis] * std::fabs(c * rotation[0][axis] + s * rotation[1][axis]);
            obstacle.halfExtents.y += half_sizes[axis] * std::fabs(-s * rotation[0][axis] + c * rotation[1][axis]);
        }
        received.push_back(obstacle);
    }
    {
        std::lock_guard<std::mutex> lock(mutexobstacle);
        obstacle_group.swap(received);
    }
    LOG_EVERY_N(spdlog::level::info, 10, "接收障碍物 boxes: {}", msg->boxes.size());
}

void DataPool::receive_location_data(const igv_msgs::msg::Location::SharedPtr msg)
{
    std::unique_lock<std::mutex> lock(mutexlocationpoint);      
    if(check_location(msg))
    {        
        currect_position.x = msg->car_pose.position.x;
        currect_position.y = msg->car_pose.position.y;   
        currect_position.z = msg->car_pose.position.z;   
        currect_position.yaw = tf2::getYaw(msg->car_pose.orientation);
        currect_position.vx = msg->vel.x;
        currect_position.vy = msg->vel.y;
        currect_position.vz = msg->vel.z;
        // currect_position.dot_yaw = msg->gyr.z;     
        currect_position.a = 0.0;  
        location_receive_time = nh->now();
        LOG_INFO("receive location data,x: {}, y: {}, phi: {}, v: {}", currect_position.x, currect_position.y, currect_position.yaw * 180 / 3.14159, currect_position.v);
    }
    else
    {        
        LOG_ERROR("location fail!!!");
    }

}

bool DataPool::check_location(const igv_msgs::msg::Location::SharedPtr temp_location_point)
{    
    if(!check_location_status(temp_location_point))
    {
        prediction_status.location_warp = 3;
        
        return false;
    }
    if((nh->now().seconds() - temp_location_point->timestamp /1.0 / 1e6) > 0.2)
    {
        prediction_status.location_warp = 1;
        LOG_ERROR("location is failure!!!time gap: {}",
            (nh->now().seconds() - temp_location_point->timestamp /1.0 / 1e6));
        return false;
    } 
    prediction_status.location_warp = 0;
    return true;
}
bool DataPool::check_location_status(const igv_msgs::msg::Location::SharedPtr temp_location_point)
{
    if(2 == temp_location_point->status || 8 == temp_location_point->status || 9 == temp_location_point->status)
    {
        LOG_ERROR("location is failure!!!status: {}", temp_location_point->status);
        return false;
    }
    if(3 == temp_location_point->status || 4 == temp_location_point->status ||
        5 == temp_location_point->status || 6 == temp_location_point->status ||
        7 == temp_location_point->status)
    {
    }
    return true;
}
Position DataPool::get_currect_position(){
    std::unique_lock<std::mutex> lock(mutexlocationpoint);
    return currect_position;
}
nav_msgs::msg::OccupancyGrid DataPool::get_occupancy_grid(){
    std::unique_lock<std::mutex> lock(mutexoccupancygrid);
    return occupancy_grid;
}

ObstacleGroup DataPool::get_obstacle_group(){
    std::unique_lock<std::mutex> lock(mutexobstacle); 
    return obstacle_group;
}
LocalTrajectory DataPool::get_ref_line()
{
    std::unique_lock<std::mutex> lock(mutexrefline);
    return ref_line;
}
LocalTrajectory DataPool::get_left_bound(){
    std::unique_lock<std::mutex> lock(mutexleftbound);
    return left_bound;
}
LocalTrajectory DataPool::get_right_bound(){
    std::unique_lock<std::mutex> lock(mutexrightbound);
    return right_bound;
}
LatticConfig DataPool::get_lattic_config(){
    std::unique_lock<std::mutex> lock(mutexlatticconfig);
    return lattic_config;
}
CIlqrConfig DataPool::get_ilqr_config(){
    std::unique_lock<std::mutex> lock(mutexilqrconfig);
    return cilqr_config;
;
}
