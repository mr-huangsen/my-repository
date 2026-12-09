#include "datapool.h"
#include <spdlog/fmt/ranges.h>


DataPool* DataPool::instance = nullptr;
std::mutex DataPool::mtx;

DataPool::DataPool(rclcpp::Node::SharedPtr nh):nh(nh){

    control_alg_type = nh->declare_parameter<int>("control_alg_type", 0);
    LOG_INFO("control_alg_type = {}", control_alg_type);
    by_time = nh->declare_parameter<bool>("by_time", false);
    LOG_INFO("by_time = {}", by_time);
    vehicle_param.L = nh->declare_parameter<double>("L", 0.65);
    LOG_INFO("L = {}", vehicle_param.L);
    vehicle_param.Cf = nh->declare_parameter<double>("Cf", -8000.0);
    LOG_INFO("Cf = {}", vehicle_param.Cf);
    vehicle_param.Cr = nh->declare_parameter<double>("Cr", -8000.0);
    LOG_INFO("Cr = {}", vehicle_param.Cr);
    vehicle_param.m = nh->declare_parameter<double>("m", 150.0);
    LOG_INFO("m = {}", vehicle_param.m);
    vehicle_param.I = nh->declare_parameter<double>("I", 125.0);
    LOG_INFO("I = {}", vehicle_param.I);
    vehicle_param.lr = nh->declare_parameter<double>("lr", 0.32);
    LOG_INFO("lr = {}", vehicle_param.lr);
    vehicle_param.lf = nh->declare_parameter<double>("lf", 0.33);
    LOG_INFO("lf = {}", vehicle_param.lf);
    prediction_time = nh->declare_parameter<double>("prediction_time", 0.1);
    LOG_INFO("prediction_time = {}", prediction_time);
//lat
    lat_param.min_lookahead_dist = nh->declare_parameter<double>("min_lookahead_dist", 1.45);
    LOG_INFO("min_lookahead_dist = {}", lat_param.min_lookahead_dist);
    lat_param.max_lookahead_dist = nh->declare_parameter<double>("max_lookahead_dist", 3.5);
    LOG_INFO("max_lookahead_dist = {}", lat_param.max_lookahead_dist);
    lat_param.manufacturing_accuracy_compensation = nh->declare_parameter<double>("manufacturing_accuracy_compensation", 2.5);
    LOG_INFO("manufacturing_accuracy_compensation = {}", lat_param.manufacturing_accuracy_compensation);
    lat_param.model_compensate = nh->declare_parameter<double>("model_compensate", 2.5);
    LOG_INFO("model_compensate = {}", lat_param.model_compensate);
    lat_param.ki_lat = nh->declare_parameter<double>("ki_lat", 0.02);
    LOG_INFO("ki_lat = {}", lat_param.ki_lat);
    lat_param.ki_phi = nh->declare_parameter<double>("ki_phi", 0.0);
    LOG_INFO("ki_phi = {}", lat_param.ki_phi);
    lat_param.kd_lat = nh->declare_parameter<double>("kd_lat", 0.1);
    LOG_INFO("kd_lat = {}", lat_param.kd_lat);
    lat_param.kd_phi = nh->declare_parameter<double>("kd_phi", 0.5);
    LOG_INFO("kd_phi = {}", lat_param.kd_phi);
    //MPC param
    lat_param.Hp = nh->declare_parameter<int>("Hp", 6);
    LOG_INFO("Hp = {}", lat_param.Hp);
    lat_param.Hu = nh->declare_parameter<int>("Hu", 6);
    LOG_INFO("Hu = {}", lat_param.Hu);
    // angular velocity
    lat_param.max_w = nh->declare_parameter<double>("max_w", 0.5);
    LOG_INFO("max_w = {}", lat_param.max_w);
    lat_param.min_w = nh->declare_parameter<double>("min_w", 0.0);
    LOG_INFO("min_w = {}", lat_param.min_w);
    lat_param.max_w_delta = nh->declare_parameter<double>("max_w_delta", 0.5);
    LOG_INFO("max_w_delta = {}", lat_param.max_w_delta);

    // weight matrix trace
    lat_param.Q_matrix_kinematics = nh->declare_parameter<std::vector<double>>("Q_matrix_kinematics", {0.72, 0.22});
    LOG_INFO("Q_matrix_kinematics = [{}]", fmt::join(lat_param.Q_matrix_kinematics, ", "));
    lat_param.R_matrix_kinematics_lat = nh->declare_parameter<std::vector<double>>("R_matrix_kinematics_lat", {10.88});
    LOG_INFO("R_matrix_kinematics_lat = [{}]", fmt::join(lat_param.R_matrix_kinematics_lat, ", "));
    lat_param.Q_matrix_dynamical = nh->declare_parameter<std::vector<double>>("Q_matrix_dynamical", {10.0, 1.5, 10.0, 1.5});
    LOG_INFO("Q_matrix_dynamical = [{}]", fmt::join(lat_param.Q_matrix_dynamical, ", "));
    lat_param.R_matrix_dynamical_lat = nh->declare_parameter<std::vector<double>>("R_matrix_dynamical_lat", {100.0});
    LOG_INFO("R_matrix_dynamical_lat = [{}]", fmt::join(lat_param.R_matrix_dynamical_lat, ", "));
    lat_param.Q_matrix_kinematics_mpc = nh->declare_parameter<std::vector<double>>("Q_matrix_kinematics_mpc", {0.05, 0.06});
    LOG_INFO("Q_matrix_kinematics_mpc = [{}]", fmt::join(lat_param.Q_matrix_kinematics_mpc, ", "));
    lat_param.R_matrix_kinematics_lat_mpc = nh->declare_parameter<std::vector<double>>("R_matrix_kinematics_lat_mpc", {6.5});
    LOG_INFO("R_matrix_kinematics_lat_mpc = [{}]", fmt::join(lat_param.R_matrix_kinematics_lat_mpc, ", "));
    lat_param.Q_matrix_dynamical_mpc = nh->declare_parameter<std::vector<double>>("Q_matrix_dynamical_mpc", {0.5, 0.5, 0.5, 0.5});
    LOG_INFO("Q_matrix_dynamical_mpc = [{}]", fmt::join(lat_param.Q_matrix_dynamical_mpc, ", "));
    lat_param.R_matrix_dynamical_lat_mpc = nh->declare_parameter<std::vector<double>>("R_matrix_dynamical_lat_mpc", {10.0});
    LOG_INFO("R_matrix_dynamical_lat_mpc = [{}]", fmt::join(lat_param.R_matrix_dynamical_lat_mpc, ", "));
    
    // Validate array sizes before the controllers index matrix weights.
    if (lat_param.Q_matrix_kinematics.size() != 2) throw std::invalid_argument("Q_matrix_kinematics must contain 2 weights");
    if (lat_param.Q_matrix_dynamical.size() != 4) throw std::invalid_argument("Q_matrix_dynamical must contain 4 weights");
    if (lat_param.Q_matrix_kinematics_mpc.size() != 2) throw std::invalid_argument("Q_matrix_kinematics_mpc must contain 2 weights");
    if (lat_param.Q_matrix_dynamical_mpc.size() != 4) throw std::invalid_argument("Q_matrix_dynamical_mpc must contain 4 weights");
    if (lat_param.R_matrix_kinematics_lat.size() != 1) throw std::invalid_argument("R_matrix_kinematics_lat must contain 1 weights");
    if (lat_param.R_matrix_dynamical_lat.size() != 1) throw std::invalid_argument("R_matrix_dynamical_lat must contain 1 weights");
    if (lat_param.R_matrix_kinematics_lat_mpc.size() != 1) throw std::invalid_argument("R_matrix_kinematics_lat_mpc must contain 1 weights");
    if (lat_param.R_matrix_dynamical_lat_mpc.size() != 1) throw std::invalid_argument("R_matrix_dynamical_lat_mpc must contain 1 weights");

    // iteration 
    lat_param.max_iter = nh->declare_parameter<int>("max_iter", 500);
    LOG_INFO("max_iter = {}", lat_param.max_iter);
    lat_param.eps_iter = nh->declare_parameter<double>("eps_iter", 1e-4);
    LOG_INFO("eps_iter = {}", lat_param.eps_iter);
    lat_param.max_kappa = nh->declare_parameter<double>("max_kappa", 0.4);
    LOG_INFO("max_kappa = {}", lat_param.max_kappa);
    lat_param.max_diff_kappa = nh->declare_parameter<double>("max_diff_kappa", 0.1);
    LOG_INFO("max_diff_kappa = {}", lat_param.max_diff_kappa);
    lat_param.max_diff_phi = nh->declare_parameter<double>("max_diff_phi", 0.1);
    LOG_INFO("max_diff_phi = {}", lat_param.max_diff_phi);
    lat_param.max_dist_between_two_points = nh->declare_parameter<double>("max_dist_between_two_points", 0.2);
    LOG_INFO("max_dist_between_two_points = {}", lat_param.max_dist_between_two_points);
//lon
    // linear velocity
    lon_param.max_v = nh->declare_parameter<double>("max_v", 1.5);
    LOG_INFO("max_v = {}", lon_param.max_v);
    lon_param.max_v_back = nh->declare_parameter<double>("max_v_back", -0.6);
    LOG_INFO("max_v_back = {}", lon_param.max_v_back);
    lon_param.min_v = nh->declare_parameter<double>("min_v", 0.0);
    LOG_INFO("min_v = {}", lon_param.min_v);
    lon_param.max_v_delta = nh->declare_parameter<double>("max_v_delta", 0.5);
    LOG_INFO("max_v_delta = {}", lon_param.max_v_delta);

    //lon_control param
    lon_param.kp_lon = nh->declare_parameter<double>("kp_lon", 1.0);
    LOG_INFO("kp_lon = {}", lon_param.kp_lon);
    lon_param.ki_lon = nh->declare_parameter<double>("ki_lon", 0.01);
    LOG_INFO("ki_lon = {}", lon_param.ki_lon);
    lon_param.kd_lon = nh->declare_parameter<double>("kd_lon", 0.05);
    LOG_INFO("kd_lon = {}", lon_param.kd_lon);
    lon_param.torque_rpm_mode = nh->declare_parameter<int>("torque_rpm_mode", 1);
    LOG_INFO("torque_rpm_mode = {}", lon_param.torque_rpm_mode);
    
    lon_param.k_pressure = nh->declare_parameter<double>("k_pressure", 100.0);
    LOG_INFO("k_pressure = {}", lon_param.k_pressure);
    lon_param.kp_press = nh->declare_parameter<double>("kp_press", 10.0);
    LOG_INFO("kp_press = {}", lon_param.kp_press);
    lon_param.k_torque = nh->declare_parameter<double>("k_torque", 4.5);
    LOG_INFO("k_torque = {}", lon_param.k_torque);
    lon_param.kp_t_p = nh->declare_parameter<double>("kp_t_p", 1.0);
    LOG_INFO("kp_t_p = {}", lon_param.kp_t_p);
    lon_param.ki_t_p = nh->declare_parameter<double>("ki_t_p", 0.1);
    LOG_INFO("ki_t_p = {}", lon_param.ki_t_p);
    lon_param.kd_t_p = nh->declare_parameter<double>("kd_t_p", 0.1);
    LOG_INFO("kd_t_p = {}", lon_param.kd_t_p);
    lon_param.kp_t_s = nh->declare_parameter<double>("kp_t_s", 5.0);
    LOG_INFO("kp_t_s = {}", lon_param.kp_t_s);
    lon_param.ki_t_s = nh->declare_parameter<double>("ki_t_s", 0.1);
    LOG_INFO("ki_t_s = {}", lon_param.ki_t_s);
    lon_param.kd_t_s = nh->declare_parameter<double>("kd_t_s", 0.1);
    LOG_INFO("kd_t_s = {}", lon_param.kd_t_s);
    bool temp_bool_value;
    temp_bool_value = nh->declare_parameter<bool>("is_use_adaptive_pid", false);
    LOG_INFO("is_use_adaptive_pid = {}", temp_bool_value);
    lon_param.is_use_adaptive_pid = temp_bool_value;
    temp_bool_value = nh->declare_parameter<bool>("slope_mode", false);
    LOG_INFO("slope_mode = {}", temp_bool_value);
    lon_param.slope_mode = temp_bool_value;  
    lon_param.k_slope_compensate = nh->declare_parameter<double>("k_slope_compensate", 0.028);
    LOG_INFO("k_slope_compensate = {}", lon_param.k_slope_compensate);
    
    //停车逻辑    
    stop_type = 2;
    k_stop_speed = nh->declare_parameter<double>("k_stop_speed", 0.6);
    LOG_INFO("k_stop_speed = {}", k_stop_speed);
    acc_stop = nh->declare_parameter<double>("acc_stop", 0.2);
    LOG_INFO("acc_stop = {}", acc_stop);
    k_stop_speed_slow = nh->declare_parameter<double>("k_stop_speed_slow", 0.8);
    LOG_INFO("k_stop_speed_slow = {}", k_stop_speed_slow);
    acc_stop_slow = nh->declare_parameter<double>("acc_stop_slow", 0.1);
    LOG_INFO("acc_stop_slow = {}", acc_stop_slow);
    //
    control_status.path_check = 0;
    control_status.trapped = 0;
    control_status.location_warp = 0;
    control_status.solution = 0;
    control_status.deviation = 0;
    control_status.prediction_check = 0;    
    location_receive_time = turnlight_command_receive_time =
        path_receive_time =
        last_odom_receive_time = rclcpp::Time(0, 0, nh->get_clock()->get_clock_type());
    dt = 1 / 50.0;
    receive_decision_turnlight_cmd = false;
    odom_sub = nh->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&DataPool::receive_odom_data, this, std::placeholders::_1));
    location_sub = nh->create_subscription<igv_msgs::msg::Location>("/localization", 10, std::bind(&DataPool::receive_location_data, this, std::placeholders::_1));
    trajectory_path_sub = nh->create_subscription<igv_msgs::msg::LocalTrajectory>(
        "/trajectory_path", 5,
        std::bind(&DataPool::receive_trajectory_path, this, std::placeholders::_1));
    chassis_status_sub = nh->create_subscription<igv_msgs::msg::ICCPStatus>("/iccp_status", 10, std::bind(&DataPool::receive_chassis_status, this, std::placeholders::_1));
    turnlight_sub = nh->create_subscription<std_msgs::msg::Int8>("/turnlight_command", 10, std::bind(&DataPool::receive_turnlight_command, this, std::placeholders::_1));
}
DataPool::~DataPool()
{
}
void DataPool::receive_turnlight_command(const std_msgs::msg::Int8::ConstSharedPtr& msg)
{
    std::unique_lock<std::mutex> lock(mutexturnlightcommand);
    turnligth_command_by_decision = msg->data;
    receive_decision_turnlight_cmd = true;   
    turnlight_command_receive_time = nh->now();
    LOG_INFO("get decision turnlight cmd: {}", (int)msg->data);

}
void DataPool::receive_odom_data(const nav_msgs::msg::Odometry::ConstSharedPtr& msg)
{
    std::scoped_lock lock(mutexodomdata, mutexlocationpoint);
    odom_data = *msg;
    currect_position.last_v = currect_position.v;
    currect_position.v = msg->twist.twist.linear.x;
    currect_position.dot_phi = msg->twist.twist.angular.z;
    
    last_odom_receive_time = nh->now();
}
void DataPool::receive_chassis_status(const igv_msgs::msg::ICCPStatus::ConstSharedPtr& msg)
{
    std::scoped_lock lock(mutexiccpdata, mutexlocationpoint);
    chassis_status = *msg;
    currect_position.steer = msg->current_angle * 3.14159 / 180.0;
}
void DataPool::receive_location_data(const igv_msgs::msg::Location::ConstSharedPtr& msg)
{
    std::unique_lock<std::mutex> lock(mutexlocationpoint);      
    if(check_location(msg))
    {
        // LOG_INFO("location receive success");
        currect_position.x = msg->car_pose.position.x;
        currect_position.y = msg->car_pose.position.y;        

        tf2::Quaternion quat;
        tf2::fromMsg(msg->car_pose.orientation, quat);
        double roll, pitch, yaw;//定义存储roll,pitch and yaw的容器
        tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw); //进行转换
        currect_position.roll = roll;
        currect_position.pitch = pitch;
        currect_position.phi = yaw;

        auto qq = msg->car_pose.orientation;
        Eigen::Quaterniond q(qq.w, qq.x, qq.y, qq.z);
        Eigen::Matrix3d temp = q.toRotationMatrix();
        Eigen::Vector3d vel(msg->vel.x, msg->vel.y, msg->vel.z);
        auto local_v = temp.inverse() * vel;
        // currect_position.v = local_v.x();
        // currect_position.dot_phi = msg->gyr.z;
        currect_position.status = msg->status;
        location_receive_time = nh->now();
        // LOG_INFO("location receive success, x: {}, y: {}, yaw: {}, speed: {}",
        //           currect_position.x, currect_position.y, currect_position.phi, local_v.x());
    }
    else
    {
        currect_position.status = msg->status; 
        LOG_ERROR("location fail!!!currect_position.status: {}", currect_position.status);
    }    
}

void DataPool::receive_trajectory_path(const igv_msgs::msg::LocalTrajectory::ConstSharedPtr& msg)
{
    std::unique_lock<std::mutex> lock(mutexlocalpath);
    if (msg->flag_stop < 0 || msg->flag_stop > 2) {
        LOG_ERROR("invalid trajectory flag_stop: {}", msg->flag_stop);
        return;
    }

    if(0 == msg->flag_stop)
    {
        LOG_INFO("receive path, the point of path is: {}", msg->waypoint.size());
        // for(size_t i = 0; i < msg->waypoint.size(); ++i)
        // {
        //     const auto& point = msg->waypoint[i];
        //     LOG_INFO("local_path.index: {}, local_path.x: {}, local_path.y: {}, local_path.phi: {}, "
        //               "local_path.kappa: {}, local_path.v: {}, local_path.a: {}, local_path.timestamp: {}",
        //               i, point.x, point.y, point.phi,
        //               point.kappa, point.v, point.a, point.timestamp);
        // }
        local_trajectory.waypoint.clear();
        if(check_path(*msg))
        {
            local_trajectory = *msg;
        }
        else
        {
            LOG_ERROR("check path is not pass!!!!");
        }
    }else if(1 == msg->flag_stop)
    {
        stop_type = msg->flag_stop;
        local_trajectory.waypoint.clear();
        LOG_ERROR("clear path over, EMERGENCY STOP !!!");
    
    }else if (2 == msg->flag_stop)
    {
        stop_type = msg->flag_stop;
        local_trajectory.waypoint.clear();
        LOG_WARN("clear path, by clear path commond!!!");
    }
    local_trajectory.flag_stop = msg->flag_stop;
    path_receive_time = nh->now();
}
bool DataPool::check_path(const LocalTrajectory& trajectory)
{    
    const auto& points = trajectory.waypoint;
    if (points.size() < 2) {
        control_status.path_check = 4;
        LOG_ERROR("trajectory must contain at least 2 points, received: {}", points.size());
        return false;
    }
    int cnt = 0;
    if((nh->now().seconds() - points.front().timestamp/1.0/1e6) > 1)
    {
        control_status.path_check = 1;
        LOG_ERROR("local path time is serious lag!!!time gap: {}",
                   (nh->now().seconds() - points.front().timestamp/1.0/1e6));
        // return false;
        return true;
    }
    for(const auto& point : points)
    {
        if(point.kappa > lat_param.max_kappa)
        {
            cnt = cnt + 1;
            LOG_INFO("local path kappa: {}", point.kappa);
        }
    }
    if(0 != cnt)
    {
        control_status.path_check = 2;
        LOG_ERROR("the number of local path which kappa is over maxkappa : {}, maxkappa: {}",
                   cnt, lat_param.max_kappa);
        // return false;
        return true;
    }
    for(size_t i = 0; i + 1 < points.size(); ++i)
    {
        double diff_kappa = points[i+1].kappa - points[i].kappa;
        double diff_phi = norm_angle(points[i+1].phi - points[i].phi);
        double diff_dist = std::hypot(points[i+1].x - points[i].x, points[i+1].y - points[i].y);
        if((diff_kappa > lat_param.max_diff_kappa) || (diff_phi > lat_param.max_diff_phi) || diff_dist > lat_param.max_dist_between_two_points)
        {
            control_status.path_check = 3;
            LOG_ERROR("the phi and kappa of local path change too fast!!diff_kappa:  {}, diff_phi: {}, "
                       "diff_dist{}, point index: {}",
                       diff_kappa, diff_phi, diff_dist, i);
            // return false;
            return true;
        }
    }
    for(const auto& point : points)
    {
        if(!std::isfinite(point.x) || !std::isfinite(point.y) ||
            !std::isfinite(point.phi) || !std::isfinite(point.v) ||
            !std::isfinite(point.a) || !std::isfinite(point.kappa))
        {
            control_status.path_check = 5;
            LOG_ERROR("path exist nan or inf !!!");
            return true;
        }    

        
    }
    control_status.path_check = 0;   
    return true;

}
bool DataPool::check_location(std::shared_ptr<const igv_msgs::msg::Location> temp_location_point)
{    
    if(!check_location_status(temp_location_point))
    {
        control_status.location_warp = 3;
        
        return false;
    }
    if((nh->now().seconds() - temp_location_point->timestamp /1.0 / 1e6) > 1.0)
    {
        control_status.location_warp = 1;
        LOG_ERROR("location is failure!!!time gap: {}",
                   (temp_location_point->timestamp /1.0 / 1e6 - nh->now().seconds()));
        return false;
    }

    auto qq = temp_location_point->car_pose.orientation;
    Eigen::Quaterniond q(qq.w, qq.x, qq.y, qq.z);
    Eigen::Matrix3d temp = q.toRotationMatrix();
    Eigen::Vector3d vel(temp_location_point->vel.x, temp_location_point->vel.y, temp_location_point->vel.z);
    auto local_v = temp.inverse() * vel;
    double c_spd =  sqrt(local_v.x()* local_v.x() + local_v.y()*local_v.y() + local_v.z()*local_v.z());
    
    if(fabs(c_spd - fabs(odom_data.twist.twist.linear.x)) > 0.3)
    {
        control_status.location_warp = 0;
        // LOG_ERROR("local_speed: {}, odom_speed: {}", c_spd, odom_data.twist.twist.linear.x);
        // LOG_ERROR("There is a significant difference between location data and odom data!!!");
        // return false;
    }    
    control_status.location_warp = 0;
    return true;
}
bool DataPool::check_location_status(std::shared_ptr<const igv_msgs::msg::Location> temp_location_point)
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
        // LOG_WARN("location is unstable, status: {}", temp_location_point->status);
    }
    return true;
}
void DataPool::clear_path()
{
    std::unique_lock<std::mutex> lock(mutexlocalpath);
    local_trajectory.waypoint.clear();
    LOG_WARN("clear path ! by control node!");
}
double DataPool::norm_angle(double angle)
{
    angle = std::fmod (angle,2*M_PI);
    angle = angle > M_PI ? (angle - 2*M_PI):angle;
    angle = angle < -M_PI ? (angle + 2*M_PI):angle;
    return angle;
}
LateralParam DataPool::get_lat_param(){
    std::unique_lock<std::mutex> lock(mutexgetlatparam);  
    return lat_param;
}
LongitudinalParam DataPool::get_lon_param(){
    std::unique_lock<std::mutex> lock(mutexgetlonparam);
    return lon_param;
}
VehicleParam DataPool::get_vehicle_param(){
    std::unique_lock<std::mutex> lock(mutexgetvehicleparam);
    return vehicle_param;
}

Position DataPool::get_currect_position(){
    std::unique_lock<std::mutex> lock(mutexlocationpoint);
    return currect_position;
}
LocalTrajectory DataPool::get_local_trajectory(){
    std::unique_lock<std::mutex> lock(mutexlocalpath);
    return local_trajectory;
}
nav_msgs::msg::Odometry DataPool::get_odom_data(){
    std::unique_lock<std::mutex> lock(mutexodomdata);
    return odom_data;
}
ControlStatus* DataPool::get_control_status(){
    std::unique_lock<std::mutex> lock(mutexgetcontrolstatus);
    return &control_status;
}

