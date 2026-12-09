#pragma once
#include "rclcpp/rclcpp.hpp"
#include <algorithm>
#include <iostream>
#include <cmath>
#include <memory>
#include <mutex>
#include <chrono>
#include <ctime>
#include "igv_msgs/msg/location.hpp"
#include "igv_msgs/msg/local_trajectory.hpp"
#include "igv_msgs/msg/position.hpp"
#include "control_param.h"
#include "log/log.h"
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <igv_msgs/msg/control_status.hpp>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <std_msgs/msg/int8.hpp>
#include "igv_msgs/msg/iccp_status.hpp"
typedef igv_msgs::msg::Location Location;
typedef igv_msgs::msg::ControlStatus ControlStatus;
typedef igv_msgs::msg::ICCPStatus ChassisStatus;
typedef igv_msgs::msg::LocalTrajectory LocalTrajectory;
typedef igv_msgs::msg::Position Position;

class DataPool{
    private:
    DataPool(rclcpp::Node::SharedPtr nh);
    static DataPool* instance;
    static std::mutex mtx; 
    
    // 删除拷贝构造函数和赋值运算符，防止拷贝
    DataPool(const DataPool&) = delete;
    DataPool& operator=(const DataPool&) = delete;

    rclcpp::Node::SharedPtr nh;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
    rclcpp::Subscription<igv_msgs::msg::Location>::SharedPtr location_sub;
    rclcpp::Subscription<igv_msgs::msg::ICCPStatus>::SharedPtr chassis_status_sub;
    rclcpp::Subscription<igv_msgs::msg::LocalTrajectory>::SharedPtr trajectory_path_sub;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr turnlight_sub;
    rclcpp::Time last_odom_receive_time;
public:
    static void Initialize(const rclcpp::Node::SharedPtr nh) {
        if (instance == nullptr) {
            std::lock_guard<std::mutex> lock(mtx); 
            instance = new DataPool(nh);                        
        }        
    }
    // 获取单例实例的静态方法
    static DataPool* getInstance() {
        // if (instance == nullptr) {
        //     instance = new DataPool(nh);
        // }
        // static DataPool instance(nh);  // 静态局部变量，保证在第一次调用时创建实例
        return instance;
    }
    
    public:
        // DataPool();
        ~DataPool();      
        int stop_type;
        double k_stop_speed;//停车时，缓慢降速的增益
        double acc_stop;
        double k_stop_speed_slow;//缓停        
        double acc_stop_slow;
        
        int control_alg_type;
        int8_t turnligth_command_by_decision = 0;
        bool receive_decision_turnlight_cmd, by_time;
        LocalTrajectory local_trajectory;

        Location local_point;
        Position currect_position;
        nav_msgs::msg::Odometry odom_data;
        LateralParam lat_param;
        LongitudinalParam lon_param;
        VehicleParam vehicle_param;
        ControlStatus control_status;
        ChassisStatus chassis_status;
        rclcpp::Time location_receive_time, turnlight_command_receive_time, path_receive_time;
        double dt; //控制周期 50Hz
        double prediction_time; //预测时间 
        std::mutex mutexiccpdata;
        std::mutex mutexodomdata;
        std::mutex mutexlocalpath;
        std::mutex mutexlocationpoint;        
        std::mutex mutexgetlatparam;
        std::mutex mutexgetlonparam;
        std::mutex mutexgetvehicleparam;  
        std::mutex mutexgetcontrolstatus;    
        std::mutex mutexturnlightcommand;
    
    void receive_turnlight_command(const std_msgs::msg::Int8::ConstSharedPtr& msg);
    void receive_odom_data(const nav_msgs::msg::Odometry::ConstSharedPtr& msg);
    void receive_location_data(const igv_msgs::msg::Location::ConstSharedPtr& msg);
    void receive_trajectory_path(const igv_msgs::msg::LocalTrajectory::ConstSharedPtr& msg);
    void receive_chassis_status(const igv_msgs::msg::ICCPStatus::ConstSharedPtr& msg);
    void clear_path();
    bool check_path(const LocalTrajectory& trajectory);
    bool check_location(std::shared_ptr<const igv_msgs::msg::Location> temp_location_point);
    bool check_location_status(std::shared_ptr<const igv_msgs::msg::Location> temp_location_point);
    double norm_angle(double angle);
    LateralParam get_lat_param();
    LongitudinalParam get_lon_param();
    VehicleParam get_vehicle_param();
    Position get_currect_position();
    LocalTrajectory get_local_trajectory();
    nav_msgs::msg::Odometry get_odom_data();
    ControlStatus* get_control_status();
};
