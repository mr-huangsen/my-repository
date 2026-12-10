#pragma once
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/create_timer.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <nav_msgs/msg/path.hpp>
#include "datapool.h"
#include "lattic_plan/Frenet_path.hpp"
#include "common/path_smoother.h"
#include <chrono>
#include <ctime>
#include <tuple>
#include <string>
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "ilqr/cilqr_solver.hpp"
#include "ilqr/ilqr_config.h"
class Plan{

private:
    rclcpp::Node::SharedPtr nh;
    rclcpp::TimerBase::SharedPtr run_timer;
    rclcpp::Publisher<igv_msgs::msg::LocalTrajectory>::SharedPtr trajectory_path_pub;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr start_point_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_ptr, smooth_path_ptr;    

    int last_ref_line_match_point_index = -1;
    int last_left_bound_match_point_index = -1;
    int last_right_bound_match_point_index = -1;
    
    LocalTrajectory last_local_trajectory, stitch_trajectory, plan_result, toll_trajectory, smooth_path;
    Trajectory trajectory_path;
    int point_number = DataPool::getInstance()->sample_point_number;
    Position start_plan_point;
    std::shared_ptr<PathSmoother> path_smoother_ptr = std::make_shared<PathSmoother>(150);
    std::shared_ptr<Frenet_plan> lattic_plan_ptr = std::make_shared<Frenet_plan>(DataPool::getInstance()->get_lattic_config(),DataPool::getInstance()->control_cycle);
    std::shared_ptr<CILQRSolver> cilqr_ptr = std::make_shared<CILQRSolver>(DataPool::getInstance()->get_ilqr_config());
public:
    Plan(rclcpp::Node::SharedPtr nh);

    ~Plan(){};

private:
    void run();    

    void VisualizationPath();

    bool is_arrive(Position m_current_position, LocalTrajectory m_ref_line);

    bool CheckPathData(LocalTrajectory m_left_bound, LocalTrajectory m_right_bound, LocalTrajectory m_ref_line);

    void LocalTrajectoryToTestPath(LocalTrajectory trajectory, Trajectory &trajectory_path);

    void pub_path(const LocalTrajectory path, rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub);
    
    void CalcYawAndKappa(LocalTrajectory &local_trajectory);

    void CalcOnlyKappa(LocalTrajectory &local_trajectory, const int start_index);

    bool ControlWeak(Position desire_position, Position current_position);

    int FindPointByTime(LocalTrajectory local_trajectory, double dt);

    std::tuple<LocalTrajectory, LocalTrajectory, LocalTrajectory> GetLineSection(const LocalTrajectory& m_ref_line, const LocalTrajectory& m_left_bound, const LocalTrajectory& m_right_bound, const Position& m_current_position);

    geometry_msgs::msg::Quaternion createQuaternionMsgFromYaw(double yaw);

    LocalTrajectory PathTransform(Position ego_state,Eigen::MatrixX4d path);
    
    Position GetStartPlanPoint(Position current_position,LocalTrajectory last_local_trajectory,double dt);

    LocalTrajectory get_line_part(const LocalTrajectory& path, const Position& m_current_position, bool is_new_line, int& last_match_point_index);
   
    LocalTrajectory get_line_part(const LocalTrajectory& path, const Position& m_current_position, bool is_new_line, int& last_match_point_index, int waypoint_number);

};
