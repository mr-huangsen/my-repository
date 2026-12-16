#pragma once
#include <vector>
#include <cstdint>
#include <string>
#include <optional>
#include <Eigen/Dense>

struct VehicleParam {
    // 与 plan.algorithm 对齐，单位 m。FrenetPathPoint::l 只表示横向偏移。
    double length = 2.111;
    double width = 1.400;
    double height = 0.784;
    double wheelbase = 1.5114;
    double lf = 0.5543;
    double lr = 0.9571;

    // 前后悬等长。定位参考点在两轴之间，包围盒中心沿车头方向的偏移为 (lf - lr) / 2。
    double centerOffset() const { return (lf - lr) * 0.5; }
    double frontExtent() const { return length * 0.5 + centerOffset(); }
    double rearExtent() const { return length * 0.5 - centerOffset(); }
};

class CartesianPathPoint: public VehicleParam{

    public:
        double x;
        double y;
        double z;
        double yaw; 
        double cur;    
        uint64_t time = 0;
        CartesianPathPoint()
        {
            x = 0;
            y = 0;
            z = 0;
            yaw = 0; 
            cur = 0; 
        } 
    };
    
    class CartesianCarInfo : public CartesianPathPoint{
    
    public:
        double vx; 
        double vy; 
        double vz;
        double v;
        double ax;
        double ay;
        double az;
        double a; 
        double dot_yaw;
        CartesianCarInfo()
        {
            vx = 0; 
            vy = 0; 
            vz = 0;
            v = 0;
            ax = 0;
            ay = 0;
            az = 0;
            a = 0; 
            dot_yaw = 0;

        }
    };
    
    class FrenetPathPoint : public CartesianCarInfo{
    public:
        double s;
        double l;
        double s_d; 
        double l_d; 
        double s_dd;
        double l_dd;
        double s_ddd;
        double l_ddd;
    
        double l_ds;
        double l_dds;
        double l_ddds;
           
        FrenetPathPoint()
        {
            s = 0;
            l = 0;
            s_d = 0; 
            l_d = 0; 
            s_dd = 0;
            l_dd = 0;
            s_ddd = 0;
            l_ddd = 0;
        
            l_ds = 0;
            l_dds = 0;
            l_ddds = 0;
        }
    };
enum ObsStatus{
    untreated = 0,      //未处理的障碍物
    handled_right,      //已处理的障碍物,右转
    handled_left,       //已处理的障碍物,左转
    unknown             //未知

};
enum ObsType{
    static_obs = 0,     //静态障碍物
    dynamic_obs,        //动态障碍物
    unknown_obs         //未知障碍物

};

class Obstacle{
public:
        std::string id; // 障碍物id
        std::optional<std::uint64_t> observation_time; // 观测时间，ROS 时钟，微秒
        ObsType type = unknown_obs; // 障碍物类型
        ObsStatus obs_status = untreated;   //  障碍物处理状态
        FrenetPathPoint center; // 中心点
        FrenetPathPoint halfExtents; // 半边长   x:长 y：宽
        float rotation = 0; // 旋转角度，弧度                      
        std::vector<FrenetPathPoint> collision_box;
        Eigen::Vector3d velocity = Eigen::Vector3d::Zero(); // 障碍物速度，map，m/s
        Eigen::Vector3d acceleration = Eigen::Vector3d::Zero(); // 障碍物加速度，map，m/s^2
};

typedef std::vector<FrenetPathPoint> LocalTrajectory;
typedef FrenetPathPoint Position;
typedef std::vector<Obstacle> ObstacleGroup;

struct LatticConfig
{
    double MAX_SPEED; // maximum speed [m/s]
    double MAX_SPEED_LAT; //maximum angluar 
    double MAX_ACCEL;  // maximum acceleration [m/ss]
    double MAX_CURVATURE;  // maximum curvature [1/m]
    double MAX_ROAD_WIDTH;  // maximum road width [m]
    double D_ROAD_W;  // road width sampling length [m]
    double DT;  // time tick [s]
    double MAXT;  // max prediction time [m]
    double MINT;  // min prediction time [m]
    double DTIME;
    double TARGET_SPEED;  // target speed [m/s]
    double D_T_S;  // target speed sampling length [m/s]
    double SMALL_SPEED;
    double DS;  // distance tick [s]
    double MAXS;  // max prediction time [m]
    double MINS;  // min prediction time [m]
    // cost weights
    double KJ;
    double KT;
    double KJD;
    double KS;  // longitudinal distance
    double KDE; // lateral endpoint offset
    double KSE; // terminal speed error
    double KLAT;
    double KLON;
    double KCAC;
    double KEFF;
    int sample_type;
    VehicleParam vehicle;
};
