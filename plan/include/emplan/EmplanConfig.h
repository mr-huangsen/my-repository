#pragma once

#include "point.h"

struct DPConfig{
    int rows = 5;
    int cols = 5;
    double sample_s = 4.0;
    double sample_l = 1.0;

    double w_cost_obs = 1000000.0;
    double w_cost_dl = 300.0;
    double w_cost_ddl = 2000.0;
    double w_cost_dddl = 10000.0;
    double w_cost_ref = 20.0;

};

struct QPConfig{
    double w_cost_dl = 100000.0;
    double w_cost_ddl = 50.0;
    double w_cost_dddl = 20.0;
    double w_cost_ref = 2.0;
    double w_cost_center = 1200.0;

    double w_cost_end_l = 15.0;
    double w_cost_end_dl = 15.0;
    double w_cost_end_ddl = 15.0;

    double delta_dl_max = 10.0;
    double delta_ddl_max = 20.0;
    double dl_max = 10.0;
    double ddl_max = 3.0;

    int size = 20;

};

struct LonPlanConfig {
    double control_cycle = 0.02;  // 由 plan.algorithm.control_cycle 提供
    double dt = 0.5;
    int steps = 12;
    int obstacle_substeps = 5;
    double buffer_l = 0.1;
    double buffer_s = 0.5;
    double target_speed = 3.0;
    double max_speed = 5.0;
    double max_accel = 3.0;
    double max_decel = 3.0;
    double max_jerk = 4.0;

    double sample_s = 0.25;
    double sample_v = 0.25;
    double sample_a = 1.0;
    double dp_w_speed = 4.0;
    double dp_w_accel = 1.0;
    double dp_w_jerk = 0.5;

    int qp_point_size = 60;
    double qp_w_s = 2.0;
    double qp_w_speed = 4.0;
    double qp_w_accel = 1.0;
    double qp_w_jerk = 1.0;
};

struct LatPlanConfig {
    DPConfig dp;
    QPConfig qp;
};

struct EmPlanConfig {
    VehicleParam vehicle;
    LatPlanConfig lat;
    LonPlanConfig lon;
};
