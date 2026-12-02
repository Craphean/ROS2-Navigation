
/*
 *
 * Control Module for Lynx and YHS
 * by Shaobing Xu
 * email: shaobxu@tsinghua.edu.cn
 * main.cpp
 *
 */


#include <iostream>
#include "globalDef.hpp"



MOTIONCONTROL MC;
GUI_Set_S guiSet;

void ini()
{
    MC.rosNode.ini(MC._rosnh, &MC.ssData);
    
    //pat tracker
    MC.path_tracker.ini(
        &MC.ssData.p2c,
        &MC.ssData.vs,
        &MC.ssData.ctrl);
    MC.path_tracker.max_allowed_ey = guiSet.ros_max_ey;
    MC.path_tracker.max_allowed_eh = guiSet.ros_max_ephi;

    MC.path_tracker.pp_preview_step = guiSet.look_ahead_step;
    MC.path_tracker.pp_smooth_cof = guiSet.smooth_coe;

    //speed tracker
    MC.speed_tracker.ini(
        &MC.ssData.p2c,
        &MC.ssData.vs,
        &MC.ssData.ctrl);

    MC.speed_tracker.max_speed = 20; //m/s
}



bool arc_input_ready(const SYSTEM_DATA_S &data, double now)
{
    const auto &plan = data.p2c;
    const auto &state = data.vs;
    const auto fresh = [now](double stamp) {
        return now >= stamp && now - stamp <= 0.25;
    };
    return plan.Go && plan.Estop == ESTOP_NONE && plan.path.size() > 40 &&
           fresh(plan.timestamp) && fresh(state.timestamp) &&
           std::isfinite(state.x) && std::isfinite(state.y) &&
           std::abs(state.heading) <= 2 * M_PI + 1e-6 &&
           std::isfinite(state.speed_x) && std::isfinite(state.wheelbase) && state.wheelbase > 0;
}

int main(int argc, char *argv[])
{

    //ros
    ros::init (argc, argv, "cav_control");
    ros::NodeHandle nh;
    MC._rosnh = &nh;

    //input
    ros::NodeHandle priv_nh("~");
    priv_nh.getParam("ros_max_ey", guiSet.ros_max_ey);
    priv_nh.getParam("ros_max_ephi", guiSet.ros_max_ephi);
    priv_nh.getParam("look_ahead_step", guiSet.look_ahead_step);
    priv_nh.getParam("smooth_coe", guiSet.smooth_coe);

    printf("\n\n");
    printf("  getParam ros_max_ey               %lf m\n", guiSet.ros_max_ey);
    printf("  getParam ros_max_ephi             %lf degree\n", guiSet.ros_max_ephi);
    printf("  getParam look_ahead_step          %d\n", guiSet.look_ahead_step);
    printf("  getParam smooth_coe               %lf\n", guiSet.smooth_coe);

    guiSet.ros_max_ephi = guiSet.ros_max_ephi * M_PI/180.0f;

    //ros setup and loop
    ini();
    bool local_arc = false;
    double max_angle = 0.4;
    priv_nh.param("local_arc", local_arc, false);
    if (local_arc)
    {
        priv_nh.param("max_speed", MC.speed_tracker.max_speed, 0.4);
        priv_nh.param("max_angle", max_angle, 0.4);
        if (!std::isfinite(MC.speed_tracker.max_speed) || MC.speed_tracker.max_speed <= 0 ||
            !(max_angle > 0 && max_angle < M_PI/2) || ros::Time::isSimTime())
        {
            ROS_ERROR("Invalid vehicle limits or simulated clock");
            return 2;
        }
        MC.speed_tracker.local_arc = MC.path_tracker.local_arc = true;
    }
    long count = 0;
    ros::Rate loop_rate(50);

    while (ros::ok())
    {
        if(count++ > 1e8)
            count = 0;

        //step 1: update recv data
        ros::spinOnce();
        if (local_arc && !arc_input_ready(MC.ssData, ros::Time::now().toSec()))
        {
            MC.ssData.ctrl.speed_cmd = MC.ssData.ctrl.steering = 0;
            MC.rosNode.publishCmd();
            loop_rate.sleep();
            continue;
        }
        MC.rosNode.gen_p2c();//update tracking info


        //step 2: check in path or not, and path tracking
        MC.path_tracker.run();


        // step 3: speed control
        MC.speed_tracker.run();


        // step 4: check stop/go
        if(MC.ssData.p2c.Go == 0 && 
           MC.ssData.p2c.Estop == ESTOP_NONE)
        {
            MC.speed_tracker.setStop();
            ROS_WARN_THROTTLE(2,"Decision Go = 0, set stop");
        }
        

        // step 5: check recv state
        if (ros::Time::now().toSec() - 
                MC.ssData.p2c.timestamp > 0.5)
        {
            MC.speed_tracker.setEstop();
            ROS_WARN_THROTTLE(5,
                "NOT able to recv decision result in 0.5 seconds, set Estop");
        }


        if (local_arc && (MC.ssData.p2c.Estop != ESTOP_NONE ||
            !std::isfinite(MC.ssData.ctrl.steering) ||
            std::abs(MC.ssData.ctrl.steering) > max_angle + 1e-8 ||
            !(MC.ssData.ctrl.speed_cmd >= 0 && MC.ssData.ctrl.speed_cmd <= MC.speed_tracker.max_speed)))
        {
            MC.ssData.ctrl.speed_cmd = MC.ssData.ctrl.steering = 0;
        }

        // step 6: publish commands
        MC.rosNode.publishCmd();
        ROS_INFO_THROTTLE(1,"Control cmd sent %ld",count);


        // step 7： sleep        
        loop_rate.sleep();
    }

    ros::shutdown();
    return 0;
}



