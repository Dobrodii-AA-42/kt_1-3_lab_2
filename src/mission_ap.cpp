#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

struct Waypoint {
    std::string name;
    double x;
    double y;
    double z;
};

mavros_msgs::State current_state;
geometry_msgs::PoseStamped current_pose;
bool pose_received = false;

void stateCallback(const mavros_msgs::State::ConstPtr& msg) {
    current_state = *msg;
}

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
    pose_received = true;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "mission_ap");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    double h = 10.0;
    double ax = 0.0, ay = 0.0;
    double bx = 20.0, by = 0.0;
    double cx = 20.0, cy = 20.0;
    double dx = 0.0, dy = 20.0;

    const char* home_env = std::getenv("HOME");
    std::string default_csv = home_env ? (std::string(home_env) + "/mission_ap_log.csv") : "mission_ap_log.csv";
    std::string csv_path;

    pnh.param("h", h, 10.0);
    pnh.param("Ax", ax, 0.0);
    pnh.param("Ay", ay, 0.0);
    pnh.param("Bx", bx, 20.0);
    pnh.param("By", by, 0.0);
    pnh.param("Cx", cx, 20.0);
    pnh.param("Cy", cy, 20.0);
    pnh.param("Dx", dx, 0.0);
    pnh.param("Dy", dy, 20.0);
    pnh.param("csv_path", csv_path, default_csv);

    std::vector<Waypoint> route = {
        {"A", ax, ay, h},
        {"B", bx, by, h},
        {"C", cx, cy, h},
        {"D", dx, dy, h},
        {"A", ax, ay, h}
    };

    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 10, stateCallback);
    ros::Subscriber pose_sub = nh.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, poseCallback);
    ros::Publisher local_pos_pub = nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);

    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    ros::ServiceClient takeoff_client = nh.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/takeoff");

    ros::Rate rate(20.0);

    ROS_INFO("Waiting for FCU connection...");
    while (ros::ok() && (!current_state.connected || !pose_received)) {
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("FCU connected!");

    ros::Time last_mode_req(0);
    while (ros::ok() && current_state.mode != "GUIDED") {
        if ((ros::Time::now() - last_mode_req).toSec() >= 1.5) {
            mavros_msgs::SetMode guided_srv;
            guided_srv.request.custom_mode = "GUIDED";
            if (set_mode_client.call(guided_srv) && guided_srv.response.mode_sent) {
                ROS_INFO("GUIDED mode requested...");
            }
            last_mode_req = ros::Time::now();
        }
        ros::spinOnce();
        rate.sleep();
    }
    ROS_INFO("Mode is GUIDED.");

    bool takeoff_done = false;
    while (ros::ok() && !takeoff_done) {
        ros::Time last_arm_req(0);
        while (ros::ok() && !current_state.armed) {
            if ((ros::Time::now() - last_arm_req).toSec() >= 1.5) {
                mavros_msgs::CommandBool arm_srv;
                arm_srv.request.value = true;
                if (arming_client.call(arm_srv) && arm_srv.response.success) {
                    ROS_INFO("Arming command accepted...");
                } else {
                    ROS_WARN("Vehicle not armed yet, retrying in 1.5s...");
                }
                last_arm_req = ros::Time::now();
            }
            ros::spinOnce();
            rate.sleep();
        }
        ROS_INFO("Vehicle ARMED!");

        mavros_msgs::CommandTOL takeoff_srv;
        takeoff_srv.request.altitude = h;
        takeoff_srv.request.latitude = 0.0;
        takeoff_srv.request.longitude = 0.0;
        takeoff_srv.request.min_pitch = 0.0;
        takeoff_srv.request.yaw = 0.0;

        if (takeoff_client.call(takeoff_srv) && takeoff_srv.response.success) {
            ROS_INFO("Takeoff command sent, climbing to %.2f m...", h);
        } else {
            ROS_WARN("Takeoff service call failed!");
        }

        while (ros::ok()) {
            ros::spinOnce();
            if (!current_state.armed) {
                ROS_WARN("Disarmed before reaching target altitude! Returning to arming...");
                break;
            }
            if (current_pose.pose.position.z >= 0.95 * h) {
                ROS_INFO("Takeoff reached %.2f m (>= 0.95 * %.2f m).", current_pose.pose.position.z, h);
                takeoff_done = true;
                break;
            }
            rate.sleep();
        }
    }

    std::ofstream csv_file(csv_path);
    if (csv_file.is_open()) {
        csv_file << "time_s,waypoint,target_x,target_y,target_z,x,y,z,distance_m\n";
        csv_file << std::fixed << std::setprecision(3);
    } else {
        ROS_ERROR("Failed to open CSV file: %s", csv_path.c_str());
    }

    ros::Time mission_start_time = ros::Time::now();
    double total_path_length = 0.0;
    double prev_x = current_pose.pose.position.x;
    double prev_y = current_pose.pose.position.y;
    double prev_z = current_pose.pose.position.z;

    std::vector<std::pair<std::string, double>> segment_times;
    std::string prev_wp_name = "Takeoff";

    for (size_t i = 0; i < route.size() && ros::ok(); ++i) {
        const Waypoint& wp = route[i];
        std::string seg_label = prev_wp_name + " -> " + wp.name;
        ROS_INFO("Navigating segment [%s]: target (%.2f, %.2f, %.2f)", seg_label.c_str(), wp.x, wp.y, wp.z);

        ros::Time seg_start_time = ros::Time::now();
        bool in_radius = false;
        ros::Time hold_start_time;

        while (ros::ok()) {
            ros::spinOnce();

            geometry_msgs::PoseStamped target_msg;
            target_msg.header.stamp = ros::Time::now();
            target_msg.header.frame_id = "map";
            target_msg.pose.position.x = wp.x;
            target_msg.pose.position.y = wp.y;
            target_msg.pose.position.z = wp.z;
            target_msg.pose.orientation.w = 1.0;
            local_pos_pub.publish(target_msg);

            double cur_x = current_pose.pose.position.x;
            double cur_y = current_pose.pose.position.y;
            double cur_z = current_pose.pose.position.z;

            double step_dist = std::sqrt(
                std::pow(cur_x - prev_x, 2) +
                std::pow(cur_y - prev_y, 2) +
                std::pow(cur_z - prev_z, 2)
            );
            total_path_length += step_dist;
            prev_x = cur_x;
            prev_y = cur_y;
            prev_z = cur_z;

            double dist_to_wp = std::sqrt(
                std::pow(wp.x - cur_x, 2) +
                std::pow(wp.y - cur_y, 2) +
                std::pow(wp.z - cur_z, 2)
            );

            ros::Time now = ros::Time::now();
            if (csv_file.is_open()) {
                csv_file << (now - mission_start_time).toSec() << ","
                         << wp.name << ","
                         << wp.x << "," << wp.y << "," << wp.z << ","
                         << cur_x << "," << cur_y << "," << cur_z << ","
                         << dist_to_wp << "\n";
            }

            if (dist_to_wp < 0.5) {
                if (!in_radius) {
                    in_radius = true;
                    hold_start_time = now;
                } else if ((now - hold_start_time).toSec() >= 1.0) {
                    double seg_duration = (now - seg_start_time).toSec();
                    segment_times.push_back({seg_label, seg_duration});
                    ROS_INFO("Reached waypoint %s in %.2f s", wp.name.c_str(), seg_duration);
                    break;
                }
            } else {
                in_radius = false;
            }

            rate.sleep();
        }
        prev_wp_name = wp.name;
    }

    if (csv_file.is_open()) {
        csv_file.close();
    }

    ROS_INFO("Switching to LAND mode...");
    ros::Time last_land_req(0);
    while (ros::ok() && current_state.armed) {
        if (current_state.mode != "LAND" && (ros::Time::now() - last_land_req).toSec() >= 1.5) {
            mavros_msgs::SetMode land_srv;
            land_srv.request.custom_mode = "LAND";
            if (set_mode_client.call(land_srv) && land_srv.response.mode_sent) {
                ROS_INFO("LAND mode requested, descending...");
            }
            last_land_req = ros::Time::now();
        }
        ros::spinOnce();
        rate.sleep();
    }

    double total_flight_time = (ros::Time::now() - mission_start_time).toSec();

    ROS_INFO("================ FLIGHT SUMMARY ================");
    ROS_INFO("Total mission time (with landing): %.2f s", total_flight_time);
    ROS_INFO("Total route path length:           %.2f m", total_path_length);
    for (const auto& seg : segment_times) {
        ROS_INFO("  Segment %-14s : %.2f s", seg.first.c_str(), seg.second);
    }
    ROS_INFO("CSV log saved to: %s", csv_path.c_str());
    ROS_INFO("================================================");

    return 0;
}
