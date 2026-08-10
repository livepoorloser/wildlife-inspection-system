#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/transform_datatypes.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sensor_msgs/Range.h>

geometry_msgs::PoseStamped local_pose;
Eigen::Quaterniond fixed_q;
bool use_tof = 1;

void lidarCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pose.header.stamp = ros::Time::now();
    local_pose.header.frame_id = "map";


    Eigen::Vector3d raw_pos(
        msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z
    );


    Eigen::Vector3d transformed_pos = fixed_q * raw_pos;

    local_pose.pose.position.x = transformed_pos.x();
    local_pose.pose.position.y = transformed_pos.y();

    Eigen::Quaterniond lidar_q(
        msg->pose.pose.orientation.w,
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z
    );


    Eigen::Quaterniond transformed_q = fixed_q * lidar_q;

    local_pose.pose.orientation.w = transformed_q.w();
    local_pose.pose.orientation.x = transformed_q.x();
    local_pose.pose.orientation.y = transformed_q.y();
    local_pose.pose.orientation.z = transformed_q.z();
}
    
void tofCallback(const sensor_msgs::RangeConstPtr& distance)
{
    if(use_tof){
        local_pose.pose.position.z = distance->range;
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "lidar_transfer");
    ros::NodeHandle nh;
    ros::NodeHandle nh_("~");
    nh_.param<bool>("use_tof", use_tof, true);


    tf::Quaternion tf_q;
    tf_q.setRPY(0, 0, 0.26); 
    fixed_q = Eigen::Quaterniond(tf_q.w(), tf_q.x(), tf_q.y(), tf_q.z());

    ros::Subscriber tof_sub = nh.subscribe<sensor_msgs::Range>("Drone_2/mavros/distance_sensor/hrlv_ez4_pub", 10, tofCallback, ros::TransportHints().tcpNoDelay());
    ros::Subscriber lidar_sub = nh.subscribe<nav_msgs::Odometry>("pointlio/odom", 1, lidarCallback, ros::TransportHints().tcpNoDelay());
    ros::Publisher pose_pub = nh.advertise<geometry_msgs::PoseStamped>("Drone_2/mavros/vision_pose/pose", 10);

    ros::Rate rate(20.0);

    while (ros::ok())
    {
        if (!(local_pose.pose.position.x == 0 &&
              local_pose.pose.position.y == 0 &&
              local_pose.pose.position.z == 0))
        {

            pose_pub.publish(local_pose);
        }
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
