#include "ros/ros.h"
#include "string"
#include "sstream"
#include "tools_msgs/ConeArray.h"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/TransformStamped.h"
#include "geometry_msgs/PointStamped.h"
#include "tf2/LinearMath/Quaternion.h"
#include "cmath"

const double PIX2M = 0.01;
const double PI = 3.1416;
const double yaw = 30.0*PI/180.0;
const double cam_x = -0.3;
const double cam_y = 0.1;
const double cam_z = 0.95;

tf2_ros::TransformBroadcaster pub_tf;
ros::Publisher pub_cone_base;

void pub_camera_tf()
{
    geometry_msgs::TransformStamped ts;
    ts.header.frame_id = "base_link";
    ts.child_frame_id = "camera";
    ts.header.stamp = ros::Time::now();

    ts.transform.translation.x = cam_x;
    ts.transform.translation.y = cam_y;
    ts.transform.translation.z = cam_z;

    tf2::Quaternion qtn;
    qtn.setRPY(0,0,yaw);
    ts.transform.rotation.x = qtn.getX();
    ts.transform.rotation.y = qtn.getY();
    ts.transform.rotation.z = qtn.getZ();
    ts.transform.rotation.w = qtn.getW();
    pub_tf.sendTransform(ts);
}

void cone_callback(const tools_msgs::ConeArray::ConstPtr& cone_msg){
   pub_camera_tf();
   for(int i=0;i < cone_msg->cones.size();i++)
   {
        double x_cam = cone_msg->cones[i].position.x*PIX2M;
        double y_cam = cone_msg->cones[i].position.y*PIX2M;

        double x_rot = cos(yaw)*x_cam - sin(yaw)*y_cam;
        double y_rot = sin(yaw)*x_cam + cos(yaw)*y_cam;

        double x_base = x_rot + cam_x;
        double y_base = y_rot + cam_y;
        double z_base = cam_z;

        geometry_msgs::TransformStamped ts_cone;
        ts_cone.header.frame_id="base_link";
        ts_cone.child_frame_id="cone_"+std::to_string(i);
        ts_cone.header.stamp = ros::Time::now();
        ts_cone.transform.translation.x = x_base;
        ts_cone.transform.translation.y = y_base;
        ts_cone.transform.translation.z = z_base;

        tf2::Quaternion q_cone;
        q_cone.setRPY(0,0,0);
        ts_cone.transform.rotation.x = q_cone.getX();
        ts_cone.transform.rotation.y = q_cone.getY();
        ts_cone.transform.rotation.z = q_cone.getZ();
        ts_cone.transform.rotation.w = q_cone.getW();

        pub_tf.sendTransform(ts_cone);
        geometry_msgs::PointStamped point;
        point.header.frame_id = "base_link";
        point.header.stamp = ros::Time::now();
        point.point.x = x_base;
        point.point.y = y_base;
        point.point.z = z_base;
        pub_cone_base.publish(point);
   }

}


int main(int argc, char *argv[])
{
    setlocale(LC_ALL,"");
    ros::init(argc,argv,"cone_tf_node");
    ros::NodeHandle nh;
    ros::Subscriber sub = nh.subscribe("/test/camera_cones",10,cone_callback);

    pub_cone_base = nh.advertise<geometry_msgs::PointStamped>("/cone_tf_node/cone_base",10);

    ros::spin();

    return 0;
}

