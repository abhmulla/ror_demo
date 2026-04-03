#include <vector>
#include <iostream>
#include <string>
// Ros Includes
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

// PCL Includes
#include <pcl/search/kdtree.h> 
#include <pcl/filters/filter.h> 
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl_conversions/pcl_conversions.h>


rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub;

std::string subscribed_topic;
std::string published_topic;

sensor_msgs::msg::PointCloud2 output_cloud;


// Callback
void cloud_cb(const sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg)
{
    std::cout<<"In callback"<<std::endl;
    // store the latest cloud as a *typed* PCL cloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered (new pcl::PointCloud<pcl::PointXYZ>);

    // Conversions
    pcl::PCLPointCloud2 pcl_pc2;
    pcl_conversions::toPCL(*cloud_msg,pcl_pc2);
    pcl::fromPCLPointCloud2(pcl_pc2,*cloud);

    // // Remove NaNs
    // std::vector<int> indices;
    // pcl::PointCloud<pcl::PointXYZ>::Ptr temp(new pcl::PointCloud<pcl::PointXYZ>);
    // pcl::removeNaNFromPointCloud(*cloud, *temp, indices);

    // Perform the Radius Outlier Removal Filter
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(cloud);
    sor.setMeanK(100);
    sor.setStddevMulThresh(0.5);
    sor.setNegative (false); // Remove outliers (keep inliers)

    if (cloud->is_dense) {
    std::cout<<"cloud is dense"<<std::endl;
    sor.filter(*cloud_filtered);  // failing here  
    }

    // Convert back to ROS2 and preserve header
    pcl::toROSMsg(*cloud_filtered, output_cloud);

}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("radius_removal");

    // Parameters with defaults (same style as ROS1 nh_private.param)
    node->declare_parameter("subscribed_topic","/depth_camera/points");
    node->declare_parameter("published_topic", "cloud_cleaned");

    node->get_parameter("subscribed_topic", subscribed_topic);
    node->get_parameter("published_topic", published_topic);

    // Subscriber
    auto sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        subscribed_topic, 10, cloud_cb);

    // Publisher
    pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(published_topic, 10);

    rclcpp::Rate rate(10);

    while (rclcpp::ok())
    {
      rclcpp::spin_some(node);
      pub->publish(output_cloud);

      rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}

