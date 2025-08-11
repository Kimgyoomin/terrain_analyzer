#ifndef TERRAIN_ANALYZER_HPP
#define TERRAIN_ANALYZER_HPP

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_msgs/GridMap.h>

class TerrainAnalyzer {
public:
    // Constructor
    TerrainAnalyzer(const ros::NodeHandle& nh);

private:
    // Callback function
    void pointCloudCallback(const sensor_msgs::PointCloud2& msg);

    // Member variables
    ros::NodeHandle nh_;
    ros::Subscriber pointCloudSubscriber_;
    ros::Publisher gridMapPublisher_;
    grid_map::GridMap map_;
};

#endif // TERRAIN_ANALYZER_HPP