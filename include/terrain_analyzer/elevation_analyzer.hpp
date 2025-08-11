#ifndef ELEVATION_ANALYZER_HPP
#define ELEVATION_ANALYZER_HPP

#include <ros/ros.h>
#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_msgs/GridMap.h>

class ElevationAnalyzer {
public:
    // Constructor
    ElevationAnalyzer(const ros::NodeHandle& nh);

private:
    // Callback function
    void mapCallback(const grid_map_msgs::GridMap::ConstPtr& msg);

    // Variables related to ROS
    ros::NodeHandle nh_;
    ros::Subscriber mapSubscriber_;
    ros::Publisher analyzedMapPublisher_;
};


#endif // ELEVATION_ANALYZER_HPP