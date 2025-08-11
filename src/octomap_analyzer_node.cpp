#include <ros/ros.h>
#include <grid_map_ros/grid_map_ros.hpp>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <octomap/octomap.h>


class OctomapAnalyzer {
public:
    OctomapAnalyzer(ros::NodeHandle& nh) {
        // Subscribe OctoMap topic
        octomapSubscriber_ = nh.subscribe("/octomap_binary", 1, &OctomapAnalyzer::octomapCallback, this);

        // Publish analyzed GridMap
        gridMapPublisher_ = nh.advertise<grid_map_msgs::GridMap>("/analyzed_grid_map", 1, true);

        ROS_INFO("OctomapAnalyzer node has started.");
    }

private:
    void octomapCallback(const octomap_msgs::Octomap::ConstPtr& msg) {
        ROS_INFO_ONCE("Received first OctoMap message...");



        // In here, point logic will be in here
        // 1. Octomap -> GridMap conversion
        // 2. custom layer(step_height, traversability etc...) calculateion
        // 3. Publish GridMap


        // From now, publish empty GridMap and just check connection
        grid_map::GridMap map({"elevation"});
        map.setFrameId("odom");
        map.setGeometry(grid_map::Length(5.0, 5.0), 0.1); // 5m x 5m grid map with 0.1m resolution

        grid_map_msgs::GridMap outputMessage;
        grid_map::GridMapRosConverter::toMessage(map, outputMessage);
        gridMapPublisher_.publish(outputMessage);
    }

    ros::Subscriber octomapSubscriber_;
    ros::Publisher gridMapPublisher_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "octomap_analyzer_node");
    ros::NodeHandle nh;

    OctomapAnalyzer octomapAnalyzer(nh);

    ros::spin();
    return 0;
}