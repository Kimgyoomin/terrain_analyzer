#include "terrain_analyzer/terrain_analyzer.hpp"


// For Constructor
TerrainAnalyzer::TerrainAnalyzer(const ros::NodeHandle& nh) : nh_(nh) {
    pointCloudSubscriber_ = nh_.subscribe("/velodyne_points", 1, &TerrainAnalyzer::pointCloudCallback, this);
    gridMapPublisher_ = nh_.advertise<grid_map_msgs::GridMap>("terrain_grid_map", 1, true);

    map_.setFrameId("map");                                 // Fixed Frame for purpose
    map_.setGeometry(grid_map::Length(2.0, 2.0), 0.1);      // 5 * 5 m grid map with 0.1 m resolution
    map_.add("elevation");
    map_.add("obstacle_height");
    map_.add("traversability");
    ROS_INFO("Terrain Analyzer Node Initialized");
}





// For Callback Function
void TerrainAnalyzer::pointCloudCallback(const sensor_msgs::PointCloud2& msg) {
    ROS_INFO_ONCE("Received and processing first PointCloud2 message...");
    map_.clear("elevation");  // Clear 'elevation' layer of Grid Map

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
        // Find Grid Map cell index from (x, y) position for point
        grid_map::Position point_position(*iter_x, *iter_y);
        grid_map::Index index;
        if (map_.getIndex(point_position, index))
        {   
            // If there are value in current cell, set more high value (to express terrain height
            const float ground_z = *iter_z + 0.6; // Get the z value of the point
            if (map_.isValid(index, "elevation")) {
                if (*iter_z > map_.at("elevation", index)) {
                    // map_.at("elevation", index) = *iter_z; // Set the maximum height
                    map_.at("elevation", index) = ground_z; // Set the maximum height
                }
            }
            else {
                // If no value in current cell, set the height value
                // map_.at("elevation", index) = *iter_z;
                map_.at("elevation", index) = ground_z;
            }
        }
    }

    map_["obstacle_height"].setZero();  // Initialize 'obstacle_height' layer with zero
    map_["traversability"].setConstant(1.0);  // Initialize 'traversability' layer with 1.0 (traversable)

    for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
        const grid_map::Index index = *it;
        if (!map_.isValid(index, "elevation")) continue; // Skip if no elevation data

        float max_neighbor_diff = 0.0f;
        const float& current_elevation = map_.at("elevation", index);

        for (int i = -1; i <= 1; ++i) {
            for (int j = -1; j <= 1; ++j) {
                if (i == 0 && j ==0) continue; // Skip the current cell itself
                grid_map::Index neighbor_index(index(0) + i, index(1) + j);
                if (map_.isValid(neighbor_index, "elevation")) {
                    const float& neighbor_elevation = map_.at("elevation", neighbor_index);
                    float diff = std::abs(current_elevation - neighbor_elevation);
                    if (diff > max_neighbor_diff) {
                        max_neighbor_diff = diff; // Update max difference
                    }
                }
            }
        }
        map_.at("obstacle_height", index) = max_neighbor_diff;
        float score = 1.0 - (max_neighbor_diff / 0.2); // Normalize to 0-1 range
        map_.at("traversability", index) = std::max(0.0f, std::min(1.0f, score)); // Clamp to 0-1

    }

    grid_map_msgs::GridMap message;
    grid_map::GridMapRosConverter::toMessage(map_, message);
    gridMapPublisher_.publish(message);
}