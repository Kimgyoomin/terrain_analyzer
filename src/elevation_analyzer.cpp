// elevation_analyzer source file
#include "terrain_analyzer/elevation_analyzer.hpp"

// For Constructor
ElevationAnalyzer::ElevationAnalyzer(const ros::NodeHandle& nh) : nh_(nh) {
    // Subscribe /elevation_map topic which published by elevation_mapping
    mapSubscriber_ = nh_.subscribe("/elevation_map", 1, &ElevationAnalyzer::mapCallback, this);

    
    // Publish analyzed map by /analyzed_map topic
    analyzedMapPublisher_ = nh_.advertise<grid_map_msgs::GridMap>("/analyzed_map", 1, true);

    ROS_INFO("Elevation Analyzer Node has started.");
}


// For Callback Function
void ElevationAnalyzer::mapCallback(const grid_map_msgs::GridMap::ConstPtr& msg) {
    ROS_INFO_ONCE("Received first elevation map. Starting analysis...");


    // 1. Convert message to GridMap
    grid_map::GridMap map;
    grid_map::GridMapRosConverter::fromMessage(*msg, map);


    // 2. Add new custom layers and initialize them
    map.add("step_height", 0.0);
    map.add("slope", 0.0);          // Layer for slope calculation
    map.add("roughness", 0.0);      // Layer for roughness calculation
    map.add("traversability", 1.0); // Layer for traversability,


    // 3. Based on 'elevation' layer, calculate step height
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
        const grid_map::Index index = *it;
        if (!map.isValid(index, "elevation")) continue; // Skip if no elevation data

        float max_neighbor_diff = 0.0f;
        const float& current_elevation = map.at("elevation", index);

        for (int i = -1; i <= 1; ++i) {
            for (int j = -1; j <= 1; ++j) {
                if (i == 0 && j == 0) continue; // Skip the current cell
                grid_map::Index neighbor_index(index(0) + i, index(1) + j);
                if (map.isValid(neighbor_index, "elevation")) {
                    const float& neighbor_elevation = map.at("elevation", neighbor_index);
                    float diff = std::abs(current_elevation - neighbor_elevation);
                    if (diff > max_neighbor_diff) {
                        max_neighbor_diff = diff;
                    }
                }
            }
        }
        map.at("step_height", index) = max_neighbor_diff; // Set the maximum step height

        // Based on step height, set traversability (From now, just simple)
        float score = 1.0 - (max_neighbor_diff / 0.2); // If over 0.2m, set traversability to 0
        map.at("traversability", index) = std::max(0.0f, std::min(1.0f, score)); // Clamp between 0 and 1
    }

    // Publish final map with custom layers
    grid_map_msgs::GridMap outputMessage;
    grid_map::GridMapRosConverter::toMessage(map, outputMessage);
    analyzedMapPublisher_.publish(outputMessage);
}