#include "terrain_analyzer/terrain_analyzer.hpp"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "terrain_analyzer");
    ros::NodeHandle nh("~");

    TerrainAnalyzer terrainAnalyzer(nh);

    ros::spin();
    return 0;
}