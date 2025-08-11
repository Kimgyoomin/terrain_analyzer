#pragma once
#include <string>
#include <cmath>

namespace terrain_analyzer {


    struct Params {
    //
    std::string in_map_topic        = "/elevation_mapping/elevation_map";
    std::string out_map_topic       = "/walkable_map";
    
    // layer names
    std::string elevation_name      = "elevation";
    std::string slope_name          = "slope";
    std::string variance_name       = "variance";
    std::string normal_z_name       = "normal_z";
    std::string out_layer_name      = "walkable";

    // thresholds
    double slope_max_rad            = 20.0 * M_PI/180.0; // 30 degrees in radians
    double step_max_m               = 0.15;              // 15 cm
    double rough_max_m              = 0.02;              // 2 cm
    double var_max                  = 0.01;              // 1 cm^2
    double nz_min                   = 0.3;               // Normal Z value minimum threshold



    // footprint parameters
    double footprint_radius_m       = 0.031;

    // morphology parameters
    bool use_morphology             = true;
    int morph_iters                 = 1;                 // Number of iterations for morphology
    
};


}


