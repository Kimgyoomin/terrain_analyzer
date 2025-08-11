#include "terrain_analyzer/walkable_evaluator.hpp"
#include "terrain_analyzer/params.hpp"


#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/GridMap.h>
#include <dynamic_reconfigure/server.h>
#include <terrain_analyzer/AnalyzerConfig.h>
#include <ros/ros.h>
#include <memory>
#include <boost/bind.hpp>


using namespace terrain_analyzer;

class AnalyzerNode {
public:
    AnalyzerNode() : nh_("~") {

        // Initialize parameters, Load from parameter server
        nh_.param("in_map_topic", params_.in_map_topic, params_.in_map_topic);
        nh_.param("out_map_topic", params_.out_map_topic, params_.out_map_topic);

        double slope_deg = 20.0; // Default slope threshold in degrees
        nh_.param("slope_max_deg", slope_deg, slope_deg);
        params_.slope_max_rad = slope_deg * M_PI / 180.0;

        nh_.param("step_max_m",             params_.step_max_m,             params_.step_max_m);
        nh_.param("rough_max_m",            params_.rough_max_m,            params_.rough_max_m);
        nh_.param("var_max",                params_.var_max,                params_.var_max);
        nh_.param("nz_min",                 params_.nz_min,                 params_.nz_min);
        nh_.param("footprint_radius_m",     params_.footprint_radius_m,     params_.footprint_radius_m);
        nh_.param("use_morphology",         params_.use_morphology,         params_.use_morphology);
        nh_.param("morph_iters",            params_.morph_iters,            params_.morph_iters);

        // Evlauator
        eval_ = std::make_unique<WalkableEvaluator>(params_);

        // Subscribe and Publish
        sub_ = nh_.subscribe(params_.in_map_topic, 1, &AnalyzerNode::cb, this);
        pub_ = nh_.advertise<grid_map_msgs::GridMap>(params_.out_map_topic, 1, true);

        // dynamic reconfigure 
        srv_.setCallback(boost::bind(&AnalyzerNode::reconf, this, _1, _2));
    }

    void spin() {
        ros::Rate r(20); // 20 Hz
        while(ros::ok()) {
            ros::spinOnce();
            r.sleep();
        }
    }
    

private:
    void cb(const grid_map_msgs::GridMap& msg)
    {
        grid_map::GridMap m;
        grid_map::GridMapRosConverter::fromMessage(msg, m);
        eval_->compute(m);
        grid_map_msgs::GridMap out;
        grid_map::GridMapRosConverter::toMessage(m, out);
        pub_.publish(out);
    }

    void reconf(terrain_analyzer::AnalyzerConfig& c, uint32_t)
    {
        params_.slope_max_rad       = c.slope_max_deg * M_PI / 180.0;
        params_.step_max_m          = c.step_max_m;
        params_.rough_max_m         = c.rough_max_m;
        params_.var_max             = c.var_max;
        params_.nz_min              = c.nz_min;
        params_.footprint_radius_m  = c.footprint_radius_m;
        params_.use_morphology      = c.use_morphology;
        params_.morph_iters         = c.morph_iters;
    }
        ros::NodeHandle nh_;
        Params params_;
        std::unique_ptr<WalkableEvaluator> eval_;
        ros::Subscriber sub_;
        ros::Publisher pub_;
        dynamic_reconfigure::Server<terrain_analyzer::AnalyzerConfig> srv_;
    };

int main(int argc, char** argv) {
    ros::init(argc, argv, "elevation_analyzer_node");
    AnalyzerNode n;
    n.spin();
    return 0;
}