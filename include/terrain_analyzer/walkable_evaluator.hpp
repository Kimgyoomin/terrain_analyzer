#pragma once
#include "terrain_analyzer/params.hpp"
#include <grid_map_ros/grid_map_ros.hpp>


namespace terrain_analyzer {

class WalkableEvaluator {
public:
    explicit WalkableEvaluator(const Params& p) : p_(p) {}
    void compute(grid_map::GridMap& map);

private:
    Params p_;
    double  slopeAt(const grid_map::GridMap& m, const grid_map::Index& idx) const;
    bool    patchOk(const grid_map::GridMap& m, const grid_map::Index& cidx) const;
};

} // namespace terrain_analyzer