#pragma once
#include <grid_map_ros/grid_map_ros.hpp>

namespace terrain_analyzer {


inline bool readLayer(const grid_map::GridMap& m, const std::string& name,
                      const grid_map::Index& idx, float& out) {
    if (!m.exists(name) || !m.isValid(idx)) return false;
    out = m.at(name, idx);
    return std::isfinite(out);
}


inline void ensureLayer(grid_map::GridMap& m, const std::string& name, float init=0.0f) {
    if (!m.exists(name)) m.add(name, init);
}


} // namespace