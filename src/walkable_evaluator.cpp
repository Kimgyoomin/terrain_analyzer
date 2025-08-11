#include "terrain_analyzer/walkable_evaluator.hpp"
#include "terrain_analyzer/gridmap_io.hpp"
#include "terrain_analyzer/morphology.hpp"
#include <cmath>
#include <limits>

namespace ta = terrain_analyzer;

namespace terrain_analyzer {


double WalkableEvaluator::slopeAt(const grid_map::GridMap& m, const grid_map::Index& idx) const {
    float s;
    if (readLayer(m, p_.slope_name, idx, s)) return std::fabs(s);       // Use slope Layer


    // If none, use centeral difference method to calculate slope
    const double res = m.getResolution();
    grid_map::Index ixp = idx + grid_map::Index(1, 0);
    grid_map::Index ixm = idx + grid_map::Index(-1, 0);
    grid_map::Index iyp = idx + grid_map::Index(0, 1);
    grid_map::Index iym = idx + grid_map::Index(0, -1);
    if (!m.isValid(ixp) || !m.isValid(ixm) || !m.isValid(iyp) || !m.isValid(iym))
        return std::numeric_limits<double>::infinity();

    float zxp, zxm, zyp, zym;
    if (!readLayer(m, p_.elevation_name, ixp, zxp) ||
        !readLayer(m, p_.elevation_name, ixm, zxm) ||
        !readLayer(m, p_.elevation_name, iyp, zyp) ||
        !readLayer(m, p_.elevation_name, iym, zym))
        return std::numeric_limits<double>::infinity();


    const double gx = (zxp - zxm) / (2.0 * res);
    const double gy = (zyp - zym) / (2.0 * res);
    return std::atan(std::sqrt(gx * gx + gy * gy));

}

bool WalkableEvaluator::patchOk(const grid_map::GridMap& m, const grid_map::Index& cidx) const {
    if (!m.exists(p_.elevation_name) || !m.isValid(cidx)) return false;

    // Optional : Check covariance/normal
    float v;
    if (readLayer(m, p_.variance_name, cidx, v) && v > p_.var_max) return false;

    float nz;
    if (readLayer(m, p_.normal_z_name, cidx, nz) && std::fabs(nz) < p_.nz_min) return false;

    // Check slope
    if (slopeAt(m, cidx) > p_.slope_max_rad) return false;

    // step/roughness based on patch
    const double res = m.getResolution();
    const int r = std::max(1, int(std::ceil(p_.footprint_radius_m / res)));

    std::vector<float> zs;
    zs.reserve((2 * r + 1) * (2 * r + 1));

    for (int dx = -r; dx <= r; ++dx) {
        for (int dy = -r; dy <= r; ++dy) {
            grid_map::Index q = cidx + grid_map::Index(dx, dy);
            float z;
            if (!readLayer(m, p_.elevation_name, q, z)) return false;  // unknown included -> cannot
            zs.push_back(z);
        }
    }

    double sum = 0.0; for (auto z: zs) sum += z;
    const double mean = sum/zs.size();
    double s2 = 0.0, maxdev = 0.0;
    for (auto z: zs) {
        const double d = z - mean;
        s2 += d * d;
        if (std::fabs(d) > maxdev) maxdev = std::fabs(d);
    }
    const double rms = std::sqrt(s2 / zs.size());
    if (maxdev > p_.step_max_m) return false; // step height
    if (rms > p_.rough_max_m) return false; // roughness

    return true;
}

void WalkableEvaluator::compute(grid_map::GridMap& map) {
    ensureLayer(map, p_.out_layer_name, 0.0f);
    map[p_.out_layer_name].setZero();


    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
        const grid_map::Index idx(*it);

        grid_map::Position pos;
        if (!map.getPosition(idx, pos)) continue;           // Skip if position is invalid
        if (!map.isInside(pos)) continue;                   // Check whether position is inside the map

        map.at(p_.out_layer_name, idx) = patchOk(map, idx) ? 1.0f : 0.0f;
    }

    // Morphology : exclude valid patches which is smaller than footprint radius
    if (p_.use_morphology) {
        const int r = std::max(1, int(std::ceil(p_.footprint_radius_m / map.getResolution())));
        morphOpen01(map, p_.out_layer_name, r, p_.morph_iters);
    }
}

} // namespace terrain_analyzer