#pragma once
#include <grid_map_cv/grid_map_cv.hpp>
#include <opencv2/imgproc.hpp>
#include <limits>

namespace terrain_analyzer {


inline void morphOpen01(grid_map::GridMap& map, const std::string& layer,
                        int radius_cells, int iters = 1) {
    cv::Mat img;
    // static bool toImage(const GridMap&, const std::string&, int, float, float, cv::Mat&)
    // toImage template needs (gridMap, layer, encoding, lowerValue, upperValue, img)
    grid_map::GridMapCvConverter::toImage<unsigned char, 1>(
        map, layer, CV_8UC1, 0.0f, 1.0f, img);    // 0 ... 1 scalar -> 0 ... 255 img

    cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_ELLIPSE, cv::Size(2*radius_cells + 1, 2*radius_cells + 1));

    for (int i = 0; i < iters; ++i)
        cv::morphologyEx(img, img, cv::MORPH_OPEN, kernel);

    grid_map::GridMapCvConverter::addLayerFromImage<unsigned char, 1>(
        img, layer, map, 0.0f, 1.0f, std::numeric_limits<double>::quiet_NaN());
}


} // namespace terrain_analyzer