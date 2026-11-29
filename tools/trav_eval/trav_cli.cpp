/*******************************************************************************
*   Copyright (C) 2024-2026 Cardinal Space Mining Club                         *
*                                                                              *
*   Licensed under the Apache License, Version 2.0 (the "License");            *
*   you may not use this file except in compliance with the License.           *
*   You may obtain a copy of the License at                                    *
*                                                                              *
*       http://www.apache.org/licenses/LICENSE-2.0                             *
*                                                                              *
*   Unless required by applicable law or agreed to in writing, software        *
*   distributed under the License is distributed on an "AS IS" BASIS,          *
*   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.   *
*   See the License for the specific language governing permissions and        *
*   limitations under the License.                                             *
*******************************************************************************/

/* Offline driver for TraversibilityGenerator, used by the traversability
 * comparison scripts: reads one chunk of map points from a binary file, runs
 * the generator exactly as TraversibilityWorker does and writes the result.
 *
 * Input file (little endian): uint32 num_points, float32[3] bounds_min,
 * float32[3] bounds_max, float32[3] gravity, float32[3] source_position,
 * then num_points x float32[3] points.
 * Output file: uint32 num_points, then num_points x float32[4] (x, y, z,
 * weight); the timing in microseconds is printed on stdout.
 *
 * usage: trav_cli IN OUT [key=value ...] with the keys of the
 * `traversibility` section (normal_estimation_radius, output_res, ...). */

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <pcl/point_types.h>

#include <modules/traversibility_gen.hpp>


namespace
{

using MapPoint = pcl::PointXYZ;
using TravPoint = pcl::PointXYZI;
using Generator = csm::perception::TraversibilityGenerator<MapPoint, TravPoint>;

struct Chunk
{
    pcl::PointCloud<MapPoint> points;
    Eigen::Vector3f bounds_min;
    Eigen::Vector3f bounds_max;
    Eigen::Vector3f gravity;
    Eigen::Vector3f source_position;
};

bool readChunk(const char* path, Chunk& chunk)
{
    std::ifstream file{path, std::ios::binary};
    uint32_t num_points = 0;
    file.read(reinterpret_cast<char*>(&num_points), sizeof(num_points));
    file.read(reinterpret_cast<char*>(chunk.bounds_min.data()), 12);
    file.read(reinterpret_cast<char*>(chunk.bounds_max.data()), 12);
    file.read(reinterpret_cast<char*>(chunk.gravity.data()), 12);
    file.read(reinterpret_cast<char*>(chunk.source_position.data()), 12);
    chunk.points.resize(num_points);
    for (uint32_t i = 0; i < num_points; i++)
    {
        file.read(
            reinterpret_cast<char*>(chunk.points[i].getVector3fMap().data()),
            12);
    }
    return static_cast<bool>(file);
}

bool writeResult(const char* path, const pcl::PointCloud<TravPoint>& result)
{
    std::ofstream file{path, std::ios::binary};
    const uint32_t num_points = static_cast<uint32_t>(result.size());
    file.write(reinterpret_cast<const char*>(&num_points), sizeof(num_points));
    for (const TravPoint& point : result)
    {
        const float values[4]{point.x, point.y, point.z, point.intensity};
        file.write(reinterpret_cast<const char*>(values), sizeof(values));
    }
    return static_cast<bool>(file);
}

}  // namespace



int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::fprintf(
            stderr,
            "usage: trav_cli IN OUT [key=value ...] [traversed=FILE]\n");
        return 2;
    }

    // --- Parameters (lance2 defaults) ---
    std::map<std::string, float> config{
        {   "normal_estimation_radius",  0.2f},
        {                 "output_res",  0.1f},
        {         "grad_search_radius",  0.3f},
        {              "min_grad_diff", 0.15f},
        {        "non_trav_grad_angle",  45.f},
        {           "avoidance_radius",  0.5f},
        {"trav_score_curvature_weight",   5.f},
        {     "trav_score_grad_weight",   1.f},
        {        "min_vox_cell_points",   3.f},
        {       "interp_point_samples",   7.f},
        // extensions (configureExtensions); defaults keep the original
        {            "interp_max_dist",  -1.f},
        {             "unknown_weight",  -1.f},
        {      "inflation_hard_radius",  -1.f},
        {      "inflation_soft_radius",  -1.f},
        // footprint check (configureFootprintCheck); radius <= 0: off
        {           "footprint_radius",  -1.f},
        {      "footprint_max_step_up", 0.12f},
        {    "footprint_max_step_down", 0.12f},
        {    "footprint_max_slope_deg",  20.f},
        {       "footprint_max_height",  0.7f},
        {      "footprint_min_sectors",   5.f},
        {  "footprint_min_step_points",   2.f},
        // traversed carving; positions from an optional file (see below)
        {               "carve_radius",  -1.f},
        {          "carve_min_spacing", 0.05f},
        {           "carve_max_height",  -1.f}
    };
    std::string traversed_path;
    for (int i = 3; i < argc; i++)
    {
        const std::string argument{argv[i]};
        if (argument.rfind("traversed=", 0) == 0)
        {
            traversed_path = argument.substr(10);
            continue;
        }
        const size_t equals = argument.find('=');
        if (equals == std::string::npos ||
            !config.count(argument.substr(0, equals)))
        {
            std::fprintf(stderr, "unknown parameter %s\n", argv[i]);
            return 2;
        }
        config[argument.substr(0, equals)] =
            std::strtof(argument.c_str() + equals + 1, nullptr);
    }

    Chunk chunk;
    if (!readChunk(argv[1], chunk))
    {
        std::fprintf(stderr, "cannot read %s\n", argv[1]);
        return 1;
    }

    // --- Run as TraversibilityWorker does ---
    Generator generator;
    generator.configure(
        config["normal_estimation_radius"],
        config["output_res"],
        config["grad_search_radius"],
        config["min_grad_diff"],
        config["non_trav_grad_angle"],
        config["avoidance_radius"],
        config["trav_score_curvature_weight"],
        config["trav_score_grad_weight"],
        static_cast<int>(config["min_vox_cell_points"]),
        static_cast<int>(config["interp_point_samples"]));
    generator.configureExtensions(
        config["interp_max_dist"],
        config["unknown_weight"],
        config["inflation_hard_radius"],
        config["inflation_soft_radius"]);
    generator.configureFootprintCheck(
        config["footprint_radius"],
        config["footprint_max_step_up"],
        config["footprint_max_step_down"],
        config["footprint_max_slope_deg"],
        config["footprint_max_height"],
        static_cast<int>(config["footprint_min_sectors"]),
        static_cast<int>(config["footprint_min_step_points"]));
    generator.configureTraversedCarving(
        config["carve_radius"],
        config["carve_min_spacing"],
        config["carve_max_height"]);
    if (!traversed_path.empty())
    {
        // float32 x, y, z triples: positions the robot occupied before this chunk
        std::ifstream file{traversed_path, std::ios::binary};
        Eigen::Vector3f position;
        while (file.read(reinterpret_cast<char*>(position.data()), 12))
        {
            generator.addTraversedPosition(position);
        }
    }

    const auto start = std::chrono::steady_clock::now();
    generator.processMapPoints(
        chunk.points,
        chunk.bounds_min,
        chunk.bounds_max,
        chunk.gravity,
        chunk.source_position);
    const auto end = std::chrono::steady_clock::now();

    pcl::PointCloud<TravPoint> result;
    generator.swapPoints(result);
    std::printf(
        "%lld\n",
        static_cast<long long>(
            std::chrono::duration_cast<std::chrono::microseconds>(end - start)
                .count()));
    return writeResult(argv[2], result) ? 0 : 1;
}
