// Calls the authors' planner classes the way planner_ros_node does, without ROS.
// The grid (squared distance and cost) is the .gridm file that the authors' own node computes and saves.
// driver <map.bt> <map.gridm> <shipped|inv|edf> <wx> <wy> <wz> <cw> <los> <pairs.txt|-> <out.jsonl|occ.bin> <reps> <planner>...
#include <octomap/octomap.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "Planners/AStar.hpp"
#include "Planners/AStarM1.hpp"
#include "Planners/LazyThetaStar.hpp"
#include "Planners/LazyThetaStarM1.hpp"
#include "Planners/ThetaStar.hpp"
#ifndef EDF_BRANCH
#include "Planners/AStarM2.hpp"
#include "Planners/LazyThetaStarM1Mod.hpp"
#include "Planners/LazyThetaStarM2.hpp"
#include "Planners/ThetaStarM1.hpp"
#include "Planners/ThetaStarM2.hpp"
#endif

using namespace Planners;
using utils::Node;
using utils::Vec3i;

static long g_calls = 0, g_wrong = 0;  // SetVertex searches, and those whose parent is not the cheapest

#ifndef EDF_BRANCH
// Counts how often the authors' SetVertex ends with a parent that is not the cheapest one it looked at.
class CountM1 : public LazyThetaStarM1 {
public:
    CountM1() : LazyThetaStarM1(true) {}
protected:
    void SetVertex(Node *s) override {
        const bool los = utils::LineOfSight::bresenham3DWithMaxThreshold(s->parent, s, discrete_world_, max_line_of_sight_cells_);
        LazyThetaStarM1::SetVertex(s);
        if (los) return;
        unsigned int best = std::numeric_limits<unsigned int>::max();
        for (const auto &d : direction) {
            Node *n = discrete_world_.getNodePtr(s->coordinates + d);
            if (n == nullptr || n->occuppied || !n->isInClosedList) continue;
            const unsigned int g = n->G + utils::geometry::distanceBetween2Nodes(n, s) + static_cast<unsigned int>(cost_weight_ * n->cost);
            best = std::min(best, g);
        }
        if (best == std::numeric_limits<unsigned int>::max()) return;
        ++g_calls;
        if (s->G > best) ++g_wrong;
    }
};
// Copy of the authors' SetVertex with the missing line "G_max = G_new".
class FixedM1 : public LazyThetaStarM1 {
public:
    explicit FixedM1(bool key) : LazyThetaStarM1(true), key_(key) {}
protected:
    bool key_;
    void SetVertex(Node *s) override {
        line_of_sight_checks_++;
        if (utils::LineOfSight::bresenham3DWithMaxThreshold(s->parent, s, discrete_world_, max_line_of_sight_cells_)) return;
        unsigned int G_max = std::numeric_limits<unsigned int>::max();
        for (const auto &d : direction) {
            Node *n = discrete_world_.getNodePtr(s->coordinates + d);
            if (n == nullptr || n->occuppied || !n->isInClosedList) continue;
            const auto c = static_cast<unsigned int>(cost_weight_ * n->cost * utils::dist_scale_factor_reduced_);
            const unsigned int g = n->G + utils::geometry::distanceBetween2Nodes(n, s) + c;
            if (g < G_max) {
                G_max = g;
                s->parent = n;
                s->G = g;
                s->C = c;
                s->gplush = s->G + s->H;
            }
        }
    }
    // Second correction (key_): refresh the key of the open list, as the other planners do.
    void ComputeCost(Node *s, Node *s2) override {
        LazyThetaStarM1::ComputeCost(s, s2);
        if (key_) s2->gplush = s2->G + s2->H;
    }
};
#endif

static std::unique_ptr<AlgorithmBase> make(const std::string &n) {
    if (n == "astar") return std::make_unique<AStar>(true);
    if (n == "astar_m1") return std::make_unique<AStarM1>(true);
    if (n == "thetastar") return std::make_unique<ThetaStar>(true);
    if (n == "lazy") return std::make_unique<LazyThetaStar>(true);
    if (n == "lazy_m1") return std::make_unique<LazyThetaStarM1>(true);
#ifndef EDF_BRANCH
    if (n == "astar_m2") return std::make_unique<AStarM2>(true);
    if (n == "thetastar_m1") return std::make_unique<ThetaStarM1>(true);
    if (n == "thetastar_m2") return std::make_unique<ThetaStarM2>(true);
    if (n == "lazy_m1mod") return std::make_unique<LazyThetaStarM1Mod>(true);
    if (n == "lazy_m2") return std::make_unique<LazyThetaStarM2>(true);
    if (n == "lazy_m1_count") return std::make_unique<CountM1>();
    if (n == "lazy_m1_fix") return std::make_unique<FixedM1>(false);
    if (n == "lazy_m1_fixkey") return std::make_unique<FixedM1>(true);
#endif
    throw std::runtime_error("unknown planner " + n);
}

static long rssKb() {
    std::ifstream f("/proc/self/statm");
    long a = 0, b = 0;
    f >> a >> b;
    return b * 4;
}

int main(int argc, char **argv) {
    if (argc < 13) return 2;
    const std::string mode = argv[3];
    const float res = 0.2F;  // the node keeps the resolution as float

    octomap::OcTree tree(0.1);
    if (!tree.readBinary(argv[1])) return 3;
    double x0, y0, z0, x1, y1, z1;
    tree.getMetricMin(x0, y0, z0);
    tree.getMetricMax(x1, y1, z1);
    const float mx = static_cast<float>(x1 - x0), my = static_cast<float>(y1 - y0), mz = static_cast<float>(z1 - z0);
    const float inv = 1.0 / static_cast<float>(tree.getResolution());
    struct P { float x, y, z; };
    std::vector<P> cloud;
    for (auto it = tree.begin_leafs(), e = tree.end_leafs(); it != e; ++it)
        if (tree.isNodeOccupied(*it))
            cloud.push_back({static_cast<float>(it.getX() - x0), static_cast<float>(it.getY() - y0), static_cast<float>(it.getZ() - z0)});

    std::ifstream gf(argv[2], std::ios::binary);
    int hdr[4];
    float dev;
    gf.read(reinterpret_cast<char *>(hdr), sizeof hdr);
    gf.read(reinterpret_cast<char *>(&dev), sizeof dev);
    std::vector<utils::gridCell> grid(hdr[0]);
    gf.read(reinterpret_cast<char *>(grid.data()), sizeof(utils::gridCell) * grid.size());
    if (!gf) return 4;

    std::vector<std::pair<Vec3i, Vec3i>> pairs;
    if (std::string(argv[9]) != "-") {
        std::ifstream pf(argv[9]);
        Vec3i a, b;
        while (pf >> a.x >> a.y >> a.z >> b.x >> b.y >> b.z) pairs.push_back({a, b});
    }
    const Vec3i ws{static_cast<int>(std::floor(std::stof(argv[4]) / res)), static_cast<int>(std::floor(std::stof(argv[5]) / res)),
                   static_cast<int>(std::floor(std::stof(argv[6]) / res))};
    const double resd = res;
    std::ofstream out(argv[10], std::ios::binary);
    const int reps = std::stoi(argv[11]);

    for (int a = 12; a < argc; ++a) {
        const std::string name = argv[a];
        g_calls = g_wrong = 0;
        auto alg = make(name);
        alg->setWorldSize(ws, res);
        alg->setHeuristic(Heuristic::euclidean);
        alg->setInflationConfig(true, static_cast<unsigned int>(std::round(0.2 / res)));
        for (const auto &p : cloud)
            alg->addCollision(Vec3i{static_cast<int>(std::round(p.x / resd)), static_cast<int>(std::round(p.y / resd)), static_cast<int>(std::round(p.z / resd))});
        for (int i = 0; i < ws.x; ++i)
            for (int j = 0; j < ws.y; ++j)
                for (int k = 0; k < ws.z; ++k) {
                    const float x = i * resd, y = j * resd, z = k * resd;
                    float c = 0;
                    if (x < mx && y < my && z < mz) {
                        const int id = static_cast<int>(x * inv) + static_cast<int>(y * inv) * hdr[1] + static_cast<int>(z * inv) * hdr[1] * hdr[2];
                        const float d = std::sqrt(grid[id].dist);
                        c = mode == "shipped" ? grid[id].prob : (mode == "inv" ? 1.0F / std::max(d, 0.01F) : d);
                    }
                    alg->configureCellCost({i, j, k}, c);
                }
        alg->setMaxLineOfSight(std::stof(argv[8]));
        alg->setCostFactor(std::stof(argv[7]));
        if (name == "astar" && pairs.empty()) {  // write the inflated occupancy
            out.write(reinterpret_cast<const char *>(&ws), sizeof(int) * 3);
            for (const auto &n : alg->getInnerWorld()->getElements()) out.put(n.occuppied ? 1 : 0);
        }
        long rss0 = 0;
        for (size_t q = 0; q < pairs.size(); ++q) {
            out << "{\"planner\":\"" << name << "\",\"pair\":" << q << ",\"ms\":[";
            PathData r;
            for (int t = 0; t < reps; ++t) {
                r = alg->findPath(pairs[q].first, pairs[q].second);
                out << (t ? "," : "") << std::get<double>(r["time_spent"]) / 1000.0;
                if (q == 0 && t == 0) rss0 = rssKb();
            }
            const bool ok = std::get<bool>(r["solved"]);
            out << "],\"solved\":" << (ok ? "true" : "false") << ",\"explored\":" << std::get<size_t>(r["explored_nodes"])
                << ",\"length\":" << std::get<double>(r["path_length"]) << ",\"los_cells\":" << std::get<unsigned int>(r["max_line_of_sight_cells"])
                << ",\"los_checks\":" << std::get<unsigned int>(r["line_of_sight_checks"]) << ",\"g\":" << std::get<unsigned int>(r["g_final_node"])
                << ",\"total_cost1\":" << std::get<unsigned int>(r["total_cost1"]) << ",\"path\":[";
            const auto &path = std::get<utils::CoordinateList>(r["path"]);
            for (size_t i = 0; i < path.size(); ++i)
                out << (i ? "," : "") << "[" << path[i].x << "," << path[i].y << "," << path[i].z << "]";
            out << "]}\n" << std::flush;
        }
        std::cout << "DONE " << name << " rss_kb " << rss0 << " -> " << rssKb() << " searches " << g_calls << " wrong " << g_wrong << std::endl;
    }
    return 0;
}
