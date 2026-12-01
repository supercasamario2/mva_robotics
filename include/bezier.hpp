#ifndef BEZIER_HPP
#define BEZIER_HPP

#include <optional>
#include <utility>
#include <vector>

#include "base.hpp"
#include "types.hpp"

class BezierGCS : public baseGCS {
private:
    GcsTrajectoryOptimization trajOpt;

    Subgraph* mainGraph = nullptr;
    Subgraph* sourceGraph = nullptr;
    Subgraph* targetGraph = nullptr;

public:
    BezierGCS(
        const std::vector<HPolyhedron>& regions,
        int order,
        int continuity,
        const std::optional<RegionEdges>& edges = std::nullopt,
        bool full_dim_overlap = false,
        double h_min = 1e-6,
        double h_max = 20.0
    );

    void addTimeCost(double weight);

    void addPathLengthCost(double weight);

    void addPathEnergyCost(double weight);

    void addVelocityLimits(
        const Eigen::VectorXd& lower_bound,
        const Eigen::VectorXd& upper_bound
    );

    void addSourceTarget(
        const Eigen::VectorXd& start,
        const Eigen::VectorXd& goal,
        const std::optional<Eigen::MatrixXd>& velocity = std::nullopt,
        int zero_deriv_boundary = 0
    );

    void resetGraph();

    SolveGCSResult SolvePath(
        bool rounding = false,
        bool verbose = false,
        bool preprocessing = false
    );

    const GCS& getGraph() const;
};

#endif