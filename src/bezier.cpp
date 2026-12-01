#include "bezier.hpp"

#include <stdexcept>

#include "drake/geometry/optimization/point.h"

using drake::geometry::optimization::Point;


BezierGCS::BezierGCS(
    const std::vector<HPolyhedron>& regions,
    int order,
    int continuity,
    const std::optional<RegionEdges>& edges,
    bool full_dim_overlap,
    double h_min,
    double h_max
)
    : baseGCS(regions),
      trajOpt(regions.front().ambient_dimension())
{
    if (order < 1 || continuity < 0 || continuity >= order) {
        throw std::invalid_argument("Invalid order or continuity");
    }

    ConvexSets convexRegions;

    for (const HPolyhedron& region : regions) {
        convexRegions.emplace_back(region.Clone());
    }

    if (edges.has_value()) {
        mainGraph = &trajOpt.AddRegions(
            convexRegions, *edges, order, h_min, h_max
        );
    }
    else if (full_dim_overlap) {
        mainGraph = &trajOpt.AddRegions(
            convexRegions,
            findEdgesViaFullDimensionOverlaps(),
            order, h_min, h_max
        );
    }
    else {
        mainGraph = &trajOpt.AddRegions(
            convexRegions, order, h_min, h_max
        );
    }

    for (int k = 1; k <= continuity; k++) {
        mainGraph->AddPathContinuityConstraints(k);
    }
}

void BezierGCS::addTimeCost(double weight) {
    mainGraph->AddTimeCost(weight);
}


void BezierGCS::addPathLengthCost(double weight) {
    mainGraph->AddPathLengthCost(weight);
}


void BezierGCS::addPathEnergyCost(double weight) {
    mainGraph->AddPathEnergyCost(weight);
}


void BezierGCS::addVelocityLimits(
    const Eigen::VectorXd& lower_bound,
    const Eigen::VectorXd& upper_bound
) {
    mainGraph->AddVelocityBounds(lower_bound, upper_bound);
}

void BezierGCS::addSourceTarget(
    const Eigen::VectorXd& start,
    const Eigen::VectorXd& goal,
    const std::optional<Eigen::MatrixXd>& velocity,
    int zero_deriv_boundary
) {
    resetGraph();

    ConvexSets sourceRegions;
    ConvexSets targetRegions;

    sourceRegions.emplace_back(Point(start).Clone());
    targetRegions.emplace_back(Point(goal).Clone());

    // Source and target are fixed points with zero duration.
    sourceGraph = &trajOpt.AddRegions(
        sourceRegions, 0, 0.0, 0.0, "source"
    );

    targetGraph = &trajOpt.AddRegions(
        targetRegions, 0, 0.0, 0.0, "target"
    );

    auto& sourceEdges = trajOpt.AddEdges(*sourceGraph, *mainGraph);
    auto& targetEdges = trajOpt.AddEdges(*mainGraph, *targetGraph);

    if (sourceEdges.Edges().empty() || targetEdges.Edges().empty()) {
        resetGraph();
        throw std::runtime_error("Source or target is not connected");
    }

    // Optional boundary velocities.
    if (velocity.has_value()) {
        Eigen::VectorXd v_start = velocity->row(0).transpose();
        Eigen::VectorXd v_goal = velocity->row(1).transpose();

        sourceEdges.AddVelocityBounds(v_start, v_start);
        targetEdges.AddVelocityBounds(v_goal, v_goal);
    }

    // Optional zero boundary derivatives.
    for (int k = 1; k <= zero_deriv_boundary; k++) {
        sourceEdges.AddZeroDerivativeConstraints(k);
        targetEdges.AddZeroDerivativeConstraints(k);
    }
}

void BezierGCS::resetGraph() {
    if (sourceGraph != nullptr) {
        trajOpt.RemoveSubgraph(*sourceGraph);
        sourceGraph = nullptr;
    }

    if (targetGraph != nullptr) {
        trajOpt.RemoveSubgraph(*targetGraph);
        targetGraph = nullptr;
    }
}

SolveGCSResult BezierGCS::SolvePath(
    bool rounding,
    bool verbose,
    bool preprocessing
) {
    if (sourceGraph == nullptr || targetGraph == nullptr) {
        throw std::runtime_error("Source and target not defined");
    }

    TrajectoryContext context{
        trajOpt,
        *sourceGraph,
        *targetGraph
    };

    return solveGCS(rounding, preprocessing, verbose, &context);
}

const GCS& BezierGCS::getGraph() const {
    return trajOpt.graph_of_convex_sets();
}