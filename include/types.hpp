#ifndef TYPES_HPP
#define TYPES_HPP

#include <functional>
#include <optional>
#include <vector>

#include "drake/geometry/optimization/graph_of_convex_sets.h"
#include "drake/geometry/optimization/hpolyhedron.h"
#include "drake/solvers/mathematical_program_result.h"
#include "drake/planning/trajectory_optimization/gcs_trajectory_optimization.h"
#include "drake/common/trajectories/composite_trajectory.h"

using drake::geometry::optimization::HPolyhedron;
using GCS = drake::geometry::optimization::GraphOfConvexSets;
using GCSOptions = drake::geometry::optimization::GraphOfConvexSetsOptions;
using Result = drake::solvers::MathematicalProgramResult;
using Path = std::vector<const GCS::Edge*>;
using Paths = std::vector<Path>;
using Vertex = GCS::Vertex;
using Vertices = std::vector<Vertex*>;

using GcsTrajectoryOptimization =
    drake::planning::trajectory_optimization::GcsTrajectoryOptimization;

using Subgraph = GcsTrajectoryOptimization::Subgraph;
using ConvexSets = drake::geometry::optimization::ConvexSets;
using Trajectory = drake::trajectories::CompositeTrajectory<double>;

using RegionEdges = std::vector<std::pair<int, int>>;

struct TrajectoryContext {
    GcsTrajectoryOptimization& trajOpt;
    Subgraph& sourceGraph;
    Subgraph& targetGraph;
};

struct RelaxationResult {
    Result relaxation_result;
    double relaxation_solver_time;
    double relaxation_cost;
};

struct MIPResult {
    Result mip_result;
    double mip_solver_time;
    double mip_cost;
    std::optional<Path> mip_path;
};

struct SolveGCSResult {
    std::optional<Path> best_path;
    std::optional<Result> best_result;
    std::optional<RelaxationResult> relaxation_result;
    std::optional<MIPResult> mip_result;
    std::optional<Result> initial_result;
    std::optional<Paths> rounded_paths;
    Paths rounded_paths;
    std::vector<Result> rounded_results;

    // double initial_solve_time = 0.0;
    // double rounding_time = 0.0;
    double total_rounded_solver_time = 0.0;
    double max_rounded_solver_time = 0.0;
    std::optional<double> rounded_cost;
    std::optional<Trajectory> trajectory;
};

using RoundingFunction_t = std::function<std::optional<Paths>(
    const GCS&,
    const Result&,
    const GCS::Vertex&,
    const GCS::Vertex&
)>;

#endif