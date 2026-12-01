#ifndef TYPES_HPP
#define TYPES_HPP

#include <functional>
#include <optional>
#include <vector>

#include "drake/geometry/optimization/graph_of_convex_sets.h"
#include "drake/geometry/optimization/hpolyhedron.h"
#include "drake/solvers/mathematical_program_result.h"

using drake::geometry::optimization::HPolyhedron;
using GCS = drake::geometry::optimization::GraphOfConvexSets;
using GCSOptions = drake::geometry::optimization::GraphOfConvexSetsOptions;
using Result = drake::solvers::MathematicalProgramResult;
using Path = std::vector<const GCS::Edge*>;
using Paths = std::vector<Path>;
using Vertex = GCS::Vertex;
using Vertices = std::vector<Vertex*>;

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

    Paths rounded_paths;
    std::vector<Result> rounded_results;

    // double initial_solve_time = 0.0;
    // double rounding_time = 0.0;
    double total_rounded_solver_time = 0.0;
    double max_rounded_solver_time = 0.0;
    std::optional<double> rounded_cost;
};

using RoundingFunction_t = std::function<std::optional<Paths>(
    const GCS&,
    const Result&,
    const GCS::Vertex&,
    const GCS::Vertex&
)>;

#endif