#ifndef BASE_GCS_HPP
#define BASE_GCS_HPP

#include <vector>
#include <functional>
#include <optional>

#include <Eigen/Dense>
#include "drake/geometry/optimization/graph_of_convex_sets.h"
#include "drake/geometry/optimization/hpolyhedron.h"
#include "drake/geometry/optimization/point.h"
#include "drake/solvers/solver_options.h"
#include "drake/solvers/common_solver_option.h"
#include "drake/solvers/mosek_solver.h"
#include "drake/solvers/gurobi_solver.h"
#include "drake/solvers/mathematical_program_result.h"
#include "drake/solvers/solver_interface.h"

#include "types.hpp"


using drake::geometry::optimization::Point;
using drake::solvers::SolverOptions;
using drake::solvers::CommonSolverOption;
using drake::solvers::MosekSolver;
using drake::solvers::GurobiSolver;

// using RoundingFunction = std::function<Path(const Graph&)>;
/**
 * @brief Computes the affine dimension of a polytope P = {x | Ax <= b}.
 *
 * Iteratively identifies implicit equality constraints by solving a
 * maximum-slack linear program and examining its dual multipliers.
 * Once all implicit equalities are identified, the dimension is
 * computed as n - rank(A_eq).
 *
 * @param A Constraint matrix of size m x n.
 * @param b Constraint bounds of size m.
 * @param tol Numerical tolerance for slack and dual multiplier tests.
 * @return Affine dimension of the polytope, or -1 if it is empty.
 * @throws std::invalid_argument If A and b have incompatible dimensions.
 */
Eigen::Index polytopeDimension(const Eigen::MatrixXd &A, const Eigen::VectorXd &b, double tol = 1e-4 );

class baseGCS {
public:

    // Attributs
    std::vector<HPolyhedron> regions;
    GCS gcs;
    GCSOptions options;
    size_t dimension;
    std::vector<RoundingFunction_t> roundingFn;

    GCS::Vertex* source = nullptr;
    GCS::Vertex* target = nullptr;

    // Constructeurs
    baseGCS(std::vector<HPolyhedron> regions);
    baseGCS();

    // Méthodes
    std::vector<std::vector<GCS::Edge*>> addSourceTarget(Eigen::VectorXd source, Eigen::VectorXd target);
    std::vector<std::vector<int>> findStartGoalEdges(Eigen::VectorXd start, Eigen::VectorXd goal);
    std::vector<std::pair<int, int>> findEdgesViaOverlaps();
    std::vector<std::pair<int, int>> findEdgesViaFullDimensionOverlaps() const;
    void setSolver(const drake::solvers::SolverInterface& solver);
    void setSolverOptions(const drake::solvers::SolverOptions& solverOptions);

    void setRoundingStrategy(std::vector<RoundingFunction_t> roundingFunctions);

    void resetGraph(std::optional<Vertices> vertices = std::nullopt);

    // void visualizeGraph(std::string file_type);

    SolveGCSResult solveGCS(bool rounding, bool preprocessing, bool verbose = false, TrajectoryContext* context = nullptr);

    void setPaperOptions();
};

#endif