#ifndef BASE_GCS_HPP
#define BASE_GCS_HPP

#include <Eigen/Dense>
#include <vector>

#include "drake/geometry/optimization/graph_of_convex_sets.h"
#include "drake/geometry/optimization/hpolyhedron.h"
#include "drake/geometry/optimization/point.h"
#include "drake/solvers/solver_options.h"
#include "drake/solvers/common_solver_option.h"
#include "drake/solvers/mosek_solver.h"
#include "drake/solvers/gurobi_solver.h"

using drake::geometry::optimization::HPolyhedron;
using drake::geometry::optimization::GraphOfConvexSets;
using drake::geometry::optimization::GraphOfConvexSetsOptions;
using drake::geometry::optimization::Point;
using drake::solvers::SolverOptions;
using drake::solvers::CommonSolverOption;
using drake::solvers::MosekSolver;
using drake::solvers::GurobiSolver;

size_t polytopeDimension(Eigen::MatrixXd &A, Eigen::VectorXd &b);

class baseGCS {
public:

    // Attributs
    std::vector<HPolyhedron> regions;
    GraphOfConvexSets gcs;
    GraphOfConvexSetsOptions options;
    size_t dimension;

    GraphOfConvexSets::Vertex* source = nullptr;
    GraphOfConvexSets::Vertex* target = nullptr;

    // Constructeurs
    baseGCS(std::vector<HPolyhedron> regions);
    baseGCS();

    // Méthodes
    std::vector<std::vector<GraphOfConvexSets::Edge*>> addSourceTarget(Eigen::VectorXd source, Eigen::VectorXd target);
    std::vector<std::vector<int>> findStartGoalEdges(Eigen::VectorXd start, Eigen::VectorXd goal);
    std::vector<std::pair<int, int>> findEdgesViaOverlaps();
    void setPaperOptions();
};

#endif