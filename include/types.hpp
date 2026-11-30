#include<vector>
#include<functional>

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
using solveGCSResult = std::tuple<Path, Result>;

using RoundingFunction_t = std::function<std::optional<Paths>(
    const GCS&,
    const Result&,
    const GCS::Vertex&,
    const GCS::Vertex&
)>;