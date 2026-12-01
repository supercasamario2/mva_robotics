#include <Eigen/Dense>
#include <vector>

#include "drake/geometry/optimization/graph_of_convex_sets.h"

using drake::geometry::optimization::GraphOfConvexSets;

std::pair<float, int> removeRedundancies(GraphOfConvexSets& gcs, GraphOfConvexSets::Vertex& s, GraphOfConvexSets::Vertex& t, float tol = 1e-4, bool verbose = false);
