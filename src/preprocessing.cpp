
#include "preprocessing.hpp"
#include <vector>
#include <iostream>
#include "drake/solvers/mathematical_program.h"
#include <chrono>

using drake::solvers::MathematicalProgram;

void removeRedundancies(GraphOfConvexSets& gcs, GraphOfConvexSets::Vertex s, GraphOfConvexSets::Vertex t, float tol = 1e-4, bool verbose = false) {
    std::pair<float, int> preprocessing_times; // {total time , linear programs}
    auto start_time = std::chrono::steady_clock::now();

    if (verbose) {
        std::cout << "Edges before preprocessing : " << gcs.Edges().size() << std::endl; 
    }
    auto inedges_w = [&gcs](GraphOfConvexSets::Vertex* w) {
        std::vector<int> res;
        auto edges = gcs.Edges();
        for (int i = 0; i < edges.size(); i++) {
            if (&edges[i]->v() == w ){
                res.push_back(i);
            }
        }
        return res;
    };
    auto outedges_w = [&gcs](GraphOfConvexSets::Vertex* w) {
        std::vector<int> res;
        auto edges = gcs.Edges();
        for (int i = 0; i < edges.size(); i++) {
            if (&edges[i]->u() == w ){
                res.push_back(i);
            }
        }
        return res;
    };
    std::vector<GraphOfConvexSets::Edge*> removal_edges;
    for (int k : inedges_w(&s)) {
        removal_edges.push_back(gcs.Edges()[k]);
    }
    for (int k : outedges_w(&t)) {
        removal_edges.push_back(gcs.Edges()[k]);
    }
    for (auto e : removal_edges) {
        e->AddPhiConstraint(false);
    }

    int nE = gcs.Edges().size();
    Eigen::VectorXd zeroE = Eigen::VectorXd::Constant(nE, 0);
    Eigen::VectorXd oneE = Eigen::VectorXd::Constant(nE, 1);
    MathematicalProgram prog;
    auto f = prog.NewContinuousVariables(nE, 'f');
    auto f_limits = prog.AddBoundingBoxConstraint(zeroE, oneE, f).evaluator();

    auto g = prog.NewContinuousVariables(nE, "g");
    auto g_limits = prog.AddBoundingBoxConstraint(zeroE, oneE, g).evaluator();

    int nV = gcs.Vertices().size();
    std::vector<std::optional<Eigen::VectorXd>> conservation_f(nV); // .has_value() pour tester si la varible est assignée
    std::vector<std::optional<Eigen::VectorXd>> conservation_g(nV);
    std::vector<std::optional<int>> degree(nV);

}
