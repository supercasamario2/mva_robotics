
#include "preprocessing.hpp"
#include <vector>
#include <iostream>
#include "drake/solvers/mathematical_program.h"
#include <chrono>

using drake::solvers::MathematicalProgram;

void removeRedundancies(GraphOfConvexSets& gcs, GraphOfConvexSets::Vertex s, GraphOfConvexSets::Vertex t, float tol, bool verbose) {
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
    std::vector<std::optional<std::shared_ptr<drake::solvers::LinearEqualityConstraint>>> conservation_f(nV); // .has_value() pour tester si la varible est assignée
    std::vector<std::optional<std::shared_ptr<drake::solvers::LinearEqualityConstraint>>> conservation_g(nV);
    std::vector<std::optional<int>> degree(nV);

    for (int i = 0; i < gcs.Vertices().size(); i++) {

        auto currentVertex = gcs.Vertices()[i];
        auto Ew = inedges_w(currentVertex);
        int len_Ew_in = Ew.size(); // utile pour la suite
        auto Ew_out = outedges_w(currentVertex);
        Ew.insert(Ew.end(), Ew_out.begin(), Ew_out.end());
        drake::solvers::VectorXDecisionVariable fw(Ew.size());
        for (int i : Ew) {
            fw(i) = f(Ew[i]);
        }
        Eigen::RowVectorXd A(len_Ew_in + Ew_out.size());
        A.head(len_Ew_in).setOnes();
        A.tail(Ew_out.size()).setConstant(-1.0);
        if (currentVertex == &s) {
            conservation_f[i] = prog.AddLinearEqualityConstraint(A, -1., fw).evaluator();
        }
        else {
            conservation_f[i] = prog.AddLinearEqualityConstraint(A, 0, fw).evaluator();
        }

        drake::solvers::VectorXDecisionVariable gw(Ew.size());
        for (int i : Ew) {
            gw(i) = g(Ew[i]);
        }
        if (currentVertex == &s) {
            conservation_g[i] = prog.AddLinearEqualityConstraint(A, -1., fw).evaluator();
        }
        else {
            conservation_g[i] = prog.AddLinearEqualityConstraint(A, 0, fw).evaluator();
        }
    }

}
