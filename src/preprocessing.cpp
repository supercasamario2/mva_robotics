
#include "preprocessing.hpp"
#include <vector>
#include <iostream>
#include "drake/solvers/mathematical_program.h"
#include "drake/solvers/solve.h"
#include <chrono>
#include <iterator>
#include <algorithm>
#include "drake/solvers/mosek_solver.h"

using drake::solvers::MathematicalProgram;
using drake::solvers::Solve;
using drake::solvers::MosekSolver;

using drake::solvers::LinearConstraint;
using drake::solvers::LinearEqualityConstraint;
using drake::solvers::MathematicalProgram;
using drake::solvers::Solve;
using drake::solvers::VectorXDecisionVariable;
using Vertex = GraphOfConvexSets::Vertex;
using Edge = GraphOfConvexSets::Edge;


std::pair<float, int> removeRedundancies(GraphOfConvexSets& gcs, GraphOfConvexSets::Vertex& s, GraphOfConvexSets::Vertex& t, float tol, bool verbose) {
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

    int nE = gcs.num_edges();
    Eigen::VectorXd zeroE = Eigen::VectorXd::Constant(nE, 0);
    Eigen::VectorXd oneE = Eigen::VectorXd::Constant(nE, 1);
    MathematicalProgram prog;
    auto f = prog.NewContinuousVariables(nE, "f");
    auto f_limits = prog.AddBoundingBoxConstraint(zeroE, oneE, f).evaluator();

    auto g = prog.NewContinuousVariables(nE, "g");
    auto g_limits = prog.AddBoundingBoxConstraint(zeroE, oneE, g).evaluator();

    int nV = gcs.Vertices().size();
    std::vector<std::optional<std::shared_ptr<drake::solvers::LinearEqualityConstraint>>> conservation_f(nV); // .has_value() pour tester si la varible est assignée
    std::vector<std::optional<std::shared_ptr<drake::solvers::LinearEqualityConstraint>>> conservation_g(nV);
    std::vector<std::optional<std::shared_ptr<drake::solvers::LinearConstraint>>> degree(nV);

    for (int i = 0; i < gcs.Vertices().size(); i++) {
        auto currentVertex = gcs.Vertices()[i];
        auto Ew = inedges_w(currentVertex);
        int len_Ew_in = Ew.size(); // utile pour la suite
        auto Ew_out = outedges_w(currentVertex);
        Ew.insert(Ew.end(), Ew_out.begin(), Ew_out.end());
        drake::solvers::VectorXDecisionVariable fw(Ew.size());
        for (int k = 0; k < Ew.size(); k++) {
            int index = Ew[k];
            fw(k) = f(index);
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
        for (int k = 0; k < Ew.size(); k++) {
            int index = Ew[k];
            gw(k) = g(index);
        }
        if (currentVertex == &t) {
            conservation_g[i] = prog.AddLinearEqualityConstraint(A, 1., gw).evaluator();
        }
        else {
            conservation_g[i] = prog.AddLinearEqualityConstraint(A, 0, gw).evaluator();
        }

        if (len_Ew_in > 0) {
            Eigen::RowVectorXd A(2*len_Ew_in);
            A.setOnes();
            drake::solvers::VectorXDecisionVariable fgin(2*len_Ew_in);
            for (int i = 0; i < len_Ew_in; i++) {
                fgin(i) = f(Ew[i]); 
                fgin(i + len_Ew_in) = g(Ew[i]); 
            }

            degree[i] = prog.AddLinearConstraint(A, 0, 1, fgin).evaluator();
        }
    }

    std::vector<GraphOfConvexSets::Edge*> redundant_edges;
    for (auto* e : gcs.Edges()) {
        auto vertices = gcs.Vertices();
        auto it = std::find(vertices.begin(), vertices.end(), &e->u());
        int i = std::distance(vertices.begin(), it);
        it = std::find(vertices.begin(), vertices.end(), &e->v());
        int j = std::distance(vertices.begin(), it);

        if (&s == &e->u()) {
            f_limits->set_bounds(zeroE, zeroE);
            Eigen::VectorXd zero(1);
            zero.setZero();
            if (conservation_f[i].has_value()) conservation_f[i].value()->set_bounds(zero, zero);
        }
        else {
            Eigen::VectorXd one(1);
            one.setOnes();
            if (conservation_f[i].has_value()) conservation_f[i].value()->set_bounds(one, one);
        }

        if (&t == &e->v()) {
            g_limits->set_bounds(zeroE, zeroE);
            Eigen::VectorXd zero(1);
            zero.setZero();
            if (conservation_g[j].has_value()) conservation_g[j].value()->set_bounds(zero, zero);
        }
        else {
            Eigen::VectorXd minusone(1);
            minusone.setConstant(-1);
            if (conservation_g[j].has_value()) conservation_g[j].value()->set_bounds(minusone, minusone);
        }
        Eigen::VectorXd zero(1);
        zero.setZero();
        degree[j].value()->set_bounds(zero, zero);

        auto result = Solve(prog);
    
        // à adapter, peut être qu'un autre solver que mosek sera utilisé, mais pour les tests ça devrait passer
        //preprocessing_times.first += result.get_solver_details<MosekSolver>().optimizer_time; 
        if (!result.is_success()) redundant_edges.push_back(e);
        if (&s == &e->u()) {
            f_limits->set_bounds(zeroE, oneE);
            Eigen::VectorXd minusone(1);
            minusone.setConstant(-1);
            if (conservation_f[i].has_value()) conservation_f[i].value()->set_bounds(minusone, minusone);
        }
        else {
            Eigen::VectorXd zero(1);
            zero.setZero();
            if (conservation_f[i].has_value()) conservation_f[i].value()->set_bounds(zero, zero);
        }

        if (&t == &e->v()) {
            g_limits->set_bounds(zeroE, oneE);
            Eigen::VectorXd one(1);
            one.setConstant(1);
            if (conservation_g[j].has_value()) conservation_g[j].value()->set_bounds(one, one);
        }
        else {
            Eigen::VectorXd zero(1);
            zero.setZero();
            if (conservation_g[j].has_value()) conservation_g[j].value()->set_bounds(zero, zero);
        }
        Eigen::VectorXd one(1);
        one.setConstant(1);

        degree[j].value()->set_bounds(zero, one);

    }
    for (auto e : redundant_edges) e->AddPhiConstraint(false);
    if (verbose) {
        std::cout << "Aretes desactivees d'office (s entrant / t sortant) :";
        for (Edge* e : removal_edges) std::cout << " " << e->name();
        std::cout << std::endl;

        std::cout << "Aretes desactivees par les LP (redondantes) :";
        for (Edge* e : redundant_edges) std::cout << " " << e->name();
        std::cout << std::endl;
        std::cout << "Edges after preprocessing: "
                    << nE - static_cast<int>(redundant_edges.size()) -
                            static_cast<int>(removal_edges.size())
                    << std::endl;
        //std::cout << "Total time for preprocessing: " << times.total << std::endl;
        std::cout << "Time spent solving linear programs: " <<std::endl;
                    //<< times.linear_programs << std::endl;
    }
    return preprocessing_times;

}
