#include <Eigen/Dense>
#include "drake/solvers/mathematical_program.h"
#include "drake/solvers/mosek_solver.h"
#include "drake/solvers/solve.h"
#include "drake/common/symbolic/expression.h"
#include "drake/geometry/optimization/graph_of_convex_sets.h"
#include "drake/geometry/optimization/hpolyhedron.h"
#include "drake/geometry/optimization/point.h"
#include <iostream>
#include <vector>
#include <stdexcept>
#include "preprocessing.hpp"

using drake::solvers::MathematicalProgram;
using drake::solvers::MosekSolver;
using drake::solvers::MosekSolverDetails;
using drake::geometry::optimization::HPolyhedron;
using drake::geometry::optimization::GraphOfConvexSets;
using drake::geometry::optimization::GraphOfConvexSetsOptions;
using drake::geometry::optimization::Point;

/*
    les régions Q_i sont des hpolyhedron (dans drake/geometry/optimization/hpolyhedron.h)
    --> donc la liste des régions = std vector de hpolyedron

    source / target = des vecteurs (avec eigen du coup)

*/
int polytopeDimension(Eigen::MatrixXd &A, Eigen::VectorXd &b){
    if (A.cols() != b.size())
    {
        throw std::invalid_argument("Matrix A and vector b with incompatible sizes !");
    }
    int m = A.rows();
    int n = A.cols();

    std::vector<int> eq;
    while("jaaj" == "jaaj"){
        std::vector<int> ineq;
        for(int i=0; i<m; i++){
            if(std::find(eq.begin(), eq.end(), i) == eq.end()){
                // eq ne contient pas i
                ineq.push_back(i);
            }
        }
        std::cout << "Je vais faire des courses, Amine finis le projet stp" << std::endl;
    }
    
}
class baseGCS {
    
    public:
        std::vector<HPolyhedron> regions; // Q_i de l'article
        GraphOfConvexSets gcs;
        GraphOfConvexSetsOptions options;
        GraphOfConvexSets::Vertex* source = nullptr; // point de départ
        GraphOfConvexSets::Vertex* target = nullptr; // point d'arrivée

        baseGCS(std::vector<HPolyhedron> regions){
            std::copy(regions.begin(), regions.end(), std::back_inserter(this->regions));
        }
        baseGCS(){std::cout << "bonjour je suis le gcs" << std::endl;};

        std::vector<std::vector<GraphOfConvexSets::Edge*>> addSourceTarget(Eigen::VectorXd source, Eigen::VectorXd target){
            // j'ai séparé la condition en 2 cas jsp trop ce qu'il se passe si 
            // on donne nullptr à RemoveVertex et j'ai la flemme d'essayer

            // le paramètre "edges" n'est pas utilisé dans les programmes d'exemples sur le 
            // github de l'article, donc on peut le dégager je pense

            if(this->source != nullptr){
                this->gcs.RemoveVertex(this->source);
            }
            if(this->target != nullptr){
                this->gcs.RemoveVertex(this->target);
            }
            auto vertices = this->gcs.Vertices();
            this->source = this->gcs.AddVertex(Point(source), "source");
            this->target = this->gcs.AddVertex(Point(target), "target");
            std::cout << this->source->name() << std::endl;
            auto edges = findStartGoalEdges(source, target);
            std::vector<std::vector<GraphOfConvexSets::Edge*>> source_target_edges = {{}, {}};

            for (int i=0; i<edges[0].size(); i++){
                int index = edges[0][i];
                auto u = vertices[index];
                std::string label = "(source, " + u->name() + ")";
                auto edge = this->gcs.AddEdge(this->source, u, label);
                source_target_edges[0].push_back(edge);
            }
            for (int i=0; i<edges[1].size(); i++){
                int index = edges[1][i];
                auto u = vertices[index];
                std::string label = "(source, " + u->name() + ")";
                auto edge = this->gcs.AddEdge(this->source, u, label);
                source_target_edges[1].push_back(edge);
            }
            return source_target_edges;
        }

        std::vector<std::vector<int>> findStartGoalEdges(Eigen::VectorXd start, Eigen::VectorXd goal){
            /* Edges = [[indice des régions qui contiennent start], [indice des régions qui contiennent goal]] en python, contient des indices 
            */
            std::vector<std::vector<int>> edges = {{}, {}};
            for (int i = 0; i<this->regions.size(); i++){
                if (this->regions[i].PointInSet(start)){
                    edges[0].push_back(i);
                }
                if (this->regions[i].PointInSet(goal)){
                    edges[1].push_back(i);
                }
            }
            return edges;
            /*edges[0].push_back(5);
            edges[1].push_back(6);
            edges[1].push_back(6);
            std::cout << edges.size() << std::endl;
            std::cout << edges[0].size() << std::endl;
            std::cout << edges[1].size() << std::endl;
            for(int i = 0; i<edges.size(); i++){
                for(int j = 0; j<edges[i].size(); j++){
                    std::cout << "i et j " << i << " " << j << std::endl;
                std::cout << edges[i][j] << std::endl;}
            }
            std::cout << "end" << std::endl;*/
        }

};
int main() {
    GraphOfConvexSets gcs;
    Eigen::VectorXd x = Eigen::VectorXd::Zero(1);
    Point point(x);
    GraphOfConvexSets::Vertex* s = gcs.AddVertex(point, "s");
    GraphOfConvexSets::Vertex* a = gcs.AddVertex(point, "a");
    GraphOfConvexSets::Vertex* b = gcs.AddVertex(point, "b");
    GraphOfConvexSets::Vertex* c = gcs.AddVertex(point, "c");
    GraphOfConvexSets::Vertex* t = gcs.AddVertex(point, "t");

    gcs.AddEdge(s, a, "s_a");
    gcs.AddEdge(s, b, "s_b");
    gcs.AddEdge(a, t, "a_t");
    gcs.AddEdge(b, t, "b_t");
    gcs.AddEdge(a, b, "a_b");
    gcs.AddEdge(a, s, "a_s");  // Entrante dans s
    gcs.AddEdge(t, b, "t_b");  // Sortante de t
    gcs.AddEdge(s, c, "s_c");

    std::cout << "Avant removeRedundancies :" << std::endl;
    std::cout << "Nombre de sommets : " << gcs.num_vertices() << std::endl;
    std::cout << "Nombre d'aretes : " << gcs.num_edges() << std::endl;

    auto result = removeRedundancies(gcs, *s, *t, 1e-4, true);

    // Une arête est désactivée si AddPhiConstraint(false) a été appelé.
    const std::map<std::string, bool> expected = {
        {"s_a", false}, {"s_b", false}, {"a_t", false}, {"b_t", false},
        {"a_b", false}, {"a_s", true},  {"t_b", true}};
        bool ok = true;
    std::cout << "Apres removeRedundancies :" << std::endl;

    std::cout << (ok ? "TEST OK" : "TEST ECHOUE") << std::endl;
    return ok ? 0 : 1;

    std::cout << "\nTemps d'execution : " << result.first << std::endl;
    std::cout << "Nombre de redondances supprimees : "
              << result.second << std::endl;

    std::cout << "\nApres removeRedundancies :" << std::endl;
    std::cout << "Nombre de sommets : " << gcs.num_vertices() << std::endl;
    std::cout << "Nombre d'aretes : " << gcs.num_edges() << std::endl;
    
    /*std::vector<int> a = {1, 2, 3};
    std::vector<int> b = {4, 5, 6};
    a.insert(a.end(), b.begin(), b.end());
    for (auto jaaj : a) {
        std::cout << jaaj << std::endl;
    }
    MathematicalProgram leProgramme;
    const auto x = leProgramme.NewContinuousVariables<2>("x");
    leProgramme.AddConstraint(x(0) >= 5.);
    leProgramme.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(), x);

    MosekSolver solver;
    std::cout << "test mosek " << solver.is_available() << std::endl;
    std::cout << "test mosek " << solver.is_enabled() << std::endl;
    /*auto sol = solver.Solve(leProgramme);
    std::cout << sol.is_success() << std::endl;
    std::cout << sol.GetSolution(x) << std::endl;

    baseGCS gcs;
    Eigen::Vector3d jaaj(1, 2, 3);
    Eigen::MatrixXd jouj(3, 2); 
    Eigen::VectorXd prout(4);
    polytopeDimension(jouj, prout);*/
    return 0;
}
