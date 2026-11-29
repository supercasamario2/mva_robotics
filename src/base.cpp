#include <iostream>
#include "base.hpp"
#include <stdexcept>

/*
FONCTION :
    polytopeDimension : in progress
CLASSE BaseGCS, TODO :
    constructeur : done
    addSourceTarget : done
    findEdgesViaOverlaps : done
    findEdgesViaFullDimensionOverlaps : TODO
    findStartGoalEdges : done
    setSolver : TODO
    setSolverOptions : TODO
    setPaperSolverOptions : done
    setRoundingStrategy : TODO
    ResetGraph : TODO
    VisualizeGraph : TODO
    solveGCS : TODO
*/

size_t polytopeDimension(Eigen::MatrixXd &A, Eigen::VectorXd &b){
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
    return 0;
}
// constructeur avec régions 
baseGCS::baseGCS(std::vector<HPolyhedron> regions){
    std::copy(regions.begin(), regions.end(), std::back_inserter(this->regions));
    this->dimension = this->regions[0].ambient_dimension();
}
// constructeur par défaut pour voir si ça marche
baseGCS::baseGCS(){std::cout << "bonjour je suis le gcs" << std::endl;}

// ajout des noeuds source / target au graph
std::vector<std::vector<GraphOfConvexSets::Edge*>> baseGCS::addSourceTarget(Eigen::VectorXd source, Eigen::VectorXd target){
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

std::vector<std::pair<int, int>> baseGCS::findEdgesViaOverlaps(){
    // les régions adjacentes s'overlappent un peu => on connecte les points dans le graph
    // return : std::vector<std::pair<int, int>> 
    // -> liste de couples (i, j) tq region[i] et region[j] sont adjacentes
    std::vector<std::pair<int, int>> edges = {}; // bon jsp si tu préfères des vecteurs de pairs ou des vecteurs de vecteurs, en vrai je m'en fiche un peu
    for(int i=0; i<this->regions.size(); i++){
        for(int j=i+1; j<this->regions.size(); j++){
            if(this->regions[i].IntersectsWith(this->regions[j])){
                edges.push_back(std::make_pair(i, j));
                edges.push_back(std::make_pair(j, i));
            }
        }
    }
    return edges;
}

std::vector<std::vector<int>> baseGCS::findStartGoalEdges(Eigen::VectorXd start, Eigen::VectorXd goal){
    /* return std::vector<std::vector<int>>
     -> [[a1, a2, ...], [b1, b2, ...]]
     ai = indices des régions qui contiennent start
     bi = indices des régions qui contiennent goal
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
}

void baseGCS::setPaperOptions(){
    SolverOptions solver_options;
    solver_options.SetOption(CommonSolverOption::kPrintToConsole, 1);
    solver_options.SetOption(MosekSolver::id(), "MSK_DPAR_INTPNT_CO_TOL_REL_GAP", 1e-3);
    solver_options.SetOption(MosekSolver::id(), "MSK_IPAR_INTPNT_SOLVE_FORM", 1);
    solver_options.SetOption(MosekSolver::id(), "MSK_DPAR_MIO_TOL_REL_GAP", 1e-3);
    solver_options.SetOption(MosekSolver::id(), "MSK_DPAR_MIO_MAX_TIME", 3600.0);
    solver_options.SetOption(GurobiSolver::id(), "MIPGap", 1e-3);
    solver_options.SetOption(GurobiSolver::id(), "TimeLimit", 3600.0);
    this->options.solver_options = solver_options;
}