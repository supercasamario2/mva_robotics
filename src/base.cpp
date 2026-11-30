#include <iostream>
#include "base.hpp"
#include <stdexcept>
#include <drake/solvers/mosek_solver.h>
#include <optional>

/*
FONCTION :
    polytopeDimension : done
CLASSE BaseGCS, TODO :
    constructeur : done
    addSourceTarget : done
    findEdgesViaOverlaps : done
    findEdgesViaFullDimensionOverlaps : done
    findStartGoalEdges : done
    setSolver : done
    setSolverOptions : done
    setPaperSolverOptions : done
    setRoundingStrategy : done
    ResetGraph : done
    VisualizeGraph : TODO // laissé de côté
    solveGCS : TODO
*/

Eigen::Index polytopeDimension(const Eigen::MatrixXd &A, const Eigen::VectorXd &b, double tol) {
    if (A.rows() != b.size()) {
        throw std::invalid_argument("Matrix A and vector b with incompatible sizes !");
    }
    Eigen::Index m = A.rows();
    Eigen::Index n = A.cols();

    std::vector<int> eq;

    drake::solvers::MosekSolver solver;

    Eigen::MatrixXd A_eq;
    Eigen::VectorXd b_eq;

    while(true) {
        // c est défini au sein d'une boucle if, pour pouvoir l'utiliser à l'extérieur
        // on crée un optional de sa classe, on accède à sa valeur avec un .value()
        std::optional<drake::solvers::Binding<drake::solvers::LinearConstraint>> c;
        
        // we get indices that are not in the already found equality constraints
        std::vector<int> ineq;
        for (size_t i = 0; i < m; i++){
            if (std::find(eq.begin(), eq.end(), i) == eq.end()) {
                // eq ne contient pas i
                ineq.push_back(i);
            }
        }
        // Submatrix consisting of constraints that are still identified as ineq constraints
        Eigen::MatrixXd A_ineq = A(ineq, Eigen::all);
        Eigen::VectorXd b_ineq = b(ineq);
        
        drake::solvers::MathematicalProgram prog;
        
        // Define the following program:
        // min -r
        // s.t A_eq x = b_eq
        // A_ineqx + r1 <= b_ineq
        // 0 <= r <= 1

        const auto x = prog.NewContinuousVariables(n, "x");
        const auto r = prog.NewContinuousVariables<1>("r")(0);

        if (!eq.empty()) {
            prog.AddLinearEqualityConstraint(A_eq, b_eq, x);
        }
        if (!ineq.empty()) {
            c = prog.AddLinearConstraint((A_ineq * x).array() + r <= b_ineq.array());
        }
        prog.AddBoundingBoxConstraint(0, 1, r);
        prog.AddLinearCost(-r);

        const auto result = solver.Solve(prog);
        
        // The set is not feasible
        if (!result.is_success()) {
            return -1;
        }
        // We check solution not cost because cost is -r 
        if (result.GetSolution(r) > tol) {
            const auto eq_rank = eq.empty() ? 0 : A_eq.jacobiSvd().rank();
            return n - eq_rank;
        }

        const Eigen::VectorXd c_opt = result.GetDualSolution(c.value()).cwiseAbs();
        
        // Utilisé en fallback si aucun dual multiplier ne dépasse tol
        const auto previous_size = eq.size();
        for (Eigen::Index i = 0; i < c_opt.size(); i++) {
            if (c_opt(i) > tol) {
                eq.push_back(ineq[i]);
            }
        }

        if (eq.size() == previous_size) {
            throw std::runtime_error("No new implicit equality detected");
        }

        A_eq = A(eq, Eigen::all);
        b_eq = b(eq);
    }
}
// constructeur avec régions 
baseGCS::baseGCS(std::vector<HPolyhedron> regions){
    std::copy(regions.begin(), regions.end(), std::back_inserter(this->regions));
    this->dimension = this->regions[0].ambient_dimension();
}
// constructeur par défaut pour voir si ça marche
baseGCS::baseGCS(){std::cout << "bonjour je suis le gcs" << std::endl;}

// ajout des noeuds source / target au graph
std::vector<std::vector<GCS::Edge*>> baseGCS::addSourceTarget(Eigen::VectorXd source, Eigen::VectorXd target){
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
            std::vector<std::vector<GCS::Edge*>> source_target_edges = {{}, {}};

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

std::vector<std::pair<int, int>> baseGCS::findEdgesViaFullDimensionOverlaps() const {
    std::vector<std::pair<int, int>> edges;

    const int n = static_cast<int>(regions.size());

    for (int i = 0; i < n; i++) {
        for (int j = i + 1; j <n; j++) {
            const Eigen::MatrixXd& Ai = regions[i].A();
            const Eigen::MatrixXd& Aj = regions[j].A();
            Eigen::MatrixXd A(
                Ai.rows() + Aj.rows(),
                Ai.cols()
            );
            A << Ai, Aj;

            const Eigen::VectorXd& bi = regions[i].b();
            const Eigen::VectorXd& bj = regions[j].b();
            Eigen::VectorXd b(bi.size() + bj.size());
            b << bi, bj;
            if (polytopeDimension(A, b) >= dimension -1) {
                edges.emplace_back(i, j);
                edges.emplace_back(j, i);
            }
        }
    }
    return edges;
}

void baseGCS::setSolver(const drake::solvers::SolverInterface& solver) {
    options.solver = &solver;
}

void baseGCS::setSolverOptions(const drake::solvers::SolverOptions& solverOptions) {
    options.solver_options = solverOptions;
}

void baseGCS::setRoundingStrategy(std::vector<RoundingFunction_t> roundingFunctions) {
    roundingFn = roundingFunctions;
}

void baseGCS::resetGraph(std::optional<Vertices> vertices = std::nullopt) {
    if (!vertices.has_value()) {
        vertices = {source, target};   
    }

    for (Vertex* v : *vertices) {
        if (v == nullptr) continue;
        if (v == source) source == nullptr;
        if (v == target) target == nullptr;    
        gcs.RemoveVertex(v);
    }
    gcs.ClearAllPhiConstraints();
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