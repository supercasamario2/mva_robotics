#include "base.hpp"

#include <iostream>
#include <limits> 
#include <optional>
#include <stdexcept>

#include <drake/solvers/mosek_solver.h>

#include "constants.hpp"


/*
FONCTION :
    polytopeDimension : done
CLASSE BaseGCS, done :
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
    solveGCS : done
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
//TODO: relire ça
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

void baseGCS::resetGraph(std::optional<Vertices> vertices) {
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

SolveGCSResult baseGCS::solveGCS(
    bool rounding,
    bool preprocessing,
    bool verbose,
    TrajectoryContext* context
) {
    SolveGCSResult gcsResults;

    // NEW: Select the graph and endpoints.
    const GCS& activeGcs = context
        ? context->trajOpt.graph_of_convex_sets()
        : gcs;

    const Vertex* activeSource = context
        ? context->sourceGraph.Vertices().front()
        : source;

    const Vertex* activeTarget = context
        ? context->targetGraph.Vertices().front()
        : target;

    if (!activeSource || !activeTarget) {
        throw std::runtime_error("Source or target not defined");
    }

    // Work on a copy to avoid modifying the original options.
    GCSOptions solveOptions = options;
    solveOptions.convex_relaxation = rounding;
    solveOptions.preprocessing = preprocessing;
    solveOptions.max_rounded_paths = 0;

    // --------------------------------------------------
    // 1. Initial solve: convex relaxation or MIP
    // --------------------------------------------------

    Result result;

    // NEW: For a Bezier MIP, also retrieve the trajectory.
    if (context && !rounding) {
        auto [trajectory, mipResult] = context->trajOpt.SolvePath(
            context->sourceGraph,
            context->targetGraph,
            solveOptions
        );

        result = mipResult;

        if (result.is_success()) {
            gcsResults.trajectory = std::move(trajectory);
        }
    }
    else {
        result = activeGcs.SolveShortestPath(
            *activeSource, *activeTarget, solveOptions
        );
    }

    gcsResults.initial_result = result;

    // Retrieve solver time if MOSEK was used.
    std::optional<double> initialSolverTime;

    if (result.get_solver_id() == MosekSolver::id()) {
        initialSolverTime =
            result.get_solver_details<MosekSolver>().optimizer_time;
    }

    if (rounding) {
        RelaxationResult relaxation_result{
            result,
            initialSolverTime.value(),
            result.get_optimal_cost()
        };

        gcsResults.relaxation_result = relaxation_result;
    }
    else {
        MIPResult mip_result{
            result,
            initialSolverTime.value(),
            result.get_optimal_cost()
        };

        gcsResults.mip_result = mip_result;
    }

    if (!result.is_success()) {
        std::cout << "First solve failed\n";
        return gcsResults;
    }

    if (verbose) {
        std::cout << "Success: " << result.is_success() << "\n";
        std::cout << "Cost: " << result.get_optimal_cost() << "\n";

        if (initialSolverTime) {
            std::cout << "Solver time: "
                      << *initialSolverTime << "\n";
        }
    }

    // --------------------------------------------------
    // 2. Custom rounding
    // --------------------------------------------------

    Paths active_edges;

    if (rounding && !roundingFn.empty()) {

        for (const RoundingFunction_t& fn : roundingFn) {

            std::optional<Paths> rounded_edges = fn(
                activeGcs, result, *activeSource, *activeTarget
            );

            if (!rounded_edges.has_value()) {
                continue;
            }

            active_edges.insert(
                active_edges.end(),
                rounded_edges->begin(),
                rounded_edges->end()
            );
        }

        gcsResults.rounded_paths = active_edges;

        if (active_edges.empty()) {
            std::cout << "All rounding strategies failed\n";
            return gcsResults;
        }

        solveOptions.preprocessing = false;

        double best_cost = std::numeric_limits<double>::infinity();

        std::optional<Path> bestPath;
        std::optional<Result> bestResult;

        double maxRoundedSolverTime = 0.0;
        double totalRoundedSolverTime = 0.0;

        std::vector<Result> roundedResults;

        for (const Path& path_edges : active_edges) {

            // NEW: Each candidate may produce a trajectory.
            std::optional<Trajectory> candidateTrajectory;

            if (context) {

                // Convert the edge path into a vertex path.
                std::vector<const Vertex*> path_vertices;
                path_vertices.push_back(activeSource);

                for (const GCS::Edge* e : path_edges) {
                    path_vertices.push_back(&e->v());
                }

                auto [trajectory, roundedResult] =
                    context->trajOpt.SolveConvexRestriction(
                        path_vertices, solveOptions
                    );

                roundedResults.push_back(roundedResult);

                if (roundedResult.is_success()) {
                    candidateTrajectory = std::move(trajectory);
                }
            }
            else {

                // Original GCS solving mechanism.
                for (GCS::Edge* e : gcs.Edges()) {

                    bool active = std::find(
                        path_edges.begin(),
                        path_edges.end(),
                        e
                    ) != path_edges.end();

                    e->AddPhiConstraint(active);
                }

                roundedResults.push_back(
                    gcs.SolveShortestPath(
                        *activeSource, *activeTarget, solveOptions
                    )
                );
            }

            const Result& roundedResult = roundedResults.back();

            if (roundedResult.get_solver_id() == MosekSolver::id()) {

                double solveTime = roundedResult
                    .get_solver_details<MosekSolver>().optimizer_time;

                maxRoundedSolverTime =
                    std::max(solveTime, maxRoundedSolverTime);

                totalRoundedSolverTime += solveTime;
            }

            if (roundedResult.is_success() &&
                roundedResult.get_optimal_cost() < best_cost) {

                best_cost = roundedResult.get_optimal_cost();
                bestPath = path_edges;
                bestResult = roundedResult;

                // NEW: Save the best trajectory.
                gcsResults.trajectory = std::move(candidateTrajectory);
            }
        }

        // Remove constraints added during ordinary GCS rounding.
        if (!context) {
            gcs.ClearAllPhiConstraints();
        }

        gcsResults.best_path = bestPath;
        gcsResults.best_result = bestResult;
        gcsResults.rounded_results = roundedResults;
        gcsResults.max_rounded_solver_time = maxRoundedSolverTime;
        gcsResults.total_rounded_solver_time = totalRoundedSolverTime;

        if (!bestResult) {
            std::cout << "Second solve failed on all paths\n";
            return gcsResults;
        }

        gcsResults.rounded_cost = bestResult->get_optimal_cost();
    }

    // --------------------------------------------------
    // 3. Native Drake rounding
    // --------------------------------------------------

    else if (rounding) {

        solveOptions.max_rounded_paths =
            CONSTANTS::MAXROUNDEDPATHS;

        Result roundedResult;

        // NEW: Use trajectory-level solver for BezierGCS.
        if (context) {
            auto [trajectory, nativeResult] =
                context->trajOpt.SolvePath(
                    context->sourceGraph,
                    context->targetGraph,
                    solveOptions
                );

            roundedResult = nativeResult;

            if (roundedResult.is_success()) {
                gcsResults.trajectory = std::move(trajectory);
            }
        }
        else {
            roundedResult = activeGcs.SolveShortestPath(
                *activeSource, *activeTarget, solveOptions
            );
        }

        gcsResults.rounded_results = {roundedResult};

        if (!roundedResult.is_success()) {
            std::cout << "Native rounding failed\n";
            return gcsResults;
        }

        Path bestPath = activeGcs.GetSolutionPath(
            *activeSource, *activeTarget, roundedResult
        );

        gcsResults.best_path = bestPath;
        gcsResults.best_result = roundedResult;
        gcsResults.rounded_cost = roundedResult.get_optimal_cost();
    }

    // --------------------------------------------------
    // 4. MIP path extraction
    // --------------------------------------------------

    else {
        Path bestPath = activeGcs.GetSolutionPath(
            *activeSource, *activeTarget, result
        );

        gcsResults.best_path = bestPath;
        gcsResults.best_result = result;
        gcsResults.mip_result->mip_path = bestPath;
    }

    return gcsResults;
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