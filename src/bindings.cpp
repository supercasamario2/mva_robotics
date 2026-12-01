
#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <Eigen/Dense>

#include <bezier.hpp>

namespace py = pybind11;

PYBIND11_MODULE(gcs_cpp, m) {

    // Import the existing Drake bindings.
    py::module_::import_("pydrake.geometry.optimization");
    py::module_::import_("pydrake.solvers");
    py::module_::import_("pydrake.trajectories");

    py::class_<BezierGCS>(m, "BezierGCS")

        .def(py::init<
            const std::vector<HPolyhedron>&,
            int,
            int,
            const std::optional<RegionEdges>&,
            bool,
            double,
            double
        >(),
            py::arg("regions"),
            py::arg("order"),
            py::arg("continuity"),
            py::arg("edges") = py::none(),
            py::arg("full_dim_overlap") = false,
            py::arg("h_min") = 1e-6,
            py::arg("h_max") = 20.0
        )

        .def("addTimeCost", &BezierGCS::addTimeCost,
            py::arg("weight")
        )

        .def("addPathLengthCost", &BezierGCS::addPathLengthCost,
            py::arg("weight")
        )

        .def("addPathEnergyCost", &BezierGCS::addPathEnergyCost,
            py::arg("weight")
        )

        .def("addVelocityLimits", &BezierGCS::addVelocityLimits,
            py::arg("lower_bound"),
            py::arg("upper_bound")
        )

        .def("addSourceTarget", &BezierGCS::addSourceTarget,
            py::arg("start"),
            py::arg("goal"),
            py::arg("velocity") = py::none(),
            py::arg("zero_deriv_boundary") = 0
        )

        .def("setSolver", &BezierGCS::setSolver,
            py::arg("solver"),
            py::keep_alive<1, 2>()
        )

        .def("setSolverOptions", &BezierGCS::setSolverOptions,
            py::arg("options")
        )

        .def("resetGraph", &BezierGCS::resetGraph)

        .def("getGraph", &BezierGCS::getGraph,
            py::return_value_policy::reference_internal
        )

        .def("SolvePath",
            [](BezierGCS& self,
               bool rounding,
               bool verbose,
               bool preprocessing) {

                SolveGCSResult result = self.SolvePath(
                    rounding, verbose, preprocessing
                );

                py::dict results_dict;

                results_dict["best_result"] =
                    py::cast(result.best_result);

                results_dict["rounded_results"] =
                    py::cast(result.rounded_results);

                results_dict["rounded_cost"] =
                    py::cast(result.rounded_cost);

                results_dict["total_rounded_solver_time"] =
                    result.total_rounded_solver_time;

                results_dict["max_rounded_solver_time"] =
                    result.max_rounded_solver_time;

                if (result.relaxation_result) {
                    const auto& r = *result.relaxation_result;

                    results_dict["relaxation_result"] =
                        py::cast(r.relaxation_result);

                    results_dict["relaxation_solver_time"] =
                        r.relaxation_solver_time;

                    results_dict["relaxation_cost"] =
                        r.relaxation_cost;
                }

                if (result.mip_result) {
                    const auto& r = *result.mip_result;

                    results_dict["mip_result"] =
                        py::cast(r.mip_result);

                    results_dict["mip_solver_time"] =
                        r.mip_solver_time;

                    results_dict["mip_cost"] =
                        r.mip_cost;
                }

                return py::make_tuple(
                    std::move(result.trajectory),
                    results_dict
                );
            },
            py::arg("rounding") = false,
            py::arg("verbose") = false,
            py::arg("preprocessing") = false
        );
}

