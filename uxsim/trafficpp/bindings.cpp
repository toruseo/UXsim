// clang-format off

#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/unique_ptr.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/map.h>
#include <nanobind/ndarray.h>

#include <memory>
#include <string>
#include <iostream>
#include <streambuf>
#include <cstring>

#include "traffi.cpp"
#include "dta_solver.cpp"

namespace nb = nanobind;

// ----------------------------------------------------------------------
// Helper: create a numpy array that owns a copy of the data (for raw pointers)
// ----------------------------------------------------------------------
template<typename T>
nb::ndarray<nb::numpy, T, nb::ndim<1>> make_numpy_copy(const T* data, size_t n) {
    T* copy = new T[n];
    std::memcpy(copy, data, n * sizeof(T));
    nb::capsule owner(copy, [](void* p) noexcept { delete[] static_cast<T*>(p); });
    return nb::ndarray<nb::numpy, T, nb::ndim<1>>(copy, {n}, owner);
}

// ----------------------------------------------------------------------
// Helper: take ownership of a unique_ptr<T[]> into a numpy array (zero-copy)
// ----------------------------------------------------------------------
template<typename T>
nb::ndarray<nb::numpy, T, nb::ndim<1>> make_numpy_own(std::unique_ptr<T[]>&& ptr, size_t n) {
    T* raw = ptr.release();
    nb::capsule owner(raw, [](void* p) noexcept { delete[] static_cast<T*>(p); });
    return nb::ndarray<nb::numpy, T, nb::ndim<1>>(raw, {n}, owner);
}

// ----------------------------------------------------------------------
// Helper: move a vector into a numpy array (zero-copy, vector owns data)
// ----------------------------------------------------------------------
template<typename T>
nb::ndarray<nb::numpy, T, nb::ndim<1>> make_numpy_move(std::vector<T>&& vec) {
    auto* v = new std::vector<T>(std::move(vec));
    nb::capsule owner(v, [](void* p) noexcept { delete static_cast<std::vector<T>*>(p); });
    return nb::ndarray<nb::numpy, T, nb::ndim<1>>(v->data(), {v->size()}, owner);
}

// ----------------------------------------------------------------------
// Helper: flatten vector<vector<int>> into CSR numpy arrays (values + offsets)
// ----------------------------------------------------------------------
static void routes_to_csr(std::vector<std::vector<int>> &&routes,
                          std::vector<int> &values,
                          std::vector<int64_t> &offsets) {
    offsets.clear();
    offsets.reserve(routes.size() + 1);
    offsets.push_back(0);
    size_t total = 0;
    for (const auto &r : routes) total += r.size();
    values.clear();
    values.reserve(total);
    for (const auto &r : routes) {
        for (int lid : r) values.push_back(lid);
        offsets.push_back((int64_t)values.size());
    }
}

// ----------------------------------------------------------------------
// Interned Python strings for state names.
// Heap-allocated and explicitly cleaned up via atexit to avoid static destruction order issues (segfault at interpreter shutdown).
// ----------------------------------------------------------------------
struct InternedStrings {
    nb::str states[5];   // home, wait, run, end, abort
    nb::str unknown;
    nb::str minus1;

    void init() {
        states[0] = nb::str("home");
        states[1] = nb::str("wait");
        states[2] = nb::str("run");
        states[3] = nb::str("end");
        states[4] = nb::str("abort");
        unknown = nb::str("unknown");
        minus1 = nb::str("-1");
    }
};
static InternedStrings *g_intern = nullptr;


// ----------------------------------------------------------------------
// Custom streambuf that redirects C++ output to Python sys.stdout.
// Uses raw PyObject* instead of nb::object to avoid GIL issues during static destruction at Python interpreter shutdown.
// ----------------------------------------------------------------------
class py_stdout_redirect_buf : public std::streambuf {
public:
    py_stdout_redirect_buf() : py_stdout_raw(nullptr) {
        nb::object sys = nb::module_::import_("sys");
        nb::object stdout_obj = sys.attr("stdout");
        py_stdout_raw = stdout_obj.ptr();
        Py_XINCREF(py_stdout_raw);
    }

    ~py_stdout_redirect_buf() {
        // Only decref if Python interpreter is still alive
        if (Py_IsInitialized() && py_stdout_raw) {
            nb::gil_scoped_acquire gil;
            Py_XDECREF(py_stdout_raw);
        }
        py_stdout_raw = nullptr;
    }

protected:
    virtual int overflow(int c) override {
        if (c != EOF && Py_IsInitialized() && py_stdout_raw) {
            nb::gil_scoped_acquire gil;
            std::string s(1, static_cast<char>(c));
            PyObject *result = PyObject_CallMethod(py_stdout_raw, "write", "s", s.c_str());
            Py_XDECREF(result);
        }
        return c;
    }

    virtual std::streamsize xsputn(const char* s, std::streamsize n) override {
        if (Py_IsInitialized() && py_stdout_raw) {
            nb::gil_scoped_acquire gil;
            std::string str(s, n);
            PyObject *result = PyObject_CallMethod(py_stdout_raw, "write", "s", str.c_str());
            Py_XDECREF(result);
        }
        return n;
    }

private:
    PyObject *py_stdout_raw;
};

// ----------------------------------------------------------------------
// Helper to get a Python-redirected ostream.
// Uses heap allocation to control destruction order and avoid static destruction crashes at interpreter shutdown.
// ----------------------------------------------------------------------
static py_stdout_redirect_buf *g_custom_buf = nullptr;
static std::ostream *g_pyout = nullptr;

std::ostream* get_pyout() {
    if (!g_pyout) {
        g_custom_buf = new py_stdout_redirect_buf();
        g_pyout = new std::ostream(g_custom_buf);
    }
    return g_pyout;
}

// ----------------------------------------------------------------------
// create_world() の実装（World::writer を Python の sys.stdout 経由の ostream に切り替える）
// ----------------------------------------------------------------------
std::unique_ptr<World> create_world(
        const std::string &world_name,
        double t_max,
        double delta_n,
        double tau,
        double duo_update_time,
        double duo_update_weight,
        double route_choice_uncertainty,
        int print_mode,
        long long random_seed,
        bool vehicle_log_mode,
        bool hard_deterministic_mode = false,
        bool route_choice_update_gradual = false,
        bool no_cyclic_routing = false){
    auto world = std::make_unique<World>(
        world_name,
        t_max,
        delta_n,
        tau,
        duo_update_time,
        duo_update_weight,
        route_choice_uncertainty,
        print_mode,
        random_seed,
        vehicle_log_mode,
        hard_deterministic_mode,
        route_choice_update_gradual,
        no_cyclic_routing);
    // World 内の出力先を Python の sys.stdout 経由に変更
    world->writer = get_pyout();
    return world;
}

// ----------------------------------------------------------------------
// シナリオ定義関数
// ----------------------------------------------------------------------
void add_node(World &world, const std::string &node_name, double x, double y,
        vector<double> signal_intervals = {0}, double signal_offset = 0,
        double flow_capacity = -1.0, int number_of_lanes = 0) {
    new Node(&world, node_name, x, y, signal_intervals, signal_offset, flow_capacity, number_of_lanes);
}

void add_link(
        World &world,
        const std::string &link_name,
        const std::string &start_node_name,
        const std::string &end_node_name,
        double vmax,
        double kappa,
        double length,
        int number_of_lanes,
        double merge_priority,
        double capacity_out,
        double capacity_in,
        vector<int> signal_group={0}){
    new Link(&world, link_name, start_node_name, end_node_name,
                        vmax, kappa, length, number_of_lanes, merge_priority, capacity_out, capacity_in, signal_group);
}

void add_demand(
    World *w,
    const std::string &orig_name,
    const std::string &dest_name,
    double start_t,
    double end_t,
    double flow,
    vector<string> links_preferred_str);

// ----------------------------------------------------------------------
// コンパイル日時を返す関数
// ----------------------------------------------------------------------
std::string get_compile_datetime() {
    return std::string("Compiled on ") + __DATE__ + " at " + __TIME__;
}

// ----------------------------------------------------------------------
// nanobind モジュール定義
// ----------------------------------------------------------------------
NB_MODULE(uxsim_cpp, m) {
    m.doc() = "uxsim_cpp: nanobind bindings for C++ mesoscopic traffic simulation (UXsim integrated)";

    //
    // MARK: ODRouteSetStore (C++-resident OD route sets in ID form)
    //
    nb::class_<ODRouteSetStore>(m, "ODRouteSetStore")
        .def_prop_ro("n_od_pairs", [](const ODRouteSetStore &s) { return s.sets.size(); },
                     "Number of OD pairs in the store")
        .def_prop_ro("n_routes", [](const ODRouteSetStore &s) {
                 size_t n = 0;
                 for (auto &kv : s.sets) n += kv.second.size();
                 return n;
             }, "Total number of routes across all OD pairs")
        .def("to_csr", [](const ODRouteSetStore &s) -> nb::dict {
                 // Flat CSR representation for cheap name-dict construction in Python.
                 // Nested CSR: OD pair -> routes -> link ids.
                 std::vector<int> od_o, od_d;
                 std::vector<int64_t> route_offsets;   // size n_od+1
                 std::vector<int64_t> link_offsets;    // size n_routes+1
                 std::vector<int> link_ids;            // flat link ids
                 size_t n_od = s.sets.size();
                 od_o.reserve(n_od); od_d.reserve(n_od);
                 route_offsets.reserve(n_od + 1);
                 route_offsets.push_back(0);
                 link_offsets.push_back(0);
                 for (auto &kv : s.sets) {
                     od_o.push_back(kv.first.first);
                     od_d.push_back(kv.first.second);
                     const auto &routes = kv.second;
                     route_offsets.push_back(route_offsets.back() + (int64_t)routes.size());
                     for (const auto &r : routes) {
                         for (int lid : r) link_ids.push_back(lid);
                         link_offsets.push_back((int64_t)link_ids.size());
                     }
                 }
                 nb::dict d;
                 d["od_o"] = make_numpy_move(std::move(od_o));
                 d["od_d"] = make_numpy_move(std::move(od_d));
                 d["route_offsets"] = make_numpy_move(std::move(route_offsets));
                 d["link_offsets"] = make_numpy_move(std::move(link_offsets));
                 d["link_ids"] = make_numpy_move(std::move(link_ids));
                 return d;
             }, "Return nested-CSR numpy arrays (od_o, od_d, route_offsets, link_offsets, link_ids)")
        ;

    //
    // MARK: Scenario
    //
    m.def("create_world", &create_world,
          nb::arg("world_name"),
          nb::arg("t_max"),
          nb::arg("delta_n"),
          nb::arg("tau"),
          nb::arg("duo_update_time"),
          nb::arg("duo_update_weight"),
          nb::arg("route_choice_uncertainty"),
          nb::arg("print_mode"),
          nb::arg("random_seed"),
          nb::arg("vehicle_log_mode"),
          nb::arg("hard_deterministic_mode") = false,
          nb::arg("route_choice_update_gradual") = false,
          nb::arg("no_cyclic_routing") = false,
          R"docstring(
          Create a World (simulation environment).

          Parameters
          ----------
          world_name : str
              The name of the world.
          t_max : float
              The simulation duration.
          delta_n : float
              The platoon size.
          tau : float
              The reaction time.
          duo_update_time : float
              The time interval for route choice update.
          duo_update_weight : float
              The update weight for route choice.
          route_choice_uncertainty : float
              The noise in route choice.
          print_mode : int
              Whether print the simulation progress or not.
          random_seed : int
              The random seed.
          vehicle_log_mode : bool
              Whether save vehicle data or not.

          Returns
          -------
          World
              World simulation object.
          )docstring");

    m.def("add_node", &add_node,
          nb::arg("world"),
          nb::arg("node_name"),
          nb::arg("x"),
          nb::arg("y"),
          nb::arg("signal_intervals") = vector<double>{0},
          nb::arg("signal_offset") = 0.0,
          nb::arg("flow_capacity") = -1.0,
          nb::arg("number_of_lanes") = 0,
          R"docstring(
          Add a node to the world.

          Parameters
          ----------
          world : World
              The world to which the node belongs.
          node_name : str
              The name of the node.
          x : float
              The x-coordinate of the node.
          y : float
              The y-coordinate of the node.
          signal_intervals : list of float
              A list representing the signal at the node.
          signal_offset : float
              The offset of the signal.
          flow_capacity : float
              The flow capacity of the node. -1 means unlimited.
          number_of_lanes : int
              The number of lanes at the node. 0 means auto-determined.
          )docstring");

    m.def("add_link", &add_link,
          nb::arg("world"),
          nb::arg("link_name"),
          nb::arg("start_node_name"),
          nb::arg("end_node_name"),
          nb::arg("vmax"),
          nb::arg("kappa"),
          nb::arg("length"),
          nb::arg("number_of_lanes"),
          nb::arg("merge_priority"),
          nb::arg("capacity_out"),
          nb::arg("capacity_in"),
          nb::arg("signal_group"),
          R"docstring(
          Add a link to the world.

          Parameters
          ----------
          world : World
              The world to which the link belongs.
          link_name : str
              The name of the link.
          start_node_name : str
              The name of the start node.
          end_node_name : str
              The name of the end node.
          vmax : float
              The free flow speed on the link.
          kappa : float
              The jam density on the link.
          length : float
              The length of the link.
          number_of_lanes : int
              The number of lanes on the link.
          merge_priority : float
              The priority of the link when merging.
          capacity_out : float
              The capacity out of the link.
          capacity_in : float
              The capacity into the link.
          signal_group : list of int
              The signal group(s) to which the link belongs.
          )docstring");

    m.def("add_demand", &add_demand,
          nb::arg("world"),
          nb::arg("orig_name"),
          nb::arg("dest_name"),
          nb::arg("start_t"),
          nb::arg("end_t"),
          nb::arg("flow"),
          nb::arg("links_preferred_str"),
          R"docstring(
          Add demand (vehicle generation) to the world.

          Parameters
          ----------
          world : World
              The world to which the demand belongs.
          orig_name : str
              The origin node.
          dest_name : str
              The destination node.
          start_t : float
              The start time of demand.
          end_t : float
              The end time of demand.
          flow : float
              The flow rate of vehicles.
          links_preferred_str : list of str
              The names of the links the vehicles prefer.
          )docstring");

    //
    // 2) MARK: World
    //
    nb::class_<World>(m, "World")
        .def("initialize_adj_matrix", &World::initialize_adj_matrix)
        .def("print_scenario_stats", &World::print_scenario_stats)
        .def("reset_sim_start_time", &World::reset_sim_start_time)
        .def("main_loop", &World::main_loop)
        .def("check_simulation_ongoing", &World::check_simulation_ongoing)
        .def("print_simple_results", &World::print_simple_results)
        .def("update_adj_time_matrix", &World::update_adj_time_matrix)
        .def("enumerate_k_random_routes_cpp", [](World &w, int k, unsigned int seed) -> nb::dict {
                 auto result = w.enumerate_k_random_routes_cpp(k, seed);
                 nb::dict out;
                 for (auto &[key, routes] : result){
                     // Use node names as keys to match Python API
                     nb::tuple py_key = nb::make_tuple(
                         nb::str(w.nodes[key.first]->name.c_str()),
                         nb::str(w.nodes[key.second]->name.c_str()));
                     nb::list py_routes;
                     for (auto &route : routes){
                         nb::list py_route;
                         for (int lid : route){
                             py_route.append(nb::str(w.links[lid]->name.c_str()));
                         }
                         py_routes.append(py_route);
                     }
                     out[py_key] = py_routes;
                 }
                 return out;
             },
             nb::arg("k"), nb::arg("seed"),
             "Enumerate k random routes between all node pairs (C++ accelerated)")
        .def("enumerate_od_route_sets_ids_cpp",
             [](World &w, int k, unsigned int seed) -> ODRouteSetStore {
                 return dta_enumerate_od_route_sets_ids(&w, k, seed);
             },
             nb::arg("k"), nb::arg("seed"),
             "Enumerate k random routes and return them as a C++-resident "
             "ODRouteSetStore (link IDs, no name/string round-trip)")
        .def("make_od_route_set_store",
             [](World &, nb::dict py_od_routes) -> ODRouteSetStore {
                 ODRouteSetStore store;
                 for (auto [key, val] : py_od_routes) {
                     nb::tuple k = nb::cast<nb::tuple>(key);
                     int o = nb::cast<int>(k[0]);
                     int d = nb::cast<int>(k[1]);
                     nb::list routes_list = nb::cast<nb::list>(val);
                     std::vector<std::vector<int>> routes;
                     routes.reserve(nb::len(routes_list));
                     for (size_t ri = 0; ri < nb::len(routes_list); ri++) {
                         nb::list route = nb::cast<nb::list>(routes_list[ri]);
                         std::vector<int> r;
                         r.reserve(nb::len(route));
                         for (size_t li = 0; li < nb::len(route); li++) {
                             r.push_back(nb::cast<int>(route[li]));
                         }
                         routes.push_back(std::move(r));
                     }
                     store.sets.emplace(std::make_pair(o, d), std::move(routes));
                 }
                 return store;
             },
             nb::arg("od_route_sets_ids"),
             "Build an ODRouteSetStore from {(o_id,d_id): [[link_id,...],...]}")
        .def("estimate_congestion_externality_route",
             [](World &w, nb::list py_route, double departure_time) -> double {
                 std::vector<Link*> route;
                 for (auto item : py_route){
                     std::string name = nb::cast<std::string>(item.attr("name"));
                     Link *ln = w.get_link(name);
                     if (ln) route.push_back(ln);
                 }
                 return w.estimate_congestion_externality_route(route, departure_time);
             },
             nb::arg("route"), nb::arg("departure_time"),
             "Estimate congestion externality for a route (list of Link objects)")
        .def("get_node", &World::get_node,
             nb::rv_policy::reference,
             "Get a Node by name (reference)")
        .def("get_link", &World::get_link,
             nb::rv_policy::reference,
             "Get a Link by name (reference)")
        .def("get_vehicle_by_index", &World::get_vehicle_by_index,
             nb::rv_policy::reference,
             "Get a Vehicle by index in vehicles vector (O(1), no list conversion)")
        // Aliases for explicit by-name lookup (same as get_node/get_link)
        .def("get_node_by_name", &World::get_node,
             nb::arg("name"),
             nb::rv_policy::reference,
             "Get a Node by name string (alias for get_node)")
        .def("get_link_by_name", &World::get_link,
             nb::arg("name"),
             nb::rv_policy::reference,
             "Get a Link by name string (alias for get_link)")
        .def_ro("VEHICLES", &World::vehicles,
                      "Vector of pointers to all Vehicles in the world.")
        .def_prop_ro("vehicle_count", [](const World &w) { return w.vehicles.size(); },
                      "Number of vehicles (O(1), avoids list conversion)")
        .def_ro("LINKS", &World::links,
                      "Vector of pointers to all Links in the world.")
        .def_ro("NODES", &World::nodes,
                      "Vector of pointers to all Nodes in the world.")
        .def_ro("timestep", &World::timestep)
        .def_ro("time", &World::time)
        .def_ro("delta_t", &World::delta_t)
        .def_ro("DELTAT", &World::delta_t)
        .def_ro("t_max", &World::t_max)
        .def_ro("TMAX", &World::t_max)
        .def_ro("name", &World::name)
        .def_ro("deltan", &World::delta_n)
        .def_rw("show_progress", &World::show_progress)
        .def_rw("show_progress_deltat_timestep", &World::show_progress_deltat_timestep)
        .def_rw("hard_deterministic_mode", &World::hard_deterministic_mode)
        .def_rw("route_choice_update_gradual", &World::route_choice_update_gradual)
        .def_rw("no_cyclic_routing", &World::no_cyclic_routing)
        .def_rw("adjust_node_capacity", &World::adjust_node_capacity)
        .def_rw("instantaneous_TT_timestep_interval", &World::instantaneous_TT_timestep_interval)
        .def_rw("num_threads", &World::num_threads)
        // The engine searches routes toward the destinations only; these all-pairs and all-node attributes are computed from the stored route graphs when read.
        .def_prop_ro("route_dist", [](const World &w) {
            vector<vector<double>> dist;
            if (!w.route_graphs.empty()) w.route_search_all_pairs(w.route_graphs.back(), dist, nullptr);
            return dist;
        })
        .def_prop_ro("route_dist_record", [](const World &w) {
            map<int, vector<vector<double>>> record;
            for (const auto &g : w.route_graphs){
                w.route_search_all_pairs(g, record[g.ts], nullptr);
            }
            return record;
        })
        .def_prop_ro("route_next", [](const World &w) {
            vector<vector<double>> dist;
            vector<vector<int>> next;
            if (!w.route_graphs.empty()) w.route_search_all_pairs(w.route_graphs.back(), dist, &next);
            return next;
        })
        .def_prop_ro("adj_mat_time", &World::adj_mat_time_dense)
        .def_prop_ro("route_preference", &World::route_preference_all)
        .def_rw("vehicle_log_mode", &World::vehicle_log_mode)
        .def_ro("ave_v", &World::ave_v)
        .def_ro("ave_vratio", &World::ave_vratio)
        .def_prop_ro("ave_v_sum", [](const World &w) { return w.ave_v_sum(); })
        .def_prop_ro("stat_sample_count", [](const World &w) { return w.stat_sample_count(); })
        .def("set_t_max", &World::set_t_max,
             nb::arg("new_t_max"),
             "Update t_max/total_timesteps and resize per-link time-indexed arrays (call before simulation start)")
        .def_ro("trips_total", &World::trips_total)
        .def_ro("trips_completed", &World::trips_completed)
        .def_ro("flag_initialized", &World::flag_initialized)
        .def_ro("node_id", &World::node_id)
        .def_ro("link_id", &World::link_id)
        .def_ro("vehicle_id", &World::vehicle_id)
        .def_prop_ro("adj_mat", &World::adj_mat_dense)
        .def_ro("random_seed", &World::random_seed)
        .def_ro("total_timesteps", &World::total_timesteps)
        .def_ro("delta_n", &World::delta_n)
        .def_rw("duo_update_time", &World::duo_update_time)
        .def_rw("duo_update_weight", &World::duo_update_weight)
        .def_rw("route_choice_uncertainty", &World::route_choice_uncertainty)
        .def_ro("vehicles_map", &World::vehicles_map)
        .def_ro("nodes_map", &World::nodes_map)
        .def_ro("links_map", &World::links_map)
        .def("get_all_vehicle_states", &World::get_all_vehicle_states,
             "Get (name, state_int) pairs for all vehicles. "
             "Abort is detected and returned as state 4.")
        .def("get_vehicle_state_codes", [](const World &w) {
                 std::vector<int> states(w.vehicles.size());
                 for (size_t i = 0; i < states.size(); i++) states[i] = w.vehicles[i]->state;
                 return make_numpy_move(std::move(states));
             },
             "Get Vehicle::state of all vehicles in index order as a numpy array.")
        .def("build_all_vehicle_logs_flat_compact", [](const World &w) -> nb::dict {
                 // Compact flat SoA: no home prepend. Only actual log entries.
                 auto fl = w.build_all_vehicle_logs_flat_compact();
                 nb::dict d;
                 d["log_t"] = make_numpy_own(std::move(fl.log_t), fl.total_log);
                 d["log_x"] = make_numpy_own(std::move(fl.log_x), fl.total_log);
                 d["log_v"] = make_numpy_own(std::move(fl.log_v), fl.total_log);
                 d["log_state"] = make_numpy_own(std::move(fl.log_state), fl.total_log);
                 d["log_s"] = make_numpy_own(std::move(fl.log_s), fl.total_log);
                 d["log_lane"] = make_numpy_own(std::move(fl.log_lane), fl.total_log);
                 d["log_link"] = make_numpy_own(std::move(fl.log_link), fl.total_log);
                 d["offsets"] = make_numpy_own(std::move(fl.offsets), fl.n_vehicles + 1);
                 d["n_missing"] = make_numpy_own(std::move(fl.n_missing), fl.n_vehicles);
                 d["ltl_t"] = make_numpy_own(std::move(fl.ltl_t), fl.total_ltl);
                 d["ltl_id"] = make_numpy_own(std::move(fl.ltl_id), fl.total_ltl);
                 d["ltl_offsets"] = make_numpy_own(std::move(fl.ltl_offsets), fl.n_vehicles + 1);
                 return d;
             },
             "Build compact flat SoA logs (no home prepend). Includes n_missing array.")
        .def("build_all_vehicle_logs_flat", [](const World &w, bool int_time) -> nb::dict {
                 auto fl = w.build_all_vehicle_logs_flat(int_time);
                 nb::dict d;
                 if (fl.int_time) d["log_t"] = make_numpy_own(std::move(fl.log_t_i64), fl.total_log);
                 else             d["log_t"] = make_numpy_own(std::move(fl.log_t_f64), fl.total_log);
                 d["log_x"] = make_numpy_own(std::move(fl.log_x), fl.total_log);
                 d["log_v"] = make_numpy_own(std::move(fl.log_v), fl.total_log);
                 d["log_state"] = make_numpy_own(std::move(fl.log_state), fl.total_log);
                 d["log_s"] = make_numpy_own(std::move(fl.log_s), fl.total_log);
                 d["log_lane"] = make_numpy_own(std::move(fl.log_lane), fl.total_log);
                 d["log_link"] = make_numpy_own(std::move(fl.log_link), fl.total_log);
                 d["offsets"] = make_numpy_own(std::move(fl.offsets), fl.n_vehicles + 1);
                 d["ltl_t"] = make_numpy_own(std::move(fl.ltl_t), fl.total_ltl);
                 d["ltl_id"] = make_numpy_own(std::move(fl.ltl_id), fl.total_ltl);
                 d["ltl_offsets"] = make_numpy_own(std::move(fl.ltl_offsets), fl.n_vehicles + 1);
                 return d;
             },
             nb::arg("int_time") = false,
             "Build full flat SoA logs (with home prepend). Emits int64 log_t when int_time=True.")
        .def("build_vehicle_log", [](const World &w, int vehicle_index, bool int_time) -> nb::dict {
                 auto fl = w.build_vehicle_log_single(vehicle_index, int_time);
                 nb::dict d;
                 if (fl.int_time) d["log_t"] = make_numpy_own(std::move(fl.log_t_i64), fl.total_log);
                 else             d["log_t"] = make_numpy_own(std::move(fl.log_t_f64), fl.total_log);
                 d["log_x"] = make_numpy_own(std::move(fl.log_x), fl.total_log);
                 d["log_v"] = make_numpy_own(std::move(fl.log_v), fl.total_log);
                 d["log_state"] = make_numpy_own(std::move(fl.log_state), fl.total_log);
                 d["log_s"] = make_numpy_own(std::move(fl.log_s), fl.total_log);
                 d["log_lane"] = make_numpy_own(std::move(fl.log_lane), fl.total_log);
                 d["log_link"] = make_numpy_own(std::move(fl.log_link), fl.total_log);
                 d["log_t_link_t"] = make_numpy_own(std::move(fl.ltl_t), fl.total_ltl);
                 d["log_t_link_id"] = make_numpy_own(std::move(fl.ltl_id), fl.total_ltl);
                 return d;
             },
             nb::arg("vehicle_index"), nb::arg("int_time") = false,
             "Build full log dict (with home prepend) for a single vehicle by index.")
        .def("_build_enter_logs", [](const World &w, size_t n_links, nb::sequence vehicles) {
                 std::vector<nb::dict> logs(n_links);
                 // Keep vehicle order so simultaneous entries retain the last vehicle at that time.
                 for (size_t i = 0; i < w.vehicles.size(); i++) {
                     const Vehicle *v = w.vehicles[i];
                     if (v->log_link_transitions.empty()) continue;
                     nb::object vehicle = vehicles[i];
                     for (auto [index, lid] : v->log_link_transitions) {
                         if (lid >= 0 && (size_t)lid < n_links) {
                             logs[lid][nb::float_(v->log_t_at(index))] = vehicle;
                         }
                     }
                 }
                 return logs;
             })
        .def("build_enter_log_data", [](const World &w) -> nb::dict {
                 auto entries = w.build_enter_log_data();
                 size_t n = entries.size();
                 std::vector<int> link_ids(n);
                 std::vector<double> times(n);
                 std::vector<int> veh_indices(n);
                 for (size_t i = 0; i < n; i++) {
                     link_ids[i] = entries[i].link_id;
                     times[i] = entries[i].time;
                     veh_indices[i] = entries[i].vehicle_index;
                 }
                 nb::dict d;
                 d["link_id"] = make_numpy_move(std::move(link_ids));
                 d["time"] = make_numpy_move(std::move(times));
                 d["vehicle_index"] = make_numpy_move(std::move(veh_indices));
                 return d;
             },
             "Build enter_log data for all vehicles. Returns dict with link_id/time/vehicle_index arrays.")
        // ----- DTA Solver batch operations (from dta_solver.h) -----
        .def("batch_enforce_routes", [](World &w, nb::list py_routes) {
                 size_t nv = nb::len(py_routes);
                 std::vector<std::vector<int>> routes(nv);
                 for (size_t i = 0; i < nv; i++) {
                     nb::list r = nb::cast<nb::list>(py_routes[i]);
                     size_t nr = nb::len(r);
                     routes[i].reserve(nr);
                     for (size_t j = 0; j < nr; j++) {
                         routes[i].push_back(nb::cast<int>(r[j]));
                     }
                 }
                 dta_batch_enforce_routes(&w, routes);
             },
             nb::arg("routes_per_vehicle"),
             "Batch enforce routes for all vehicles. routes_per_vehicle[i] = list of link IDs (empty = skip)")
        .def("batch_enforce_routes_csr",
             [](World &w,
                nb::ndarray<const int, nb::ndim<1>, nb::c_contig> link_ids,
                nb::ndarray<const int64_t, nb::ndim<1>, nb::c_contig> offsets) {
                 size_t no = offsets.shape(0);
                 size_t nv = no > 0 ? no - 1 : 0;
                 const int *ids = link_ids.data();
                 const int64_t *off = offsets.data();
                 std::vector<std::vector<int>> routes(nv);
                 for (size_t i = 0; i < nv; i++) {
                     int64_t s = off[i], e = off[i + 1];
                     if (e > s) routes[i].assign(ids + s, ids + e);
                 }
                 dta_batch_enforce_routes(&w, routes);
             },
             nb::arg("link_ids"), nb::arg("offsets"),
             "Batch enforce routes from flat CSR arrays (link_ids values + per-vehicle offsets)")
        .def("route_swap_due", [](World &w, const ODRouteSetStore &store, double swap_prob,
                                   bool has_external_route_sets, unsigned int rng_seed) -> nb::dict {
                 auto result = dta_route_swap_due(&w, store, swap_prob, has_external_route_sets, rng_seed);
                 nb::dict out;
                 std::vector<int> rs_vals, ra_vals;
                 std::vector<int64_t> rs_off, ra_off;
                 routes_to_csr(std::move(result.routes_specified), rs_vals, rs_off);
                 routes_to_csr(std::move(result.route_actual), ra_vals, ra_off);
                 out["rs_link_ids"] = make_numpy_move(std::move(rs_vals));
                 out["rs_offsets"] = make_numpy_move(std::move(rs_off));
                 out["ra_link_ids"] = make_numpy_move(std::move(ra_vals));
                 out["ra_offsets"] = make_numpy_move(std::move(ra_off));
                 out["cost_actual"] = make_numpy_move(std::move(result.cost_actual));
                 out["n_swap"] = result.n_swap;
                 out["potential_n_swap"] = result.potential_n_swap;
                 out["total_t_gap"] = result.total_t_gap;
                 return out;
             },
             nb::arg("od_route_sets"), nb::arg("swap_prob"),
             nb::arg("has_external_route_sets"), nb::arg("rng_seed"),
             "DUE route swap: compute next-iteration routes for all vehicles in batch. "
             "od_route_sets is an ODRouteSetStore. Returns flat CSR arrays.")
        .def("route_swap_dso", [](World &w, const ODRouteSetStore &store, double swap_prob,
                                   int swap_num, bool has_external_route_sets,
                                   unsigned int rng_seed) -> nb::dict {
                 auto result = dta_route_swap_dso(&w, store, swap_prob, swap_num,
                                                  has_external_route_sets, rng_seed);
                 nb::dict out;
                 std::vector<int> rs_vals, ra_vals;
                 std::vector<int64_t> rs_off, ra_off;
                 routes_to_csr(std::move(result.routes_specified), rs_vals, rs_off);
                 routes_to_csr(std::move(result.route_actual), ra_vals, ra_off);
                 out["rs_link_ids"] = make_numpy_move(std::move(rs_vals));
                 out["rs_offsets"] = make_numpy_move(std::move(rs_off));
                 out["ra_link_ids"] = make_numpy_move(std::move(ra_vals));
                 out["ra_offsets"] = make_numpy_move(std::move(ra_off));
                 out["cost_actual"] = make_numpy_move(std::move(result.cost_actual));
                 out["n_swap"] = result.n_swap;
                 out["potential_n_swap"] = result.potential_n_swap;
                 out["total_t_gap"] = result.total_t_gap;
                 return out;
             },
             nb::arg("od_route_sets"), nb::arg("swap_prob"), nb::arg("swap_num"),
             nb::arg("has_external_route_sets"), nb::arg("rng_seed"),
             "DSO route swap: compute next-iteration routes using marginal cost (private + externality). "
             "od_route_sets is an ODRouteSetStore. Returns flat CSR arrays.")
        ;

    //
    // MARK: Node
    //
    nb::class_<Node>(m, "Node")
        .def(nb::init<World *, const std::string &, double, double>(),
             nb::arg("world"),
             nb::arg("node_name"),
             nb::arg("x"),
             nb::arg("y"))
        .def_ro("W", &Node::w)
        .def_ro("id", &Node::id)
        .def_ro("name", &Node::name)
        .def_rw("x", &Node::x)
        .def_rw("y", &Node::y)
        .def_rw("signal_intervals", &Node::signal_intervals)
        .def_rw("signal_offset", &Node::signal_offset)
        .def_rw("signal_t", &Node::signal_t)
        .def_rw("signal_phase", &Node::signal_phase)
        .def_ro("signal_log", &Node::signal_log)
        .def_rw("flow_capacity", &Node::flow_capacity)
        .def_rw("flow_capacity_remain", &Node::flow_capacity_remain)
        .def_rw("number_of_lanes", &Node::number_of_lanes)
        .def_ro("in_links", &Node::in_links)
        .def_ro("out_links", &Node::out_links)
        .def_ro("incoming_vehicles", &Node::incoming_vehicles)
        .def("generate", &Node::generate)
        .def("transfer", &Node::transfer)
        .def("signal_update", &Node::signal_update)
        .def("flow_capacity_update", &Node::flow_capacity_update)
        .def("adjust_node_capacity", &Node::adjust_node_capacity)
        ;

    //
    // MARK: Link
    //
    nb::class_<Link>(m, "Link")
        .def(nb::init<World *, const std::string &, const std::string &, const std::string &,
                      double, double, double, int, double, double, double>(),
             nb::arg("world"),
             nb::arg("link_name"),
             nb::arg("start_node_name"),
             nb::arg("end_node_name"),
             nb::arg("vmax"),
             nb::arg("kappa"),
             nb::arg("length"),
             nb::arg("number_of_lanes"),
             nb::arg("merge_priority"),
             nb::arg("capacity_out"),
             nb::arg("capacity_in"))
        .def_ro("W", &Link::w)
        .def_ro("id", &Link::id)
        .def_ro("name", &Link::name)
        .def_rw("length", &Link::length)
        .def_rw("number_of_lanes", &Link::number_of_lanes)
        .def_rw("u", &Link::vmax)
        .def_rw("vmax", &Link::vmax)
        .def_rw("kappa", &Link::kappa)
        .def_rw("delta", &Link::delta)
        .def_rw("delta_per_lane", &Link::delta_per_lane)
        .def_rw("tau", &Link::tau)
        .def_rw("capacity", &Link::capacity)
        .def_rw("w", &Link::backward_wave_speed)
        .def_rw("merge_priority", &Link::merge_priority)
        .def_rw("capacity_out", &Link::capacity_out)
        .def_rw("capacity_in", &Link::capacity_in)
        .def_rw("signal_group", &Link::signal_group)
        .def_rw("route_choice_penalty", &Link::route_choice_penalty)
        .def("set_toll_timeseries", [](Link &self, std::vector<double> ts){
            self.toll_timeseries = std::move(ts);
        })
        .def("estimate_congestion_externality", &Link::estimate_congestion_externality,
             nb::arg("timestep"),
             "Estimate congestion externality for this link at given timestep")
        // Aliases matching Python uxsim naming
        .def_rw("free_flow_speed", &Link::vmax)
        .def_rw("backward_wave_speed", &Link::backward_wave_speed)
        .def_rw("capacity_out_remain", &Link::capacity_out_remain)
        .def_rw("capacity_in_remain", &Link::capacity_in_remain)
        .def_ro("start_node", &Link::start_node)
        .def_ro("end_node", &Link::end_node)
        .def_ro("arrival_curve", &Link::arrival_curve)
        .def_ro("cum_arrival", &Link::arrival_curve)
        .def_ro("departure_curve", &Link::departure_curve)
        .def_ro("cum_departure", &Link::departure_curve)
        .def_prop_ro("traveltime_real", [](const Link &l) {
                 l.ensure_traveltime_real();
                 return l.traveltime_real;
             })
        .def_prop_ro("traveltime_actual", [](const Link &l) {
                 l.ensure_traveltime_real();
                 return l.traveltime_real;
             })
        .def_ro("traveltime_instant", &Link::traveltime_instant)
        .def("update", &Link::update)
        .def("set_travel_time", &Link::set_travel_time)
        .def("change_free_flow_speed", &Link::change_free_flow_speed, nb::arg("new_value"))
        .def("change_jam_density", &Link::change_jam_density, nb::arg("new_value"))
        .def("count_vehicles_in_queue", &Link::count_vehicles_in_queue)
        .def_prop_ro("vehicle_count", [](const Link &l) -> size_t {
                 return l.vehicles.size();
             },
             "Number of vehicles on this link (O(1), no list conversion)")
        .def_prop_ro("avg_speed", [](const Link &l) -> double {
                 if (l.vehicles.empty()) return l.vmax;
                 double sum = 0;
                 for (auto *v : l.vehicles) sum += v->v;
                 return sum / l.vehicles.size();
             },
             "Average speed of vehicles on this link (computed in C++)")
        // Numpy array accessors — avoid list() conversion overhead on Python side
        .def("get_cum_arrival_np", [](const Link &l) {
                 return make_numpy_copy(l.arrival_curve.data(), l.arrival_curve.size());
             },
             "Return cum_arrival as a numpy array (memcpy, no list conversion)")
        .def("get_cum_departure_np", [](const Link &l) {
                 return make_numpy_copy(l.departure_curve.data(), l.departure_curve.size());
             },
             "Return cum_departure as a numpy array (memcpy, no list conversion)")
        .def("get_traveltime_actual_np", [](const Link &l) {
                 l.ensure_traveltime_real();
                 return make_numpy_copy(l.traveltime_real.data(), l.traveltime_real.size());
             },
             "Return traveltime_actual (traveltime_real) as a numpy array")
        .def("get_traveltime_instant_np", [](const Link &l) {
                 return make_numpy_copy(l.traveltime_instant.data(), l.traveltime_instant.size());
             },
             "Return traveltime_instant as a numpy array")
        ;

    //
    // MARK: Vehicle
    //
    nb::class_<Vehicle>(m, "Vehicle")
        .def(nb::init<World *, const std::string &, double, const std::string &, const std::string &>(),
             nb::arg("world"),
             nb::arg("name"),
             nb::arg("departure_time"),
             nb::arg("orig_name"),
             nb::arg("dest_name"))
        .def_ro("W", &Vehicle::w)
        .def_ro("id", &Vehicle::id)
        .def_rw("name", &Vehicle::name)
        .def_ro("departure_time", &Vehicle::departure_time)
        .def_rw("orig", &Vehicle::orig)
        .def_rw("dest", &Vehicle::dest)
        .def_ro("link", &Vehicle::link)
        .def_ro("x", &Vehicle::x)
        .def_ro("x_next", &Vehicle::x_next)
        .def_ro("v", &Vehicle::v)
        .def_ro("lane", &Vehicle::lane)
        .def_ro("leader", &Vehicle::leader)
        .def_ro("follower", &Vehicle::follower)
        .def_prop_rw("state", [](const Vehicle &v) { return v.state; },
                     [](Vehicle &v, int state) { v.state = state; v.w->vehicle_state_overridden = true; })
        .def_ro("arrival_time_link", &Vehicle::arrival_time_link)
        .def_rw("route_next_link", &Vehicle::route_next_link)
        .def_rw("route_choice_flag_on_link", &Vehicle::route_choice_flag_on_link)
        .def_rw("route_adaptive", &Vehicle::route_adaptive)
        .def_prop_rw("route_preference",
             [](const Vehicle &v) {
                 return (int)v.route_preference.size() == v.route_preference_size ? v.route_preference : vector<double>(v.route_preference_size, 0.0);
             },
             [](Vehicle &v, vector<double> value) {
                 v.route_preference_size = (int)value.size();
                 v.route_preference = std::move(value);
             })
        .def_rw("links_preferred", &Vehicle::links_preferred)
        .def_rw("links_avoid", &Vehicle::links_avoid)
        .def_rw("specified_route", &Vehicle::specified_route)
        .def("enforce_route", &Vehicle::enforce_route, nb::arg("route"))
        .def_rw("move_remain", &Vehicle::move_remain)
        .def_ro("x_old", &Vehicle::x_old)
        .def_rw("trip_abort", &Vehicle::trip_abort)
        .def_ro("flag_trip_aborted", &Vehicle::flag_trip_aborted)
        .def_ro("flag_waiting_for_trip_end", &Vehicle::flag_waiting_for_trip_end)
        .def_prop_ro("log_t", [](const Vehicle &v) {
                 std::vector<double> out;
                 out.reserve(v.log_size);
                 for (size_t i = 0; i < v.log_size; i++) out.push_back(v.log_t_at(i));
                 return out; })
        .def_prop_ro("log_state", [](const Vehicle &v) {
                 std::vector<int> out;
                 out.reserve(v.log_size);
                 for (size_t i = 0; i < v.log_size; i++) out.push_back(v.log_state_at(i));
                 return out; })
        .def_prop_ro("log_link", [](const Vehicle &v) {
                 std::vector<int> out(v.log_size, -1);
                 if (v.log_run_start >= 0) {
                     size_t start = static_cast<size_t>(v.log_run_start);
                     size_t n = std::min(v.log_run.size(), v.log_size > start ? v.log_size - start : 0);
                     for (size_t i = 0; i < n; i++) out[start + i] = v.log_run[i].link;
                 }
                 return out; })
        .def_prop_ro("log_x", [](const Vehicle &v) {
                 std::vector<double> out(v.log_size, -1.0);
                 if (v.log_run_start >= 0) {
                     size_t start = static_cast<size_t>(v.log_run_start);
                     size_t n = std::min(v.log_run.size(), v.log_size > start ? v.log_size - start : 0);
                     for (size_t i = 0; i < n; i++) out[start + i] = v.log_run[i].x;
                 }
                 return out; })
        .def_prop_ro("log_v", [](const Vehicle &v) {
                 std::vector<double> out(v.log_size, -1.0);
                 if (v.log_run_start >= 0) {
                     size_t start = static_cast<size_t>(v.log_run_start);
                     size_t n = std::min(v.log_run.size(), v.log_size > start ? v.log_size - start : 0);
                     for (size_t i = 0; i < n; i++) out[start + i] = v.log_run[i].v;
                 }
                 return out; })
        .def_prop_ro("log_lane", [](const Vehicle &v) {
                 std::vector<int> out(v.log_size, -1);
                 if (v.log_run_start >= 0) {
                     size_t start = static_cast<size_t>(v.log_run_start);
                     size_t n = std::min(v.log_run.size(), v.log_size > start ? v.log_size - start : 0);
                     for (size_t i = 0; i < n; i++) out[start + i] = v.log_run[i].lane;
                 }
                 return out; })
        .def_ro("log_size", &Vehicle::log_size)
        .def_ro("arrival_time", &Vehicle::arrival_time)
        .def_ro("travel_time", &Vehicle::travel_time)
        .def_rw("distance_traveled", &Vehicle::distance_traveled)
        .def_prop_ro("departure_time_in_second", &Vehicle::departure_time_in_second,
             "Departure time in seconds")
        .def_rw("route_choice_principle", &Vehicle::route_choice_principle)
        .def_rw("route_choice_uncertainty", &Vehicle::route_choice_uncertainty)
        ;

    m.def("get_compile_datetime", &get_compile_datetime, "Return the compile date and time");

    // Initialize interned strings for state names (heap-allocated)
    g_intern = new InternedStrings();
    g_intern->init();

    // Register cleanup to run before Python interpreter shuts down.
    // This ensures heap-allocated objects with Python references are destroyed while Py_IsInitialized() still returns true.
    auto atexit = nb::module_::import_("atexit");
    atexit.attr("register")(nb::cpp_function([]() {
        delete g_intern;
        g_intern = nullptr;
        delete g_pyout;
        g_pyout = nullptr;
        delete g_custom_buf;
        g_custom_buf = nullptr;
    }));
}
