// clang-format off

// DTA solver batch operations — implementation.
// Separate from traffi.cpp to keep normal simulation code untouched.

#include "dta_solver.h"

// -----------------------------------------------------------------------
// OD route set store construction
// -----------------------------------------------------------------------

// Enumerate k random routes and store them in ID form (link IDs) directly,
// avoiding the name/string round-trip through Python. Reuses the exact same
// enumeration logic (and RNG seed) as the name-based public API, so the route
// sets are identical.
ODRouteSetStore dta_enumerate_od_route_sets_ids(World *w, int k, unsigned int seed) {
    ODRouteSetStore store;
    auto routes_by_od = w->enumerate_k_random_routes_cpp(k, seed);
    store.sets.reserve(routes_by_od.size());
    for (auto &kv : routes_by_od) {
        store.sets.emplace(kv.first, std::move(kv.second));
    }
    return store;
}

// -----------------------------------------------------------------------
// Traveled route extraction
// -----------------------------------------------------------------------

TraveledRouteInfo dta_get_traveled_route(const Vehicle *veh) {
    TraveledRouteInfo info;
    info.arrival_time = -1.0;

    // Reserve to the number of distinct links traveled (avoids push_back reallocs).
    if (veh->_traveled_link_count > 0){
        info.link_ids.reserve(veh->_traveled_link_count);
        info.entry_times.reserve(veh->_traveled_link_count);
    }

    size_t n_run = veh->log_run.size();
    if (n_run > 0 && veh->log_run_start >= 0){
        size_t run_begin = static_cast<size_t>(veh->log_run_start);
        const auto &chunks = veh->log_run.get_chunks();
        int prev_lid = -999;
        size_t r_idx = 0;
        for (size_t ci = 0; ci < chunks.size(); ci++){
            const VehicleLogEntry *chunk = chunks[ci];
            size_t chunk_len = std::min(VehicleLogBuffer::CHUNK_SIZE, n_run - r_idx);
            for (size_t j = 0; j < chunk_len; j++, r_idx++){
                int lid = chunk[j].link;
                if (lid >= 0 && lid != prev_lid){
                    info.link_ids.push_back(lid);
                    info.entry_times.push_back(veh->log_t_at(run_begin + r_idx));
                    prev_lid = lid;
                }
            }
        }
    }

    if (veh->state == vsEND && veh->arrival_time >= 0){
        info.arrival_time = veh->arrival_time;
    }
    return info;
}

// -----------------------------------------------------------------------
// Route cost computation
// -----------------------------------------------------------------------

double dta_compute_route_travel_time(const World *w, const std::vector<int> &route_link_ids,
                                     double departure_time, std::vector<double> *details) {
    double tt_total = 0.0;
    double t = departure_time;
    for (int lid : route_link_ids){
        Link *ln = w->links[lid];
        double ltt = dta_get_actual_travel_time(ln, t);
        tt_total += ltt;
        t += ltt;
        if (details) details->push_back(ltt);
    }
    return tt_total;
}

double dta_compute_route_cost_due(const World *w, const std::vector<int> &route_link_ids,
                                  double departure_time) {
    double tt_total = 0.0;
    double toll_total = 0.0;
    double t = departure_time;
    for (int lid : route_link_ids){
        Link *ln = w->links[lid];
        double ltt = dta_get_actual_travel_time(ln, t);
        toll_total += dta_get_toll(ln, t);
        tt_total += ltt;
        t += ltt;
    }
    return tt_total + toll_total;
}

double dta_compute_route_cost_dso(World *w, const std::vector<int> &route_link_ids,
                                  double departure_time) {
    double tt_total = 0.0;
    double ext_total = 0.0;
    double t = departure_time;
    for (int lid : route_link_ids){
        Link *ln = w->links[lid];
        double ltt = dta_get_actual_travel_time(ln, t);
        int ts = (int)(t / w->delta_t);
        ext_total += ln->estimate_congestion_externality(ts);
        tt_total += ltt;
        t += ltt;
    }
    return tt_total + ext_total;
}

// -----------------------------------------------------------------------
// Batch enforce routes
// -----------------------------------------------------------------------

void dta_batch_enforce_routes(World *w, const std::vector<std::vector<int>> &routes_per_vehicle) {
    size_t n = std::min(routes_per_vehicle.size(), w->vehicles.size());
    for (size_t i = 0; i < n; i++){
        const auto &route_ids = routes_per_vehicle[i];
        if (route_ids.empty()) continue;
        // Convert link IDs to Link pointers
        std::vector<Link*> route;
        route.reserve(route_ids.size());
        for (int lid : route_ids){
            if (lid >= 0 && lid < (int)w->links.size()){
                route.push_back(w->links[lid]);
            }
        }
        w->vehicles[i]->enforce_route(route);
    }
}

// -----------------------------------------------------------------------
// DUE route swap
// -----------------------------------------------------------------------

// Internal helper assuming ln->ensure_traveltime_real() has already been called.
static inline double dta_get_actual_travel_time_materialized(const Link *ln, double t, double dt) {
    int n = (int)ln->traveltime_real.size();
    if (n == 0) return ln->length / ln->vmax;
    int idx = (int)(t / dt);
    if (idx < 0) idx = 0;
    if (idx >= n) idx = n - 1;
    return ln->traveltime_real[idx];
}

static inline double dta_compute_route_cost_due_fast(const World *w, const std::vector<int> &route_link_ids,
                                                     double departure_time, double dt) {
    double tt_total = 0.0;
    double toll_total = 0.0;
    double t = departure_time;
    for (int lid : route_link_ids){
        const Link *ln = w->links[lid];
        double ltt = dta_get_actual_travel_time_materialized(ln, t, dt);
        toll_total += dta_get_toll(ln, t);
        tt_total += ltt;
        t += ltt;
    }
    return tt_total + toll_total;
}

static inline double dta_compute_route_cost_dso_cached(World *w, const std::vector<int> &route_link_ids,
                                                       double departure_time, double dt,
                                                       std::vector<std::vector<double>> &ext_cache) {
    double tt_total = 0.0;
    double ext_total = 0.0;
    double t = departure_time;
    for (int lid : route_link_ids){
        Link *ln = w->links[lid];
        double ltt = dta_get_actual_travel_time_materialized(ln, t, dt);
        int ts = (int)(t / dt);
        auto &cache = ext_cache[lid];
        double ext;
        if (ts >= 0 && ts < (int)cache.size()){
            ext = cache[ts];
            if (std::isnan(ext)){
                ext = ln->estimate_congestion_externality(ts);
                cache[ts] = ext;
            }
        } else {
            ext = ln->estimate_congestion_externality(ts);
        }
        ext_total += ext;
        tt_total += ltt;
        t += ltt;
    }
    return tt_total + ext_total;
}

RouteSwapResult dta_route_swap_due(
    World *w,
    const ODRouteSetStore &od_route_sets_store,
    double swap_prob,
    bool has_external_route_sets,
    unsigned int rng_seed)
{
    for (Link *ln : w->links) ln->ensure_traveltime_real();
    const double dt = w->delta_t;
    const auto &od_route_sets = od_route_sets_store.sets;
    size_t nv = w->vehicles.size();
    RouteSwapResult result;
    result.routes_specified.resize(nv);
    result.route_actual.resize(nv);
    result.cost_actual.resize(nv, 0.0);
    result.n_swap = 0;
    result.potential_n_swap = 0;
    result.total_t_gap = 0;

    std::mt19937 local_rng(rng_seed);
    std::uniform_real_distribution<double> udist(0.0, 1.0);

    for (size_t vi = 0; vi < nv; vi++){
        Vehicle *veh = w->vehicles[vi];
        int orig_id = veh->orig->id;
        int dest_id = veh->dest->id;

        // Get traveled route
        auto traveled = dta_get_traveled_route(veh);
        result.route_actual[vi] = traveled.link_ids;

        // Compute travel time as Python's ts[-1] - ts[0]: arrival_time is -1
        // for unfinished vehicles, and both terms coincide if no link was entered.
        if (!traveled.entry_times.empty()){
            result.cost_actual[vi] = traveled.arrival_time - traveled.entry_times[0];
        } else {
            result.cost_actual[vi] = 0;
        }

        // Skip vehicles that didn't finish their trip (leave empty = no enforce_route)
        if (veh->state != vsEND){
            continue;
        }

        // Look up route set for this OD pair
        auto it = od_route_sets.find({orig_id, dest_id});
        if (it == od_route_sets.end()){
            result.routes_specified[vi] = traveled.link_ids;
            continue;
        }
        const auto &route_set = it->second;

        // Check if external route_sets and traveled route is not in set
        if (has_external_route_sets){
            bool found = false;
            for (const auto &rs : route_set){
                if (rs == traveled.link_ids){
                    found = true;
                    break;
                }
            }
            if (!found && !route_set.empty()){
                result.routes_specified[vi] = route_set[0];
                continue;
            }
        }

        // Determine if this vehicle is a swap candidate
        bool flag_swap = (udist(local_rng) < swap_prob);

        // Compute current route cost (DUE: travel_time + tolls at actual entry times)
        double departure_t = traveled.entry_times.empty() ? veh->departure_time : traveled.entry_times[0];
        double cost_current = 0.0;
        {
            double t = departure_t;
            for (size_t j = 0; j < traveled.link_ids.size(); j++){
                Link *ln = w->links[traveled.link_ids[j]];
                double ltt = dta_get_actual_travel_time_materialized(ln, t, dt);
                // Toll at actual entry time for current route
                double toll_t = (j < traveled.entry_times.size()) ? traveled.entry_times[j] : t;
                cost_current += dta_get_toll(ln, toll_t);
                cost_current += ltt;
                t += ltt;
            }
        }

        bool flag_route_changed = false;
        int route_changed_idx = -1;
        double t_gap = 0.0;
        double potential_n_swap_delta = 0.0;

        for (size_t ri = 0; ri < route_set.size(); ri++){
            double cost_alt = dta_compute_route_cost_due_fast(w, route_set[ri], departure_t, dt);
            if (cost_alt < cost_current){
                if (!flag_route_changed || cost_alt < cost_current){
                    t_gap = cost_current - cost_alt;
                    potential_n_swap_delta = w->delta_n;
                    if (flag_swap){
                        flag_route_changed = true;
                        route_changed_idx = (int)ri;
                        cost_current = cost_alt;
                    }
                }
            }
        }

        result.potential_n_swap += potential_n_swap_delta;
        result.total_t_gap += t_gap;

        if (flag_route_changed && route_changed_idx >= 0){
            result.routes_specified[vi] = route_set[route_changed_idx];
            result.n_swap += w->delta_n;
        } else {
            result.routes_specified[vi] = traveled.link_ids;
        }
    }

    return result;
}

// -----------------------------------------------------------------------
// DSO route swap
// -----------------------------------------------------------------------

RouteSwapResult dta_route_swap_dso(
    World *w,
    const ODRouteSetStore &od_route_sets_store,
    double swap_prob,
    int swap_num,
    bool has_external_route_sets,
    unsigned int rng_seed)
{
    const double dt = w->delta_t;
    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    std::vector<std::vector<double>> ext_cache(w->links.size());
    for (size_t li = 0; li < w->links.size(); li++){
        w->links[li]->ensure_traveltime_real();
        ext_cache[li].assign(w->links[li]->traveltime_real.size(), nan_val);
    }
    const auto &od_route_sets = od_route_sets_store.sets;
    size_t nv = w->vehicles.size();
    RouteSwapResult result;
    result.routes_specified.resize(nv);
    result.route_actual.resize(nv);
    result.cost_actual.resize(nv, 0.0);
    result.n_swap = 0;
    result.potential_n_swap = 0;
    result.total_t_gap = 0;

    std::mt19937 local_rng(rng_seed);
    std::uniform_real_distribution<double> udist(0.0, 1.0);

    // Determine swap candidates
    std::vector<bool> is_swap_candidate(nv, false);
    if (swap_num >= 0){
        // Fixed number of swaps: sample swap_num indices
        std::vector<int> indices(nv);
        for (size_t i = 0; i < nv; i++) indices[i] = (int)i;
        std::shuffle(indices.begin(), indices.end(), local_rng);
        int actual_swap_num = std::min(swap_num, (int)nv);
        for (int i = 0; i < actual_swap_num; i++){
            is_swap_candidate[indices[i]] = true;
        }
    } else {
        // Probabilistic swap
        for (size_t i = 0; i < nv; i++){
            is_swap_candidate[i] = (udist(local_rng) < swap_prob);
        }
    }

    for (size_t vi = 0; vi < nv; vi++){
        Vehicle *veh = w->vehicles[vi];
        int orig_id = veh->orig->id;
        int dest_id = veh->dest->id;

        // Get traveled route
        auto traveled = dta_get_traveled_route(veh);
        result.route_actual[vi] = traveled.link_ids;

        // Compute travel time as Python's ts[-1] - ts[0] (see DUE above)
        if (!traveled.entry_times.empty()){
            result.cost_actual[vi] = traveled.arrival_time - traveled.entry_times[0];
        } else {
            result.cost_actual[vi] = 0;
        }

        // Skip vehicles that didn't finish their trip (leave empty = no enforce_route)
        if (veh->state != vsEND){
            continue;
        }

        // Look up route set for this OD pair
        auto it = od_route_sets.find({orig_id, dest_id});
        if (it == od_route_sets.end()){
            result.routes_specified[vi] = traveled.link_ids;
            continue;
        }
        const auto &route_set = it->second;

        // Check if external route_sets and traveled route is not in set
        if (has_external_route_sets){
            bool found = false;
            for (const auto &rs : route_set){
                if (rs == traveled.link_ids){
                    found = true;
                    break;
                }
            }
            if (!found && !route_set.empty()){
                result.routes_specified[vi] = route_set[0];
                continue;
            }
        }

        bool flag_swap = is_swap_candidate[vi];

        // Compute current route cost (DSO: travel_time + congestion externality)
        double departure_t = traveled.entry_times.empty() ? veh->departure_time : traveled.entry_times[0];
        double cost_current = dta_compute_route_cost_dso_cached(w, traveled.link_ids, departure_t, dt, ext_cache);

        bool flag_route_changed = false;
        int route_changed_idx = -1;
        double t_gap = 0.0;
        double potential_n_swap_delta = 0.0;

        for (size_t ri = 0; ri < route_set.size(); ri++){
            double cost_alt = dta_compute_route_cost_dso_cached(w, route_set[ri], departure_t, dt, ext_cache);
            if (cost_alt < cost_current){
                if (!flag_route_changed || cost_alt < cost_current){
                    t_gap = cost_current - cost_alt;
                    potential_n_swap_delta = w->delta_n;
                    if (flag_swap){
                        flag_route_changed = true;
                        route_changed_idx = (int)ri;
                        cost_current = cost_alt;
                    }
                }
            }
        }

        result.potential_n_swap += potential_n_swap_delta;
        result.total_t_gap += t_gap;

        if (flag_route_changed && route_changed_idx >= 0){
            result.routes_specified[vi] = route_set[route_changed_idx];
            result.n_swap += w->delta_n;
        } else {
            result.routes_specified[vi] = traveled.link_ids;
        }
    }

    return result;
}
