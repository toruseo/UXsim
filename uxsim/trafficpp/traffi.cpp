// clang-format off

#include <iostream>
#include <iomanip>
#include <fstream>
#include <vector>
#include <deque>
#include <string>
#include <cmath>
#include <random>
#include <map>
#include <algorithm>
#include <chrono>
#include <climits>
#include <exception>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "traffi.h"

using std::string, std::vector, std::deque, std::pair, std::map, std::unordered_map;
using std::round, std::floor, std::ceil;
using std::cout, std::endl;

// How many queue positions ahead the car-following and RUN passes prefetch a vehicle.
// Vehicles of a queue are scattered in memory, so without it each one stalls the pass on a cache miss.
static constexpr int QUEUE_PREFETCH_AHEAD = 4;

// Thread-local scratch for the outlink filters of route_next_link_choice, which runs in the parallel generate and RUN stages.
static thread_local vector<Link *> tls_route_outlinks;
static thread_local vector<Link *> tls_route_filtered;

// -----------------------------------------------------------------------
// MARK: Node 
// -----------------------------------------------------------------------

/**
 * @brief Create a node.
 * 
 * @param w The world to which the node belongs.
 * @param node_name The name of the node.
 * @param x The x-coordinate of the node.
 * @param y The y-coordinate of the node.
 * @param signal_intervals A list representing the signal at the node.
 * @param signal_offset The offset of the signal.
 */
Node::Node(World *w, const string &node_name, double x, double y, vector<double> signal_intervals, double signal_offset, double flow_capacity, int number_of_lanes)
    : w(w),
      id(w->node_id),
      name(node_name),
      x(x),
      y(y),
      signal_intervals(signal_intervals),
      signal_offset(signal_offset),
      flow_capacity(flow_capacity),
      number_of_lanes(number_of_lanes){
    w->nodes.push_back(this);
    // Per-node RNG stream (kind=1) and stat partial sum, seeded/sized by node id.
    w->node_rngs.push_back(make_entity_rng(w->random_seed, 1u, (unsigned int)id));
    w->node_stat_count.push_back(0.0);
    w->node_id++;
    w->nodes_map[node_name] = this;

    // Signal initialization matching Python's Node.__init__
    signal_phase = 0;
    signal_t = 0;
    double cycle_length = 0;
    for (auto s : this->signal_intervals) cycle_length += s;

    if (this->signal_intervals.size() > 1 || (this->signal_intervals.size() == 1 && this->signal_intervals[0] != 0)){
        double offset = cycle_length - this->signal_offset;
        int i = 0;
        while (true){
            if (offset < this->signal_intervals[i]){
                signal_phase = i;
                signal_t = offset;
                break;
            }
            offset -= this->signal_intervals[i];
            i++;
            if (i >= (int)this->signal_intervals.size()){
                i = 0;
            }
        }
    }

    // Reserve signal_log for expected timesteps to avoid reallocations
    signal_log.reserve(w->total_timesteps + 1);

    // flow capacity initialization (matching Python Node.__init__)
    if (flow_capacity >= 0.0){
        this->flow_capacity_remain = flow_capacity * w->tau * w->delta_n;
        if (number_of_lanes <= 0){
            this->number_of_lanes = (int)std::ceil(flow_capacity / 0.8);
        }
    } else {
        this->flow_capacity = -1.0;
        this->flow_capacity_remain = 10e10;
    }
}

/**
 * @brief Generate a single vehicle if possible.
 */
void Node::generate(){
    if (generation_queue.empty() || out_links.empty()){
        return;
    }

    // Total lanes across all outgoing links determines max generation attempts
    int total_lanes = 0;
    for (auto ol : out_links){
        total_lanes += ol->number_of_lanes;
    }

    for (int i = 0; i < total_lanes; i++){
        if (generation_queue.empty()){
            break;
        }
        Vehicle *veh = generation_queue.front();

        // Choose the next link (generate uses this node's RNG stream)
        veh->route_next_link_choice(out_links, w->node_rngs[id]);

        if (veh->route_next_link == nullptr){
            break;
        }
        Link *outlink = veh->route_next_link;

        // Multi-lane acceptance check
        bool can_accept = false;
        if ((int)outlink->vehicles.size() < outlink->number_of_lanes){
            can_accept = true;
        } else {
            int idx = (int)outlink->vehicles.size() - outlink->number_of_lanes;
            if (outlink->vehicles[idx]->x > outlink->delta_per_lane * w->delta_n){
                can_accept = true;
            }
        }
        if (outlink->capacity_in_remain < w->delta_n){
            can_accept = false;
        }

        if (!can_accept){
            break;
        }

        // Accept vehicle
        generation_queue.pop_front();

        if (veh->log_wait_start >= 0) veh->log_wait_until((int)w->timestep);
        veh->state = vsRUN;
        // Structural parity with Python: a generated vehicle enters VEHICLES_RUNNING.
        w->vehicles_running[veh->id] = veh;
        veh->link = outlink;
        veh->x = 0.0;
        veh->v = outlink->vmax;  // initial speed at link entry (matches Python)
        veh->record_travel_time(nullptr, (double)w->timestep * w->delta_t);

        // Track visited nodes for no_cyclic_routing and link count for specified_route
        if (w->no_cyclic_routing){
            const std::size_t required_traveled_nodes_size = w->nodes.size();
            if (veh->_traveled_nodes.size() < required_traveled_nodes_size){
                veh->_traveled_nodes.resize(required_traveled_nodes_size, false);
            }
            veh->_traveled_nodes[outlink->start_node->id] = true;
        }
        veh->_traveled_link_count++;

        // Lane assignment
        if (!outlink->vehicles.empty()){
            veh->lane = (outlink->vehicles.back()->lane + 1) % outlink->number_of_lanes;
        } else {
            veh->lane = 0;
        }

        // Leader-Follower (leader is number_of_lanes positions back)
        veh->leader = nullptr;
        if ((int)outlink->vehicles.size() >= outlink->number_of_lanes){
            int leader_idx = (int)outlink->vehicles.size() - outlink->number_of_lanes;
            veh->leader = outlink->vehicles[leader_idx];
            veh->leader->follower = veh;
        }

        outlink->vehicles.push_back(veh);

        // Cumulative arrival curve
        outlink->arrival_curve[w->timestep] += w->delta_n;
        outlink->capacity_in_remain -= w->delta_n;
    }
}

/**
 * @brief Update the signal state of the node.
 */
void Node::signal_update(){
    // Match Python's signal_control() exactly
    if (signal_intervals.size() > 1){
        if (signal_t > signal_intervals[signal_phase]){
            signal_phase++;
            signal_t = 0;
            if ((size_t)signal_phase >= signal_intervals.size()){
                signal_phase = 0;
            }
        }
        signal_t += w->delta_t;
    }
    signal_log.push_back(signal_phase);
}

/**
 * @brief Automatically determine the flow capacity of this node from the capacities of connected links, matching Python's Node.adjust_node_capacity. Does not override an already-set flow_capacity.
 */
void Node::adjust_node_capacity(){
    if (flow_capacity < 0.0 && !in_links.empty() && !out_links.empty()){
        double capacity_in = in_links[0]->capacity;
        for (auto l : in_links) capacity_in = std::max(capacity_in, l->capacity);
        double capacity_out = out_links[0]->capacity;
        for (auto l : out_links) capacity_out = std::max(capacity_out, l->capacity);
        flow_capacity = (capacity_in + capacity_out) / 2.0;
        flow_capacity_remain = flow_capacity * w->delta_t;
        if (number_of_lanes <= 0){
            number_of_lanes = (int)std::ceil(flow_capacity / 0.8); //the number of lanes is determined by assuming 0.8 veh/s capacity per lane
        }
    }
}

void Node::flow_capacity_update(){
    if (flow_capacity >= 0.0){
        if (flow_capacity_remain < w->delta_n * (number_of_lanes > 0 ? number_of_lanes : 1)){
            flow_capacity_remain += flow_capacity * w->delta_t;
        }
    } else {
        flow_capacity_remain = 10e10;
    }
}

/**
 * @brief Transfer vehicles between links at the node.
 */
void Node::transfer(){
    // Aggregate the per-link arrival buffers (filled by the RUN system pass) into this node's
    // incoming_vehicles, and check whether any incoming link has a vehicle waiting for trip end.
    bool any_waiting_end = false;
    for (auto inlink : in_links){
        if (!inlink->arrived_vehicles.empty()){
            for (auto veh : inlink->arrived_vehicles){
                incoming_vehicles.push_back(veh);
            }
            inlink->arrived_vehicles.clear();
        }
        if (inlink->waiting_for_trip_end_count > 0){
            any_waiting_end = true;
        }
    }

    if (incoming_vehicles.empty()){
        if (any_waiting_end){
            for (auto inlink : in_links){
                if (inlink->waiting_for_trip_end_count <= 0) continue;
                for (int lane = 0; lane < inlink->number_of_lanes; lane++){
                    if (!inlink->vehicles.empty() && inlink->vehicles.front()->flag_waiting_for_trip_end){
                        inlink->vehicles.front()->end_trip();
                    } else {
                        break;
                    }
                }
            }
        }
        return;
    }

    // Sort by vehicle id to reproduce the id-ordered fill of the original update() loop.
    const size_t n_inc = incoming_vehicles.size();
    if (n_inc == 2){
        if (incoming_vehicles[1]->id < incoming_vehicles[0]->id){
            std::swap(incoming_vehicles[0], incoming_vehicles[1]);
        }
    } else if (n_inc > 2 && n_inc <= 8){
        for (size_t i = 1; i < n_inc; i++){
            Vehicle *key = incoming_vehicles[i];
            int key_id = key->id;
            size_t j = i;
            while (j > 0 && key_id < incoming_vehicles[j - 1]->id){
                incoming_vehicles[j] = incoming_vehicles[j - 1];
                j--;
            }
            incoming_vehicles[j] = key;
        }
    } else if (n_inc > 8){
        std::sort(incoming_vehicles.begin(), incoming_vehicles.end(),
                  [](Vehicle *a, Vehicle *b){ return a->id < b->id; });
    }

    // Build outlink list with repetition per lane (multi-lane gets more transfer attempts)
    _buf_outlinks_expanded.clear();
    _buf_unique_outlinks.clear();
    auto &outlinks_expanded = _buf_outlinks_expanded;
    auto &unique_outlinks = _buf_unique_outlinks;
    for (auto veh : incoming_vehicles){
        Link *req = veh->route_next_link;
        if (req != nullptr){
            if (!contains(unique_outlinks, req)){
                unique_outlinks.push_back(req);
                for (int i = 0; i < req->number_of_lanes; i++){
                    outlinks_expanded.push_back(req);
                }
            }
        }
    }

    // Shuffle for fairness (skip if hard_deterministic_mode)
    if (!w->hard_deterministic_mode){
        for (int i = (int)outlinks_expanded.size() - 1; i > 0; i--){
            std::uniform_int_distribution<int> dist(0, i);
            int j = dist(w->node_rngs[id]);
            std::swap(outlinks_expanded[i], outlinks_expanded[j]);
        }
    }

    const double dn = w->delta_n;
    const double dt = w->delta_t;
    const size_t ts = w->timestep;
    const double cur_time = (double)ts * dt;
    const bool has_signal = (signal_intervals.size() > 1);
    const bool hard_det = w->hard_deterministic_mode;
    const bool no_cyclic = w->no_cyclic_routing;

    for (auto outlink : outlinks_expanded){
        if (incoming_vehicles.empty()) break;

        // Multi-lane acceptance check
        bool can_accept = false;
        const int ol_size = (int)outlink->vehicles.size();
        const int ol_lanes = outlink->number_of_lanes;
        if (ol_size < ol_lanes){
            can_accept = true;
        } else {
            if (outlink->vehicles[ol_size - ol_lanes]->x > outlink->delta_per_lane * dn){
                can_accept = true;
            }
        }
        if (outlink->capacity_in_remain < dn || flow_capacity_remain < dn){
            can_accept = false;
        }
        if (!can_accept){
            continue;
        }

        // Collect merging vehicles: must be at front of their inlink AND heading to this outlink
        _buf_merging_vehs.clear();
        _buf_merge_priorities.clear();
        auto &merging_vehs = _buf_merging_vehs;
        auto &merge_priorities = _buf_merge_priorities;
        for (auto veh : incoming_vehicles){
            if (veh->route_next_link == outlink){
                Link *il = veh->link;
                if (veh == il->vehicles.front() &&
                        il->capacity_out_remain >= dn &&
                        (!has_signal || il->has_signal_phase(signal_phase))){
                    merging_vehs.push_back(veh);
                    merge_priorities.push_back(il->merge_priority);
                }
            }
        }
        if (merging_vehs.empty()){
            continue;
        }

        // Pick one vehicle to merge
        Vehicle *chosen_veh = nullptr;
        if (hard_det){
            int best_idx = 0;
            for (size_t i = 1; i < merge_priorities.size(); i++){
                if (merge_priorities[i] > merge_priorities[best_idx]){
                    best_idx = i;
                }
            }
            chosen_veh = merging_vehs[best_idx];
        } else {
            chosen_veh = random_choice<Vehicle>(
                merging_vehs,
                [&](size_t i){ return merge_priorities[i]; },
                w->node_rngs[id]);
        }
        if (!chosen_veh){
            continue;
        }

        Link *inlink = chosen_veh->link;

        // Update capacity
        inlink->capacity_out_remain -= dn;
        outlink->capacity_in_remain -= dn;
        if (flow_capacity >= 0.0){
            flow_capacity_remain -= dn;
        }

        // Cumulative curves
        inlink->departure_curve[ts] += dn;
        outlink->arrival_curve[ts] += dn;

        // Record traveltime_real event (lazily materialized on read, matching Python's traveltime_actual slice update)
        {
            double current_tt = cur_time - chosen_veh->arrival_time_link;
            int start_idx = (int)(chosen_veh->arrival_time_link / dt);
            if (start_idx < 0) start_idx = 0;
            inlink->traveltime_real_events.emplace_back(start_idx, current_tt);
        }

        chosen_veh->arrival_time_link = cur_time;

        // Remove from old link
        inlink->vehicles.pop_front();

        chosen_veh->link = outlink;
        chosen_veh->x = 0.0;

        // Track visited nodes for no_cyclic_routing and link count for specified_route
        if (no_cyclic){
            const std::size_t required_size = w->nodes.size();
            if (chosen_veh->_traveled_nodes.size() < required_size){
                chosen_veh->_traveled_nodes.resize(required_size, false);
            }
            chosen_veh->_traveled_nodes[outlink->start_node->id] = true;
        }
        chosen_veh->_traveled_link_count++;

        if (chosen_veh->follower){
            chosen_veh->follower->leader = nullptr;
        }
        chosen_veh->follower = nullptr;

        // Lane assignment on new link
        const int cur_ol_size = (int)outlink->vehicles.size();
        if (cur_ol_size > 0){
            chosen_veh->lane = (outlink->vehicles.back()->lane + 1) % ol_lanes;
        } else {
            chosen_veh->lane = 0;
        }

        // Leader-Follower (leader is number_of_lanes positions back in the same lane)
        chosen_veh->leader = nullptr;
        if (cur_ol_size >= ol_lanes){
            chosen_veh->leader = outlink->vehicles[cur_ol_size - ol_lanes];
            chosen_veh->leader->follower = chosen_veh;
        }

        // Move-remain processing: carry residual distance to next link
        double x_next_mr = chosen_veh->move_remain * outlink->vmax / inlink->vmax;
        if (chosen_veh->leader != nullptr){
            double x_cong = chosen_veh->leader->x_old - outlink->delta_per_lane * dn;
            if (x_cong < chosen_veh->x){
                x_cong = chosen_veh->x;
            }
            if (x_next_mr > x_cong){
                x_next_mr = x_cong;
            }
        }
        if (x_next_mr >= outlink->length){
            x_next_mr = outlink->length;
        }
        if (x_next_mr < 0.0){
            x_next_mr = 0.0;
        }
        chosen_veh->x = x_next_mr;
        chosen_veh->v += chosen_veh->x / dt;
        chosen_veh->move_remain = 0.0;

        // If the new front vehicle of inlink is waiting for trip end, let it end
        if (inlink->waiting_for_trip_end_count > 0 && !inlink->vehicles.empty() && inlink->vehicles.front()->flag_waiting_for_trip_end){
            inlink->vehicles.front()->end_trip();
        }

        outlink->vehicles.push_back(chosen_veh);

        // Remove chosen_veh from incoming_vehicles (preserves id order)
        for (size_t i = 0; i < incoming_vehicles.size(); i++){
            if (incoming_vehicles[i] == chosen_veh){
                incoming_vehicles.erase(incoming_vehicles.begin() + (ptrdiff_t)i);
                break;
            }
        }
    }

    // Process trip-end-waiting vehicles at the front of each inlink
    if (any_waiting_end){
        for (auto inlink : in_links){
            if (inlink->waiting_for_trip_end_count <= 0) continue;
            for (int lane = 0; lane < inlink->number_of_lanes; lane++){
                if (!inlink->vehicles.empty() && inlink->vehicles.front()->flag_waiting_for_trip_end){
                    inlink->vehicles.front()->end_trip();
                } else {
                    break;
                }
            }
        }
    }

    incoming_vehicles.clear();
}

// -----------------------------------------------------------------------
// MARK: Link 
// -----------------------------------------------------------------------

/**
 * @brief Create a link.
 * 
 * @param w The world to which the link belongs.
 * @param link_name The name of the link.
 * @param start_node_name The name of the start node.
 * @param end_node_name The name of the end node.
 * @param vmax The free flow speed on the link.
 * @param kappa The jam density on the link.
 * @param length The length of the link.
 * @param merge_priority The priority of the link when merging.
 * @param capacity_out The capacity out of the link.
 * @param signal_group The signal group(s) to which the link belongs.
 */
Link::Link(
    World *w,
    const string &link_name,
    const string &start_node_name,
    const string &end_node_name,
    double vmax,
    double kappa,
    double length,
    int number_of_lanes,
    double merge_priority,
    double capacity_out,
    double capacity_in,
    vector<int> signal_group)
    : w(w),
      length(length),
      vmax(vmax),
      number_of_lanes(number_of_lanes),
      id(w->link_id),
      merge_priority(merge_priority),
      capacity_out(capacity_out),
      capacity_in(capacity_in),
      name(link_name),
      kappa(kappa),
      signal_group(signal_group),
      route_choice_penalty(0.0){

    if (this->kappa <= 0.0){
        this->kappa = 0.2;
    }
    this->delta = 1.0/this->kappa;
    this->delta_per_lane = this->delta * this->number_of_lanes;
    this->tau = w->tau / this->number_of_lanes;

    this->backward_wave_speed = 1/this->tau/this->kappa;
    this->capacity = this->vmax*this->backward_wave_speed*this->kappa/(this->vmax+this->backward_wave_speed);

    if (this->capacity_out < 0.0){
        this->capacity_out = this->capacity * 2;
    }
    this->capacity_out_remain = this->capacity_out*w->delta_t;

    if (this->capacity_in < 0.0){
        this->capacity_in = this->capacity * 2;
        this->capacity_in_remain = this->capacity * 2;  // large initial value = effectively unlimited
    } else {
        this->capacity_in_remain = this->capacity_in * w->delta_t;
    }

    start_node = w->nodes_map[start_node_name];
    end_node = w->nodes_map[end_node_name];

    arrival_curve.resize(w->total_timesteps, 0.0);
    departure_curve.resize(w->total_timesteps, 0.0);

    traveltime_real.resize(w->total_timesteps, this->length / this->vmax);
    traveltime_real_events.clear();
    traveltime_real_events_applied = 0;
    traveltime_instant.resize(w->total_timesteps, 0.0);

    // Insert self into global vectors
    start_node->out_links.push_back(this);
    end_node->in_links.push_back(this);

    w->links.push_back(this);
    // Per-link RNG stream (kind=2) and completed-trip count, seeded/sized by link id.
    w->link_rngs.push_back(make_entity_rng(w->random_seed, 2u, (unsigned int)id));
    w->link_trips_completed.push_back(0.0);
    w->link_id++;
    w->links_map[link_name] = this;
}

/**
 * @brief Update link state and capacity.
 */
inline void Link::update_step(size_t ts, bool compute_tt, double dt, double dn){
    set_travel_time_step(ts, compute_tt);

    if (ts != 0){
        arrival_curve[ts] = arrival_curve[ts - 1];
        departure_curve[ts] = departure_curve[ts - 1];
    }

    const double cap_limit = dn * number_of_lanes;
    if (capacity_out < 10e9){
        if (capacity_out_remain < cap_limit){
            capacity_out_remain += capacity_out * dt;
        }
    } else {
        capacity_out_remain = 10e9;
    }

    if (capacity_in < 10e9){
        if (capacity_in_remain < cap_limit){
            capacity_in_remain += capacity_in * dt;
        }
    } else {
        capacity_in_remain = 10e9;
    }
}

void Link::update(){
    size_t ts = w->timestep;
    bool compute_tt = (ts % (size_t)w->instantaneous_TT_timestep_interval == 0);
    update_step(ts, compute_tt, w->delta_t, w->delta_n);
}

/**
 * @brief Set travel time based on current traffic conditions.
 */
void Link::change_free_flow_speed(double new_value){
    if (new_value >= 0){
        vmax = new_value;
        backward_wave_speed = 1.0/tau/kappa;
        capacity = vmax*backward_wave_speed*kappa/(vmax+backward_wave_speed);
        delta = 1.0/kappa;
    }
}

void Link::change_jam_density(double new_value){
    if (new_value >= 0){
        kappa = new_value;
        backward_wave_speed = 1.0/tau/kappa;
        capacity = vmax*backward_wave_speed*kappa/(vmax+backward_wave_speed);
        delta = 1.0/kappa;
        delta_per_lane = delta * number_of_lanes;
    }
}

int Link::count_vehicles_in_queue() const {
    int count = 0;
    for (auto veh : vehicles){
        if (veh->v < vmax){
            count++;
        }
    }
    return count;
}

inline void Link::set_travel_time_step(size_t ts, bool compute_tt){
    // Interval skipping: only compute fresh at intervals, otherwise copy previous value
    if (!compute_tt){
        if (ts > 0){
            traveltime_instant[ts] = traveltime_instant[ts - 1];
        }
        return;
    }
    // Instantaneous travel time = length / average speed
    const size_t n = vehicles.size();
    if (n > 0){
        Vehicle **queue = vehicles.begin();
        double vsum = 0.0;
        for (size_t i = 0; i < n; i++){
            if (i + QUEUE_PREFETCH_AHEAD < n) UXSIM_PREFETCH(queue[i + QUEUE_PREFETCH_AHEAD]);
            vsum += queue[i]->v;
        }
        double avg_v = vsum / (double)n;
        if (avg_v > 0.0){
            traveltime_instant[ts] = length / avg_v;
        } else {
            traveltime_instant[ts] = length / (vmax / 100.0);
        }
    } else {
        traveltime_instant[ts] = length / vmax;
    }
}

void Link::set_travel_time(){
    size_t ts = w->timestep;
    bool compute_tt = (ts % (size_t)w->instantaneous_TT_timestep_interval == 0);
    set_travel_time_step(ts, compute_tt);
}

/**
 * @brief Materialize pending traveltime_real events into the array.
 *
 * Link-exit events are buffered as (start_idx, tt) pairs during the main loop (write-only phase) and replayed here on first read.
 * Replay rule: event k fills [s_k, min(s_{k+1}, n)) and the last pending event fills [s_k, n).
 * This is equivalent to the eager behavior where each event overwrites [s_k, n) in order: position i ends up with the value of the last event whose s_k <= i, regardless of start_idx monotonicity.
 */
void Link::ensure_traveltime_real() const {
    size_t n_events = traveltime_real_events.size();
    if (traveltime_real_events_applied >= n_events) return;
    size_t n = traveltime_real.size();
    for (size_t k = traveltime_real_events_applied; k < n_events; k++){
        size_t s = (size_t)traveltime_real_events[k].first; // clamped >= 0 at record time
        double tt = traveltime_real_events[k].second;
        size_t e = n;
        if (k + 1 < n_events){
            size_t s_next = (size_t)traveltime_real_events[k + 1].first;
            if (s_next < n) e = s_next;
        }
        for (size_t idx = s; idx < e; idx++){
            traveltime_real[idx] = tt;
        }
    }
    traveltime_real_events_applied = n_events;
}

double Link::estimate_congestion_externality(int ts){
    ensure_traveltime_real();
    int n = (int)traveltime_real.size();
    double dt = w->delta_t;
    double free_flow_tt = length / vmax * 1.01;

    // Step 1: Find congestion tail (forward scan)
    int ts_end = ts;
    for (int i = ts; i < n; i++){
        double tt_i = traveltime_real[i];
        int future_idx = i + (int)(tt_i / dt);
        if (future_idx >= n) break;
        if (tt_i > free_flow_tt && arrival_curve[future_idx] - departure_curve[future_idx] > 0){
            ts_end = i;
        } else {
            break;
        }
    }
    double veh_count = 0;
    if (ts >= 0 && ts < n && ts_end >= 0 && ts_end < n){
        veh_count = arrival_curve[ts_end] - arrival_curve[ts];
    }

    // Step 2: Find leader headway (backward scan)
    int ts_out = 0;
    if (ts >= 0 && ts < n){
        ts_out = (int)(ts + (int)(traveltime_real[ts] / dt)) + 1;
    }
    if (ts_out >= n) ts_out = n - 1;
    int ts_out_leader = ts_out;
    for (int i = ts_out; i > 0; i--){
        if (i < n && ts_out < n && departure_curve[i] < departure_curve[ts_out]){
            ts_out_leader = i;
            break;
        }
    }

    double headway_consumed = (double)(ts_out - ts_out_leader) * dt;
    return headway_consumed * veh_count;
}

double World::estimate_congestion_externality_route(const vector<Link*> &route, double departure_time){
    double t = departure_time;
    double exts = 0;
    for (auto ln : route){
        ln->ensure_traveltime_real();
        int ts = (int)(t / delta_t);
        exts += ln->estimate_congestion_externality(ts);
        // Advance t by the actual travel time on this link
        int n = (int)ln->traveltime_real.size();
        if (ts >= 0 && ts < n){
            t += ln->traveltime_real[ts];
        } else {
            t += ln->length / ln->vmax;
        }
    }
    return exts;
}

// -----------------------------------------------------------------------
// MARK: Vehicle
// -----------------------------------------------------------------------


/**
 * @brief Create a vehicle.
 * 
 * @param w The world to which the vehicle belongs.
 * @param vehicle_name The name of the vehicle.
 * @param departure_time The departure time of the vehicle.
 * @param orig_name The origin node.
 * @param dest_name The destination node.
 */
Vehicle::Vehicle(
    World *w,
    const string &vehicle_name,
    double departure_time,
    Node *orig_node,
    Node *dest_node)
    : link(nullptr),
      leader(nullptr),
      x(0.0),
      x_next(0.0),
      x_old(0.0),
      v(0.0),
      distance_traveled(0.0),
      state(vsHOME),
      id(w->vehicle_id),
      w(w),
      lane(0),
      move_remain(0.0),
      flag_waiting_for_trip_end(0),
      follower(nullptr),
      dest(dest_node),
      route_next_link(nullptr),
      route_choice_flag_on_link(0),
      trip_abort(1),
      arrival_time_link(0.0),
      name(vehicle_name),
      departure_time(departure_time),
      orig(orig_node),
      arrival_time(-1.0),
      travel_time(-1.0),
      flag_trip_aborted(0),
      route_adaptive(0.0),
      route_choice_uncertainty(w->route_choice_uncertainty),
      route_preference_size((int)w->links.size()),
      route_choice_principle(rcpDUO){
    // Incremental tracking for no_cyclic_routing and specified_route
    if (w->no_cyclic_routing){
        _traveled_nodes.assign(w->nodes.size(), false);
    }
    _traveled_link_count = 0;

    log_size = 0;
    log_first_ts = -1;
    log_last_ts = -1;
    log_wait_count = 0;
    log_end_count = 0;
    log_run_start = -1;
    log_last_link_id = -999;

    w->vehicles.push_back(this);
    w->vehicle_id++;
    w->vehicles_map[vehicle_name] = this;
    // Structural parity with Python: a newly created vehicle is "living" (home) from birth.
    w->vehicles_living.push_back(this);
    w->vehicles_running.push_back(nullptr);
}

Vehicle::Vehicle(
    World *w,
    const string &vehicle_name,
    double departure_time,
    const string &orig_name,
    const string &dest_name)
    : Vehicle(w, vehicle_name, departure_time, w->nodes_map[orig_name], w->nodes_map[dest_name]){}

/**
 * @brief Apply Newell's car-following model (computes x_next only).
 *
 * Mirrors uxsim.py Vehicle.carfollow. Runs as an independent pass before the RUN update pass, so
 * the leader is read at its pre-move position (leader->x, unchanged this step): the result is
 * independent of the intra-link processing order and of the OpenMP thread count. The leader is
 * this->leader (the maintained same-link leader pointer, nullptr once the leader leaves).
 */
inline void Vehicle::car_follow_newell_link(double vmax_dt, double gap_offset, double lk_len){
    // free-flow
    x_next = x + vmax_dt;

    // congested (use delta_per_lane for multi-lane car following)
    if (leader != nullptr){
        double gap = leader->x - gap_offset;
        if (gap < x){
            gap = x;
        }
        if (x_next > gap){
            x_next = gap;
        }
    }

    // non-decreasing
    if (x_next < x){
        x_next = x;
    }

    // clamp to link length, carry over residual as move_remain
    if (x_next > lk_len){
        move_remain = x_next - lk_len;
        x_next = lk_len;
    }
}

void Vehicle::car_follow_newell(const World *w){
    car_follow_newell_link(link->vmax * w->delta_t, link->delta_per_lane * w->delta_n, link->length);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void Vehicle::handle_link_end(World *w, Link *lk){
    if (lk->end_node == dest){
        // prepare for trip end (wait if not at front of link)
        if (!flag_waiting_for_trip_end){
            flag_waiting_for_trip_end = 1;
            lk->waiting_for_trip_end_count++;
        }
        if (lk->vehicles.front() == this){
            end_trip();
        }
    } else if (lk->end_node->out_links.empty() && trip_abort == 1){
        // dead-end: abort trip
        flag_trip_aborted = 1;
        route_next_link = nullptr;
        if (!flag_waiting_for_trip_end){
            flag_waiting_for_trip_end = 1;
            lk->waiting_for_trip_end_count++;
        }
        if (lk->vehicles.front() == this){
            end_trip();
        }
    } else {
        // request link transfer (RUN-path route choice uses this link's RNG stream; the
        // arrival is staged in this link's buffer, aggregated id-ordered in transfer)
        route_next_link_choice(lk->end_node->out_links, w->link_rngs[lk->id]);
        lk->arrived_vehicles.push_back(this);
    }
}

inline void Vehicle::update_run_body(World *w, Link *lk, double lk_len, double dt){
    // drive within the link
    if (x == 0.0){
        route_choice_flag_on_link = 0;
    }

    v = (x_next - x) / dt;
    x_old = x;
    x = x_next;

    distance_traveled += x - x_old;

    // at the end of the link
    if (std::fabs(x - lk_len) < 1e-9){
        handle_link_end(w, lk);
    }
}

/**
 * @brief Update the vehicle's state and position (HOME/WAIT/RUN/END state machine).
 *
 * Mirrors uxsim.py Vehicle.update. record_log runs first for every state; the RUN branch then
 * applies the already-computed x_next, and handles trip end / link transfer at the link end.
 * snap_leader (the pre-pass queue-position leader) is forwarded to log_data so the RUN-state
 * leader-spacing reproduces the original id-ordered read even though the RUN pass is per-link.
 */
inline void Vehicle::update(World *w, Vehicle *snap_leader){
    log_data(w, snap_leader);

    if (state == vsHOME){
        // depart when the current time reaches the departure time
        if ((double)w->timestep * w->delta_t >= departure_time){
            state = vsWAIT;
            orig->generation_queue.push_back(this);
        }
    } else if (state == vsWAIT){
        // wait in the vertical queue at the origin node (route pref update is World-level in C++)
    } else if (state == vsRUN){
        update_run_body(w, link, link->length, w->delta_t);
    }
    // vsEND / vsABORT: nothing
}

/**
 * @brief End the vehicle's trip.
 */
void Vehicle::end_trip(){
    state = vsEND;
    // Per-link completed-trip counter (end_trip runs in this link's exclusive context).
    w->link_trips_completed[link->id] += 1.0;
    link->departure_curve[w->timestep] += w->delta_n;

    // Record traveltime_real event (lazily materialized on read, matching Python's traveltime_actual slice update)
    {
        double current_tt = ((double)w->timestep + 1.0) * w->delta_t - arrival_time_link;
        int start_idx = (int)(arrival_time_link / w->delta_t);
        if (start_idx < 0) start_idx = 0;
        link->traveltime_real_events.emplace_back(start_idx, current_tt);
    }

    record_travel_time(link, (double)w->timestep * w->delta_t);

    arrival_time = (double)w->timestep * w->delta_t;
    travel_time = arrival_time - departure_time;

    // Structural parity with Python's VEHICLES_RUNNING.pop / VEHICLES_LIVING.pop.
    w->vehicles_running[id] = nullptr;
    w->vehicles_living[id] = nullptr;

    link->vehicles.pop_front();

    if (follower){
        follower->leader = nullptr;
    }
    if (flag_waiting_for_trip_end){
        link->waiting_for_trip_end_count--;
        flag_waiting_for_trip_end = 0;
    }
    link = nullptr;
    x = 0.0;

    if (flag_trip_aborted){
        state = vsABORT;
        arrival_time = -1.0;
        travel_time = -1.0;
    }

    // Final log entry (END/ABORT tail; non-RUN state logs -1s, so no leader spacing needed)
    log_data(w, nullptr);
}

/**
 * @brief Choose the next link based on route choice principle.
 * 
 * @param linkset Available links to choose from.
 */
void Vehicle::route_next_link_choice(const vector<Link*>& linkset, std::mt19937 &rng){
    if (linkset.empty()){
        route_next_link = nullptr;
        route_choice_flag_on_link = 1;
        return;
    }

    // specified_route: force next link from the route plan.
    // Inconsistencies raise the same exceptions as Python: IndexError (out_of_range) when the route is exhausted, ValueError (invalid_argument) when the forced link is not an outgoing link.
    if (!specified_route.empty()){
        int traveled = _traveled_link_count;
        if (traveled >= (int)specified_route.size()){
            throw std::out_of_range("Vehicle " + name + ": specified route has no more links (index " + std::to_string(traveled) + " out of range for route of length " + std::to_string(specified_route.size()) + ")");
        }
        Link *forced = specified_route[traveled];
        if (!contains(linkset, forced)){
            throw std::invalid_argument("Vehicle " + name + ": specified route is inconsistent; link " + forced->name + " is not an outgoing link of the current node");
        }
        route_next_link = forced;
        route_choice_flag_on_link = 1;
        return;
    }

    // Filter by links_preferred (intersection with linkset)
    const vector<Link*> *current = &linkset;
    if (!links_preferred.empty()){
        auto &filtered = tls_route_filtered;
        filtered.clear();
        for (auto ln : *current){
            if (contains(links_preferred, ln)){
                filtered.push_back(ln);
            }
        }
        if (!filtered.empty()){
            tls_route_outlinks.swap(filtered);
            current = &tls_route_outlinks;
        }
    }

    // Filter out links_avoid (subtraction from linkset).
    // As in Python, the subtraction applies whenever any outlink is avoided, even if the result becomes empty; an empty result raises ValueError.
    if (!links_avoid.empty()){
        auto &filtered = tls_route_filtered;
        filtered.clear();
        for (auto ln : *current){
            if (!contains(links_avoid, ln)){
                filtered.push_back(ln);
            }
        }
        if (filtered.size() != current->size()){
            tls_route_outlinks.swap(filtered);
            current = &tls_route_outlinks;
        }
        if (current->empty()){
            throw std::invalid_argument("Vehicle " + name + ": links_avoid excludes all outgoing links of the current node");
        }
    }

    // No nodes have been visited before the vehicle enters its first link.
    if (w->no_cyclic_routing && _traveled_link_count > 0){
        auto &filtered = tls_route_filtered;
        filtered.clear();
        for (auto ln : *current){
            auto end_node_id = ln->end_node->id;
            if (static_cast<size_t>(end_node_id) >= _traveled_nodes.size() || !_traveled_nodes[end_node_id]){
                filtered.push_back(ln);
            }
        }
        if (!filtered.empty()){
            current = &filtered;
        }
    }

    const vector<Link*> &outlinks = *current;
    if (outlinks.empty()){
        route_next_link = nullptr;
        route_choice_flag_on_link = 1;
        return;
    }

    // Preference weights (O(1) vector access by link id)
    const double *pref = w->route_preference[dest->id].data();

    if (w->hard_deterministic_mode){
        // Pick link with highest preference
        int best_idx = 0;
        for (size_t i = 1; i < outlinks.size(); i++){
            if (pref[outlinks[i]->id] > pref[outlinks[best_idx]->id]){
                best_idx = i;
            }
        }
        route_next_link = outlinks[best_idx];
    } else {
        route_next_link = random_choice<Link>(
            outlinks,
            [&](size_t i){ return pref[outlinks[i]->id]; },
            rng);
    }
    route_choice_flag_on_link = 1;
}

void Vehicle::enforce_route(vector<Link*> route){
    specified_route = route;
    // For backward compatibility, also set links_preferred
    links_preferred = route;
}

/**
 * @brief Record travel time for the link.
 *
 * @param link The link to record travel time for.
 * @param t The current time.
 */
void Vehicle::record_travel_time(Link *link, double t){
    if (link != nullptr){
        link->traveltime_t.push_back(t);
        link->traveltime_tt.push_back(t - arrival_time_link);
    }
    arrival_time_link = t;
}

// WAIT entries contain only placeholders, so count the whole interval before the first RUN entry.
inline void Vehicle::log_wait_until(int end_ts){
    int count = end_ts - log_wait_start;
    log_wait_count += count;
    log_size += count;
    if (count > 0) log_last_ts = end_ts - 1;
    log_wait_start = -1;
}

/**
 * @brief Append one entry to the vehicle log.
 * Only RUN entries are stored in the chunked log_run buffer; HOME/WAIT/END/ABORT entries are all -1 and reconstructed from the scalar counters.
 */
inline void Vehicle::log_append(Vehicle *snap_leader){
    if (log_size == 0) log_first_ts = (int)w->timestep;
    log_last_ts = (int)w->timestep;
    if (state == vsRUN){
        if (log_run_start < 0) log_run_start = (int)log_size;
        // Leader spacing reproduces the original id-ordered read even though the RUN pass is
        // per-link front-to-back. snap_leader is the pre-pass queue-position leader: a lower-id
        // leader was updated before self, so self saw its post-move x (or, if it end_trip()'d,
        // no leader -> -1); a higher-id leader had not yet moved when self logged in id order,
        // so self saw its pre-move x (x_old). (Python's record_log reads s.leader.x - s.x.)
        double spacing = -1.0;
        if (snap_leader != nullptr){
            if (snap_leader->id < id){
                if (snap_leader->state != vsEND && snap_leader->state != vsABORT){
                    spacing = snap_leader->x - x;
                }
            } else {
                spacing = snap_leader->x_old - x;
            }
        }
        int lid = link ? link->id : -1;
        if (lid >= 0 && lid != log_last_link_id){
            log_link_transitions.emplace_back((int)log_size, lid);
            log_last_link_id = lid;
        }
        log_run.push_back({x, v, spacing, lid, lane});
    } else if (state == vsWAIT){
        log_wait_count++;
    } else if (state == vsEND || state == vsABORT){
        log_end_count++;
    }
    log_size++;
}

/**
 * @brief Count the statistic sample of this step and append to the vehicle log when logging is on.
 */
inline void Vehicle::log_data(World *w, Vehicle *snap_leader){
    // Accumulate stats for print_simple_results (regardless of log mode).
    // A waiting vehicle counts as a zero-speed sample for the average speed statistic, as in Python's record_log.
    if (state == vsRUN){
        // RUN samples accumulate on the current link's partial sums.
        if (link){
            link->ave_v_sum += v;
            link->ave_vratio_sum += v / link->vmax;
            link->stat_count += 1.0;
        }
    } else if (state == vsWAIT){
        // WAIT samples accumulate on the origin node (where the vehicle queues).
        w->node_stat_count[orig->id] += 1.0;
    }

    if (w->vehicle_log_mode) log_append(snap_leader);
}

/**
 * @brief Reconstruct log_t entry i.
 * Bit-identical to the eager version: entries run one-per-timestep from log_first_ts, except the final END/ABORT tail (recorded by end_trip()) which, on the update() path, duplicates the timestep of the immediately preceding RUN entry (log_last_ts).
 * Uses the same (double)ts * delta_t expression as the eager push.
 */
double Vehicle::log_t_at(size_t i) const {
    size_t tail = log_size - (size_t)log_end_count;
    long long ts = (i < tail) ? (long long)log_first_ts + (long long)i
                              : (long long)log_last_ts;
    return (double)ts * w->delta_t;
}

/**
 * @brief Reconstruct log_state entry i.
 * Log structure is always: HOME x1, WAIT x log_wait_count, RUN x r, [END|ABORT] x log_end_count.
 */
int Vehicle::log_state_at(size_t i) const {
    if (log_end_count > 0 && i >= log_size - (size_t)log_end_count) return state;
    if (i == 0) return vsHOME;
    if (i < (size_t)(1 + log_wait_count)) return vsWAIT;
    return vsRUN;
}

/**
 * @brief Return departure_time in seconds.
 * Note: In C++, departure_time is already stored in seconds.
 */
double Vehicle::departure_time_in_second() const {
    return departure_time;
}





// -----------------------------------------------------------------------
// MARK: World
// -----------------------------------------------------------------------

/**
 * @brief Create a World (simulation environment).
 * 
 * @param world_name The name of the world.
 * @param t_max The simulation duration.
 * @param delta_n The platoon size.
 * @param tau The reaction time.
 * @param duo_update_time The time interval for route choice update.
 * @param duo_update_weight The update weight for route choice.
 * @param route_choice_uncertainty The noise in route choice.
 * @param print_mode Whether print the simulation progress or not.
 * @param random_seed The random seed.
 * @param vehicle_log_mode Whether save vehicle data or not.
 */
World::World(
    const string &world_name,
    double t_max,
    double delta_n,
    double tau,
    double duo_update_time,
    double duo_update_weight,
    double route_choice_uncertainty,
    int print_mode,
    long long random_seed,
    bool vehicle_log_mode,
    bool hard_deterministic_mode,
    bool route_choice_update_gradual,
    bool no_cyclic_routing)
    : timestamp(std::chrono::high_resolution_clock::now().time_since_epoch().count()),
      name(world_name),
      t_max(t_max),
      delta_n(delta_n),
      tau(tau),
      duo_update_time(duo_update_time),
      duo_update_weight(duo_update_weight),
      print_mode(print_mode),
      hard_deterministic_mode(hard_deterministic_mode),
      route_choice_update_gradual(route_choice_update_gradual),
      no_cyclic_routing(no_cyclic_routing),
      delta_t(tau * delta_n),
      total_timesteps((int)(t_max / (tau * delta_n))),
      timestep_for_route_update((int)(duo_update_time / (tau * delta_n))),
      time(0),
      node_id(0),
      link_id(0),
      vehicle_id(0),
      timestep(0),
      route_choice_uncertainty(route_choice_uncertainty),
      random_seed(random_seed),
      vehicle_log_reserve_size(0),
      vehicle_log_mode(vehicle_log_mode),
      ave_v(0.0),
      ave_vratio(0.0),
      trips_total(0.0),
      trips_completed(0.0),
      flag_initialized(false),
      writer(&std::cout){
    // The route update interval has a minimum of 1 timestep, like Python's DELTAT_ROUTE.
    // Without the clamp, duo_update_time < delta_t would yield 0 and disable route updates entirely.
    if (timestep_for_route_update == 0){
        timestep_for_route_update = 1;
    }
    show_progress = 1;
    show_progress_deltat_timestep = (size_t)(600.0 / delta_t);  // Python World default: show_progress_deltat=600
    sim_start_time = std::chrono::steady_clock::now();
}

World::~World(){
    // Reset writer to avoid calling into Python stdout during destruction
    writer = &std::cout;
    for (auto veh : vehicles) {
        if (!veh->pooled) delete veh;
    }
    vehicle_pool.destroy_all();
    for (auto ln : links) delete ln;
    for (auto nd : nodes) delete nd;
    vehicles.clear();
    links.clear();
    nodes.clear();
    nodes_map.clear();
    links_map.clear();
    vehicles_map.clear();
    vehicles_living.clear();
    vehicles_running.clear();
}

void World::set_t_max(double new_t_max){
    t_max = new_t_max;
    total_timesteps = (size_t)(t_max / delta_t);
    for (auto ln : links){
        ln->arrival_curve.resize(total_timesteps, 0.0);
        ln->departure_curve.resize(total_timesteps, 0.0);
        ln->traveltime_real.resize(total_timesteps, ln->length / ln->vmax);
        ln->traveltime_instant.resize(total_timesteps, 0.0);
    }
}

void World::initialize_adj_matrix(){
    if (flag_initialized==false){
        if (adjust_node_capacity){
            for (auto nd : nodes){
                nd->adjust_node_capacity();
            }
        }
        // Rows are allocated for destination nodes only, by update_route_dests.
        route_preference.assign(nodes.size(), vector<double>());
        route_pref_active.assign(nodes.size(), 0);
        flag_initialized = true;
    }
}

void World::update_adj_time_matrix(){
    double noise = route_choice_uncertainty;
    // Reset the arcs (running-average state).
    // Matches Python's route_search_all, which rebuilds adj_mat_time from a zero matrix each call.
    ensure_route_arcs();
    arc_time.assign(rsa_targets.size(), 0.0);
    arc_link_count.assign(rsa_targets.size(), 0);
    for (auto ln : links){
        int a = link_arc[ln->id];
        double tt = ln->traveltime_instant[timestep];
        if (tt <= 0.0){
            tt = ln->length / ln->vmax;
        }
        // Use dynamic toll timeseries if available, otherwise fall back to static penalty
        double penalty = ln->route_choice_penalty;
        if (!ln->toll_timeseries.empty() && timestep < (int)ln->toll_timeseries.size()){
            penalty = ln->toll_timeseries[timestep];
        }
        double new_link_tt;
        if (hard_deterministic_mode){
            new_link_tt = tt + penalty;
        } else {
            double noise_factor = random_range_float64(1.0, 1.0 + noise, link_rngs[ln->id]);
            new_link_tt = tt * noise_factor + penalty;
        }
        // If there are multiple links between the same nodes, average the travel time
        double n = (double)arc_link_count[a];
        arc_time[a] = arc_time[a] * n / (n + 1.0) + new_link_tt / (n + 1.0);
        arc_link_count[a] += 1;
        // If the inflow is prohibited, travel time is assumed to be infinite
        if (ln->capacity_in == 0.0){
            arc_time[a] = std::numeric_limits<double>::infinity();
        }
    }
}

/**
 * @brief Build the route graph arcs (one per node pair joined by links) and the per-link lookups, unless the network is unchanged since the last call.
 */
void World::ensure_route_arcs(){
    int nsize = (int)nodes.size();
    int nlinks = (int)links.size();
    if (rsa_cached_nnodes == nsize && rsa_cached_nlinks == nlinks && (int)link_arc.size() == nlinks) return;
    rsa_target_start.resize(nsize + 1);
    rsa_targets.clear();
    rsa_targets.reserve(nlinks);
    vector<int> tmp;
    for (int i = 0; i < nsize; i++) {
        rsa_target_start[i] = rsa_targets.size();
        tmp.clear();
        for (Link *ln : nodes[i]->out_links) {
            tmp.push_back(ln->end_node->id);
        }
        if (tmp.size() > 1) {
            std::sort(tmp.begin(), tmp.end());
            tmp.erase(std::unique(tmp.begin(), tmp.end()), tmp.end());
        }
        for (int j : tmp) rsa_targets.push_back(j);
    }
    rsa_target_start[nsize] = rsa_targets.size();
    rsa_cached_nnodes = nsize;
    rsa_cached_nlinks = nlinks;
    route_hierarchy.rank.clear();
    route_hierarchy_dests = 0;

    link_arc.resize(nlinks);
    duo_link_start_ids.resize(nlinks);
    duo_link_end_ids.resize(nlinks);
    for (int l = 0; l < nlinks; l++){
        int i = links[l]->start_node->id;
        int j = links[l]->end_node->id;
        auto first = rsa_targets.begin() + (ptrdiff_t)rsa_target_start[i];
        auto last = rsa_targets.begin() + (ptrdiff_t)rsa_target_start[i + 1];
        link_arc[l] = (int)(std::lower_bound(first, last, j) - rsa_targets.begin());
        duo_link_start_ids[l] = i;
        duo_link_end_ids[l] = j;
    }
}

/**
 * @brief Store the arc times of the current route update as a reversed route graph.
 */
void World::build_route_graph(){
    int nsize = (int)nodes.size();
    const size_t *tstart = rsa_target_start.data();
    const int *targets = rsa_targets.data();
    RouteGraph g;
    g.ts = (int)timestep;
    g.in_start.assign(nsize + 1, 0);
    for (int i = 0; i < nsize; i++){
        for (size_t k = tstart[i]; k < tstart[i + 1]; k++){
            if (arc_time[k] > 0.0) g.in_start[targets[k] + 1]++;
        }
    }
    for (int u = 0; u < nsize; u++) g.in_start[u + 1] += g.in_start[u];
    g.in_arcs.resize(g.in_start[nsize]);
    vector<size_t> fill(g.in_start.begin(), g.in_start.end() - 1);
    for (int i = 0; i < nsize; i++){
        for (size_t k = tstart[i]; k < tstart[i + 1]; k++){
            if (arc_time[k] > 0.0) g.in_arcs[fill[targets[k]]++] = {arc_time[k], i};
        }
    }
    route_graphs.push_back(std::move(g));
}

int World::resolve_num_threads() const {
#ifdef _OPENMP
    if (num_threads == -1) return omp_get_max_threads();
    return num_threads;
#else
    return 1;
#endif
}

// Queue entry of the route search, ordered by (distance, node id).
struct RouteQueueEntry {
    double d;
    int node;
};

static inline bool route_queue_less(const RouteQueueEntry &a, const RouteQueueEntry &b){
    return a.d < b.d || (a.d == b.d && a.node < b.node);
}

// Comparator of the heap functions, which build a max-heap, so that the heap pops the smallest entry.
struct RouteQueueLater {
    bool operator()(const RouteQueueEntry &a, const RouteQueueEntry &b) const {
        return route_queue_less(b, a);
    }
};

void World::route_search_all_prepare(const vector<vector<double>> &adj, double &infty, bool link_only) {
    int nsize = (int)adj.size();
    if (std::fabs(infty) < 1e-9) {
        infty = std::numeric_limits<double>::infinity();
    }

    // Build the flat adjacency into reused scratch buffers.
    rsa_arc_start.resize(nsize + 1);
    rsa_arcs.clear();
    if (link_only && nsize == (int)nodes.size()) {
        ensure_route_arcs();
        const size_t *tstart = rsa_target_start.data();
        const int *targets = rsa_targets.data();
        for (int i = 0; i < nsize; i++) {
            rsa_arc_start[i] = rsa_arcs.size();
            const double *adji = adj[i].data();
            for (size_t k = tstart[i]; k < tstart[i + 1]; k++) {
                int j = targets[k];
                double w = adji[j];
                if (w > 0.0) {
                    rsa_arcs.push_back({w, j});
                }
            }
        }
    } else {
        // General path: the `adj[i][j] > 0.0` edge filter runs on every cell, so positive cells that are not links act as edges.
        for (int i = 0; i < nsize; i++) {
            rsa_arc_start[i] = rsa_arcs.size();
            const auto &adji = adj[i];
            for (int j = 0; j < nsize; j++) {
                if (adji[j] > 0.0) {
                    rsa_arcs.push_back({adji[j], j});
                }
            }
        }
    }
    rsa_arc_start[nsize] = rsa_arcs.size();

    // Only size the outer vectors here; each row is allocated/initialized in parallel inside route_search_all_parallel_work.
    rsa_dist.resize(nsize);
    rsa_next.resize(nsize);
}

/**
 * @brief Dijkstra from start over CSR arcs (the arcs of node i are arcs[arc_start[i] .. arc_start[i+1])).
 *
 * dstart and nhstart must hold infty and -1 for every node, and q needs room for the number of arcs plus 2 entries.
 * Forward (kReverse = false): nhstart[v] is the first node after start on the path start -> v.
 * Reverse (kReverse = true, on the arcs of a reversed graph): nhstart[v] is the node after v on the path v -> start.
 * nhstart[start] is start in both.
 */
template <bool kReverse>
static void route_dijkstra(int start, const size_t *arc_start, const World::RouteArc *arcs, double infty, RouteQueueEntry *q, double *dstart, int *nhstart) {
    const double neg_inf = -std::numeric_limits<double>::infinity();
    dstart[start] = 0.0;
    nhstart[start] = start;

    // q[head..tail) holds the live entries in ascending (distance, node id) order, which is also a valid binary min-heap.
    // q[head - 1] always holds the sentinel {-inf, -1} during the sorted phase, removing the `i > head` check from insertion.
    size_t head = 1;
    size_t tail = 1;
    q[0] = {neg_inf, -1};
    long long shift_credit = 1024;

    // Pre-expand the source node so the main loops never branch on (current == start).
    for (size_t e = arc_start[start]; e < arc_start[start + 1]; e++) {
        int next = arcs[e].to;
        double new_dist = arcs[e].weight;
        if (new_dist < dstart[next]) {
            dstart[next] = new_dist;
            nhstart[next] = kReverse ? start : next;
            RouteQueueEntry entry{new_dist, next};
            size_t i = tail++;
            while (route_queue_less(entry, q[i - 1])) {
                q[i] = q[i - 1];
                i--;
            }
            q[i] = entry;
            shift_credit += 32 - (long long)(tail - 1 - i);
        }
    }

    // Phase 1: sorted array queue (optimal for road networks where pushes arrive nearly sorted).
    while (head < tail && shift_credit >= 0) {
        RouteQueueEntry top = q[head];
        q[head] = {neg_inf, -1};
        head++;
        int current = top.node;
        double dcur = top.d;
        int hop = kReverse ? current : nhstart[current];

        for (size_t e = arc_start[current]; e < arc_start[current + 1]; e++) {
            int next = arcs[e].to;
            double new_dist = dcur + arcs[e].weight;
            double old_dist = dstart[next];
            if (new_dist < old_dist) {
                dstart[next] = new_dist;
                nhstart[next] = hop;
                RouteQueueEntry entry{new_dist, next};
                size_t i;
                if (old_dist == infty) {
                    i = tail++;
                } else {
                    i = tail - 1;
                    while (q[i].node != next) i--;
                }
                while (route_queue_less(entry, q[i - 1])) {
                    q[i] = q[i - 1];
                    i--;
                }
                q[i] = entry;
                shift_credit += 32 - (long long)(tail - 1 - i);
                if (shift_credit < 0) {
                    // q[head..tail) is sorted ascending, hence already a valid min-heap; finish remaining arcs of `current` in heap mode.
                    for (e++; e < arc_start[current + 1]; e++) {
                        int next2 = arcs[e].to;
                        double new_dist2 = dcur + arcs[e].weight;
                        if (new_dist2 < dstart[next2]) {
                            dstart[next2] = new_dist2;
                            nhstart[next2] = hop;
                            q[tail++] = {new_dist2, next2};
                            std::push_heap(q + head, q + tail, RouteQueueLater());
                        }
                    }
                    break;
                }
            }
        }
    }

    // Phase 2: binary min-heap fallback when shift budget is exhausted.
    while (head < tail) {
        std::pop_heap(q + head, q + tail, RouteQueueLater());
        RouteQueueEntry top = q[--tail];
        int current = top.node;
        double dcur = top.d;
        if (dcur > dstart[current]) continue;
        int hop = kReverse ? current : nhstart[current];

        for (size_t e = arc_start[current]; e < arc_start[current + 1]; e++) {
            int next = arcs[e].to;
            double new_dist = dcur + arcs[e].weight;
            if (new_dist < dstart[next]) {
                dstart[next] = new_dist;
                nhstart[next] = hop;
                q[tail++] = {new_dist, next};
                std::push_heap(q + head, q + tail, RouteQueueLater());
            }
        }
    }
}

void World::route_search_all_parallel_work(int nsize, double infty) {
    const size_t *arc_start = rsa_arc_start.data();
    const RouteArc *arcs = rsa_arcs.data();
    // Every arc pushes at most once plus one sentinel slot at index 0.
    vector<RouteQueueEntry> queue(rsa_arcs.size() + 2);
    #pragma omp for schedule(static)
    for (int start = 0; start < nsize; start++) {
        rsa_dist[start].assign(nsize, infty);
        rsa_next[start].assign(nsize, -1);
        route_dijkstra<false>(start, arc_start, arcs, infty, queue.data(), rsa_dist[start].data(), rsa_next[start].data());
    }
}

void World::route_search_all(const vector<vector<double>> &adj, double infty) {
    int nsize = (int)adj.size();
    route_search_all_prepare(adj, infty, false);
    int nth = resolve_num_threads();
    #pragma omp parallel if(nth > 1) num_threads(nth)
    {
        route_search_all_parallel_work(nsize, infty);
    }
}

// Thread-local scratch of route_search_to, which runs in parallel over destinations.
static thread_local vector<double> tls_route_dist;
static thread_local vector<int> tls_route_next;
static thread_local vector<RouteQueueEntry> tls_route_queue;

/**
 * @brief Dijkstra toward one destination on a reversed route graph, as Python's route_search_all runs it on the transposed matrix.
 *
 * dist[v] is the shortest travel time from v to dest and next[v] the node after v on that path (dest for dest itself, -1 when dest is unreachable from v).
 */
static void route_search_to(const World::RouteGraph &g, int dest, vector<double> &dist, vector<int> &next, vector<RouteQueueEntry> &queue){
    const double infty = std::numeric_limits<double>::infinity();
    const size_t n = g.in_start.size() - 1;
    dist.assign(n, infty);
    next.assign(n, -1);
    // Every arc pushes at most once plus one sentinel slot at index 0.
    if (queue.size() < g.in_arcs.size() + 2) queue.resize(g.in_arcs.size() + 2);
    route_dijkstra<true>(dest, g.in_start.data(), g.in_arcs.data(), infty, queue.data(), dist.data(), next.data());
}

/**
 * @brief Collect the links on the shortest-path tree toward dest: link (i, j) is on it when j is the next node after i.
 */
static void on_path_links_to(const World::RouteGraph &g, int dest, const vector<int> &l_start, const vector<int> &l_end, vector<int> &out){
    route_search_to(g, dest, tls_route_dist, tls_route_next, tls_route_queue);
    const int *next = tls_route_next.data();
    out.clear();
    for (size_t lid = 0; lid < l_start.size(); lid++){
        if (next[l_start[lid]] == l_end[lid]) out.push_back((int)lid);
    }
}

/**
 * @brief Rank the nodes by minimum degree elimination and list the arcs and triangles of the hierarchy.
 *
 * Returns false, leaving no hierarchy, when it would need more than max_triangles.
 */
bool RouteHierarchy::build(const vector<size_t> &target_start, const vector<int> &targets, size_t max_triangles){
    const int n = (int)target_start.size() - 1;
    *this = RouteHierarchy();
    vector<std::set<int>> neighbors(n);
    for (int i = 0; i < n; i++){
        for (size_t k = target_start[i]; k < target_start[i + 1]; k++){
            if (targets[k] == i) continue;
            neighbors[i].insert(targets[k]);
            neighbors[targets[k]].insert(i);
        }
    }
    std::set<pair<size_t, int>> queue;
    for (int i = 0; i < n; i++) queue.insert({neighbors[i].size(), i});
    vector<int> order, node_rank(n);
    size_t n_triangles = 0;
    while (!queue.empty()){
        const int v = queue.begin()->second;
        queue.erase(queue.begin());
        node_rank[v] = (int)order.size();
        order.push_back(v);
        const auto &nb = neighbors[v];  // the neighbors with a higher rank
        n_triangles += nb.size() * (nb.size() - 1) / 2;
        if (n_triangles > max_triangles) return false;
        for (int a : nb){
            queue.erase({neighbors[a].size(), a});
            neighbors[a].erase(v);
            for (int b : nb) if (b != a) neighbors[a].insert(b);
            queue.insert({neighbors[a].size(), a});
        }
    }

    start.push_back(0);
    for (int v : order){
        for (int a : neighbors[v]) head.push_back(node_rank[a]);
        std::sort(head.begin() + start.back(), head.end());
        start.push_back((int)head.size());
    }
    auto arc = [&](int low, int high){
        return (int)(std::lower_bound(head.begin() + start[low], head.begin() + start[low + 1], high) - head.begin());
    };
    for (int i = 0; i < n; i++){
        for (size_t k = target_start[i]; k < target_start[i + 1]; k++){
            const int a = node_rank[i], b = node_rank[targets[k]];
            arc_of.push_back(a == b ? -1 : arc(std::min(a, b), std::max(a, b)));
        }
    }
    triangles.reserve(n_triangles);
    for (int r = 0; r < n; r++){
        for (int i = start[r]; i < start[r + 1]; i++){
            for (int j = i + 1; j < start[r + 1]; j++) triangles.push_back({i, j, arc(head[i], head[j])});
        }
    }
    up.resize(head.size());
    down.resize(head.size());
    rank = std::move(node_rank);
    return true;
}

void RouteHierarchy::set_times(const vector<size_t> &target_start, const vector<int> &targets, const vector<double> &time){
    const double infty = std::numeric_limits<double>::infinity();
    std::fill(up.begin(), up.end(), infty);
    std::fill(down.begin(), down.end(), infty);
    for (size_t i = 0; i < rank.size(); i++){
        for (size_t k = target_start[i]; k < target_start[i + 1]; k++){
            if (arc_of[k] < 0 || !(time[k] > 0.0)) continue;
            (rank[i] < rank[targets[k]] ? up : down)[arc_of[k]] = time[k];
        }
    }
    for (const auto &t : triangles){
        up[t.top] = std::min(up[t.top], down[t.down] + up[t.up]);
        down[t.top] = std::min(down[t.top], down[t.up] + up[t.down]);
    }
}

/**
 * @brief Travel time from every node to at most DESTS destinations: dist[r * DESTS + d] from the node with rank r to dests[d].
 */
void RouteHierarchy::times_to(const int *dests, int n_dests, vector<double> &dist) const {
    const int n = (int)rank.size();
    dist.assign((size_t)n * DESTS, std::numeric_limits<double>::infinity());
    int first = n;
    for (int d = 0; d < n_dests; d++){
        dist[(size_t)rank[dests[d]] * DESTS + d] = 0.0;
        first = std::min(first, rank[dests[d]]);
    }
    auto relax = [](double *to, const double *from, double time){
        for (int d = 0; d < DESTS; d++){
            const double t = from[d] + time;
            to[d] = t < to[d] ? t : to[d];
        }
    };
    for (int r = first; r < n; r++){
        for (int a = start[r]; a < start[r + 1]; a++) relax(&dist[(size_t)head[a] * DESTS], &dist[(size_t)r * DESTS], down[a]);
    }
    for (int r = n - 1; r >= 0; r--){
        for (int a = start[r]; a < start[r + 1]; a++) relax(&dist[(size_t)r * DESTS], &dist[(size_t)head[a] * DESTS], up[a]);
    }
}

/**
 * @brief Collect duo_on_path_links of at most RouteHierarchy::DESTS destinations with the hierarchy: every node takes the arc that gives the shortest travel time.
 *
 * The result equals that of on_path_links_to. A destination for which rounding could decide between two arcs is left to that function, so ties are broken in one way only.
 */
void World::route_search_dest_block(const int *dests, int n_dests){
    constexpr int D = RouteHierarchy::DESTS;
    const double infty = std::numeric_limits<double>::infinity();
    const int n = (int)nodes.size();
    vector<double> &dist = tls_route_dist;
    vector<int> &next = tls_route_next;
    route_hierarchy.times_to(dests, n_dests, dist);
    next.assign((size_t)n * D, -1);
    bool tie[D] = {};
    for (int i = 0; i < n; i++){
        double best[D], second[D];
        std::fill_n(best, D, infty);
        std::fill_n(second, D, infty);
        int *to = &next[(size_t)i * D];
        for (size_t k = rsa_target_start[i]; k < rsa_target_start[i + 1]; k++){
            if (!(arc_time[k] > 0.0)) continue;
            const int j = rsa_targets[k];
            const double time = arc_time[k];
            const double *rest = &dist[(size_t)route_hierarchy.rank[j] * D];
            for (int d = 0; d < D; d++){
                const double t = time + rest[d];
                const bool better = t < best[d];
                second[d] = better ? best[d] : (t < second[d] ? t : second[d]);
                best[d] = better ? t : best[d];
                to[d] = better ? j : to[d];
            }
        }
        // The margin is far above the rounding error of a path. The test is false when `second` is infinite.
        for (int d = 0; d < D; d++) tie[d] |= second[d] - best[d] <= 1e-10 * best[d];
    }
    for (int d = 0; d < n_dests; d++){
        if (tie[d]) continue;
        next[(size_t)dests[d] * D + d] = dests[d];
        vector<int> &out = duo_on_path_links[dests[d]];
        out.clear();
        for (size_t lid = 0; lid < links.size(); lid++){
            if (next[(size_t)duo_link_start_ids[lid] * D + d] == duo_link_end_ids[lid]) out.push_back((int)lid);
        }
    }
    // Last, because on_path_links_to overwrites the scratch.
    for (int d = 0; d < n_dests; d++){
        if (tie[d]) on_path_links_to(route_graphs.back(), dests[d], duo_link_start_ids, duo_link_end_ids, duo_on_path_links[dests[d]]);
    }
}

/**
 * @brief Route search toward every destination on the latest route graph (orphaned omp for: call inside a parallel region or serially).
 */
void World::route_search_dests_parallel_work(){
    const RouteGraph &g = route_graphs.back();
    const int ndests = (int)route_dests.size();
    if (!route_hierarchy.rank.empty()){
        #pragma omp single
        route_hierarchy.set_times(rsa_target_start, rsa_targets, arc_time);
        #pragma omp for schedule(static)
        for (int d = 0; d < ndests; d += RouteHierarchy::DESTS){
            route_search_dest_block(&route_dests[d], std::min(RouteHierarchy::DESTS, ndests - d));
        }
        return;
    }
    #pragma omp for schedule(static)
    for (int d = 0; d < ndests; d++){
        int k = route_dests[d];
        on_path_links_to(g, k, duo_link_start_ids, duo_link_end_ids, duo_on_path_links[k]);
    }
}

/**
 * @brief Apply one DUO preference update to the row of one destination.
 */
static void duo_update_preference_row(double *pref, char &active, const vector<int> &opl, int nlinks, double weight){
    // psum==0.0 iff the row has never been reinforced.
    // Tracked incrementally via the active flag to avoid an O(links) sum here.
    if (!active){
        std::fill_n(pref, nlinks, 0.0);
        for (int lid : opl){
            pref[lid] = 1.0;
        }
        if (!opl.empty()) active = 1;
    } else {
        const double keep = 1.0 - weight;
        for (int lid = 0; lid < nlinks; lid++){
            pref[lid] = keep * pref[lid];
        }
        for (int lid : opl){
            pref[lid] += weight;
        }
        if (!opl.empty()) active = 1;
    }
}

void World::replay_route_preference(int k, vector<double> &pref, char &active, vector<int> &on_path) const {
    const int nlinks = (int)links.size();
    pref.assign(nlinks, 0.0);
    active = 0;
    on_path.clear();
    int graph = -1;
    for (const auto &st : duo_steps){
        if (st.graph != graph){
            graph = st.graph;
            on_path_links_to(route_graphs[graph], k, duo_link_start_ids, duo_link_end_ids, on_path);
        }
        duo_update_preference_row(pref.data(), active, on_path, nlinks, st.weight);
    }
    if (!route_graphs.empty() && graph != (int)route_graphs.size() - 1){
        on_path_links_to(route_graphs.back(), k, duo_link_start_ids, duo_link_end_ids, on_path);
    }
}

/**
 * @brief Register the destinations of all vehicles, giving each new one its preference row.
 * Python can add vehicles or change their destinations between main_loop calls, so every call rescans the vehicles.
 */
void World::update_route_dests(){
    const size_t nsize = nodes.size();
    if (route_preference.size() < nsize) route_preference.resize(nsize);
    route_pref_active.resize(nsize, 0);
    duo_on_path_links.resize(nsize);
    route_dest_flag.resize(nsize, 0);
    ensure_route_arcs();
    bool added = false;
    for (auto veh : vehicles){
        Node *d = veh->dest;
        if (d == nullptr || route_dest_flag[d->id]) continue;
        route_dest_flag[d->id] = 1;
        added = true;
        replay_route_preference(d->id, route_preference[d->id], route_pref_active[d->id], duo_on_path_links[d->id]);
    }
    if (added){
        route_dests.clear();
        for (size_t k = 0; k < nsize; k++){
            if (route_dest_flag[k]) route_dests.push_back((int)k);
        }
    }
    // The hierarchy pays off when it has fewer triangles than the links that Dijkstra scans for all destinations.
    // It does not depend on the destinations, so only a rejected one is tried again, once their number has doubled.
    if (route_hierarchy.rank.empty() && route_dests.size() > 2 * route_hierarchy_dests){
        route_hierarchy_dests = route_dests.size();
        route_hierarchy.build(rsa_target_start, rsa_targets, route_dests.size() * links.size());
    }
}

void World::route_search_all_pairs(const RouteGraph &g, vector<vector<double>> &dist, vector<vector<int>> *next) const {
    const int nsize = (int)g.in_start.size() - 1;
    dist.assign(nsize, vector<double>(nsize));
    if (next) next->assign(nsize, vector<int>(nsize));
    const int nth = resolve_num_threads();
    #pragma omp parallel for schedule(static) if(nth > 1) num_threads(nth)
    for (int k = 0; k < nsize; k++){
        route_search_to(g, k, tls_route_dist, tls_route_next, tls_route_queue);
        for (int s = 0; s < nsize; s++){
            dist[s][k] = tls_route_dist[s];
            if (next) (*next)[s][k] = tls_route_next[s];
        }
    }
}

vector<vector<double>> World::route_preference_all() const {
    const size_t nsize = nodes.size();
    vector<vector<double>> out(nsize);
    vector<int> on_path;
    for (size_t k = 0; k < nsize; k++){
        if (k < route_dest_flag.size() && route_dest_flag[k]){
            out[k] = route_preference[k];
        } else {
            char active = 0;
            replay_route_preference((int)k, out[k], active, on_path);
        }
    }
    return out;
}

vector<vector<double>> World::adj_mat_time_dense() const {
    if (!flag_initialized) return {};
    vector<vector<double>> adj(nodes.size(), vector<double>(nodes.size(), 0.0));
    for (auto ln : links){
        int i = ln->start_node->id;
        int j = ln->end_node->id;
        // Before the first route update, the free-flow time of the last link of the pair, as initialize_adj_matrix set it.
        adj[i][j] = arc_time.empty() ? ln->length / ln->vmax : arc_time[link_arc[ln->id]];
    }
    return adj;
}

vector<vector<int>> World::adj_mat_dense() const {
    if (!flag_initialized) return {};
    vector<vector<int>> adj(nodes.size(), vector<int>(nodes.size(), 0));
    for (auto ln : links){
        adj[ln->start_node->id][ln->end_node->id] = 1;
    }
    return adj;
}

map<pair<int,int>, vector<vector<int>>>
World::enumerate_k_random_routes_cpp(int k, unsigned int seed){
    int nsize = node_id;

    // Build node_pair → link_id lookup (last link wins for multi-link pairs, matching Python)
    vector<vector<int>> node_pair_link(nsize, vector<int>(nsize, -1));
    for (auto ln : links){
        node_pair_link[ln->start_node->id][ln->end_node->id] = ln->id;
    }

    // Flat 2D table of collected unique routes per OD pair (avoids O(log N^2) map lookups in the inner loop)
    vector<vector<vector<int>>> grid_routes((size_t)nsize * (size_t)nsize);
    std::mt19937 local_rng(seed);
    std::uniform_real_distribution<double> rdist(0.0, 100.0);

    int counter = 0;
    int iteration = 0;
    double average_n_routes_old = 0;

    // Weighted adjacency matrix, allocated once and reused.
    // Every iteration overwrites exactly the same (i,j) link cells; non-link cells stay 0.0, so reuse is bit-identical to reallocating a zero-filled matrix each time.
    vector<vector<double>> adj(nsize, vector<double>(nsize, 0.0));
    vector<int> path;
    const int nth = resolve_num_threads();

    while (true){
        // Build weighted adj matrix (free-flow on iter 0, random on subsequent)
        for (auto ln : links){
            int i = ln->start_node->id;
            int j = ln->end_node->id;
            double base_weight = ln->length / ln->vmax;
            if (iteration == 0){
                adj[i][j] = base_weight;
            } else {
                adj[i][j] = base_weight * rdist(local_rng);
            }
        }

        // All-pairs Dijkstra using link-only O(E) adjacency extraction
        double infty = 0.0;
        route_search_all_prepare(adj, infty, true);
        #pragma omp parallel if(nth > 1) num_threads(nth)
        {
            route_search_all_parallel_work(nsize, infty);
        }
        const auto &next_hop = rsa_next;

        // Reconstruct paths and collect unique routes
        int total_routes = 0;
        int total_pairs = 0;
        for (int src = 0; src < nsize; src++){
            const int *nh_src = next_hop[src].data();
            size_t row_off = (size_t)src * (size_t)nsize;
            for (int dst = 0; dst < nsize; dst++){
                if (src == dst) continue;
                if (nh_src[dst] == -1) continue;

                auto &routes = grid_routes[row_off + (size_t)dst];
                total_pairs++;
                total_routes += (int)routes.size();

                if ((int)routes.size() >= k) continue;

                // Reconstruct path as link IDs via next_hop chain
                path.clear();
                int cur = src;
                bool valid = true;
                while (cur != dst){
                    int nxt = next_hop[cur][dst];
                    if (nxt == -1 || nxt == cur){ valid = false; break; }
                    int lid = node_pair_link[cur][nxt];
                    if (lid == -1){ valid = false; break; }
                    path.push_back(lid);
                    cur = nxt;
                }

                if (!valid || path.empty()) continue;

                // Check uniqueness
                bool duplicate = false;
                for (const auto &existing : routes){
                    if (existing == path){ duplicate = true; break; }
                }
                if (!duplicate){
                    routes.push_back(path);
                }
            }
        }

        // Convergence check (matches Python: average routes per OD pair)
        double average_n_routes = total_pairs > 0 ?
            (double)total_routes / (double)total_pairs : 0.0;
        if (average_n_routes == average_n_routes_old){
            counter++;
        } else {
            counter = 0;
            average_n_routes_old = average_n_routes;
        }

        iteration++;
        if (counter > 10) break;
    }

    map<pair<int,int>, vector<vector<int>>> dict_routes;
    for (int src = 0; src < nsize; src++){
        size_t row_off = (size_t)src * (size_t)nsize;
        for (int dst = 0; dst < nsize; dst++){
            auto &routes = grid_routes[row_off + (size_t)dst];
            if (!routes.empty()){
                dict_routes.emplace(std::make_pair(src, dst), std::move(routes));
            }
        }
    }

    return dict_routes;
}

void World::duo_update_preference_parallel_work(double weight){
    const int nlinks = (int)links.size();
    const int ndests = (int)route_dests.size();
    #pragma omp for schedule(static)
    for (int d = 0; d < ndests; d++){
        int k = route_dests[d];
        duo_update_preference_row(route_preference[k].data(), route_pref_active[k], duo_on_path_links[k], nlinks, weight);
    }
}

void World::duo_update_preference(double weight){
    int nth = resolve_num_threads();
    #pragma omp parallel if(nth > 1) num_threads(nth)
    {
        duo_update_preference_parallel_work(weight);
    }
    duo_steps.push_back({(int)route_graphs.size() - 1, weight});
}

/**
 * @brief Update route choice using dynamic user optimum.
 */
void World::route_choice_duo(){
    duo_update_preference(duo_update_weight);
}

void World::route_choice_duo_gradual(){
    // Gradual DUO update: scaled weight applied every timestep
    double weight0 = duo_update_weight * (delta_t / duo_update_time);
    duo_update_preference(weight0);
}

void World::print_scenario_stats(){
    if (print_mode == 1){
        (*writer) << "Scenario statistics:\n";
        (*writer) << "    duration: " << t_max << " s\n";
        (*writer) << "    timesteps: " << total_timesteps << "\n";
        (*writer) << "    nodes: " << nodes.size() << "\n";
        (*writer) << "    links: " << links.size() << "\n";
        (*writer) << "    vehicles: " << (int)vehicles.size() * (int)delta_n << " veh\n";
        (*writer) << "    platoon size: " << delta_n << " veh\n";
        (*writer) << "    platoons: " << vehicles.size() << "\n";
        (*writer) << "    vehicles: " << (double)vehicles.size() * delta_n << " veh\n";
    }
}

// Id-ordered reductions of the per-entity statistic partial sums. Summation is over index
// (== entity id) in ascending order so repeated reads are bit-identical.
double World::ave_v_sum() const {
    double s = 0.0;
    for (auto ln : links) s += ln->ave_v_sum;
    return s;
}
double World::ave_vratio_sum() const {
    double s = 0.0;
    for (auto ln : links) s += ln->ave_vratio_sum;
    return s;
}
double World::stat_sample_count() const {
    double s = 0.0;
    for (auto ln : links) s += ln->stat_count;
    for (size_t i = 0; i < node_stat_count.size(); i++) s += node_stat_count[i];
    return s;
}
double World::trips_completed_count() const {
    double s = 0.0;
    for (size_t i = 0; i < link_trips_completed.size(); i++) s += link_trips_completed[i];
    return s;
}

void World::print_simple_results(){
    // Compute from incrementally accumulated stats (no log scan needed)
    trips_total = (double)vehicles.size() * delta_n;
    trips_completed = trips_completed_count() * delta_n;
    double n_samples = stat_sample_count();
    if (n_samples > 0){
        ave_v = ave_v_sum() / n_samples;
        ave_vratio = ave_vratio_sum() / n_samples;
    }

    (*writer) << "Stats:\n";
    (*writer) << "    Average speed: " << ave_v << "\n";
    (*writer) << "    Average speed ratio: " << ave_vratio << "\n";
    (*writer) << "    Trips completion: "
              << trips_completed << " / " << trips_total << "\n";
}

void World::reset_sim_start_time(){
    sim_start_time = std::chrono::steady_clock::now();
}

// Print one progress line in the same format and semantics as Python's Analyzer.show_simulation_progress
void World::print_progress_line(double t_print){
    double platoon_count = 0;
    double v_sum = 0;
    for (auto ln : links){
        platoon_count += (double)ln->vehicles.size();
        for (auto veh : ln->vehicles){
            v_sum += veh->v;
        }
    }
    double sum_vehs = platoon_count * delta_n;
    double avev = platoon_count > 0 ? v_sum / platoon_count : 0;
    double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - sim_start_time).count();
    char buf[128];
    snprintf(buf, sizeof(buf), "%8.0f s| %8.0f vehs|  %4.1f m/s| %8.2f s", t_print, sum_vehs, avev, elapsed);
    (*writer) << buf << endl;
}

// -----------------------------------------------------------------------
//MARK: mainloop
// -----------------------------------------------------------------------

/**
 * @brief Group the nodes for the Node::transfer stage by a greedy coloring of the undirected node adjacency.
 *
 * Node::transfer touches only its own node, its in/out links and the vehicles on them, so two nodes interact only through a link joining them.
 * Processing the groups one after another is therefore the same as a serial transfer pass in group order, and the nodes inside a group can run in parallel.
 * Python processes the nodes in creation order, which is an arbitrary order as well, so the group order changes results only within that freedom.
 */
void World::build_transfer_color_groups(){
    const int nn = (int)nodes.size();
    vector<int> color(nn, -1);
    vector<int> taken_by;  // taken_by[c] == i: color c is used by a neighbor of node i
    transfer_color_groups.clear();
    for (int i = 0; i < nn; i++){
        Node *nd = nodes[i];
        for (auto lk : nd->in_links){
            int c = color[lk->start_node->id];
            if (c >= 0) taken_by[c] = i;
        }
        for (auto lk : nd->out_links){
            int c = color[lk->end_node->id];
            if (c >= 0) taken_by[c] = i;
        }
        int c = 0;
        while (c < (int)taken_by.size() && taken_by[c] == i) c++;
        if (c == (int)taken_by.size()){
            taken_by.push_back(-1);
            transfer_color_groups.emplace_back();
        }
        color[i] = c;
        transfer_color_groups[c].push_back(nd);
    }
}

/**
 * @brief Main simulation loop.
 * 
 * @param duration_t Duration to run simulation.
 * @param until_t Time to run simulation until.
 */
void World::main_loop(double duration_t=-1, double until_t=-1){
    int start_ts, end_ts;
    start_ts = timestep;

    if (duration_t < 0 && until_t < 0){
        end_ts = total_timesteps;
    } else if (duration_t >= 0 && until_t < 0){
        end_ts = static_cast<size_t>(floor((duration_t+time)/delta_t)) + 1;
    } else if (duration_t < 0 && until_t >= 0){
        end_ts = static_cast<size_t>(floor(until_t/delta_t)) + 1;
    } else {
        throw std::runtime_error("Cannot specify both `duration_t` and `until_t` parameters for `World.main_loop`");
    }

    if (end_ts > total_timesteps){
        end_ts = total_timesteps;
    }
    if (end_ts <= start_ts){
        return;
    }

    // Bring the HOME departure buckets up to date.
    // Until Python writes Vehicle::state, only the HOME pass moves a vehicle out of HOME, so a call keeps the buckets and adds only the vehicles created since the previous call.
    // After such a write, each call rebuilds the buckets from the states at its entry.
    // The first call allocates the buckets, and a call rebuilds them when set_t_max has changed the horizon.
    // ts0 is the smallest timestep with (double)ts0*delta_t >= departure_time, then clamped to the chunk start (past-due vehicles depart on the first step of the chunk).
    if (vehicle_state_overridden || departure_buckets.size() != total_timesteps){
        departure_buckets.assign(total_timesteps, {});
        departures_scanned = 0;
    }
    for (; departures_scanned < vehicles.size(); departures_scanned++){
        Vehicle *veh = vehicles[departures_scanned];
        if (veh->state == vsHOME){
            int ts0 = (int)(veh->departure_time / delta_t);
            while ((double)ts0 * delta_t < veh->departure_time) ts0++;
            if (ts0 < start_ts) ts0 = start_ts;
            if (ts0 < total_timesteps) departure_buckets[ts0].push_back(veh);
        }
    }

    update_route_dests();
    build_transfer_color_groups();

    const int nlinks = (int)links.size();
    const int nnodes = (int)nodes.size();
    const int nthreads = resolve_num_threads();
    const double dt = delta_t;
    const double dn = delta_n;
    const bool log_mode = vehicle_log_mode;
    const bool state_overridden = vehicle_state_overridden;
    const bool batch_wait_logs = log_mode && !state_overridden;

    // Start a new interval at each call because Python can toggle logging between calls.
    if (batch_wait_logs){
        for (auto nd : nodes){
            for (auto veh : nd->generation_queue) veh->log_wait_start = start_ts;
        }
    }

    // Exceptions thrown by route_next_link_choice (specified_route) are captured per stage
    // (smallest entity id wins, for determinism) and rethrown after the parallel region.
    std::exception_ptr gen_exc; int gen_exc_id = INT_MAX;
    std::exception_ptr run_exc; int run_exc_id = INT_MAX;

    // Single parallel region spanning the entire timestep loop eliminates per-step fork/join overhead.
    // When nthreads <= 1, if(nthreads > 1) bypasses OpenMP runtime overhead completely.
    #pragma omp parallel if(nthreads > 1) num_threads(nthreads)
    {
        #pragma omp single
        {
            timestep = (size_t)start_ts;
            time = (double)start_ts * dt;
            // Progress header and initial line at t=0 (same as Python's exec_simulation)
            if (print_mode == 1 && start_ts == 0){
                (*writer) << "      time| # of vehicles| ave speed| computation time" << endl;
                print_progress_line(time);
            }
        }

        for (int ts = start_ts; ts < end_ts; ts++){
            // Link updates (per-link): Link::update_step() touches only its own time-indexed arrays
            // and capacities, so it is entity-exclusive and independent of thread count.
            const bool compute_tt = ((size_t)ts % (size_t)instantaneous_TT_timestep_interval == 0);
            #pragma omp for schedule(static)
            for (int i = 0; i < nlinks; i++){
                links[i]->update_step((size_t)ts, compute_tt, dt, dn);
            }

            // Node generate + signal + capacity (per-node): a node's out_links are its exclusive
            // property (a link has a single start_node), and generate() uses this node's RNG
            // stream; signal/capacity touch only this node.
            #pragma omp for schedule(static)
            for (int i = 0; i < nnodes; i++){
                Node *nd = nodes[i];
                try {
                    nd->generate();
                } catch (...) {
                    #pragma omp critical (aos_exc)
                    { if (nd->id < gen_exc_id){ gen_exc_id = nd->id; gen_exc = std::current_exception(); } }
                }
                nd->signal_update();
                nd->flow_capacity_update();
            }

            // Node transfer, one color group after another (see build_transfer_color_groups). Nodes of
            // one group share no link and use their own RNG streams, so the result equals a serial pass
            // in group order and does not depend on the thread count or the schedule.
            for (const auto &group : transfer_color_groups){
                const int ng = (int)group.size();
                #pragma omp for schedule(static)
                for (int i = 0; i < ng; i++){
                    group[i]->transfer();
                }
            }

            // Fused per-link Car-following + RUN update pass:
            // Both passes are strictly per-link exclusive. Running car_follow_newell over a link's
            // queue immediately before its RUN update keeps the link's vehicles hot in L1/L2 cache
            // and removes a full-network barrier while preserving exact two-pass semantics and
            // bit-identical results. schedule(static) preserves per-thread cache affinity across
            // timesteps; nowait avoids a barrier before the disjoint WAIT pass.
            #pragma omp for schedule(static) nowait
            for (int li = 0; li < nlinks; li++){
                Link *lk = links[li];
                int n = (int)lk->vehicles.size();
                if (n == 0) continue;

                Vehicle **queue = lk->vehicles.begin();
                const double vmax_dt = lk->vmax * dt;
                const double gap_offset = lk->delta_per_lane * dn;
                const double lk_len = lk->length;

                for (int i = 0; i < n; i++){
                    if (i + QUEUE_PREFETCH_AHEAD < n) UXSIM_PREFETCH(queue[i + QUEUE_PREFETCH_AHEAD]);
                    if (log_mode) UXSIM_PREFETCH(&queue[i]->log_run);
                    queue[i]->car_follow_newell_link(vmax_dt, gap_offset, lk_len);
                }

                try {
                    const int lanes = lk->number_of_lanes;
                    if (!state_overridden){
                        const double lk_vmax = lk->vmax;
                        double sum_v = lk->ave_v_sum;
                        double sum_vr = lk->ave_vratio_sum;
                        if (log_mode){
                            for (int i = 0; i < n; i++){
                                if (i + QUEUE_PREFETCH_AHEAD < n) UXSIM_PREFETCH(queue[i + QUEUE_PREFETCH_AHEAD]);
                                Vehicle *veh = queue[i];
                                Vehicle *snap_leader = (i - lanes >= 0) ? queue[i - lanes] : nullptr;
                                sum_v += veh->v;
                                sum_vr += veh->v / lk_vmax;
                                veh->log_append(snap_leader);
                                veh->update_run_body(this, lk, lk_len, dt);
                            }
                        } else {
                            for (int i = 0; i < n; i++){
                                if (i + QUEUE_PREFETCH_AHEAD < n) UXSIM_PREFETCH(queue[i + QUEUE_PREFETCH_AHEAD]);
                                Vehicle *veh = queue[i];
                                sum_v += veh->v;
                                sum_vr += veh->v / lk_vmax;
                                veh->update_run_body(this, lk, lk_len, dt);
                            }
                        }
                        lk->ave_v_sum = sum_v;
                        lk->ave_vratio_sum = sum_vr;
                        lk->stat_count += (double)n;
                    } else {
                        for (int i = 0; i < n; i++){
                            if (i + QUEUE_PREFETCH_AHEAD < n) UXSIM_PREFETCH(queue[i + QUEUE_PREFETCH_AHEAD]);
                            Vehicle *veh = queue[i];
                            Vehicle *snap_leader = (i - lanes >= 0) ? queue[i - lanes] : nullptr;
                            veh->update(this, snap_leader);
                        }
                    }
                } catch (...) {
                    #pragma omp critical (aos_exc)
                    { if (lk->id < run_exc_id){ run_exc_id = lk->id; run_exc = std::current_exception(); } }
                }
            }

            // WAIT system pass (per-node): completely disjoint from the RUN pass above (touches
            // only waiting vehicles in generation_queue and node_stat_count).
            #pragma omp for schedule(static)
            for (int i = 0; i < nnodes; i++){
                Node *nd = nodes[i];
                if (!state_overridden){
                    size_t qsz = nd->generation_queue.size();
                    if (qsz > 0) node_stat_count[i] += (double)qsz;
                } else {
                    for (auto veh : nd->generation_queue){
                        veh->update(this);
                    }
                }
            }

            // Exit the parallel region deterministically if any stage threw an exception this step.
            if (gen_exc || run_exc) break;

            // HOME departure pass (serial) + route search / progress + advance timestep for next iteration.
            const bool do_route_search = (timestep_for_route_update > 0 && ((size_t)ts % timestep_for_route_update == 0));
            const bool do_duo = route_choice_update_gradual || do_route_search;
            const bool do_progress = (print_mode == 1 && show_progress == 1 && show_progress_deltat_timestep > 0 && ts > 0 && ((size_t)ts % show_progress_deltat_timestep == 0));

            #pragma omp single
            {
                // Python can inspect logs while writing progress output.
                if (batch_wait_logs && do_progress){
                    for (auto nd : nodes){
                        for (auto veh : nd->generation_queue){
                            veh->log_wait_until(ts + 1);
                            veh->log_wait_start = ts + 1;
                        }
                    }
                }
                for (auto veh : departure_buckets[ts]){
                    veh->update(this);
                    if (batch_wait_logs) veh->log_wait_start = ts + 1;
                }
                if (do_route_search){
                    update_adj_time_matrix();
                    build_route_graph();
                } else if (!do_duo){
                    if (do_progress) print_progress_line(time);
                    if (ts + 1 < end_ts){
                        timestep = (size_t)(ts + 1);
                        time = (double)(ts + 1) * dt;
                    }
                }
            }

            if (do_route_search){
                route_search_dests_parallel_work();
            }

            if (do_duo){
                double w_duo = route_choice_update_gradual ? (duo_update_weight * (dt / duo_update_time)) : duo_update_weight;
                duo_update_preference_parallel_work(w_duo);
                #pragma omp single
                {
                    duo_steps.push_back({(int)route_graphs.size() - 1, w_duo});
                    if (do_progress) print_progress_line(time);
                    if (ts + 1 < end_ts){
                        timestep = (size_t)(ts + 1);
                        time = (double)(ts + 1) * dt;
                    }
                }
            }
        }
    } // end omp parallel region

    // Include the last WAIT step even when a route choice exception interrupted the call.
    if (batch_wait_logs){
        for (auto nd : nodes){
            for (auto veh : nd->generation_queue) veh->log_wait_until((int)timestep + 1);
        }
    }

    // Rethrow the deterministic (smallest-id) captured exception, if any.
    if (gen_exc) std::rethrow_exception(gen_exc);
    if (run_exc) std::rethrow_exception(run_exc);

    timestep = (size_t)end_ts;

    // Final progress line when the simulation reaches its end (same as Python's exec_simulation)
    if (print_mode == 1 && show_progress == 1 && timestep >= total_timesteps){
        print_progress_line(timestep * delta_t);
    }
}


bool World::check_simulation_ongoing(){
    if (timestep < total_timesteps){
        return true;
    } else {
        return false;
    }
}

// -----------------------------------------------------------------------
// MARK: World utils
// -----------------------------------------------------------------------

Node *World::get_node(const string &node_name){
    auto it = nodes_map.find(node_name);
    if (it != nodes_map.end()){
        return it->second;
    }
    (*writer) << "Error at function get_node(): `"
              << node_name << "` not found\n";
    throw std::runtime_error("get_node() error");
}

Link *World::get_link(const string &link_name){
    auto it = links_map.find(link_name);
    if (it != links_map.end()){
        return it->second;
    }
    (*writer) << "Error at function get_link(): `"
              << link_name << "` not found\n";
    throw std::runtime_error("get_link() error");
}


Vehicle *World::get_vehicle_by_index(int index) const {
    if (index >= 0 && index < static_cast<int>(vehicles.size())) {
        return vehicles[index];
    }
    throw std::out_of_range("get_vehicle_by_index: index out of range");
}

// for some reason, this was defined outside of World
inline void add_demand(
        World *w,
        const string &orig_name,
        const string &dest_name,
        double start_t,
        double end_t,
        double flow,
        vector<string> links_preferred_str = {}){
    // Iterate over integer timesteps, mirroring Python's adddemand: `for t in range(int(t_start/DELTAT), int(t_end/DELTAT))`.
    // This keeps the iteration count and the timestep-quantized departure times identical to Python even when t_start/t_end are not multiples of delta_t.
    int ts_start = (int)(start_t / w->delta_t);
    int ts_end = (int)(end_t / w->delta_t);
    double demand = 0.0;
    Node *orig_node = nullptr;
    Node *dest_node = nullptr;
    vector<Link *> links_pref;
    bool resolved = false;
    for (int ts = ts_start; ts < ts_end; ts++){
        demand += flow * w->delta_t;
        while (demand >= (double)w->delta_n){
            if (!resolved){
                orig_node = w->nodes_map[orig_name];
                dest_node = w->nodes_map[dest_name];
                if (!links_preferred_str.empty()){
                    links_pref.reserve(links_preferred_str.size());
                    for (const auto &ln_str : links_preferred_str){
                        links_pref.push_back(w->links_map[ln_str]);
                    }
                }
                resolved = true;
            }
            // Allocate from World's contiguous VehiclePool slab
            Vehicle *v = w->vehicle_pool.emplace(
                w,
                std::to_string(w->vehicle_id),
                (double)ts * w->delta_t,
                orig_node,
                dest_node);

            if (!links_pref.empty()){
                v->links_preferred = links_pref;
            }

            demand -= (double)w->delta_n;
        }
    }
}

/**
 * @brief Return all vehicle states as (name, state_int) pairs.
 */
std::vector<std::pair<std::string, int>> World::get_all_vehicle_states() const {
    std::vector<std::pair<std::string, int>> result;
    result.reserve(vehicles.size());
    for (auto *v : vehicles) {
        int effective_state = v->state;
        if (effective_state == vsEND && (v->flag_trip_aborted || (v->arrival_time < 0 && v->travel_time <= 0))) {
            effective_state = vsABORT;
        }
        result.emplace_back(v->name, effective_state);
    }
    return result;
}

/**
 * @brief Build enter_log data for all vehicles in one pass.
 * Returns (link_id, time, vehicle_index) for each link-entry event.
 * Avoids per-vehicle Python property access and list creation.
 */
std::vector<World::EnterLogEntry> World::build_enter_log_data() const {
    std::vector<EnterLogEntry> result;
    size_t total_enter = 0;
    for (const Vehicle *v : vehicles) total_enter += v->log_link_transitions.size();
    result.reserve(total_enter);

    for (size_t vi = 0; vi < vehicles.size(); vi++) {
        const Vehicle *v = vehicles[vi];
        if (v->log_link_transitions.empty()) continue;
        for (const auto &tr : v->log_link_transitions) {
            result.push_back({tr.second, v->log_t_at(static_cast<size_t>(tr.first)), static_cast<int>(vi)});
        }
    }

    return result;
}

static inline int compute_vehicle_n_missing(const Vehicle *v, double dt) {
    if (v->log_size > 0 && v->log_t_at(0) > 0) {
        return static_cast<int>(v->log_t_at(0) / dt);
    }
    return 0;
}

static inline size_t compute_vehicle_ltl_count(const Vehicle *v) {
    return 1 + v->log_link_transitions.size() + (v->state == vsEND ? 1 : 0);
}

static inline void fill_vehicle_log_slice(
    const Vehicle *v,
    double dt,
    bool int_time,
    size_t nm,
    size_t base,
    size_t ltl_base,
    double *out_t_f64,
    int64_t *out_t_i64,
    double *out_x,
    double *out_v,
    int *out_state,
    double *out_s,
    int *out_lane,
    int *out_link,
    double *out_ltl_t,
    int *out_ltl_id)
{
    const int64_t dt_i64 = static_cast<int64_t>(dt);
    const bool exact_int_dt = int_time && (dt == static_cast<double>(dt_i64));

    // Prepended HOME entries (used by full flat / single-vehicle builders; nm == 0 for compact)
    if (nm > 0) {
        if (int_time) {
            if (exact_int_dt) {
                for (size_t j = 0; j < nm; j++) {
                    out_t_i64[base + j] = static_cast<int64_t>(j) * dt_i64;
                }
            } else {
                for (size_t j = 0; j < nm; j++) {
                    out_t_i64[base + j] = static_cast<int64_t>(static_cast<double>(j) * dt);
                }
            }
        } else {
            for (size_t j = 0; j < nm; j++) {
                out_t_f64[base + j] = static_cast<double>(j) * dt;
            }
        }
        std::fill_n(out_x + base, nm, -1.0);
        std::fill_n(out_v + base, nm, -1.0);
        std::fill_n(out_state + base, nm, static_cast<int>(vsHOME));
        std::fill_n(out_s + base, nm, -1.0);
        std::fill_n(out_lane + base, nm, -1);
        std::fill_n(out_link + base, nm, -1);
        base += nm;
    }

    size_t n_log = v->log_size;
    size_t n_run = v->log_run.size();
    size_t run_begin = (v->log_run_start >= 0 && n_run > 0) ? static_cast<size_t>(v->log_run_start) : n_log;
    if (run_begin > n_log) run_begin = n_log;
    size_t run_end = std::min(run_begin + n_run, n_log);
    size_t tail = n_log - static_cast<size_t>(v->log_end_count);
    long long first_ts = static_cast<long long>(v->log_first_ts);

    // Prefix (HOME + WAIT)
    for (size_t i = 0; i < run_begin; i++) {
        size_t idx = base + i;
        if (int_time) out_t_i64[idx] = static_cast<int64_t>(v->log_t_at(i));
        else          out_t_f64[idx] = v->log_t_at(i);
        out_state[idx] = v->log_state_at(i);
        out_x[idx] = -1.0;
        out_v[idx] = -1.0;
        out_s[idx] = -1.0;
        out_lane[idx] = -1;
        out_link[idx] = -1;
    }

    // RUN segment
    if (run_end > run_begin) {
        const auto &chunks = v->log_run.get_chunks();
        size_t run_count = run_end - run_begin;
        bool fast_run = (run_begin == static_cast<size_t>(1 + v->log_wait_count) && run_end <= tail);
        size_t r_idx = 0;
        for (size_t ci = 0; ci < chunks.size() && r_idx < run_count; ci++) {
            const VehicleLogEntry *chunk = chunks[ci];
            size_t chunk_len = std::min(VehicleLogBuffer::CHUNK_SIZE, run_count - r_idx);
            if (fast_run) {
                size_t pos = base + run_begin + r_idx;
                long long ts0 = first_ts + static_cast<long long>(run_begin + r_idx);
                if (int_time) {
                    if (exact_int_dt) {
                        for (size_t j = 0; j < chunk_len; j++) {
                            out_t_i64[pos + j] = static_cast<int64_t>(ts0 + static_cast<long long>(j)) * dt_i64;
                        }
                    } else {
                        for (size_t j = 0; j < chunk_len; j++) {
                            out_t_i64[pos + j] = static_cast<int64_t>(static_cast<double>(ts0 + static_cast<long long>(j)) * dt);
                        }
                    }
                } else {
                    for (size_t j = 0; j < chunk_len; j++) {
                        out_t_f64[pos + j] = static_cast<double>(ts0 + static_cast<long long>(j)) * dt;
                    }
                }
                std::fill_n(out_state + pos, chunk_len, static_cast<int>(vsRUN));
                for (size_t j = 0; j < chunk_len; j++) out_x[pos + j] = chunk[j].x;
                for (size_t j = 0; j < chunk_len; j++) out_v[pos + j] = chunk[j].v;
                for (size_t j = 0; j < chunk_len; j++) out_s[pos + j] = chunk[j].s;
                for (size_t j = 0; j < chunk_len; j++) out_lane[pos + j] = chunk[j].lane;
                for (size_t j = 0; j < chunk_len; j++) out_link[pos + j] = chunk[j].link;
                r_idx += chunk_len;
            } else {
                for (size_t j = 0; j < chunk_len; j++, r_idx++) {
                    size_t i = run_begin + r_idx;
                    size_t idx = base + i;
                    double t_val = v->log_t_at(i);
                    int st = v->log_state_at(i);
                    bool is_run = (st == vsRUN);
                    const VehicleLogEntry &e = chunk[j];
                    if (int_time) out_t_i64[idx] = static_cast<int64_t>(t_val);
                    else          out_t_f64[idx] = t_val;
                    out_state[idx] = st;
                    out_x[idx] = is_run ? e.x : -1.0;
                    out_v[idx] = is_run ? e.v : -1.0;
                    out_s[idx] = e.s;
                    out_lane[idx] = e.lane;
                    out_link[idx] = e.link;
                }
            }
        }
    }

    // Suffix (END / ABORT)
    for (size_t i = run_end; i < n_log; i++) {
        size_t idx = base + i;
        if (int_time) out_t_i64[idx] = static_cast<int64_t>(v->log_t_at(i));
        else          out_t_f64[idx] = v->log_t_at(i);
        out_state[idx] = v->log_state_at(i);
        out_x[idx] = -1.0;
        out_v[idx] = -1.0;
        out_s[idx] = -1.0;
        out_lane[idx] = -1;
        out_link[idx] = -1;
    }

    // log_t_link directly from incremental link-entry transitions (no log scan)
    size_t ltl_idx = 0;
    out_ltl_t[ltl_base] = v->departure_time;
    out_ltl_id[ltl_base] = Vehicle::LOG_T_LINK_HOME;
    ltl_idx++;

    for (const auto &tr : v->log_link_transitions) {
        out_ltl_t[ltl_base + ltl_idx] = v->log_t_at(static_cast<size_t>(tr.first));
        out_ltl_id[ltl_base + ltl_idx] = tr.second;
        ltl_idx++;
    }
    if (v->state == vsEND) {
        out_ltl_t[ltl_base + ltl_idx] = (v->arrival_time >= 0) ? v->arrival_time : -1.0;
        out_ltl_id[ltl_base + ltl_idx] = Vehicle::LOG_T_LINK_END;
    }
}

/**
 * @brief Compact version of build_all_vehicle_logs_flat.
 * No home prepend — only actual log entries (log_size per vehicle).
 * Returns n_missing array so Python can reconstruct home entries if needed.
 */
World::CompactFlatLogs World::build_all_vehicle_logs_flat_compact() const {
    CompactFlatLogs fl;
    size_t nv = vehicles.size();
    fl.n_vehicles = nv;
    fl.offsets.reset(new int64_t[nv + 1]);
    fl.ltl_offsets.reset(new int64_t[nv + 1]);
    fl.n_missing.reset(new int[nv]);

    // First pass: compute offsets and n_missing in O(nv) using incremental log_link_transitions (no log scan).
    int nth = resolve_num_threads();
    size_t total_log = 0;
    size_t total_ltl = 0;
    for (size_t vi = 0; vi < nv; vi++) {
        const Vehicle *v = vehicles[vi];
        fl.n_missing[vi] = compute_vehicle_n_missing(v, delta_t);
        fl.offsets[vi] = static_cast<int64_t>(total_log);
        total_log += v->log_size;
        fl.ltl_offsets[vi] = static_cast<int64_t>(total_ltl);
        total_ltl += compute_vehicle_ltl_count(v);
    }
    fl.offsets[nv] = static_cast<int64_t>(total_log);
    fl.ltl_offsets[nv] = static_cast<int64_t>(total_ltl);
    fl.total_log = total_log;
    fl.total_ltl = total_ltl;

    // Allocate without upfront zero-fill (second pass writes every element in parallel)
    fl.log_t.reset(new double[total_log]);
    fl.log_x.reset(new double[total_log]);
    fl.log_v.reset(new double[total_log]);
    fl.log_state.reset(new int[total_log]);
    fl.log_s.reset(new double[total_log]);
    fl.log_lane.reset(new int[total_log]);
    fl.log_link.reset(new int[total_log]);
    fl.ltl_t.reset(new double[total_ltl]);
    fl.ltl_id.reset(new int[total_ltl]);

    double *out_t = fl.log_t.get();
    double *out_x = fl.log_x.get();
    double *out_v = fl.log_v.get();
    int *out_state = fl.log_state.get();
    double *out_s = fl.log_s.get();
    int *out_lane = fl.log_lane.get();
    int *out_link = fl.log_link.get();
    double *out_ltl_t = fl.ltl_t.get();
    int *out_ltl_id = fl.ltl_id.get();

    // Second pass: fill arrays in parallel per vehicle (disjoint output slices)
    // MSVC OpenMP 2.0 requires a signed loop index
    #pragma omp parallel for schedule(guided) num_threads(nth)
    for (int64_t vi = 0; vi < static_cast<int64_t>(nv); vi++) {
        fill_vehicle_log_slice(
            vehicles[vi], delta_t, false, 0,
            static_cast<size_t>(fl.offsets[vi]),
            static_cast<size_t>(fl.ltl_offsets[vi]),
            out_t, nullptr, out_x, out_v, out_state, out_s, out_lane, out_link,
            out_ltl_t, out_ltl_id);
    }

    return fl;
}

/**
 * @brief Full flat SoA log for all vehicles (includes prepended HOME entries).
 * Eliminates Python-side per-vehicle np.concatenate and int64 cast overhead.
 */
World::FullFlatLogs World::build_all_vehicle_logs_flat(bool int_time) const {
    FullFlatLogs fl;
    size_t nv = vehicles.size();
    fl.n_vehicles = nv;
    fl.int_time = int_time;
    fl.offsets.reset(new int64_t[nv + 1]);
    fl.ltl_offsets.reset(new int64_t[nv + 1]);

    int nth = resolve_num_threads();
    std::unique_ptr<int[]> n_missing(new int[nv]);
    size_t total_log = 0;
    size_t total_ltl = 0;
    for (size_t vi = 0; vi < nv; vi++) {
        const Vehicle *v = vehicles[vi];
        int nm = compute_vehicle_n_missing(v, delta_t);
        n_missing[vi] = nm;
        fl.offsets[vi] = static_cast<int64_t>(total_log);
        total_log += static_cast<size_t>(nm) + v->log_size;
        fl.ltl_offsets[vi] = static_cast<int64_t>(total_ltl);
        total_ltl += compute_vehicle_ltl_count(v);
    }
    fl.offsets[nv] = static_cast<int64_t>(total_log);
    fl.ltl_offsets[nv] = static_cast<int64_t>(total_ltl);
    fl.total_log = total_log;
    fl.total_ltl = total_ltl;

    if (int_time) fl.log_t_i64.reset(new int64_t[total_log]);
    else          fl.log_t_f64.reset(new double[total_log]);
    fl.log_x.reset(new double[total_log]);
    fl.log_v.reset(new double[total_log]);
    fl.log_state.reset(new int[total_log]);
    fl.log_s.reset(new double[total_log]);
    fl.log_lane.reset(new int[total_log]);
    fl.log_link.reset(new int[total_log]);
    fl.ltl_t.reset(new double[total_ltl]);
    fl.ltl_id.reset(new int[total_ltl]);

    double *out_t_f64 = fl.log_t_f64.get();
    int64_t *out_t_i64 = fl.log_t_i64.get();
    double *out_x = fl.log_x.get();
    double *out_v = fl.log_v.get();
    int *out_state = fl.log_state.get();
    double *out_s = fl.log_s.get();
    int *out_lane = fl.log_lane.get();
    int *out_link = fl.log_link.get();
    double *out_ltl_t = fl.ltl_t.get();
    int *out_ltl_id = fl.ltl_id.get();

    // MSVC OpenMP 2.0 requires a signed loop index
    #pragma omp parallel for schedule(guided) num_threads(nth)
    for (int64_t vi = 0; vi < static_cast<int64_t>(nv); vi++) {
        fill_vehicle_log_slice(
            vehicles[vi], delta_t, int_time, static_cast<size_t>(n_missing[vi]),
            static_cast<size_t>(fl.offsets[vi]),
            static_cast<size_t>(fl.ltl_offsets[vi]),
            out_t_f64, out_t_i64, out_x, out_v, out_state, out_s, out_lane, out_link,
            out_ltl_t, out_ltl_id);
    }

    return fl;
}

/**
 * @brief Build full log arrays (with HOME prepend) for a single vehicle by index.
 * Avoids materializing all-vehicle flat arrays when only a few vehicles are inspected.
 */
World::FullFlatLogs World::build_vehicle_log_single(int vehicle_index, bool int_time) const {
    if (vehicle_index < 0 || static_cast<size_t>(vehicle_index) >= vehicles.size()) {
        throw std::out_of_range("build_vehicle_log_single: index out of range");
    }
    const Vehicle *v = vehicles[static_cast<size_t>(vehicle_index)];
    int nm = compute_vehicle_n_missing(v, delta_t);
    size_t total_log = static_cast<size_t>(nm) + v->log_size;
    size_t total_ltl = compute_vehicle_ltl_count(v);

    FullFlatLogs fl;
    fl.n_vehicles = 1;
    fl.int_time = int_time;
    fl.total_log = total_log;
    fl.total_ltl = total_ltl;

    if (int_time) fl.log_t_i64.reset(new int64_t[total_log]);
    else          fl.log_t_f64.reset(new double[total_log]);
    fl.log_x.reset(new double[total_log]);
    fl.log_v.reset(new double[total_log]);
    fl.log_state.reset(new int[total_log]);
    fl.log_s.reset(new double[total_log]);
    fl.log_lane.reset(new int[total_log]);
    fl.log_link.reset(new int[total_log]);
    fl.ltl_t.reset(new double[total_ltl]);
    fl.ltl_id.reset(new int[total_ltl]);

    fill_vehicle_log_slice(
        v, delta_t, int_time, static_cast<size_t>(nm),
        0, 0,
        fl.log_t_f64.get(), fl.log_t_i64.get(),
        fl.log_x.get(), fl.log_v.get(), fl.log_state.get(),
        fl.log_s.get(), fl.log_lane.get(), fl.log_link.get(),
        fl.ltl_t.get(), fl.ltl_id.get());

    return fl;
}

