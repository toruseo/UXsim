// clang-format off
#pragma once

#include <iostream>
#include <iomanip>
#include <limits>
#include <fstream>
#include <vector>
#include <deque>
#include <string>
#include <cmath>
#include <random>
#include <map>
#include <unordered_map>
#include <algorithm>
#include <chrono>
#include <memory>
#include <set>

#include "utils.h"

using std::string, std::vector, std::deque, std::pair, std::map, std::unordered_map, std::cout, std::endl;

// Forward declarations
struct World;
struct Node;
struct Link;
struct Vehicle;


enum VehicleState : int {
    vsHOME  = 0,
    vsWAIT  = 1,
    vsRUN   = 2,
    vsEND   = 3,
    vsABORT = 4
};

enum RouteChoicePrinciple : int {
    rcpDUO = 0,
    rcpFIXED = 1
};

// -----------------------------------------------------------------------
// MARK: class Node
// -----------------------------------------------------------------------

struct Node {
    World *w;
    int id;
    string name;

    vector<Link *> in_links;
    vector<Link *> out_links;

    // Vehicles just arrived at this node (not on any link)
    vector<Vehicle *> incoming_vehicles;
    // Requested next-links by each incoming vehicle
    vector<Link *> incoming_vehicles_requests;

    // Vehicles waiting to be generated onto the outgoing link
    deque<Vehicle *> generation_queue;

    double x;
    double y;

    // signal
    vector<double> signal_intervals;
    double signal_offset;
    double signal_t;
    int signal_phase;
    vector<int> signal_log;

    // flow capacity (macroscopic/continuous representation for signal)
    double flow_capacity;
    double flow_capacity_remain;
    int number_of_lanes;

    // Reusable buffers for transfer() to avoid per-call allocation
    vector<Link *> _buf_outlinks_expanded;
    vector<Link *> _buf_unique_outlinks;
    vector<Vehicle *> _buf_merging_vehs;
    vector<double> _buf_merge_priorities;

    Node(
        World *w,
        const string &node_name,
        double x,
        double y,
        vector<double> signal_intervals = {0},
        double signal_offset = 0,
        double flow_capacity = -1.0,
        int number_of_lanes = 0);

    void generate();
    void transfer();
    void signal_update();
    void flow_capacity_update();
    void adjust_node_capacity();
};

// -----------------------------------------------------------------------
// MARK: class Link
// -----------------------------------------------------------------------

// FIFO of the vehicles on a link, stored contiguously from front to back.
// pop_front only advances `first`, so slots read through begin() keep their values until the next push_back.
class VehicleQueue {
public:
    bool empty() const { return first == last; }
    size_t size() const { return last - first; }
    Vehicle *front() const { return *first; }
    Vehicle *back() const { return last[-1]; }
    Vehicle *operator[](size_t i) const { return first[i]; }
    Vehicle **begin() const { return first; }
    Vehicle **end() const { return last; }
    void pop_front() { first++; }
    void push_back(Vehicle *veh) {
        if (last == limit) make_room();
        *last++ = veh;
    }

private:
    Vehicle **first = nullptr;
    Vehicle **last = nullptr;
    Vehicle **limit = nullptr;
    std::unique_ptr<Vehicle *[]> storage;

    // Moves the queue to the start of storage, doubling storage unless the queue fills less than half of it.
    // A move copies at most twice as many slots as were pushed since the previous one, so push_back is amortized O(1).
    void make_room() {
        size_t n = size();
        size_t capacity = limit - storage.get();
        if (n * 2 >= capacity) {
            size_t grown = std::max(capacity * 2, (size_t)8);
            auto bigger = std::make_unique<Vehicle *[]>(grown);
            std::copy(first, last, bigger.get());
            storage = std::move(bigger);
            limit = storage.get() + grown;
        } else {
            std::copy(first, last, storage.get());
        }
        first = storage.get();
        last = first + n;
    }
};

struct Link {
    // Read by the per-link and per-vehicle loops of every timestep.
    World *w;
    double length;
    double vmax;
    double delta_per_lane;
    int number_of_lanes;
    VehicleQueue vehicles;

    int id;
    Node *start_node;
    Node *end_node;

    // Partial sums of the RUN-state samples on this link, reduced in link id order by World::ave_v_sum, World::ave_vratio_sum and World::stat_sample_count.
    double ave_v_sum = 0.0;
    double ave_vratio_sum = 0.0;
    double stat_count = 0.0;

    double merge_priority;

    // The fields below down to traveltime_instant are touched for every link in every timestep, even an empty one.

    // Per-link buffer collecting vehicles that reached this link's end this timestep and
    // will transfer to a next link. Filled by the RUN system pass (this link's exclusive
    // context) and drained/aggregated into the end_node's incoming_vehicles at the start of
    // Node::transfer. Replaces the RUN pass pushing directly into the shared node buffer, so
    // per-link stages can run independently once parallelized.
    vector<Vehicle *> arrived_vehicles;
    int waiting_for_trip_end_count = 0;

    double capacity_out;
    double capacity_out_remain;
    double capacity_in;
    double capacity_in_remain;

    vector<double> arrival_curve;
    vector<double> departure_curve;
    vector<double> traveltime_instant;

    string name;
    double delta;
    double tau;
    double kappa;
    double capacity;
    double backward_wave_speed;

    vector<double> traveltime_tt; // increments of time
    vector<double> traveltime_t;

    // traveltime_real is lazily materialized: link-exit events are buffered as (start_idx, travel_time) pairs and replayed into the array on first read via ensure_traveltime_real().
    // Members are mutable so that const read paths can trigger materialization.
    mutable vector<double> traveltime_real;
    mutable vector<pair<int, double>> traveltime_real_events;
    mutable size_t traveltime_real_events_applied;

    //signal
    vector<int> signal_group;

    // route choice penalty (congestion pricing support)
    double route_choice_penalty;
    // dynamic toll timeseries (indexed by timestep, set from Python wrapper)
    vector<double> toll_timeseries;

    Link(
        World *w,
        const string &link_name,
        const string &start_node_name,
        const string &end_node_name,
        double vmax,
        double kappa,
        double length,
        int number_of_lanes,
        double merge_priority,
        double capacity_out=-1.0,
        double capacity_in=-1.0,
        vector<int> signal_group={0});

    void update();
    void update_step(size_t ts, bool compute_tt, double dt, double dn);
    void set_travel_time();
    void set_travel_time_step(size_t ts, bool compute_tt);
    inline bool has_signal_phase(int phase) const {
        size_t n = signal_group.size();
        if (n == 1) return signal_group[0] == phase;
        for (size_t i = 0; i < n; i++){
            if (signal_group[i] == phase) return true;
        }
        return false;
    }
    void ensure_traveltime_real() const;
    double estimate_congestion_externality(int timestep);
    void change_free_flow_speed(double new_value);
    void change_jam_density(double new_value);
    int count_vehicles_in_queue() const;

};

// -----------------------------------------------------------------------
// MARK: class Vehicle
// -----------------------------------------------------------------------

struct VehicleLogEntry {
    double x;
    double v;
    double s;
    int link;
    int lane;
};

// Chunked append-only storage for RUN-state vehicle log entries.
// Allocate on demand so short trips leave less unused space in the last chunk.
class VehicleLogBuffer {
public:
    static constexpr size_t CHUNK_SHIFT = 6;
    static constexpr size_t CHUNK_SIZE = 1u << CHUNK_SHIFT; // 64 entries = 2048 B
    static constexpr size_t CHUNK_MASK = CHUNK_SIZE - 1;

    VehicleLogBuffer() = default;
    ~VehicleLogBuffer() {
        for (auto *c : chunks) delete[] c;
    }
    VehicleLogBuffer(const VehicleLogBuffer &) = delete;
    VehicleLogBuffer &operator=(const VehicleLogBuffer &) = delete;

    size_t size() const { return count; }
    bool empty() const { return count == 0; }

    inline void push_back(const VehicleLogEntry &e) {
        if (cur == cur_end) grow();
        *cur++ = e;
        count++;
    }

    inline const VehicleLogEntry &operator[](size_t i) const {
        return chunks[i >> CHUNK_SHIFT][i & CHUNK_MASK];
    }

    const vector<VehicleLogEntry *> &get_chunks() const { return chunks; }

private:
    VehicleLogEntry *cur = nullptr;
    VehicleLogEntry *cur_end = nullptr;
    size_t count = 0;
    vector<VehicleLogEntry *> chunks;

    void grow() {
        auto *chunk = new VehicleLogEntry[CHUNK_SIZE];
        chunks.push_back(chunk);
        cur = chunk;
        cur_end = chunk + CHUNK_SIZE;
    }
};

struct alignas(64) Vehicle {
    // The alignment keeps this block on one cache line, touched for every vehicle on a link in every timestep.
    Link *link;
    Vehicle *leader;
    double x;
    double x_next;
    double x_old;
    double v;
    double distance_traveled;
    int state; // VehicleState enum: 0=home, 1=wait, 2=run, 3=end, 4=abort
    int id;

    // Keep the fields used by each RUN log entry and the buffer cursor on the second cache line.
    World *w;
    int lane;
    int log_last_ts;
    size_t log_size;  // total number of log entries (HOME + WAIT + RUN + END/ABORT)
    int log_run_start;   // log index of the first RUN entry (-1 if no RUN entry recorded yet)
    int log_last_link_id; // last link id seen by log_append (initialized to -999)
    VehicleLogBuffer log_run;

    // Touched when the vehicle changes links.
    double move_remain;
    int flag_waiting_for_trip_end;
    Vehicle *follower;
    Node *dest;
    Link *route_next_link;
    int route_choice_flag_on_link;
    int trip_abort;
    double arrival_time_link;

    string name;

    double departure_time;
    Node *orig;

    double arrival_time;
    double travel_time;

    int flag_trip_aborted;

    // Route logic
    double route_adaptive;
    double route_choice_uncertainty;
    // The engine never reads route_preference, it only exists for Python.
    // It stays empty until Python assigns it and reads as route_preference_size zeros until then.
    vector<double> route_preference;  // indexed by link->id
    int route_preference_size;
    int route_choice_principle;
    vector<Link *> links_preferred;
    vector<Link *> links_avoid;
    vector<Link *> specified_route;

    // Incremental tracking for no_cyclic_routing (O(1) lookup instead of log_link scan)
    vector<bool> _traveled_nodes;       // _traveled_nodes[node_id] = true if visited
    int _traveled_link_count;           // number of distinct links traveled (for specified_route)

    // Only RUN entries are stored in log_run. The counters reconstruct the remaining entries.
    // The log structure is always HOME x1, WAIT x log_wait_count, RUN x r, [END|ABORT] x log_end_count, with one entry per timestep after departure; the only exception is trip end (the update() path records the END entry in the same timestep as the immediately preceding RUN entry, so log_last_ts may duplicate the previous timestep).
    int log_first_ts;
    int log_wait_count;
    int log_wait_start = -1;  // First uncounted WAIT step in the current main_loop call.
    int log_end_count;   // single END/ABORT entry at tail, recorded by end_trip()
    // Link-entry transitions recorded at log_append time as (log_index, link_id) pairs.
    // Eliminates full log scans in build_enter_log_data, flat ltl export, and dta_get_traveled_route.
    vector<pair<int, int>> log_link_transitions;
    bool pooled = false; // true when allocated inside World::vehicle_pool

    Vehicle(
        World *w,
        const string &vehicle_name,
        double departure_time,
        const string &orig_name,
        const string &dest_name);
    Vehicle(
        World *w,
        const string &vehicle_name,
        double departure_time,
        Node *orig_node,
        Node *dest_node);

    void end_trip();
    // Newell car-following: computes x_next only (no state change), read as an independent pass
    // before the RUN update pass so leaders are read at their pre-move position (order-neutral).
    // car_follow_newell, update and log_data take the World as a parameter because the member w lies outside the first cache line.
    void car_follow_newell(const World *w);
    void car_follow_newell_link(double vmax_dt, double gap_offset, double lk_len);
    // update() drives the HOME/WAIT/RUN/END state machine (structural parity with Python's
    // Vehicle.update). snap_leader is the pre-pass queue-position leader supplied by the RUN
    // pass so log_data() can reproduce the id-ordered leader-spacing read; nullptr for the
    // WAIT/HOME passes and the end_trip tail entry.
    void update(World *w, Vehicle *snap_leader = nullptr);
    void update_run_body(World *w, Link *lk, double lk_len, double dt);
    void handle_link_end(World *w, Link *lk);
    void route_next_link_choice(const vector<Link*>& linkset, std::mt19937 &rng);
    void enforce_route(vector<Link*> route);
    void record_travel_time(Link *link, double t);
    void log_data(World *w, Vehicle *snap_leader);
    void log_append(Vehicle *snap_leader);
    void log_wait_until(int end_ts);

    // Reconstruct log_t / log_state entry i from the scalar counters above.
    double log_t_at(size_t i) const;
    int log_state_at(size_t i) const;

    // Helper: return departure_time in seconds (already in seconds in C++)
    double departure_time_in_second() const;

    // Special link IDs for log_t_link entries
    static constexpr int LOG_T_LINK_HOME = -1;
    static constexpr int LOG_T_LINK_END  = -2;

};

// Chunked slab allocator for Vehicle objects.
// Allocates 64-byte-aligned contiguous blocks (growing 64 -> 1024 slots) so Vehicle pointers stay stable
// for World's lifetime while improving spatial locality and avoiding per-vehicle malloc/free overhead.
class VehiclePool {
public:
    static constexpr size_t INITIAL_CHUNK_SIZE = 64;
    static constexpr size_t MAX_CHUNK_SIZE = 1024;

    VehiclePool() = default;
    ~VehiclePool() { destroy_all(); }
    VehiclePool(const VehiclePool &) = delete;
    VehiclePool &operator=(const VehiclePool &) = delete;

    template <typename... Args>
    Vehicle *emplace(Args &&...args) {
        if (cur_idx == cur_cap) {
            size_t cap = chunks.empty() ? INITIAL_CHUNK_SIZE : std::min(cur_cap * 2, MAX_CHUNK_SIZE);
            void *mem = ::operator new(sizeof(Vehicle) * cap, std::align_val_t{alignof(Vehicle)});
            chunks.push_back({static_cast<Vehicle *>(mem), 0, cap});
            cur_idx = 0;
            cur_cap = cap;
        }
        Chunk &ch = chunks.back();
        Vehicle *slot = ch.data + cur_idx;
        ::new (slot) Vehicle(std::forward<Args>(args)...);
        slot->pooled = true;
        cur_idx++;
        ch.used = cur_idx;
        return slot;
    }

    void destroy_all() {
        for (auto &ch : chunks) {
            for (size_t j = 0; j < ch.used; j++) {
                ch.data[j].~Vehicle();
            }
            ::operator delete(ch.data, std::align_val_t{alignof(Vehicle)});
        }
        chunks.clear();
        cur_idx = 0;
        cur_cap = 0;
    }

private:
    struct Chunk {
        Vehicle *data;
        size_t used;
        size_t cap;
    };
    vector<Chunk> chunks;
    size_t cur_idx = 0;
    size_t cur_cap = 0;
};

// Customizable contraction hierarchy of the route graph (Dibbelt, Strasser and Wagner, 2016).
// The nodes are ranked once per network. New travel times then need only a pass over `triangles`, after which one upward and one downward sweep give the travel times from all nodes to DESTS destinations.
struct RouteHierarchy {
    static constexpr int DESTS = 8;
    struct Triangle {
        int down, up, top;  // the path over arcs `down` and `up` is an alternative for arc `top`
    };
    vector<int> rank;             // by node id; empty when there is no hierarchy
    vector<int> start;            // arcs of the node with rank r to higher ranks: start[r] .. start[r+1]
    vector<int> head;             // rank at the higher end of each arc, ascending per node
    vector<int> arc_of;           // arc of each route graph arc, -1 for a self-loop
    vector<Triangle> triangles;   // in ascending rank of their lowest node
    vector<double> up, down;      // travel time over each arc, to and from its higher end

    bool build(const vector<size_t> &target_start, const vector<int> &targets, size_t max_triangles);
    void set_times(const vector<size_t> &target_start, const vector<int> &targets, const vector<double> &time);
    void times_to(const int *dests, int n_dests, vector<double> &dist) const;
};

// -----------------------------------------------------------------------
// MARK: class World
// -----------------------------------------------------------------------

struct World {
    // Simulation config 
    long long timestamp;
    string name;

    double t_max;
    double delta_n;
    double tau;
    double duo_update_time;
    double duo_update_weight;
    int print_mode;
    int show_progress;
    size_t show_progress_deltat_timestep;
    bool hard_deterministic_mode;
    bool route_choice_update_gradual;
    bool no_cyclic_routing;
    bool adjust_node_capacity = false;
    int instantaneous_TT_timestep_interval = 5;
    int num_threads = 1;   // OpenMP thread count for parallel regions; -1 = all cores

    double delta_t;
    size_t total_timesteps;
    size_t timestep_for_route_update;

    int node_id;
    int link_id;
    int vehicle_id;

    // Collections of objects
    VehiclePool vehicle_pool;
    vector<Vehicle *> vehicles;         //all state
    // HOME departure schedule: departure_buckets[ts] holds the vehicles (id ascending, since `vehicles` is in id order) whose first departing timestep is ts.
    // main_loop adds vehicles[departures_scanned ..] to it on entry, and a bucket keeps its vehicles after they have departed.
    // The RUN/WAIT stages find their vehicles via the per-link queues and the per-node generation_queues, so no global update order is needed.
    vector<vector<Vehicle *>> departure_buckets;
    size_t departures_scanned = 0;
    vector<Link *> links;
    vector<Node *> nodes;
    // Node::transfer schedule: nodes grouped by a greedy coloring of the undirected node adjacency, each group in id order.
    // Two nodes joined by a link share that link's vehicle queue, so they get different colors; the nodes of one color touch disjoint state and run in parallel.
    vector<vector<Node *>> transfer_color_groups;
    unordered_map<string, Node *> nodes_map;
    unordered_map<string, Link *> links_map;
    unordered_map<string, Vehicle *> vehicles_map;

    // Live-vehicle registries, restored for structural parity with Python's VEHICLES_LIVING / VEHICLES_RUNNING (same membership semantics: living = home|wait|run, running = run).
    // Populated at Vehicle construction (living) and Node::generate (running); entries removed in Vehicle::end_trip.
    // Not exposed to bindings (read-out is zero); maintained so future feature ports keep line-by-line correspondence with uxsim.py.
    // Both are indexed by vehicle id and hold nullptr for a vehicle that is not a member.
    // A write in the parallel generate and RUN stages touches only the slot of a vehicle owned by that node or link.
    vector<Vehicle *> vehicles_living;   // home, wait, run
    vector<Vehicle *> vehicles_running;  // run

    size_t timestep;    //simulation timestep
    double time;    //simulation time in second

    double route_adaptive;
    double route_choice_uncertainty;
    vector<vector<double>> route_preference;   // route_preference[dest_id][link_id]: preference weight for link towards dest
    vector<char> route_pref_active;            // route_pref_active[dest_id]: true once sum(route_preference[dest]) != 0

    // Scratch buffers of route_search_all().
    // Filled by route_search_all; callers read from these.
    struct RouteArc {
        double weight;
        int to;
    };
    vector<size_t> rsa_arc_start;                    // arcs of node i: rsa_arcs[rsa_arc_start[i] .. rsa_arc_start[i+1])
    vector<RouteArc> rsa_arcs;                       // flat adjacency, ascending target per node (rebuilt each call)
    vector<vector<double>> rsa_dist;                 // all-pairs distances
    vector<vector<int>> rsa_next;                    // all-pairs next-hop
    // Cached unique sorted out-neighbors per node for O(E) adjacency extraction when adj only has link entries.
    // Arc k of the route graph joins node i to rsa_targets[k] for k in [rsa_target_start[i], rsa_target_start[i+1]).
    vector<size_t> rsa_target_start;
    vector<int> rsa_targets;
    int rsa_cached_nnodes = -1;
    int rsa_cached_nlinks = -1;
    vector<int> link_arc;                            // link_arc[link_id]: the arc joining the link's start and end nodes
    vector<int> duo_link_start_ids;
    vector<int> duo_link_end_ids;

    // Arc travel times of the latest route update (the average over parallel links), indexed like rsa_targets.
    // They replace the dense node x node matrix adj_mat_time of Python.
    vector<double> arc_time;
    vector<int> arc_link_count;                      // scratch for multi-link averaging in update_adj_time_matrix

    // Snapshot of the route graph at one route update, stored reversed: the arcs into node u are in_arcs[in_start[u] .. in_start[u+1]), with RouteArc::to holding the arc's start node.
    // Arcs whose time is not positive are left out, as in route_search_all.
    struct RouteGraph {
        int ts;
        vector<size_t> in_start;
        vector<RouteArc> in_arcs;
    };
    vector<RouteGraph> route_graphs;                 // one per route update, in time order
    // One entry per DUO preference update: the index of the route graph it used and its weight.
    struct DuoStep {
        int graph;
        double weight;
    };
    vector<DuoStep> duo_steps;

    // The route search runs only toward the destinations of the vehicles.
    // route_preference[k] and duo_on_path_links[k] are allocated for those nodes only.
    // A node that becomes a destination between main_loop calls gets them by replaying route_graphs and duo_steps, so they equal what an update of every node would have given.
    vector<int> route_dests;                         // ascending destination node ids
    vector<char> route_dest_flag;                    // route_dest_flag[node_id]
    RouteHierarchy route_hierarchy;
    size_t route_hierarchy_dests = 0;                // number of destinations when it was last built or rejected
    vector<vector<int>> duo_on_path_links;           // ascending link ids on the shortest-path tree toward the destination in the latest route graph

    bool flag_initialized;

    // stats
    double ave_v;
    double ave_vratio;
    double trips_total;
    double trips_completed;

    // Incremental stats accumulators as per-entity partial sums (parallel-safe).
    // RUN-state samples accumulate on the vehicle's current link (Link::ave_v_sum, Link::ave_vratio_sum, Link::stat_count); WAIT-state samples on the origin node.
    // Read back via the id-ordered reductions below so repeated reads are identical.
    // Indexed by link id (link_*) / node id (node_*), grown in the Link/Node constructors.
    vector<double> link_trips_completed;
    vector<double> node_stat_count;

    // Fixed-order (id-ascending) reductions of the per-entity partial sums above.
    double ave_v_sum() const;
    double ave_vratio_sum() const;
    double stat_sample_count() const;
    double trips_completed_count() const;

    // Randomness. The single World rng is split into per-node and per-link streams, seeded
    // deterministically from (random_seed, kind, id) so results are independent of thread
    // count once the per-node/per-link stages are parallelized. node_rngs: Node::transfer
    // shuffle + merge lottery and generate-time route_next_link_choice. link_rngs: RUN-path
    // route_next_link_choice and update_adj_time_matrix per-link noise.
    long long random_seed;
    vector<std::mt19937> node_rngs;
    vector<std::mt19937> link_rngs;

    std::ostream *writer;

    // Wall-clock start of simulation, for the "computation time" column of the progress display (same semantics as Python's W.sim_start_time)
    std::chrono::steady_clock::time_point sim_start_time;

    World(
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
        bool hard_deterministic_mode = false,
        bool route_choice_update_gradual = false,
        bool no_cyclic_routing = false);

    ~World();

    void initialize_adj_matrix();
    void update_adj_time_matrix();

    // Update t_max/total_timesteps and resize per-link time-indexed arrays.
    // Must be called before simulation start; the world may be created with a placeholder horizon before the final TMAX is known.
    void set_t_max(double new_t_max);

    // Resolve num_threads into a concrete OpenMP thread count for the num_threads() clause.
    // -1 means all available cores (omp_get_max_threads(), which honours OMP_NUM_THREADS and
    // affinity limits). Returns 1 when OpenMP is disabled at build time.
    int resolve_num_threads() const;

    void duo_update_preference(double weight);
    void duo_update_preference_parallel_work(double weight);
    void route_choice_duo();
    void route_choice_duo_gradual();

    // All-pairs shortest path (Dijkstra from each source).
    // Results are written into rsa_dist / rsa_next.
    void route_search_all(const vector<vector<double>> &adj, double infty);
    void route_search_all_prepare(const vector<vector<double>> &adj, double &infty, bool link_only = false);
    void route_search_all_parallel_work(int nsize, double infty);

    // Route search toward the destinations (see route_graphs).
    void ensure_route_arcs();
    void build_route_graph();
    void route_search_dests_parallel_work();
    void route_search_dest_block(const int *dests, int n_dests);
    void update_route_dests();
    // Recompute the preference row, its active flag and the on-path links of node k from route_graphs and duo_steps.
    void replay_route_preference(int k, vector<double> &pref, char &active, vector<int> &on_path) const;
    // Builders of the attributes that Python keeps for every node pair or every node, called when the bindings read them.
    // route_search_all_pairs fills dist[i][j] and next[i][j] on route graph g, as Python's ROUTECHOICE.dist / next.
    void route_search_all_pairs(const RouteGraph &g, vector<vector<double>> &dist, vector<vector<int>> *next) const;
    vector<vector<double>> route_preference_all() const;
    vector<vector<double>> adj_mat_time_dense() const;
    vector<vector<int>> adj_mat_dense() const;

    // Enumerate k random routes between all reachable node pairs
    map<pair<int,int>, vector<vector<int>>>
        enumerate_k_random_routes_cpp(int k, unsigned int seed);

    // Estimate congestion externality for a route (sum of per-link externalities)
    double estimate_congestion_externality_route(const vector<Link*> &route, double departure_time);

    void print_scenario_stats();
    void print_simple_results();
    void reset_sim_start_time();
    void print_progress_line(double t_print);
    void build_transfer_color_groups();
    void main_loop(double duration_t, double end_t);

    bool check_simulation_ongoing();

    Node *get_node(const string &node_name);
    Link *get_link(const string &link_name);
    Vehicle *get_vehicle_by_index(int index) const;

    size_t vehicle_log_reserve_size;
    bool vehicle_log_mode;

    // Set when Python writes Vehicle::state.
    // Until then a vehicle is in a generation_queue if and only if its state is vsWAIT.
    bool vehicle_state_overridden = false;

    // Helper: return vehicle states as a vector of (name, state_int) pairs
    std::vector<std::pair<std::string, int>> get_all_vehicle_states() const;

    // Build enter_log data: returns (link_id, time, vehicle_index) triples for all vehicle link-entry events.
    // Used by _build_vehicles_enter_log.
    struct EnterLogEntry {
        int link_id;
        double time;
        int vehicle_index;
    };
    std::vector<EnterLogEntry> build_enter_log_data() const;

    // Compact flat SoA log for all vehicles. No home prepend — only actual log entries.
    // n_missing[i] = number of home timesteps before vehicle i's first log entry.
    // Backing buffers are default-initialized unique_ptr<T[]> (no upfront zero-fill) and moved directly to numpy.
    struct CompactFlatLogs {
        size_t total_log = 0;
        size_t total_ltl = 0;
        size_t n_vehicles = 0;
        std::unique_ptr<double[]>  log_t;
        std::unique_ptr<double[]>  log_x;
        std::unique_ptr<double[]>  log_v;
        std::unique_ptr<int[]>     log_state;
        std::unique_ptr<double[]>  log_s;
        std::unique_ptr<int[]>     log_lane;
        std::unique_ptr<int[]>     log_link;
        std::unique_ptr<int64_t[]> offsets;      // size = n_vehicles + 1
        std::unique_ptr<int[]>     n_missing;    // size = n_vehicles
        std::unique_ptr<double[]>  ltl_t;
        std::unique_ptr<int[]>     ltl_id;
        std::unique_ptr<int64_t[]> ltl_offsets;  // size = n_vehicles + 1
    };
    CompactFlatLogs build_all_vehicle_logs_flat_compact() const;

    // Full flat SoA log for all vehicles (includes prepended HOME entries).
    // When int_time is true, log_t is emitted directly as int64_t (log_t_i64) so Python needs no float->int cast.
    struct FullFlatLogs {
        size_t total_log = 0;
        size_t total_ltl = 0;
        size_t n_vehicles = 0;
        bool int_time = false;
        std::unique_ptr<double[]>  log_t_f64;
        std::unique_ptr<int64_t[]> log_t_i64;
        std::unique_ptr<double[]>  log_x;
        std::unique_ptr<double[]>  log_v;
        std::unique_ptr<int[]>     log_state;
        std::unique_ptr<double[]>  log_s;
        std::unique_ptr<int[]>     log_lane;
        std::unique_ptr<int[]>     log_link;
        std::unique_ptr<int64_t[]> offsets;      // size = n_vehicles + 1
        std::unique_ptr<double[]>  ltl_t;
        std::unique_ptr<int[]>     ltl_id;
        std::unique_ptr<int64_t[]> ltl_offsets;  // size = n_vehicles + 1
    };
    FullFlatLogs build_all_vehicle_logs_flat(bool int_time = false) const;
    FullFlatLogs build_vehicle_log_single(int vehicle_index, bool int_time = false) const;

};
