/** @file planner_benchmark.cpp
 * @brief Flies the whole system (mapper, global and local planner) through the benchmark scenes on
 * synthetic data, for every global planner on the log-odds map and on the ESDF, and compares them.
 *
 * Usage: ros2 run path3d planner_benchmark [options]
 *   --csv PATH            where to write the results (default benchmark.csv)
 *   --scenes a,b          scenes to fly (default all: see benchmark_scenes())
 *   --planners a,b        global planners (default all: astar, theta, dijkstra, dstar, rrt, rrt_star, rrt_connect)
 *   --maps a,b            log_odds, esdf (default both)
 *   --resolution M        voxel size, m (default 0.5)
 *   --margin M            the global planner's margin, m (default 1.0); the local planner keeps half of it
 *   --max-distance M      how far the ESDF keeps distances, m (default 2.0)
 *   --runs N              flights per configuration; the times are the medians (default 1)
 *   --paths PATH          also write every flown path (scene,map,planner,x,y,z per cycle)
 *   --scenes-csv PATH     also write the scenes (boxes, start, goal, search bounds), for scripts/plot_scenes.py
 *
 * Each flight is synthetic_flight.hpp's fly(): a depth camera ray-casts the scene boxes, the mapper
 * builds the map as the drone flies, and the planners fly the drone in sim-time lockstep, without
 * threads, ROS or Gazebo. One row per scene, map and planner; columns: outcome, global planner,
 * local planner, mapping, clearance checks, total compute time. Run it with scripts/run_benchmark.sh.
 */
#include "synthetic_flight.hpp"

#include "mapping/esdf_mapper.hpp"
#include "mapping/log_odds_mapper.hpp"
#include "pipeline/factories.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace path3d;

struct Options {
	std::string csv = "benchmark.csv";
	std::vector<std::string> scenes;
	std::vector<std::string> planners{init::kGlobalPlannerNames.begin(), init::kGlobalPlannerNames.end()};
	std::vector<std::string> maps{"log_odds", "esdf"};
	double resolution = 0.5;
	double margin = 1.0;
	double max_distance = 2.0;
	int runs = 1;
	std::string paths;       ///< empty: do not write the flown paths
	std::string scenes_csv;  ///< empty: do not write the scenes
};

std::vector<std::string> split(const std::string& text) {
	std::vector<std::string> parts;
	std::stringstream stream(text);
	for (std::string part; std::getline(stream, part, ',');) {
		if (!part.empty()) parts.push_back(part);
	}
	return parts;
}

bool contains(const std::vector<std::string>& names, const std::string& name) { return std::ranges::find(names, name) != names.end(); }

/// One configuration's result: the first flight's outcome with the median times of all its flights.
struct Row {
	std::string scene;
	std::string map;
	std::string planner;
	FlightResult result;
};

FlightResult median_of(std::vector<FlightResult> flights) {
	FlightResult row = flights.front();
	const auto median = [&](double FlightResult::* field) {
		std::vector<double> values;
		for (const FlightResult& flight : flights) values.push_back(flight.*field);
		row.*field = detail::quantile(values, 0.5);
	};
	for (double FlightResult::* field :
	     {&FlightResult::plan_median_ms, &FlightResult::plan_max_ms, &FlightResult::plan_total_ms, &FlightResult::cycle_median_ms,
	      &FlightResult::cycle_p95_ms, &FlightResult::cycle_max_ms, &FlightResult::local_total_ms, &FlightResult::integrate_median_ms,
	      &FlightResult::update_median_ms, &FlightResult::mapping_total_ms, &FlightResult::check_ns, &FlightResult::check_total_ms,
	      &FlightResult::compute_total_ms}) {
		median(field);
	}
	return row;
}

FlightResult fly_on(const std::string& map, const Scene& scene, const std::string& planner, const Options& options) {
	FlightConfig config;
	config.global.margin = options.margin;
	config.local.global_margin = options.margin;
	config.local.margin = 0.5 * options.margin;
	config.local.caution_margin = std::max(config.local.caution_margin, config.local.margin);
	const LogOddsMapperConfig mapper_config{.resolution = options.resolution, .max_range = 30.0};
	if (map == "esdf") {
		EsdfMapper mapper({.log_odds = mapper_config, .max_distance = options.max_distance});
		return fly<EsdfGridMap>(scene, mapper, planner, config);
	}
	LogOddsMapper mapper(mapper_config);
	return fly<LogOddsGridMap>(scene, mapper, planner, config);
}

void print_header() {
	std::printf("  %-9s %-12s %4s %7s %8s %7s %4s %5s %8s %8s %8s %9s %10s %7s %10s\n", "map", "planner", "arr", "time s", "length",
	            "min clr", "col", "plans", "plan ms", "cycle ms", "map ms", "checks", "check ns", "chk ms", "total ms");
}

void print(const Row& row) {
	const FlightResult& r = row.result;
	std::printf("  %-9s %-12s %4s %7.1f %8.1f %7.2f %4d %5d %8.2f %8.3f %8.1f %9zu %10.1f %7.1f %10.1f\n", row.map.c_str(), row.planner.c_str(),
	            r.arrived ? "yes" : "no", r.flight_time_s, r.flown_length_m, r.min_clearance_m, r.collisions, r.plans, r.plan_median_ms,
	            r.cycle_median_ms, r.mapping_total_ms, r.checks, r.check_ns, r.check_total_ms, r.compute_total_ms);
}

void write_csv_header(std::ostream& csv) {
	csv << "scene,map,planner,arrived,flight_time_s,flown_length_m,climb_m,min_clearance_m,collisions,"
	       "plans,failed_plans,plan_median_ms,plan_max_ms,plan_total_ms,first_path_length_m,waypoints,"
	       "cycles,cycle_median_ms,cycle_p95_ms,cycle_max_ms,local_total_ms,"
	       "integrate_median_ms,update_median_ms,mapping_total_ms,known_voxels,distance_voxels,"
	       "checks,check_ns,check_total_ms,compute_total_ms\n";
}

void write_csv(std::ostream& csv, const Row& row) {
	const FlightResult& r = row.result;
	csv << row.scene << ',' << row.map << ',' << row.planner << ',' << r.arrived << ',' << r.flight_time_s << ',' << r.flown_length_m << ','
	    << r.climb_m << ',' << r.min_clearance_m << ',' << r.collisions << ',' << r.plans << ',' << r.failed_plans << ',' << r.plan_median_ms << ','
	    << r.plan_max_ms << ',' << r.plan_total_ms << ',' << r.first_path_length_m << ',' << r.waypoints << ',' << r.cycles << ','
	    << r.cycle_median_ms << ',' << r.cycle_p95_ms << ',' << r.cycle_max_ms << ',' << r.local_total_ms << ',' << r.integrate_median_ms << ','
	    << r.update_median_ms << ',' << r.mapping_total_ms << ',' << r.known_voxels << ',' << r.distance_voxels << ',' << r.checks << ','
	    << r.check_ns << ',' << r.check_total_ms << ',' << r.compute_total_ms << '\n';
}

/// Every scene as rows of `scene,kind,x0,y0,z0,x1,y1,z1`: kind box (its corners), start, goal
/// (x0-z0) and bounds (the corners of the box the global planners search, see search_bounds()).
void write_scenes(std::ostream& out) {
	out << "scene,kind,x0,y0,z0,x1,y1,z1\n";
	for (const Scene& scene : benchmark_scenes()) {
		for (const Eigen::AlignedBox3d& box : scene.obstacles) {
			out << scene.name << ",box," << box.min().x() << ',' << box.min().y() << ',' << box.min().z() << ',' << box.max().x() << ','
			    << box.max().y() << ',' << box.max().z() << '\n';
		}
		out << scene.name << ",start," << scene.start.x() << ',' << scene.start.y() << ',' << scene.start.z() << ",0,0,0\n";
		out << scene.name << ",goal," << scene.goal.x() << ',' << scene.goal.y() << ',' << scene.goal.z() << ",0,0,0\n";
		/// the box the global planners search, with the default padding and altitudes
		SearchPlannerConfig config;
		config.max_altitude = scene.max_altitude;
		const Eigen::AlignedBox3d bounds = search_bounds(scene.start, scene.goal, config.padding, config.min_altitude, config.max_altitude);
		out << scene.name << ",bounds," << bounds.min().x() << ',' << bounds.min().y() << ',' << bounds.min().z() << ',' << bounds.max().x() << ','
		    << bounds.max().y() << ',' << bounds.max().z() << '\n';
	}
}

int usage() {
	std::cerr << "usage: planner_benchmark [--csv PATH] [--scenes a,b] [--planners a,b] [--maps log_odds,esdf] [--resolution M] [--margin M] "
	             "[--max-distance M] [--runs N] [--paths PATH] [--scenes-csv PATH]\n";
	return 2;
}

}

int main(int argc, char** argv) {
	Options options;
	for (int i = 1; i < argc; ++i) {
		const std::string flag = argv[i];
		if (i + 1 >= argc) return usage();
		const std::string value = argv[++i];
		if (flag == "--csv") options.csv = value;
		else if (flag == "--scenes") options.scenes = split(value);
		else if (flag == "--planners") options.planners = split(value);
		else if (flag == "--maps") options.maps = split(value);
		else if (flag == "--resolution") options.resolution = std::stod(value);
		else if (flag == "--margin") options.margin = std::stod(value);
		else if (flag == "--max-distance") options.max_distance = std::stod(value);
		else if (flag == "--runs") options.runs = std::max(1, std::stoi(value));
		else if (flag == "--paths") options.paths = value;
		else if (flag == "--scenes-csv") options.scenes_csv = value;
		else return usage();
	}
	for (const std::string& planner : options.planners) {
		if (std::ranges::find(init::kGlobalPlannerNames, planner) == init::kGlobalPlannerNames.end()) {
			std::cerr << "unknown planner '" << planner << "'\n";
			return 2;
		}
	}
	for (const std::string& map : options.maps) {
		if (map != "log_odds" && map != "esdf") {
			std::cerr << "unknown map '" << map << "': log_odds | esdf\n";
			return 2;
		}
	}

	std::ofstream csv(options.csv);
	if (!csv) {
		std::cerr << "cannot write " << options.csv << "\n";
		return 1;
	}
	write_csv_header(csv);
	std::ofstream paths;
	if (!options.paths.empty()) {
		paths.open(options.paths);
		if (!paths) {
			std::cerr << "cannot write " << options.paths << "\n";
			return 1;
		}
		paths << "scene,map,planner,x,y,z\n";
	}
	if (!options.scenes_csv.empty()) {
		std::ofstream scenes(options.scenes_csv);
		if (!scenes) {
			std::cerr << "cannot write " << options.scenes_csv << "\n";
			return 1;
		}
		write_scenes(scenes);
	}

#ifdef NDEBUG
	const char* build = "optimized build";
#else
	const char* build = "DEBUG BUILD: times are not comparable";
#endif
	std::printf("Synthetic flights: voxel %.2f m, global margin %.2f m, ESDF max distance %.2f m, %d run(s) per configuration, %s.\n",
	            options.resolution, options.margin, options.max_distance, options.runs, build);
	if (options.max_distance <= options.margin + options.resolution) {
		std::printf("Note: the ESDF answers checks from its distances only for margins below max distance - resolution; "
		            "larger ones fall back to the scan.\n");
	}

	for (const Scene& scene : benchmark_scenes()) {
		if (!options.scenes.empty() && !contains(options.scenes, scene.name)) continue;
		std::printf("\n%s: %s\n", scene.name.c_str(), scene.description.c_str());
		print_header();
		for (const std::string& map : options.maps) {
			for (const std::string& planner : options.planners) {
				std::vector<FlightResult> flights;
				for (int run = 0; run < options.runs; ++run) flights.push_back(fly_on(map, scene, planner, options));
				const Row row{.scene = scene.name, .map = map, .planner = planner, .result = median_of(std::move(flights))};
				print(row);
				write_csv(csv, row);
				csv.flush();
				if (paths.is_open()) {
					for (const Eigen::Vector3d& p : row.result.flown) {
						paths << row.scene << ',' << row.map << ',' << row.planner << ',' << p.x() << ',' << p.y() << ',' << p.z() << '\n';
					}
				}
			}
		}
	}
	std::printf("\nResults written to %s\n", options.csv.c_str());
}
