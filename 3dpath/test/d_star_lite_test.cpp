#include "mapping/log_odds_grid_map.hpp"
#include "pipeline/clients.hpp"
#include "planning/global/algorithms/a_star.hpp"
#include "planning/global/algorithms/d_star_lite.hpp"
#include "planning/global/d_star_lite_global_planner.hpp"
#include "planning/global/global_planner_factory.hpp"
#include "planning/search_spaces/continuous_search_space.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <utility>
#include <vector>

using namespace path3d;

namespace {

using Space = GridMapSearchSpace<LogOddsGridMap, LengthCost>;
using Search = DStarLite<Space, OctileHeuristic>;
static_assert(IncrementalSearchGraph<Space>);

constexpr double kResolution = 0.5;
constexpr float kOccupied = 2.0f;
constexpr float kFree = -2.0f;

/// A box of `size` voxels from `corner`.
std::vector<Eigen::Vector3i> box(const Eigen::Vector3i& corner, const Eigen::Vector3i& size) {
	std::vector<Eigen::Vector3i> voxels;
	for (int x = 0; x < size.x(); ++x) {
		for (int y = 0; y < size.y(); ++y) {
			for (int z = 0; z < size.z(); ++z) voxels.push_back(corner + Eigen::Vector3i(x, y, z));
		}
	}
	return voxels;
}

/**
 * @brief A map that a test changes as the mapper would: by diffs, whose Occupancy changes the map
 * reports (as MapClient's journal would hand them to a planner).
 */
struct Scene {
	LogOddsGridMap map{kResolution};
	std::vector<VoxelChange> changes;  ///< since the last take()

	void set(const std::vector<Eigen::Vector3i>& voxels, float log_odds) {
		LogOddsUpdate update;
		update.resolution = kResolution;
		for (const Eigen::Vector3i& v : voxels) update.cells.push_back({.x = v.x(), .y = v.y(), .z = v.z(), .log_odds = log_odds});
		map.apply(update, changes);
	}
	std::vector<VoxelChange> take() { return std::exchange(changes, {}); }
};

/// A* from scratch on the map as it is now: the reference a repaired D* Lite must match.
SearchResult fresh_a_star(const LogOddsGridMap& map, const Eigen::AlignedBox3d& bounds, double margin, const LengthCost& cost,
                          const Eigen::Vector3i& start, const Eigen::Vector3i& goal) {
	const Space space(map, bounds, margin, true, cost);
	return a_star(space, start, goal, OctileHeuristic{});
}

/// The path goes from neighbor to free neighbor, from `start` to `goal`, and costs `result.cost`.
void expect_valid_path(const Space& space, const SearchResult& result, const Eigen::Vector3i& start, const Eigen::Vector3i& goal) {
	ASSERT_FALSE(result.path.empty());
	EXPECT_EQ(result.path.front(), start);
	EXPECT_EQ(result.path.back(), goal);
	double cost = 0.0;
	for (std::size_t i = 1; i < result.path.size(); ++i) {
		ASSERT_EQ((result.path[i] - result.path[i - 1]).cwiseAbs().maxCoeff(), 1) << "step " << i;
		cost += space.step_cost(result.path[i - 1], result.path[i]);
	}
	EXPECT_NEAR(cost, result.cost, 1e-9 * std::max(1.0, cost));
}

/// A free voxel of `space` near `voxel` (itself if it is free), searched outwards.
Eigen::Vector3i free_near(const Space& space, const Eigen::Vector3i& voxel) {
	for (int r = 0; r < 40; ++r) {
		for (int dx = -r; dx <= r; ++dx) {
			for (int dy = -r; dy <= r; ++dy) {
				for (int dz = -r; dz <= r; ++dz) {
					const Eigen::Vector3i candidate = voxel + Eigen::Vector3i(dx, dy, dz);
					if (space.is_free(candidate)) return candidate;
				}
			}
		}
	}
	return voxel;
}

// --- The search itself ---

/// 40 x 40 x 8 voxels (20 x 20 x 4 m).
const Eigen::AlignedBox3d kSmallBox(Eigen::Vector3d::Zero(), Eigen::Vector3d(19.9, 19.9, 3.9));

/**
 * @brief The test that catches a wrong repair: rounds of "the start moves along the path (or jumps
 * somewhere else), boxes appear (often on the path ahead) and disappear", and after every one the
 * repaired D* Lite must find a path as cheap as A* from scratch on the same map. Returns the
 * expansions of D* Lite and of A* over the rounds after the first.
 */
std::pair<std::size_t, std::size_t> check_repairs_against_a_star(double margin, const LengthCost& cost, bool observes_unknown, unsigned seed) {
	std::mt19937 rng(seed);
	const auto uniform = [&](int low, int high) { return std::uniform_int_distribution<int>(low, high)(rng); };
	const Eigen::Vector3i goal(37, 37, 3);
	Scene scene;
	std::vector<std::vector<Eigen::Vector3i>> boxes;
	const auto add_box = [&](const Eigen::Vector3i& around) {
		const Eigen::Vector3i size(uniform(1, 4), uniform(1, 4), uniform(1, 4));
		Eigen::Vector3i corner = around - size / 2;
		/// never on the goal: it must stay reachable for the comparison to mean something
		if ((corner - goal).cwiseAbs().maxCoeff() < 6) return;
		boxes.push_back(box(corner, size));
		scene.set(boxes.back(), kOccupied);
	};
	for (int i = 0; i < 40; ++i) add_box({uniform(0, 39), uniform(0, 39), uniform(0, 7)});

	Space space(scene.map, kSmallBox, margin, true, cost);
	Search search(space, goal);
	scene.take();
	Eigen::Vector3i start = free_near(space, {2, 2, 3});
	std::vector<Eigen::Vector3i> path;
	std::size_t d_star_expanded = 0;
	std::size_t a_star_expanded = 0;

	for (int round = 0; round < 60; ++round) {
		SCOPED_TRACE("round " + std::to_string(round));
		if (round > 0) {
			/// the start moves a few steps along the path, or (at the goal, or with no path) jumps
			if (path.size() > 1 && uniform(0, 9) > 0) {
				start = path[std::min<std::size_t>(path.size() - 1, uniform(1, 6))];
			} else {
				start = {uniform(0, 39), uniform(0, 39), uniform(0, 7)};
			}
			for (int i = uniform(1, 3); i > 0; --i) {
				const bool on_path = path.size() > 3 && uniform(0, 1) == 0;
				add_box(on_path ? path[uniform(2, static_cast<int>(path.size()) - 1)] : Eigen::Vector3i(uniform(0, 39), uniform(0, 39), uniform(0, 7)));
			}
			if (!boxes.empty() && uniform(0, 2) == 0) {
				const std::size_t gone = uniform(0, static_cast<int>(boxes.size()) - 1);
				scene.set(boxes[gone], kFree);
				boxes.erase(boxes.begin() + static_cast<long>(gone));
			}
			if (observes_unknown) {
				std::vector<Eigen::Vector3i> seen;
				for (int i = 0; i < 200; ++i) seen.push_back({uniform(0, 39), uniform(0, 39), uniform(0, 7)});
				scene.set(seen, kFree);
			}
			repair(space, search, scene.take());
		}
		start = free_near(space, start);
		search.move_start(start);
		const SearchResult repaired = search.plan();
		const SearchResult fresh = fresh_a_star(scene.map, kSmallBox, margin, cost, start, goal);
		EXPECT_EQ(repaired.found(), fresh.found());
		if (fresh.found() && repaired.found()) {
			EXPECT_NEAR(repaired.cost, fresh.cost, 1e-6 * fresh.cost);
			expect_valid_path(space, repaired, start, goal);
		}
		if (round > 0) {
			d_star_expanded += repaired.expanded;
			a_star_expanded += fresh.expanded;
		}
		path = repaired.path;
	}
	return {d_star_expanded, a_star_expanded};
}

}

TEST(DStarLite, FindsTheSameCostAsAStarOnAFixedMap) {
	for (unsigned seed = 1; seed <= 5; ++seed) {
		SCOPED_TRACE("seed " + std::to_string(seed));
		std::mt19937 rng(seed);
		Scene scene;
		for (int i = 0; i < 60; ++i) {
			const Eigen::Vector3i corner(std::uniform_int_distribution<int>(4, 33)(rng), std::uniform_int_distribution<int>(4, 33)(rng), 0);
			scene.set(box(corner, {3, 3, 6}), kOccupied);
		}
		Space space(scene.map, kSmallBox, 0.5, true);
		const Eigen::Vector3i start(1, 1, 3);
		const Eigen::Vector3i goal(38, 38, 3);
		Search search(space, goal);
		search.move_start(start);
		const SearchResult result = search.plan();
		const SearchResult reference = fresh_a_star(scene.map, kSmallBox, 0.5, {}, start, goal);
		ASSERT_TRUE(reference.found());
		ASSERT_TRUE(result.found());
		EXPECT_NEAR(result.cost, reference.cost, 1e-9 * reference.cost);
		expect_valid_path(space, result, start, goal);
	}
}

TEST(DStarLite, RepairedPathsCostWhatAStarFindsAfterEveryChange) {
	const auto [d_star, a_star] = check_repairs_against_a_star(0.5, {}, false, 7);
	std::printf("[ dstar    ] 59 replans: D* Lite expanded %zu nodes, A* from scratch %zu\n", d_star, a_star);
	EXPECT_LT(d_star, a_star);
}

TEST(DStarLite, RepairsMatchAStarWithoutAMargin) {
	for (unsigned seed = 11; seed <= 13; ++seed) check_repairs_against_a_star(0.0, {}, false, seed);
}

TEST(DStarLite, RepairsMatchAStarWhenClimbingCostsMore) {
	/// the steps into a voxel cost something else than the steps out of it
	for (unsigned seed = 21; seed <= 23; ++seed) check_repairs_against_a_star(0.5, {.climb_cost = 1.0}, false, seed);
}

TEST(DStarLite, RepairsMatchAStarWhenSeenSpaceIsCheaper) {
	/// with unknown_cost above 1, the free space the camera clears changes the costs too
	for (unsigned seed = 31; seed <= 33; ++seed) check_repairs_against_a_star(0.5, {.unknown_cost = 2.0}, true, seed);
}

TEST(DStarLite, StartAtTheGoalIsAPathOfOneVoxel) {
	Scene scene;
	Space space(scene.map, kSmallBox, 0.5, true);
	Search search(space, {5, 5, 3});
	search.move_start({5, 5, 3});
	const SearchResult result = search.plan();
	ASSERT_TRUE(result.found());
	EXPECT_EQ(result.path, std::vector<Eigen::Vector3i>{Eigen::Vector3i(5, 5, 3)});
	EXPECT_DOUBLE_EQ(result.cost, 0.0);
}

TEST(DStarLite, FindsNoPathToAWalledInGoalAndFindsItWhenTheWallOpens) {
	Scene scene;
	/// a shell around the goal (30, 30, 3)
	std::vector<Eigen::Vector3i> shell;
	for (const Eigen::Vector3i& v : box({26, 26, 0}, {9, 9, 8})) {
		if ((v - Eigen::Vector3i(30, 30, 3)).cwiseAbs().maxCoeff() >= 3) shell.push_back(v);
	}
	scene.set(shell, kOccupied);
	Space space(scene.map, kSmallBox, 0.0, true);
	Search search(space, {30, 30, 3});
	scene.take();
	search.move_start({2, 2, 3});
	EXPECT_FALSE(search.plan().found());

	/// a door in the shell
	scene.set(box({26, 29, 2}, {3, 3, 3}), kFree);
	repair(space, search, scene.take());
	search.move_start({3, 3, 3});
	const SearchResult opened = search.plan();
	ASSERT_TRUE(opened.found());
	EXPECT_NEAR(opened.cost, fresh_a_star(scene.map, kSmallBox, 0.0, {}, {3, 3, 3}, {30, 30, 3}).cost, 1e-9);
}

TEST(DStarLite, GoesOnWhereMaxExpansionsStoppedIt) {
	Scene scene;
	scene.set(box({20, 0, 0}, {1, 36, 8}), kOccupied);
	Space space(scene.map, kSmallBox, 0.5, true);
	Search search(space, {38, 2, 3});
	search.move_start({2, 2, 3});
	EXPECT_FALSE(search.plan(50).found());
	const SearchResult result = search.plan();
	ASSERT_TRUE(result.found());
	EXPECT_NEAR(result.cost, fresh_a_star(scene.map, kSmallBox, 0.5, {}, {2, 2, 3}, {38, 2, 3}).cost, 1e-9);
}

TEST(DStarLite, OnlyChangesThatMatterTouchTheSearch) {
	Scene scene;
	Space plain(scene.map, kSmallBox, 0.5, true);
	Space careful(scene.map, kSmallBox, 0.5, true, {.unknown_cost = 2.0});
	Search plain_search(plain, {38, 38, 3});
	Search careful_search(careful, {38, 38, 3});
	for (Search* search : {&plain_search, &careful_search}) {
		search->move_start({2, 2, 3});
		ASSERT_TRUE(search->plan().found());
	}
	/// the camera clears free space: no step cost changes, unless unknown space costs more
	scene.set(box({10, 10, 2}, {3, 3, 1}), kFree);
	const std::vector<VoxelChange> seen = scene.take();
	EXPECT_TRUE(forget_changed(plain, plain_search, seen).empty());
	EXPECT_FALSE(forget_changed(careful, careful_search, seen).empty());

	/// an obstacle where the search has been touches it; one where it has not been, does not
	scene.set({{20, 20, 3}}, kOccupied);
	EXPECT_FALSE(forget_changed(plain, plain_search, scene.take()).empty());
	scene.set({{30, 2, 6}}, kOccupied);
	EXPECT_TRUE(forget_changed(plain, plain_search, scene.take()).empty());
	/// but an obstacle that goes away may open a way anywhere
	scene.set({{30, 2, 6}}, kFree);
	EXPECT_FALSE(forget_changed(plain, plain_search, scene.take()).empty());
}

// --- A flight: the map is discovered on the way ---

TEST(DStarLite, FlightThroughADiscoveredCityReplansWithFewerExpansionsThanAStar) {
	/// a city of 120 x 120 x 12 voxels (60 x 60 x 6 m): blocks of buildings with streets between
	const Eigen::AlignedBox3d bounds(Eigen::Vector3d::Zero(), Eigen::Vector3d(59.9, 59.9, 5.9));
	std::mt19937 rng(3);
	const auto uniform = [&](int low, int high) { return std::uniform_int_distribution<int>(low, high)(rng); };
	LogOddsGridMap world(kResolution);
	{
		LogOddsUpdate city;
		city.resolution = kResolution;
		for (int bx = 6; bx < 112; bx += 14) {
			for (int by = 6; by < 112; by += 14) {
				if (uniform(0, 5) == 0) continue;
				for (const Eigen::Vector3i& v : box({bx + uniform(0, 2), by + uniform(0, 2), 0}, {uniform(6, 10), uniform(6, 10), uniform(6, 12)})) {
					city.cells.push_back({.x = v.x(), .y = v.y(), .z = v.z(), .log_odds = kOccupied});
				}
			}
		}
		world.apply(city);
	}

	/// the drone sees `kSight` voxels around it; the planners know only what it has seen
	constexpr int kSight = 16;
	Scene known;
	Space space(known.map, bounds, 0.5, true);
	const Eigen::Vector3i goal(117, 117, 4);
	Search search(space, goal);
	Eigen::Vector3i drone(2, 2, 4);
	std::size_t d_star_expanded = 0;
	std::size_t a_star_expanded = 0;
	double d_star_ms = 0.0;
	double a_star_ms = 0.0;
	int plans = 0;
	using Clock = std::chrono::steady_clock;
	const auto ms_since = [](Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); };

	while (drone != goal && plans < 400) {
		LogOddsUpdate seen;
		seen.resolution = kResolution;
		for (int dx = -kSight; dx <= kSight; ++dx) {
			for (int dy = -kSight; dy <= kSight; ++dy) {
				for (int dz = -kSight; dz <= kSight; ++dz) {
					if (dx * dx + dy * dy + dz * dz > kSight * kSight) continue;
					const Eigen::Vector3i v = drone + Eigen::Vector3i(dx, dy, dz);
					const bool occupied = world.occupancy_at(v) == Occupancy::Occupied;
					seen.cells.push_back({.x = v.x(), .y = v.y(), .z = v.z(), .log_odds = occupied ? kOccupied : kFree});
				}
			}
		}
		known.map.apply(seen, known.changes);

		const Clock::time_point d_star_start = Clock::now();
		if (plans > 0) repair(space, search, known.take());
		known.changes.clear();
		search.move_start(drone);
		const SearchResult repaired = search.plan();
		d_star_ms += ms_since(d_star_start);

		const Clock::time_point a_star_start = Clock::now();
		const SearchResult fresh = fresh_a_star(known.map, bounds, 0.5, {}, drone, goal);
		a_star_ms += ms_since(a_star_start);

		ASSERT_TRUE(fresh.found()) << "plan " << plans;
		ASSERT_TRUE(repaired.found()) << "plan " << plans;
		EXPECT_NEAR(repaired.cost, fresh.cost, 1e-6 * fresh.cost) << "plan " << plans;
		if (plans > 0) {
			d_star_expanded += repaired.expanded;
			a_star_expanded += fresh.expanded;
		}
		++plans;
		/// 4 voxels along the path: well inside what the drone has seen
		drone = repaired.path[std::min<std::size_t>(repaired.path.size() - 1, 4)];
	}
	EXPECT_EQ(drone, goal);
	std::printf("[ dstar    ] flight: %d plans; after the first: D* Lite %zu expansions, A* %zu; all plans: D* Lite %.1f ms, A* %.1f ms\n",
	            plans, d_star_expanded, a_star_expanded, d_star_ms, a_star_ms);
	EXPECT_LT(d_star_expanded, a_star_expanded);
}

TEST(DStarLite, LongDetourReplansFarFasterThanAStar) {
	/// 160 x 160 x 12 voxels (80 x 80 x 6 m); a wall of 70 m between the drone and the goal, known
	/// from the start; every third plan a small obstacle appears near the drone. A* searches the
	/// whole way around the wall again every time; D* Lite repairs a few voxels.
	const Eigen::AlignedBox3d bounds(Eigen::Vector3d::Zero(), Eigen::Vector3d(79.9, 79.9, 5.9));
	Scene known;
	known.set(box({0, 80, 0}, {140, 2, 12}), kOccupied);
	known.take();
	Space space(known.map, bounds, 0.5, true);
	const Eigen::Vector3i goal(20, 150, 5);
	Search search(space, goal);
	std::mt19937 rng(5);
	const auto uniform = [&](int low, int high) { return std::uniform_int_distribution<int>(low, high)(rng); };
	using Clock = std::chrono::steady_clock;
	const auto ms_since = [](Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); };
	Eigen::Vector3i drone(20, 10, 5);
	std::size_t d_star_expanded = 0;
	std::size_t a_star_expanded = 0;
	double d_star_ms = 0.0;
	double a_star_ms = 0.0;
	for (int plan = 0; plan < 8; ++plan) {
		if (plan > 0 && plan % 3 == 0) known.set(box(drone + Eigen::Vector3i(uniform(4, 10), uniform(4, 10), -drone.z()), {3, 3, 12}), kOccupied);
		const Clock::time_point d_star_start = Clock::now();
		if (plan > 0) repair(space, search, known.take());
		search.move_start(drone);
		const SearchResult repaired = search.plan();
		d_star_ms += ms_since(d_star_start);
		const Clock::time_point a_star_start = Clock::now();
		const SearchResult fresh = fresh_a_star(known.map, bounds, 0.5, {}, drone, goal);
		a_star_ms += ms_since(a_star_start);
		ASSERT_TRUE(repaired.found());
		ASSERT_TRUE(fresh.found());
		EXPECT_NEAR(repaired.cost, fresh.cost, 1e-6 * fresh.cost);
		if (plan > 0) {
			d_star_expanded += repaired.expanded;
			a_star_expanded += fresh.expanded;
		}
		drone = repaired.path[std::min<std::size_t>(repaired.path.size() - 1, 6)];
	}
	std::printf("[ dstar    ] detour: 8 plans; after the first: D* Lite %zu expansions, A* %zu; all plans: D* Lite %.1f ms, A* %.1f ms\n",
	            d_star_expanded, a_star_expanded, d_star_ms, a_star_ms);
	EXPECT_LT(d_star_expanded * 10, a_star_expanded);
}

// --- The global planner ---

namespace {

/// The map, the planner's copy of it, and the drone pose.
struct World {
	Topic<LogOddsGridMap::Update> updates;
	Topic<StampedPose> poses;
	MapClient<LogOddsGridMap> map{updates};
	UavClient uav{poses};
	std::uint64_t version = 0;

	/// Publishes the cells as the next update (the first one a keyframe).
	void publish(const std::vector<Eigen::Vector3i>& voxels, float log_odds) {
		LogOddsUpdate update;
		update.keyframe = version == 0;
		update.from_version = version;
		update.to_version = ++version;
		update.resolution = kResolution;
		for (const Eigen::Vector3i& v : voxels) update.cells.push_back({.x = v.x(), .y = v.y(), .z = v.z(), .log_odds = log_odds});
		updates.publish(update);
	}
};

ReplanRequest request_from(const Eigen::Vector3d& position) {
	ReplanRequest request;
	request.position = position;
	return request;
}

/// Every segment of the path keeps away from occupied voxels.
void expect_clear(const LogOddsGridMap& map, const GlobalPath& path) {
	const ContinuousSearchSpace<LogOddsGridMap> space(map, Eigen::AlignedBox3d(Eigen::Vector3d::Constant(-100), Eigen::Vector3d::Constant(100)), 0.0, true);
	for (std::size_t i = 1; i < path.waypoints.size(); ++i) {
		EXPECT_TRUE(space.segment_free(path.waypoints[i - 1], path.waypoints[i])) << "segment " << i;
	}
}

/// A wall across the line y = 0 at x 5-5.5 m, from y -5 to 5 m and up to 6 m.
std::vector<Eigen::Vector3i> wall() { return box({10, -10, 0}, {1, 20, 12}); }

}

TEST(DStarLiteGlobalPlanner, PlansAroundAWall) {
	World world;
	world.publish(wall(), kOccupied);
	DStarLiteGlobalPlanner<LogOddsGridMap> planner(world.map, world.uav, {10, 0, 2});
	ASSERT_TRUE(planner.prepare());
	const GlobalPath path = planner.plan(request_from({0, 0, 2}));
	ASSERT_EQ(path.status, PlanStatus::Ok);
	EXPECT_EQ(path.waypoints.front(), Eigen::Vector3d(0, 0, 2));
	EXPECT_EQ(path.waypoints.back(), Eigen::Vector3d(10, 0, 2));
	expect_clear(world.map.map(), path);
}

TEST(DStarLiteGlobalPlanner, RepairsItsPathWhenAWallAppears) {
	World world;
	world.publish({}, kOccupied);
	/// never starting over: the search after one straight path is small, and the wall touches most of it
	DStarLiteGlobalPlanner<LogOddsGridMap> planner(world.map, world.uav, {10, 0, 2}, {}, DStarLiteConfig{.restart_share = 1e9});
	ASSERT_TRUE(planner.prepare());
	const GlobalPath straight = planner.plan(request_from({0, 0, 2}));
	ASSERT_EQ(straight.status, PlanStatus::Ok);
	EXPECT_EQ(straight.waypoints.size(), 2u);

	world.publish(wall(), kOccupied);
	ASSERT_TRUE(planner.prepare());
	const GlobalPath around = planner.plan(request_from({1, 0, 2}));
	ASSERT_EQ(around.status, PlanStatus::Ok);
	EXPECT_GT(around.waypoints.size(), 2u);
	expect_clear(world.map.map(), around);
	/// repaired, not searched again
	EXPECT_EQ(planner.restart_count(), 1u);
}

TEST(DStarLiteGlobalPlanner, StartsOverWhenTheDroneLeavesItsBox) {
	World world;
	world.publish(wall(), kOccupied);
	DStarLiteGlobalPlanner<LogOddsGridMap> planner(world.map, world.uav, {10, 0, 2});
	ASSERT_TRUE(planner.prepare());
	ASSERT_EQ(planner.plan(request_from({0, 0, 2})).status, PlanStatus::Ok);
	/// the box reaches DStarLiteConfig::padding (20 m) past the start
	const GlobalPath far = planner.plan(request_from({-40, 0, 2}));
	ASSERT_EQ(far.status, PlanStatus::Ok);
	expect_clear(world.map.map(), far);
	EXPECT_EQ(planner.restart_count(), 2u);
}

TEST(DStarLiteGlobalPlanner, FailsForAWalledInGoalAndRecoversWhenItOpens) {
	World world;
	std::vector<Eigen::Vector3i> shell;
	for (const Eigen::Vector3i& v : box({14, -6, 0}, {13, 13, 13})) {
		if ((v - Eigen::Vector3i(20, 0, 6)).cwiseAbs().maxCoeff() >= 4) shell.push_back(v);
	}
	world.publish(shell, kOccupied);
	DStarLiteGlobalPlanner<LogOddsGridMap> planner(world.map, world.uav, {10.25, 0.25, 3.25}, SearchPlannerConfig{.max_expansions = 200000});
	ASSERT_TRUE(planner.prepare());
	EXPECT_EQ(planner.plan(request_from({0, 0, 3})).status, PlanStatus::Failed);

	world.publish(box({14, -1, 5}, {3, 3, 3}), kFree);
	ASSERT_TRUE(planner.prepare());
	const GlobalPath opened = planner.plan(request_from({0, 0, 3}));
	ASSERT_EQ(opened.status, PlanStatus::Ok);
	expect_clear(world.map.map(), opened);
}

TEST(GlobalPlannerFactory, MakesDStarLite) {
	World world;
	EXPECT_TRUE(make_global_planner("dstar", world.map, world.uav, {10, 0, 2}));
	EXPECT_TRUE(make_global_planner("d_star_lite", world.map, world.uav, {10, 0, 2}));
}
