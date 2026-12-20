#pragma once

#include "core/communication.hpp"
#include "core/config.hpp"
#include "core/logging.hpp"
#include "core/types.hpp"
#include "io/reader.hpp"
#include "io/vehicle.hpp"
#include "mapping/mapper.hpp"
#include "pipeline/clients.hpp"
#include "pipeline/threads.hpp"
#include "planning/core/global_planner.hpp"
#include "planning/core/local_planner.hpp"

#include <Eigen/Core>

#include <atomic>
#include <cassert>
#include <chrono>
#include <concepts>
#include <csignal>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <thread>
#include <type_traits>

/// The whole flying pipeline in one object: the app passes one factory per swappable component
/// (mapper, reader, vehicle, global and local planner) and Pipeline builds and wires everything else.
namespace path3d {

namespace detail {

/// SIGINT sets the returned flag. Installed after the reader: rclcpp::init installs its own handler.
inline const std::atomic<bool>& install_interrupt_handler() {
	static_assert(std::atomic<bool>::is_always_lock_free, "the flag is set from a signal handler");
	static std::atomic<bool> interrupted{false};
	std::signal(SIGINT, [](int) { interrupted = true; });
	return interrupted;
}

}

/**
 * @brief The flying pipeline: sensors, map, planners, vehicle and commander, wired in the right order.
 *
 * The constructor calls the factories for everything that runs before there is a goal (mapper,
 * reader, vehicle), starts mapping and the commander, and installs the Ctrl-C handler.
 * wait_until_ready() waits for a flying drone that takes our setpoints; fly_to() calls the planner
 * factories for a goal and starts the planning threads. run_pipeline() runs the usual main loop
 * around it; an app can also keep its own. Logging (add consumers to logger()) and visualizers
 * (built from the topics below, after the Pipeline) belong to the app.
 *
 * Members are declared in dependency order and destroyed in reverse: planning threads, planners,
 * commander (which sends a last hold), vehicle, reader, logger, clients, mapping.
 *
 * @tparam M The map the mapper builds and the planners read.
 */
template <ReplicatedMap M>
class Pipeline {
public:
	using Map = M;
	using GlobalPlannerT = GlobalPlanner<M>;
	using LocalPlannerT = LocalPlanner<M>;
	using GlobalThread = GlobalPlanningThread<M>;
	using LocalThread = LocalPlanningThread<M>;

	/// How to build each swappable component from what Pipeline owns. Every factory must be set.
	struct Factories {
		std::function<std::unique_ptr<Mapper<M>>()> mapper;
		std::function<std::unique_ptr<Reader>(SensorTopics& out)> reader;
		std::function<std::unique_ptr<Vehicle>(Topic<StampedPose>& world_pose, Topic<VehicleState>& state_out)> vehicle;
		std::function<std::unique_ptr<GlobalPlannerT>(MapClient<M>& map, UavClient& uav, const Eigen::Vector3d& goal)> global_planner;
		std::function<std::unique_ptr<LocalPlannerT>(MapClient<M>& map, UavClient& uav)> local_planner;
	};

	/// @param config Settings of the threads, clients and commander.
	explicit Pipeline(Factories factories, PipelineConfig config = {})
	    : m_factories(std::move(factories)),
	      m_config(std::move(config)),
	      m_latest_state(m_vehicle_state.subscribe_latest()),
	      m_mapper(m_factories.mapper()),
	      m_mapping(m_sensors, *m_mapper, m_map_updates, m_config.mapping),
	      m_uav(m_sensors.pose),
	      m_global_uav(m_sensors.pose),
	      m_local_uav(m_sensors.pose),
	      m_global_map(m_map_updates, m_config.global_planning.map_client),
	      m_local_map(m_map_updates, m_config.local_planning.map_client),
	      m_reader(m_factories.reader(m_sensors)),
	      m_vehicle(m_factories.vehicle(m_sensors.pose, m_vehicle_state)),
	      m_commander(*m_vehicle, m_trajectories, m_vehicle_state, m_sensors.pose, m_config.commander),
	      m_interrupted(detail::install_interrupt_handler()) {
		assert(m_factories.global_planner && m_factories.local_planner && "every factory must be set");
		m_mapping.start();
		m_commander.start();
	}

	~Pipeline() { stop(); }
	Pipeline(const Pipeline&) = delete;
	Pipeline& operator=(const Pipeline&) = delete;

	/// Waits until the drone flies and takes our setpoints (connected, armed, frames known, External
	/// mode, a pose), printing what it waits for every `period`. False if Ctrl-C came first.
	bool wait_until_ready(std::chrono::milliseconds period = std::chrono::seconds(2)) {
		while (!interrupted()) {
			const auto state = vehicle_state();
			const bool pose = m_uav.pose().has_value();
			if (state && pose && state->connected && state->armed && state->frames_ready && state->mode == FlightMode::External) return true;
			std::cout << "waiting for a flying drone in GUIDED mode (connected: " << (state && state->connected) << ", armed: " << (state && state->armed)
			          << ", mode: " << (state ? to_string(state->mode) : "unknown") << ", pose: " << pose
			          << ", frames ready: " << (state && state->frames_ready) << ")\n";
			std::this_thread::sleep_for(period);
		}
		return false;
	}

	/// Builds the planners for `goal` and starts their threads. Call once.
	void fly_to(const Eigen::Vector3d& goal) {
		assert(!m_global_thread && "fly_to() called twice");
		m_goal = goal;
		m_global_planner = m_factories.global_planner(m_global_map, m_global_uav, goal);
		m_local_planner = m_factories.local_planner(m_local_map, m_local_uav);
		m_global_thread.emplace(*m_global_planner, m_pipe, std::nullopt, m_config.global_planning);
		m_local_thread.emplace(*m_local_planner, m_pipe, m_trajectories, m_config.local_planning);
		m_global_thread->start();
		m_local_thread->start();
	}

	/// Stops the planning threads, then the commander (which sends a last hold). Safe to repeat.
	void stop() {
		if (m_local_thread) m_local_thread->stop();
		if (m_global_thread) m_global_thread->stop();
		m_commander.stop();
	}

	/// The goal fly_to() got, or nullopt before it.
	const std::optional<Eigen::Vector3d>& goal() const { return m_goal; }

	/// True once Ctrl-C was pressed.
	bool interrupted() const { return m_interrupted; }

	/// The newest vehicle status, or nullopt before the vehicle published one.
	std::optional<VehicleState> vehicle_state() const {
		const Msg<VehicleState> state = m_latest_state->latest();
		if (!state) return std::nullopt;
		return *state;
	}

	/// True while the drone takes our setpoints: armed and in External mode.
	bool flying() const {
		const auto state = vehicle_state();
		return state && state->armed && state->mode == FlightMode::External;
	}

	/// The app's own view of the drone pose.
	UavClient& uav() { return m_uav; }
	/// Add the app's log consumers here; call logger().process() from the app loop.
	Logger& logger() { return m_logger; }
	SensorTopics& sensors() { return m_sensors; }
	Topic<typename M::Update>& map_updates() { return m_map_updates; }
	Topic<Trajectory>& trajectories() { return m_trajectories; }
	PlanPipe& routes() { return m_pipe; }
	CommanderThread& commander() { return m_commander; }
	MappingThread<M>& mapping() { return m_mapping; }

	GlobalThread& global_thread() { return *m_global_thread; }
	LocalThread& local_thread() { return *m_local_thread; }

private:
	Factories m_factories;
	PipelineConfig m_config;
	SensorTopics m_sensors;
	Topic<typename M::Update> m_map_updates;
	Topic<Trajectory> m_trajectories;
	PlanPipe m_pipe;
	Topic<VehicleState> m_vehicle_state;
	std::shared_ptr<LatestSlot<VehicleState>> m_latest_state;
	std::unique_ptr<Mapper<M>> m_mapper;
	MappingThread<M> m_mapping;
	UavClient m_uav;
	UavClient m_global_uav;
	UavClient m_local_uav;
	MapClient<M> m_global_map;
	MapClient<M> m_local_map;
	Logger m_logger;
	std::unique_ptr<Reader> m_reader;
	std::unique_ptr<Vehicle> m_vehicle;
	CommanderThread m_commander;
	const std::atomic<bool>& m_interrupted;
	std::unique_ptr<GlobalPlannerT> m_global_planner;
	std::unique_ptr<LocalPlannerT> m_local_planner;
	std::optional<GlobalThread> m_global_thread;
	std::optional<LocalThread> m_local_thread;
	std::optional<Eigen::Vector3d> m_goal;
};

/// How run_pipeline() ended.
enum class RunEnd {
	NotReady,    ///< Ctrl-C before the drone was ready: it never flew.
	Interrupted, ///< Ctrl-C while flying.
	Disarmed,    ///< The drone was disarmed (for example after a crash).
	LeftGuided,  ///< The drone left GUIDED mode (another mode was chosen).
	Done,        ///< on_tick asked to stop.
};

inline const char* to_string(RunEnd end) {
	switch (end) {
		case RunEnd::NotReady: return "stopped before the drone was ready";
		case RunEnd::Interrupted: return "stopped (Ctrl-C)";
		case RunEnd::Disarmed: return "stopped: the drone was disarmed (a crash?)";
		case RunEnd::LeftGuided: return "stopped: the drone left GUIDED mode";
		case RunEnd::Done: return "done";
	}
	return "unknown";
}

/// Settings of run_pipeline().
struct RunOptions {
	PipelineConfig config = {};                                   ///< Settings of the Pipeline.
	std::chrono::milliseconds period = std::chrono::milliseconds(100);  ///< How often on_tick runs.
};

namespace detail {

/// The default on_end of run_pipeline(): does nothing.
struct IgnoreEnd {
	template <class... Args>
	void operator()(Args&&...) const {}
};

}

/// A goal: a point, or a callable that makes it from where the drone is when it is ready. Give the
/// callable a `-> Eigen::Vector3d` return type: an Eigen expression returned by `auto` can point to
/// temporaries that are gone.
template <class G>
concept GoalSource = std::same_as<std::remove_cvref_t<G>, Eigen::Vector3d> || std::is_invocable_r_v<Eigen::Vector3d, G&, const Eigen::Vector3d&>;

/**
 * @brief Flies a Pipeline built from `factories` to `goal`, until Ctrl-C, the drone stops taking our
 * setpoints, or on_tick returns false.
 *
 * 1. Builds the Pipeline, then calls `attach(pipeline)`. What attach returns (visualizers, log
 *    consumers, the app's state) lives until the end and is destroyed before the Pipeline.
 * 2. Waits for a flying drone, makes the goal (calling `goal(start)` if it is a callable) and calls
 *    fly_to().
 * 3. Every `options.period`: processes the logs, checks that the drone still flies, and calls
 *    `on_tick(pipeline, attached)`.
 * 4. Stops the Pipeline, processes the last logs and calls `on_end(pipeline, attached, end)`.
 *
 * It reads no command line and prints nothing but what the Pipeline prints while waiting.
 */
template <ReplicatedMap M, class Attach, class Tick, class End = detail::IgnoreEnd>
    requires std::invocable<Attach&, Pipeline<M>&> && std::predicate<Tick&, Pipeline<M>&, std::invoke_result_t<Attach&, Pipeline<M>&>&> &&
             std::invocable<End&, Pipeline<M>&, std::invoke_result_t<Attach&, Pipeline<M>&>&, RunEnd>
RunEnd run_pipeline(typename Pipeline<M>::Factories factories, GoalSource auto goal, const RunOptions& options, Attach attach, Tick on_tick, End on_end = {}) {
	Pipeline<M> pipeline(std::move(factories), options.config);
	auto attached = attach(pipeline);
	const RunEnd end = [&] {
		if (!pipeline.wait_until_ready()) return RunEnd::NotReady;
		// The callable first: Eigen's catch-all constructor makes anything look convertible to a vector.
		if constexpr (std::is_invocable_v<decltype(goal)&, const Eigen::Vector3d&>) {
			pipeline.fly_to(goal(*pipeline.uav().position()));
		} else {
			pipeline.fly_to(goal);
		}
		while (!pipeline.interrupted()) {
			pipeline.logger().process();
			if (!pipeline.flying()) {
				const auto state = pipeline.vehicle_state();
				return state && !state->armed ? RunEnd::Disarmed : RunEnd::LeftGuided;
			}
			if (!on_tick(pipeline, attached)) return RunEnd::Done;
			std::this_thread::sleep_for(options.period);
		}
		return RunEnd::Interrupted;
	}();
	pipeline.stop();
	pipeline.logger().process();
	on_end(pipeline, attached, end);
	return end;
}

}
