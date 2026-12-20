#pragma once

#include "core/types.hpp"
#include "planning/global/algorithms/a_star.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <optional>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

namespace path3d {

/**
 * @brief A SearchGraph that an incremental search can keep across changes of the costs:
 *   - its neighbors are mutual: if b is a neighbor of a, a is a neighbor of b;
 *   - step_cost(from, to): the cost of the step between two neighbors in that direction
 *     (infinity when either is not free). for_each_neighbor() gives the steps out of a node; an
 *     incremental search also needs the steps into it, which may cost something else (climbing).
 */
template <class G>
concept IncrementalSearchGraph = SearchGraph<G> && requires(const G& graph, const Eigen::Vector3i& node) {
	{ graph.step_cost(node, node) } -> std::convertible_to<double>;
};

/**
 * @brief D* Lite (Koenig and Likhachev, 2002, the optimized version): a shortest path search
 * that is repaired, not repeated, when the start moves or step costs change.
 *
 * It searches backwards, from the goal, and keeps for every node it has reached g, its cost to
 * the goal, and rhs, the cost through its best neighbor. A node with g != rhs is inconsistent and
 * waits in the queue; a search makes the nodes that matter for the start consistent, and the path
 * then goes from the start to the neighbor with the least step cost + g, to the goal.
 *
 * The costs to the goal do not depend on the start, so when the start moves they stay valid:
 * only the queue order uses the start (through the heuristic), and instead of reordering the
 * queue, km grows by how far the start moved (a lower bound for every key). When step costs
 * change, update_node() recomputes rhs of the nodes whose steps out changed, and the next search
 * spreads only what that changes. Compared to A* from scratch, a replan after a local change
 * expands far fewer nodes.
 *
 * The heuristic must be consistent (h(a, c) <= step cost(a, b) + h(b, c)), as OctileHeuristic is
 * for LengthCost: km relies on it. The queue removes entries lazily: a node keeps the key it is
 * queued with, and older entries for it are skipped. Nodes are created on first reach, so the
 * memory grows with the part of the graph the searches touched, not with its bounds.
 *
 * Keep the graph alive and unchanged except through update_node(): the search holds a reference.
 */
template <IncrementalSearchGraph G, SearchHeuristic H>
class DStarLite {
public:
	/**
	 * @param graph The graph; kept by reference.
	 * @param goal Where every path ends; fixed for the life of the search.
	 * @param heuristic A consistent heuristic.
	 */
	DStarLite(const G& graph, Eigen::Vector3i goal, H heuristic = {})
	    : m_graph(graph), m_goal(std::move(goal)), m_heuristic(std::move(heuristic)) {}

	/// Sets the start of the paths; a moved start shifts the keys (km) instead of reordering the queue.
	void move_start(const Eigen::Vector3i& start) {
		if (!m_start) {
			m_start = start;
			NodeState& goal = state(m_goal);
			goal.rhs = 0.0;
			update_vertex(m_goal, goal);
			return;
		}
		m_km += m_heuristic(*m_start, start);
		m_start = start;
	}

	/// The steps out of `node` may cost something else now (because it or a neighbor changed):
	/// recomputes its rhs and queues it if that makes it inconsistent. Cheap for a node the search
	/// never reached that is still unreachable.
	void update_node(const Eigen::Vector3i& node) {
		/// before the first search there is nothing to repair: it will see the graph as it is
		if (!m_start || node == m_goal) return;
		const double rhs = best_through_neighbors(node);
		const auto it = m_states.find(node);
		if (it == m_states.end()) {
			if (rhs == kInfinity) return;
			NodeState& created = state(node);
			created.rhs = rhs;
			update_vertex(node, created);
			return;
		}
		it->second.rhs = rhs;
		update_vertex(node, it->second);
	}

	/**
	 * @brief Brings the costs up to date for the start (move_start() first) and returns the path
	 * from the start to the goal; empty when there is none.
	 * @param max_expansions Gives up after this many expansions in this call (the path is empty
	 *   then); the search stays valid, and the next call goes on from where this one stopped.
	 */
	SearchResult plan(std::size_t max_expansions = std::numeric_limits<std::size_t>::max()) {
		SearchResult result;
		if (!m_start) return result;
		if (!compute_shortest_path(max_expansions, result.expanded)) return result;
		/// rhs, not g: the search may stop with the start overconsistent (its rhs right, its g not yet)
		if (rhs(*m_start) == kInfinity) return result;

		/// downhill in step cost + g, from the start to the goal (g only falls on the way: every
		/// step costs more than 0)
		Eigen::Vector3i node = *m_start;
		result.path.push_back(node);
		result.cost = 0.0;
		while (node != m_goal) {
			double best = kInfinity;
			double best_step = kInfinity;
			Eigen::Vector3i next = node;
			m_graph.for_each_neighbor(node, [&](const Eigen::Vector3i& neighbor, double step) {
				const double through = step + g(neighbor);
				if (through < best) {
					best = through;
					best_step = step;
					next = neighbor;
				}
			});
			if (best == kInfinity || result.path.size() > m_states.size()) {
				result.path.clear();
				result.cost = kInfinity;
				return result;
			}
			result.cost += best_step;
			result.path.push_back(next);
			node = next;
		}
		return result;
	}

	/// Nodes the search holds (reached so far).
	std::size_t node_count() const { return m_states.size(); }

	/// Whether the search holds `node`. A node it does not hold has no way to the goal yet, so a
	/// change that only makes steps dearer cannot concern it.
	bool knows(const Eigen::Vector3i& node) const { return m_states.contains(node); }

	/// The cost from `node` to the goal as the search knows it (infinity if not reached).
	double g(const Eigen::Vector3i& node) const {
		const auto it = m_states.find(node);
		return it == m_states.end() ? kInfinity : it->second.g;
	}

	/// The cost from `node` to the goal through its best neighbor (0 at the goal; infinity if not reached).
	double rhs(const Eigen::Vector3i& node) const {
		const auto it = m_states.find(node);
		return it == m_states.end() ? kInfinity : it->second.rhs;
	}

	const Eigen::Vector3i& goal() const { return m_goal; }

private:
	static constexpr double kInfinity = std::numeric_limits<double>::infinity();
	/// Keys are compared on this grid (in cost units, voxels for LengthCost): far below any real
	/// difference of costs, far above rounding.
	static constexpr double kKeyGrid = 1e-6;

	/// Queue order: the first value, then the second.
	struct Key {
		double first = kInfinity;
		double second = kInfinity;
		bool operator<(const Key& other) const { return first < other.first || (first == other.first && second < other.second); }
		bool operator==(const Key& other) const = default;
	};

	struct NodeState {
		double g = kInfinity;
		double rhs = kInfinity;
		Key key;            ///< the key it is queued with, while `queued`
		bool queued = false;
	};

	struct QueueEntry {
		Key key;
		Eigen::Vector3i node;
		/// priority_queue gives the largest first: reversed, so it gives the smallest key
		bool operator<(const QueueEntry& other) const { return other.key < key; }
	};

	NodeState& state(const Eigen::Vector3i& node) { return m_states.try_emplace(node).first->second; }

	/// The first value is rounded to kKeyGrid: with a tight heuristic, keys that are equal in theory
	/// (a node on the path and the start) are common, and must compare equal for the second value
	/// to decide; summed in another order, they differ in the last bits, and a node the path
	/// needs could stay in the queue after the search stopped.
	Key key_of(const Eigen::Vector3i& node, const NodeState& s) const {
		const double low = std::min(s.g, s.rhs);
		const double first = low + m_heuristic(*m_start, node) + m_km;
		return {std::isinf(first) ? first : std::round(first / kKeyGrid) * kKeyGrid, low};
	}

	/// Queues an inconsistent node with its current key; takes a consistent one out of the queue.
	void update_vertex(const Eigen::Vector3i& node, NodeState& s) {
		if (s.g != s.rhs) {
			s.key = key_of(node, s);
			s.queued = true;
			m_queue.push({s.key, node});
		} else {
			s.queued = false;
		}
	}

	/// The least step cost + g over the neighbors of `node`: what its cost to the goal would be.
	double best_through_neighbors(const Eigen::Vector3i& node) const {
		double best = kInfinity;
		if (!m_graph.is_free(node)) return best;
		m_graph.for_each_neighbor(node, [&](const Eigen::Vector3i& neighbor, double step) { best = std::min(best, step + g(neighbor)); });
		return best;
	}

	/// Drops the entries of nodes that left the queue or were queued again since; true if an entry is left.
	bool clean_top() {
		while (!m_queue.empty()) {
			const QueueEntry& top = m_queue.top();
			const auto it = m_states.find(top.node);
			if (it != m_states.end() && it->second.queued && it->second.key == top.key) return true;
			m_queue.pop();
		}
		return false;
	}

	/// Expands the queue until the start is consistent and nothing in the queue can change its cost.
	/// False if `max_expansions` ran out first.
	bool compute_shortest_path(std::size_t max_expansions, std::size_t& expanded) {
		while (clean_top()) {
			const NodeState& start = state(*m_start);
			if (!(m_queue.top().key < key_of(*m_start, start)) && start.rhs <= start.g) return true;
			if (expanded == max_expansions) return false;

			const QueueEntry top = m_queue.top();
			NodeState& u = m_states.at(top.node);
			const Key fresh = key_of(top.node, u);
			if (top.key < fresh) {
				/// the start moved since it was queued: queue it again with the key it has now
				m_queue.pop();
				u.key = fresh;
				m_queue.push({fresh, top.node});
				continue;
			}
			m_queue.pop();
			u.queued = false;
			++expanded;

			if (u.g > u.rhs) {
				/// cheaper than it was: settle it and offer it to the nodes that step into it
				u.g = u.rhs;
				const double g_u = u.g;
				m_graph.for_each_neighbor(top.node, [&](const Eigen::Vector3i& predecessor, double) {
					if (predecessor == m_goal) return;
					const double through = m_graph.step_cost(predecessor, top.node) + g_u;
					NodeState& p = state(predecessor);
					if (through < p.rhs) {
						p.rhs = through;
						update_vertex(predecessor, p);
					}
				});
			} else {
				/// dearer than it was: forget its cost, and recompute every node that went through it
				const double g_old = u.g;
				u.g = kInfinity;
				const Eigen::Vector3i node = top.node;
				update_node(node);
				m_graph.for_each_neighbor(node, [&](const Eigen::Vector3i& predecessor, double) {
					if (predecessor == m_goal) return;
					const auto it = m_states.find(predecessor);
					if (it == m_states.end()) return;
					/// only a node whose best way was through `node` (tolerance for rounding)
					const double through_old = m_graph.step_cost(predecessor, node) + g_old;
					if (it->second.rhs < through_old - 1e-9 * std::max(1.0, through_old)) return;
					update_node(predecessor);
				});
			}
		}
		return true;
	}

	const G& m_graph;
	Eigen::Vector3i m_goal;
	H m_heuristic;
	std::optional<Eigen::Vector3i> m_start;
	double m_km = 0.0;
	std::unordered_map<Eigen::Vector3i, NodeState, VoxelHash> m_states;
	std::priority_queue<QueueEntry> m_queue;
};

}
