#pragma once

#include "core/types.hpp"

#include <cmath>
#include <concepts>
#include <cstdint>
#include <cstdio>
#include <format>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

/// Logging: log messages are ordinary pipeline messages (a `stamp` plus their own fields, e.g.
/// TrajectoryPlannerReport) published on Topics. A LogConsumer subscribes to the topics it needs
/// and turns their messages into output; a Logger holds the consumers and lets them work when the
/// app calls Logger::process() from its loop. No thread of its own.
namespace path3d {

/**
 * @brief How important a log line is.
 */
enum class LogLevel : std::uint8_t {
	Debug,
	Info,
	Warning,
	Error,
};

/// Short readable name of a log level.
inline const char* to_string(LogLevel level) {
	switch (level) {
		case LogLevel::Debug:
			return "debug";
		case LogLevel::Info:
			return "info";
		case LogLevel::Warning:
			return "warning";
		case LogLevel::Error:
			return "error";
	}
	return "unknown";
}

/**
 * @brief Something that logs from pipeline messages. It subscribes to whatever topics it needs in
 * its constructor (queue subscriptions, so nothing is missed between calls), and handles the
 * messages that arrived since the last call in process().
 */
class LogConsumer {
public:
	virtual ~LogConsumer() = default;
	LogConsumer(const LogConsumer&) = delete;
	LogConsumer& operator=(const LogConsumer&) = delete;

	/// Handles every message received since the last call. Always called from the same thread.
	virtual void process() = 0;

protected:
	LogConsumer() = default;
};

/**
 * @brief Holds the log consumers and processes them, in the order they were added. Consumers keep
 * references to their topics: create the Logger after the topics.
 */
class Logger {
public:
	Logger() = default;
	Logger(const Logger&) = delete;
	Logger& operator=(const Logger&) = delete;

	/// Builds a consumer in place and keeps it. Returns it, so the app can query it.
	template <std::derived_from<LogConsumer> C, class... Args>
	    requires std::constructible_from<C, Args...>
	C& add(Args&&... args) {
		auto consumer = std::make_unique<C>(std::forward<Args>(args)...);
		C& added = *consumer;
		m_consumers.push_back(std::move(consumer));
		return added;
	}

	/// Calls process() on every consumer. Call it from the app loop, and once more before exit.
	void process() {
		for (const auto& consumer : m_consumers) consumer->process();
	}

private:
	std::vector<std::unique_ptr<LogConsumer>> m_consumers;
};

/// Prints one log line, "[  12.30] text", and flushes. `time` is what the caller counts from
/// (e.g. sim time since its first message). The level is not printed; it is for filtering.
inline void print_log(double time, LogLevel level, std::string_view text, std::FILE* out = stdout) {
	(void)level;
	const std::string line = std::format("[{:7.2f}] {}\n", time, text);
	std::fputs(line.c_str(), out);
	std::fflush(out);
}

/// A distance for log text: "3.1 m", or "-" for none (infinity).
inline std::string format_distance(double meters) {
	if (std::isinf(meters)) return "-";
	return std::format("{:.1f} m", meters);
}

/// A duration for log text: "0.42 s".
inline std::string format_seconds(TimeSec seconds) { return std::format("{:.2f} s", seconds); }

}
