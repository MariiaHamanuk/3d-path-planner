#include "core/communication.hpp"
#include "core/logging.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

using namespace std::chrono_literals;
using namespace path3d;

namespace {

struct Ping {
	TimeSec stamp = 0.0;
	int value = 0;
};

struct Pong {
	TimeSec stamp = 0.0;
	std::string text;
};

/// Reads two topics and records what it saw, in order; `order` records which consumer ran.
class RecordingConsumer : public LogConsumer {
public:
	RecordingConsumer(Topic<Ping>& pings, Topic<Pong>& pongs, std::vector<int>& order, int id)
	    : m_pings(pings.subscribe_queue(16)), m_pongs(pongs.subscribe_queue(16)), m_order(order), m_id(id) {}

	void process() override {
		m_order.push_back(m_id);
		while (auto ping = m_pings->pop(0ms)) seen.push_back("ping " + std::to_string(ping->value));
		while (auto pong = m_pongs->pop(0ms)) seen.push_back("pong " + pong->text);
	}

	std::vector<std::string> seen;

private:
	std::shared_ptr<BoundedQueue<Ping>> m_pings;
	std::shared_ptr<BoundedQueue<Pong>> m_pongs;
	std::vector<int>& m_order;
	int m_id;
};

std::string read_all(std::FILE* file) {
	std::rewind(file);
	std::string text;
	char buffer[256];
	while (std::fgets(buffer, sizeof(buffer), file)) text += buffer;
	return text;
}

}

TEST(Logger, ProcessHandsEveryTopicToItsConsumer) {
	Topic<Ping> pings;
	Topic<Pong> pongs;
	std::vector<int> order;
	Logger logger;
	RecordingConsumer& consumer = logger.add<RecordingConsumer>(pings, pongs, order, 1);

	pings.publish(Ping{.stamp = 1.0, .value = 7});
	pongs.publish(Pong{.stamp = 1.1, .text = "a"});
	pings.publish(Ping{.stamp = 1.2, .value = 8});
	EXPECT_TRUE(consumer.seen.empty());

	logger.process();
	EXPECT_EQ(consumer.seen, (std::vector<std::string>{"ping 7", "ping 8", "pong a"}));

	logger.process();
	EXPECT_EQ(consumer.seen.size(), 3u);
}

TEST(Logger, ConsumersRunInTheOrderTheyWereAdded) {
	Topic<Ping> pings;
	Topic<Pong> pongs;
	std::vector<int> order;
	Logger logger;
	logger.add<RecordingConsumer>(pings, pongs, order, 1);
	logger.add<RecordingConsumer>(pings, pongs, order, 2);
	logger.process();
	EXPECT_EQ(order, (std::vector<int>{1, 2}));
}

TEST(Logging, PrintLogWritesTimeAndText) {
	std::FILE* file = std::tmpfile();
	ASSERT_NE(file, nullptr);
	print_log(1.5, LogLevel::Warning, "BLOCKED: x", file);
	print_log(12.345, LogLevel::Info, "state: a -> b", file);
	EXPECT_EQ(read_all(file), "[   1.50] BLOCKED: x\n[  12.35] state: a -> b\n");
	std::fclose(file);
}

TEST(Logging, FormatHelpers) {
	EXPECT_EQ(format_distance(std::numeric_limits<double>::infinity()), "-");
	EXPECT_EQ(format_distance(3.14), "3.1 m");
	EXPECT_EQ(format_seconds(0.4249), "0.42 s");
	EXPECT_STREQ(to_string(LogLevel::Error), "error");
}
