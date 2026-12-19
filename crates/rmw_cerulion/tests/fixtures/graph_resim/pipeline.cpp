// SPDX-License-Identifier: AGPL-3.0-only
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>
#include <unistd.h>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/int32.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include "cerulion_ros2_state.hpp"

using namespace std::chrono_literals;
using Clock = rosgraph_msgs::msg::Clock;
using Tf = tf2_msgs::msg::TFMessage;
using Data = std_msgs::msg::Int32;
namespace fs = std::filesystem;

fs::path sync_dir() {
  const char* v = std::getenv("GRAPH_FIXTURE_SYNC");
  return v ? fs::path(v) : fs::path();
}
void mark(const std::string& label) {
  if (!sync_dir().empty()) std::ofstream(sync_dir() / label) << label;
}
template<class F> void until(const std::string& label, F condition) {
  const auto end = std::chrono::steady_clock::now() + 25s;
  while (!condition()) {
    if (!rclcpp::ok() || std::chrono::steady_clock::now() > end)
      throw std::runtime_error("recording timeout: " + label);
    std::this_thread::sleep_for(5ms);
  }
}
void observed(const std::string& label) {
  until(label, [&] {return fs::exists(sync_dir() / label);});
}
Tf transform(const char* from, const char* to, int sec, double x) {
  geometry_msgs::msg::TransformStamped value;
  value.header.frame_id = from;
  value.header.stamp.sec = sec;
  value.child_frame_id = to;
  value.transform.translation.x = x;
  value.transform.rotation.w = 1.0;
  Tf out;
  out.transforms.push_back(value);
  return out;
}
rclcpp::NodeOptions options(bool sim) {
  return rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false)
    .start_parameter_event_publisher(false).use_clock_thread(true)
    .parameter_overrides({rclcpp::Parameter("use_sim_time", sim)});
}
void source() {
  auto node = std::make_shared<rclcpp::Node>("source", options(false));
  auto clock = node->create_publisher<Clock>("/clock", 8);
  auto stat = node->create_publisher<Tf>("/tf_static", rclcpp::QoS(8).transient_local());
  auto dyn = node->create_publisher<Tf>("/tf", 8);
  auto samples = node->create_publisher<Data>("/samples", 8);
  mark("source-ready");
  observed("recorder-ready");
  std::vector<int32_t> native_values;
  auto native = std::getenv("GRAPH_FIXTURE_NATIVE")
    ? node->create_subscription<Data>("/native", 8, [&](Data::ConstSharedPtr m) {
        native_values.push_back(m->data);
      }) : nullptr;
  until("graph subscriptions", [&] {return clock->get_subscription_count() >= 2 &&
    dyn->get_subscription_count() && stat->get_subscription_count() && samples->get_subscription_count();});
  for (int sec = 41; sec <= 43; ++sec) {
    const auto s = std::to_string(sec);
    Clock tick;
    tick.clock.sec = sec;
    clock->publish(tick);
    observed("a-clock-" + s);
    observed("b-clock-" + s);
    if (sec == 41) stat->publish(transform("map", "odom", sec, 7));
    const bool stale = sec == 42 && std::getenv("GRAPH_FIXTURE_STALE");
    auto publish_tf = [&]{
      dyn->publish(transform("odom", "base", sec, std::array<double,3>{3,5,9}.at(sec - 41)));
      observed("tf-" + s);
    };
    if (!stale) publish_tf();
    Data sample;
    sample.data = 2 * (sec - 40);
    samples->publish(sample);
    observed("plan-" + s);
    if (stale) publish_tf();
    if (sec == 41 && std::getenv("GRAPH_FIXTURE_CUT")) {
      tick.clock.nanosec = 500000000;
      clock->publish(tick);
      observed("a-checkpoint-1");
      observed("b-checkpoint-14");
    }
    if (native) {
      until("native output", [&] {
        rclcpp::spin_some(node);
        return native_values.size() == static_cast<size_t>(sec - 40);
      });
      mark("native-" + s);
    }
  }
  observed("captured");
}

struct Observation {
  std::thread worker;
  std::atomic<bool> stop{false};
  Observation(const std::string& id, const rclcpp::Node::SharedPtr& node, tf2_ros::Buffer* buf) {
    if (sync_dir().empty()) return;
    worker = std::thread([this, id, node, buf] {
      for (int sec = 41; sec <= 43 && !stop; ++sec) {
        while (!stop && node->now().seconds() != sec) std::this_thread::sleep_for(2ms);
        if (stop) break;
        mark(id + "-clock-" + std::to_string(sec));
        if (buf) {
          while (!stop) {
            try {
              auto t = buf->lookupTransform("map", "base", tf2::TimePointZero);
              if (t.header.stamp.sec == sec) break;
            } catch (const tf2::TransformException&) {}
            std::this_thread::sleep_for(2ms);
          }
          if (!stop) mark("tf-" + std::to_string(sec));
        }
      }
    });
  }
  ~Observation() {stop = true; if (worker.joinable()) worker.join();}
};

struct Accumulator {
  explicit Accumulator(std::string id) : id(std::move(id)) {}
  std::string id;
  std::atomic<int32_t> value{0};
  bool refuse = false;
  static std::ptrdiff_t save(void* ctx, uint8_t* dst, size_t n) {
    auto& self = *static_cast<Accumulator*>(ctx);
    const int32_t saved = self.value.load();
    if (n == sizeof(saved)) {
      std::memcpy(dst, &saved, n);
      mark(self.id + "-checkpoint-" + std::to_string(saved));
    }
    return sizeof(saved);
  }
  static bool load(void* ctx, const uint8_t* data, size_t n,
      const cerulion_ros2_state::TimerPhase*, size_t timers) {
    auto& self = *static_cast<Accumulator*>(ctx);
    int32_t saved;
    if (self.refuse || n != sizeof(saved) || timers) return false;
    std::memcpy(&saved, data, n);
    self.value.store(saved);
    return true;
  }
};

void a(int gain, const std::string& fault) {
  auto node = std::make_shared<rclcpp::Node>("a", options(true));
  Accumulator processed("a");
  const auto shape = cerulion_ros2_state::StateShape::of("sample_count_i32").finish();
  const cerulion_ros2_state::StateHooks h{1, shape, &processed, Accumulator::save, Accumulator::load, nullptr};
  cerulion_ros2_state::Registration hooks(node->get_fully_qualified_name(), h);
  if (!hooks.active()) throw std::runtime_error("could not attach sample counter hooks");
  if (node->count_publishers("/stage") != 0)
    throw std::runtime_error("stage publisher already present at construction");
  auto output = node->create_publisher<Data>("/stage", 8);
  auto sub = node->create_subscription<Data>("/samples", 8, [&](Data::ConstSharedPtr input) {
    if (node->count_publishers("/stage") != 1)
      throw std::runtime_error("callback lost its recorded stage publisher");
    Data msg;
    ++processed.value;
    msg.data = gain * input->data;
    if (const char* gate = std::getenv("GRAPH_FIXTURE_BARRIER"); gate && input->data == 2) {
      std::ofstream(fs::path(gate) / std::to_string(getpid())) << "ready";
      until("both replay graphs consumed their first input", [&] {return fs::exists(fs::path(gate) / "go");});
    }
    if (input->data == 4 && fault == "crash") std::raise(SIGKILL);
    if (input->data == 4 && fault == "stall") std::this_thread::sleep_for(2min);
    output->publish(msg);
    if (input->data == 4 && fault == "extra") { ++msg.data; output->publish(msg); }
  });
  Observation observed("a", node, nullptr);
  mark("a-ready");
  rclcpp::spin(node);
}

void b(const std::string& mode, bool implicit) {
  auto node = std::make_shared<rclcpp::Node>("b", options(true));
  const bool slow_transform = std::getenv("GRAPH_FIXTURE_DELAY_TF") != nullptr;
  std::atomic<bool> transform_returned{false};
  tf2_ros::Buffer buffer(node->get_clock());
  if (slow_transform) {
    // BufferCore calls this request from setTransform on the stock listener
    // thread. The buffer is fresh before the listener callback has returned.
    buffer.addTransformableRequest(
      [&](auto, const auto&, const auto&, auto, auto) {
        std::this_thread::sleep_for(200ms);
        transform_returned.store(true);
      }, "map", "base", tf2::TimePoint(42s));
  }
  auto listener = implicit ? std::make_unique<tf2_ros::TransformListener>(buffer) :
    std::make_unique<tf2_ros::TransformListener>(buffer, node, true);
  auto output = node->create_publisher<Data>("/plan", 8);
  Accumulator state("b");
  state.refuse = mode == "refuse";
  std::unique_ptr<cerulion_ros2_state::Registration> hooks;
  if (mode != "plain") {
    const auto shape = cerulion_ros2_state::StateShape::of("graph_sum_i32").finish();
    cerulion_ros2_state::StateHooks h{1, shape, &state, Accumulator::save, Accumulator::load, nullptr};
    hooks = std::make_unique<cerulion_ros2_state::Registration>(node->get_fully_qualified_name(), h);
    if (!hooks->active()) throw std::runtime_error("could not attach accumulator hooks");
  }
  auto sub = node->create_subscription<Data>("/stage", 8, [&](Data::ConstSharedPtr input) {
    const auto ns = node->now().nanoseconds();
    const auto t = buffer.lookupTransform("map", "base", tf2::TimePointZero);
    if (slow_transform && ns == 42000000000LL && !transform_returned.load())
      throw std::runtime_error("data callback ran before the transform callback finished");
    Data result;
    result.data = input->data + static_cast<int>(t.transform.translation.x);
    if (mode != "plain") {state.value += result.data; result.data = state.value;}
    output->publish(result);
    std::cout << "result " << ns << " " << t.header.stamp.sec << " " << input->data
              << " " << result.data << std::endl;
    mark("plan-" + std::to_string(ns / 1000000000));
  });
  Observation observed("b", node, &buffer);
  mark("b-ready");
  rclcpp::spin(node);
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    const auto& role = args.at(1);
    if (role == "source") source();
    else if (role == "a") a(std::stoi(args.at(2)), args.at(3));
    else if (role == "b") b(args.at(2), args.at(3) == "implicit");
    else throw std::runtime_error("unknown participant " + role);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
}
