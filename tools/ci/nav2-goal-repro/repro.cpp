#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <time.h>
#include <vector>

#include "example_interfaces/action/fibonacci.hpp"
#include "example_interfaces/srv/add_two_ints.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

using Fibonacci = example_interfaces::action::Fibonacci;
using AddTwoInts = example_interfaces::srv::AddTwoInts;
using GoalHandleFib = rclcpp_action::ServerGoalHandle<Fibonacci>;
using ClientGoalHandleFib = rclcpp_action::ClientGoalHandle<Fibonacci>;

static uint64_t mono_ns() {
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

static int count_iox2_vmas() {
  std::ifstream f("/proc/self/maps");
  std::string line;
  int count = 0;
  while (std::getline(f, line)) {
    if (line.find("iox2") != std::string::npos) {
      ++count;
    }
  }
  return count;
}

static int count_open_fds() {
  DIR * d = opendir("/proc/self/fd");
  if (!d) return -1;
  int count = 0;
  while (struct dirent * e = readdir(d)) {
    if (e->d_name[0] != '.') ++count;
  }
  closedir(d);
  return count;
}

struct GoalStats {
  int idx;
  uint64_t t0_ns;
  uint64_t t1_ns;
  uint64_t t3_ns;
  int within_20ms;
  int accepted;
};

static int run_server() {
  auto node = std::make_shared<rclcpp::Node>("repro_action_server");
  auto server = rclcpp_action::create_server<Fibonacci>(
    node,
    "/compute_path_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Fibonacci::Goal> goal) {
      uint64_t t1 = mono_ns();
      std::printf("GOAL_T1 idx=%d t1_ns=%llu\n", goal->order, static_cast<unsigned long long>(t1));
      std::fflush(stdout);
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandleFib>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [](const std::shared_ptr<GoalHandleFib> gh) {
      auto res = std::make_shared<Fibonacci::Result>();
      res->sequence = {0, 1};
      gh->succeed(res);
    });

  std::printf("SERVER_READY vmas=%d fds=%d\n", count_iox2_vmas(), count_open_fds());
  std::fflush(stdout);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  return 0;
}

static int run_client_loop(
  rclcpp::Node::SharedPtr node,
  int goals,
  const std::string & tag,
  int node_count,
  std::mutex * t1_mu,
  std::vector<uint64_t> * t1_vec)
{
  auto cb_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::executors::SingleThreadedExecutor cb_exec;
  cb_exec.add_callback_group(cb_group, node->get_node_base_interface());

  auto client = rclcpp_action::create_client<Fibonacci>(node, "/compute_path_to_pose", cb_group);
  uint64_t tw0 = mono_ns();
  if (!client->wait_for_action_server(std::chrono::seconds(10))) {
    std::fprintf(stderr, "ERROR: action server not available after 10s\n");
    return 2;
  }
  uint64_t wait_us = (mono_ns() - tw0) / 1000ULL;
  std::printf(
    "CLIENT_READY tag=%s nodes=%d wait_server_us=%llu vmas=%d fds=%d\n",
    tag.c_str(), node_count, static_cast<unsigned long long>(wait_us),
    count_iox2_vmas(), count_open_fds());
  std::fflush(stdout);

  for (int g = 1; g <= goals; ++g) {
    Fibonacci::Goal goal_msg;
    goal_msg.order = g;
    std::atomic<bool> result_done{false};
    rclcpp_action::Client<Fibonacci>::SendGoalOptions opts;
    opts.result_callback = [&result_done](const ClientGoalHandleFib::WrappedResult &) {
      result_done.store(true, std::memory_order_release);
    };

    uint64_t t0 = mono_ns();
    auto fut = client->async_send_goal(goal_msg, opts);

    // Exact Nav2 BtActionNode spin pattern: 10 ms slices against 20 ms server_timeout
    bool accepted = false;
    bool within_20ms = false;
    uint64_t t3 = 0;

    auto start = std::chrono::steady_clock::now();
    constexpr auto server_timeout = std::chrono::milliseconds(20);
    constexpr auto max_timeout = std::chrono::milliseconds(10);
    constexpr auto hard_timeout = std::chrono::milliseconds(2000);

    while (true) {
      auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start);
      auto budget = (elapsed < server_timeout) ? (server_timeout - elapsed) : (hard_timeout - elapsed);
      if (budget <= std::chrono::milliseconds(0)) {
        break;
      }
      auto slice = (budget > max_timeout) ? max_timeout : budget;
      auto rc = cb_exec.spin_until_future_complete(fut, slice);
      if (rc == rclcpp::FutureReturnCode::SUCCESS) {
        t3 = mono_ns();
        auto gh = fut.get();
        accepted = (gh != nullptr);
        within_20ms = ((t3 - t0) <= 20000000ULL) && accepted;
        break;
      }
      if (rc == rclcpp::FutureReturnCode::INTERRUPTED) {
        break;
      }
    }

    if (accepted) {
      auto rstart = std::chrono::steady_clock::now();
      while (!result_done.load(std::memory_order_acquire) &&
        (std::chrono::steady_clock::now() - rstart) < std::chrono::milliseconds(1000))
      {
        cb_exec.spin_some(std::chrono::milliseconds(2));
      }
    }

    uint64_t t1 = 0;
    if (t1_mu && t1_vec) {
      std::lock_guard<std::mutex> lk(*t1_mu);
      if (g <= static_cast<int>(t1_vec->size())) {
        t1 = (*t1_vec)[g - 1];
      }
    }
    uint64_t accept_us = accepted ? ((t3 - t0) / 1000ULL) : 0ULL;
    std::printf(
      "GOAL_RESULT idx=%d t0_ns=%llu t1_ns=%llu t3_ns=%llu accept_us=%llu within_20ms=%d accepted=%d vmas=%d fds=%d\n",
      g,
      static_cast<unsigned long long>(t0),
      static_cast<unsigned long long>(t1),
      static_cast<unsigned long long>(t3),
      static_cast<unsigned long long>(accept_us),
      within_20ms ? 1 : 0,
      accepted ? 1 : 0,
      count_iox2_vmas(),
      count_open_fds());
    std::fflush(stdout);
  }
  return 0;
}

static int run_container(int total_nodes, int goals, int bg_topics) {
  if (total_nodes < 2) total_nodes = 2;

  std::mutex t1_mu;
  std::vector<uint64_t> t1_vec(goals, 0);

  auto server_node = std::make_shared<rclcpp::Node>("planner_server");
  auto server = rclcpp_action::create_server<Fibonacci>(
    server_node,
    "/compute_path_to_pose",
    [&t1_mu, &t1_vec](const rclcpp_action::GoalUUID &, std::shared_ptr<const Fibonacci::Goal> goal) {
      uint64_t t1 = mono_ns();
      {
        std::lock_guard<std::mutex> lk(t1_mu);
        if (goal->order >= 1 && goal->order <= static_cast<int>(t1_vec.size())) {
          t1_vec[goal->order - 1] = t1;
        }
      }
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandleFib>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [](const std::shared_ptr<GoalHandleFib> gh) {
      auto res = std::make_shared<Fibonacci::Result>();
      res->sequence = {0, 1};
      gh->succeed(res);
    });

  // Hold all background entities alive for the duration of the run
  std::vector<rclcpp::Node::SharedPtr> bg_nodes;
  std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> bg_pubs;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> bg_subs;
  std::vector<rclcpp::Service<AddTwoInts>::SharedPtr> bg_srvs;
  std::vector<std::shared_ptr<rclcpp::executors::SingleThreadedExecutor>> execs;
  std::vector<std::thread> threads;

  // One shared /bond_sim publisher so every background node subscribes to it like Nav2 /bond
  auto bond_pub = server_node->create_publisher<std_msgs::msg::String>("/bond_sim", 10);
  bg_pubs.push_back(bond_pub);

  auto srv_exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  srv_exec->add_node(server_node);
  execs.push_back(srv_exec);

  int bg_count = total_nodes - 2;
  for (int i = 0; i < bg_count; ++i) {
    auto n = std::make_shared<rclcpp::Node>("nav2_bg_" + std::to_string(i));
    bg_nodes.push_back(n);
    for (int t = 0; t < bg_topics; ++t) {
      std::string topic = "/nav2_sim/node_" + std::to_string(i) + "/ch_" + std::to_string(t);
      bg_pubs.push_back(n->create_publisher<std_msgs::msg::String>(topic, 10));
      bg_subs.push_back(n->create_subscription<std_msgs::msg::String>(
        topic, 10, [](const std_msgs::msg::String::SharedPtr) {}));
    }
    bg_subs.push_back(n->create_subscription<std_msgs::msg::String>(
      "/bond_sim", 10, [](const std_msgs::msg::String::SharedPtr) {}));
    for (int s = 0; s < 2; ++s) {
      std::string sname = "/nav2_sim/node_" + std::to_string(i) + "/srv_" + std::to_string(s);
      bg_srvs.push_back(n->create_service<AddTwoInts>(
        sname,
        [](const std::shared_ptr<AddTwoInts::Request> req,
           std::shared_ptr<AddTwoInts::Response> resp) {
          resp->sum = req->a + req->b;
        }));
    }
    auto ex = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    ex->add_node(n);
    execs.push_back(ex);
  }

  std::atomic<int> started{0};
  for (auto & ex : execs) {
    threads.emplace_back([ex, &started]() {
      started.fetch_add(1, std::memory_order_release);
      ex->spin();
    });
  }
  while (started.load(std::memory_order_acquire) < static_cast<int>(execs.size())) {
    std::this_thread::yield();
  }

  auto client_node = std::make_shared<rclcpp::Node>("bt_navigator");
  int rc = run_client_loop(client_node, goals, "container", total_nodes, &t1_mu, &t1_vec);

  for (auto & ex : execs) {
    ex->cancel();
  }
  for (auto & th : threads) {
    if (th.joinable()) th.join();
  }
  return rc;
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  std::string mode = "container";
  int nodes = 13;
  int goals = 21;
  int bg_topics = 6;

  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
      mode = argv[++i];
    } else if (std::strcmp(argv[i], "--nodes") == 0 && i + 1 < argc) {
      nodes = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--goals") == 0 && i + 1 < argc) {
      goals = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--bg-topics") == 0 && i + 1 < argc) {
      bg_topics = std::atoi(argv[++i]);
    }
  }

  int rc = 0;
  if (mode == "server") {
    rc = run_server();
  } else if (mode == "client") {
    auto node = std::make_shared<rclcpp::Node>("repro_action_client");
    rc = run_client_loop(node, goals, "separate", 2, nullptr, nullptr);
  } else {
    rc = run_container(nodes, goals, bg_topics);
  }
  rclcpp::shutdown();
  return rc;
}
