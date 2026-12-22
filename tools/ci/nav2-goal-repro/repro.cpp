#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sys/syscall.h>
#include <unistd.h>

struct SchedSample {
  uint64_t run_ns = 0;
  uint64_t rq_wait_ns = 0;
  uint64_t slices = 0;
  uint64_t blkio_ticks = 0;
  uint64_t minflt = 0;
  uint64_t majflt = 0;
  uint64_t psi_cpu_us = 0;
  uint64_t psi_io_some_us = 0;
  uint64_t psi_io_full_us = 0;
};

static uint64_t parse_psi_total(const char *path, const char *prefix) {
  FILE *f = std::fopen(path, "r");
  if (!f) return 0;
  char line[256];
  uint64_t val = 0;
  while (std::fgets(line, sizeof(line), f)) {
    if (std::strncmp(line, prefix, std::strlen(prefix)) == 0) {
      const char *p = std::strstr(line, "total=");
      if (p) val = std::strtoull(p + 6, nullptr, 10);
      break;
    }
  }
  std::fclose(f);
  return val;
}

static SchedSample sample_sched(int srv_tid) {
  SchedSample s;
  if (srv_tid > 0) {
    char p[128];
    std::snprintf(p, sizeof(p), "/proc/self/task/%d/schedstat", srv_tid);
    if (FILE *f = std::fopen(p, "r")) {
      unsigned long long a = 0, b = 0, c = 0;
      if (std::fscanf(f, "%llu %llu %llu", &a, &b, &c) == 3) {
        s.run_ns = a; s.rq_wait_ns = b; s.slices = c;
      }
      std::fclose(f);
    }
    std::snprintf(p, sizeof(p), "/proc/self/task/%d/stat", srv_tid);
    if (FILE *f = std::fopen(p, "r")) {
      char buf[1024];
      size_t n = std::fread(buf, 1, sizeof(buf) - 1, f);
      buf[n] = '\0';
      std::fclose(f);
      // Field 2 is (comm) which may contain spaces; skip past last ')'
      char *rparen = std::strrchr(buf, ')');
      if (rparen) {
        // After ')', next token is field 3 (state); field 42 is delayacct_blkio_ticks -> index 42 - 3 = 39
        char *cur = rparen + 1;
        for (int idx = 3; idx <= 42; ++idx) {
          while (*cur == ' ') ++cur;
          if (!*cur) break;
          if (idx == 10) s.minflt = std::strtoull(cur, nullptr, 10);
          else if (idx == 12) s.majflt = std::strtoull(cur, nullptr, 10);
          else if (idx == 42) {
            s.blkio_ticks = std::strtoull(cur, nullptr, 10);
            break;
          }
          while (*cur && *cur != ' ') ++cur;
        }
      }
    }
  }
  s.psi_cpu_us = parse_psi_total("/proc/pressure/cpu", "some ");
  s.psi_io_some_us = parse_psi_total("/proc/pressure/io", "some ");
  s.psi_io_full_us = parse_psi_total("/proc/pressure/io", "full ");
  return s;
}

#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "example_interfaces/action/fibonacci.hpp"
#include "example_interfaces/srv/add_two_ints.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

using Fibonacci = example_interfaces::action::Fibonacci;
using GoalHandleFib = rclcpp_action::ServerGoalHandle<Fibonacci>;
using AddTwoInts = example_interfaces::srv::AddTwoInts;

static int64_t real_now_ns() {
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
}

static int64_t now_ns() {
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

static size_t count_iox2_maps() {
  std::ifstream f("/proc/self/maps");
  std::string line;
  size_t count = 0;
  while (std::getline(f, line)) {
    if (line.find("iox2") != std::string::npos) {
      ++count;
    }
  }
  return count;
}

static size_t count_open_fds() {
  DIR *d = opendir("/proc/self/fd");
  if (!d) return 0;
  size_t count = 0;
  while (readdir(d) != nullptr) {
    ++count;
  }
  closedir(d);
  return count >= 2 ? count - 2 : 0;
}

class FibActionServerNode : public rclcpp::Node {
public:
  explicit FibActionServerNode(const std::string &name, const std::string &action_name)
      : Node(name) {
    server_ = rclcpp_action::create_server<Fibonacci>(
        this, action_name,
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Fibonacci::Goal>) {
          last_handle_goal_ns_.store(now_ns(), std::memory_order_relaxed);
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<GoalHandleFib>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [](const std::shared_ptr<GoalHandleFib> gh) {
          auto result = std::make_shared<Fibonacci::Result>();
          result->sequence = {0, 1, 1};
          gh->succeed(result);
        });
  }
  int64_t last_handle_goal_ns() const {
    return last_handle_goal_ns_.load(std::memory_order_relaxed);
  }
private:
  rclcpp_action::Server<Fibonacci>::SharedPtr server_;
  std::atomic<int64_t> last_handle_goal_ns_{0};
};

class BgNavNode : public rclcpp::Node {
public:
  BgNavNode(const std::string &name, int idx, int bg_topics)
      : Node(name, rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false)) {
    for (int t = 0; t < bg_topics; ++t) {
      std::string topic = "/bg_nav/n" + std::to_string(idx) + "/t" + std::to_string(t);
      pubs_.push_back(this->create_publisher<std_msgs::msg::String>(topic, 10));
      subs_.push_back(this->create_subscription<std_msgs::msg::String>(
          topic, 10, [](std_msgs::msg::String::UniquePtr) {}));
    }
    std::string srv_name = "/bg_nav/n" + std::to_string(idx) + "/ping";
    srv_ = this->create_service<AddTwoInts>(
        srv_name,
        [](const std::shared_ptr<AddTwoInts::Request> req,
           std::shared_ptr<AddTwoInts::Response> res) { res->sum = req->a + req->b; });
  }
private:
  std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> pubs_;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> subs_;
  rclcpp::Service<AddTwoInts>::SharedPtr srv_;
};

int main(int argc, char **argv) {
  std::string mode = "composed";
  int nodes = 13;
  int bg_topics = 6;
  int clients = 1;
  int goals = 3;
  int timeout_ms = 5000;
  std::string ready_file;
  std::string go_file;
  int idle_ms = 0;
  std::string action_name = "/compute_path_to_pose";

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--mode" && i + 1 < argc) mode = argv[++i];
    else if (a == "--nodes" && i + 1 < argc) nodes = std::atoi(argv[++i]);
    else if (a == "--bg-topics" && i + 1 < argc) bg_topics = std::atoi(argv[++i]);
    else if (a == "--clients" && i + 1 < argc) clients = std::atoi(argv[++i]);
    else if (a == "--goals" && i + 1 < argc) goals = std::atoi(argv[++i]);
    else if (a == "--timeout-ms" && i + 1 < argc) timeout_ms = std::atoi(argv[++i]);
    else if (a == "--ready-file" && i + 1 < argc) ready_file = argv[++i];
    else if (a == "--go-file" && i + 1 < argc) go_file = argv[++i];
    else if (a == "--idle-ms" && i + 1 < argc) idle_ms = std::atoi(argv[++i]);
    else if (a == "--action" && i + 1 < argc) action_name = argv[++i];
  }

  rclcpp::init(argc, argv);

  if (mode == "first-calls") {
    std::vector<std::shared_ptr<BgNavNode>> bg_nodes;
    for (int i = 0; i < std::max(0, nodes - 2); ++i) {
      bg_nodes.push_back(std::make_shared<BgNavNode>("bg_nav_" + std::to_string(i), i, bg_topics));
    }
    auto srv_node = std::make_shared<rclcpp::Node>("repro_rt_srv_node");
    auto cli_node = std::make_shared<rclcpp::Node>("repro_rt_cli_node");
    auto sub_node = std::make_shared<rclcpp::Node>("repro_rt_sub_node");

    auto rt_srv = srv_node->create_service<AddTwoInts>(
        "/repro_rt_srv",
        [](const std::shared_ptr<AddTwoInts::Request> req,
           std::shared_ptr<AddTwoInts::Response> res) { res->sum = req->a + req->b; });
    std::atomic<int64_t> sub_recv_ns{0};
    auto rt_sub = sub_node->create_subscription<std_msgs::msg::String>(
        "/repro_rt_pub", 10,
        [&sub_recv_ns](std_msgs::msg::String::UniquePtr) {
          int64_t expected = 0;
          sub_recv_ns.compare_exchange_strong(expected, now_ns());
        });
    auto rt_cli = cli_node->create_client<AddTwoInts>("/repro_rt_srv");

    rclcpp::executors::SingleThreadedExecutor exec_srv, exec_cli, exec_sub;
    exec_srv.add_node(srv_node);
    exec_cli.add_node(cli_node);
    exec_sub.add_node(sub_node);
    std::atomic<int> srv_tid{0};
  std::thread th_srv([&]() {
    srv_tid.store((int)syscall(SYS_gettid), std::memory_order_release);
    exec_srv.spin();
  });
    std::thread th_cli([&]() { exec_cli.spin(); });
    std::thread th_sub([&]() { exec_sub.spin(); });

    rt_cli->wait_for_service(std::chrono::seconds(10));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    size_t vmas = count_iox2_maps();
    size_t fds = count_open_fds();
    std::printf("META mode=first-calls nodes=%d bg_topics=%d vmas=%zu fds=%zu\n",
                nodes, bg_topics, vmas, fds);

    int64_t tp0 = now_ns();
    auto rt_pub = cli_node->create_publisher<std_msgs::msg::String>("/repro_rt_pub", 10);
    int64_t tp1 = now_ns();
    std::printf("FIRST_CALL kind=create_publisher dur_us=%lld\n", (long long)((tp1 - tp0) / 1000));

    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std_msgs::msg::String msg;
    msg.data = "hello";
    int64_t tpub0 = now_ns();
    rt_pub->publish(msg);
    int64_t tpub1 = now_ns();
    for (int w = 0; w < 200 && sub_recv_ns.load() == 0; ++w) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    int64_t trecv = sub_recv_ns.load();
    std::printf("FIRST_CALL kind=first_publish call_us=%lld deliver_us=%lld\n",
                (long long)((tpub1 - tpub0) / 1000),
                trecv > 0 ? (long long)((trecv - tpub0) / 1000) : -1LL);

    auto req = std::make_shared<AddTwoInts::Request>();
    req->a = 2;
    req->b = 3;
    int64_t treq0 = now_ns();
    auto fut = rt_cli->async_send_request(req);
    int64_t treq1 = now_ns();
    auto st = fut.wait_for(std::chrono::milliseconds(timeout_ms));
    int64_t treq2 = now_ns();
    bool rok = (st == std::future_status::ready && fut.get()->sum == 5);
    std::printf("FIRST_CALL kind=first_request send_us=%lld rtt_us=%lld ok=%d\n",
                (long long)((treq1 - treq0) / 1000),
                (long long)((treq2 - treq0) / 1000),
                rok ? 1 : 0);
    std::fflush(stdout);

    exec_srv.cancel();
    exec_cli.cancel();
    exec_sub.cancel();
    th_srv.join();
    th_cli.join();
    th_sub.join();
    rclcpp::shutdown();
    return 0;
  }

  auto srv_node = std::make_shared<FibActionServerNode>("planner_server", action_name);
  auto cli_node = std::make_shared<rclcpp::Node>("bt_navigator");

  std::vector<std::shared_ptr<BgNavNode>> bg_nodes;
  for (int i = 0; i < std::max(0, nodes - 2); ++i) {
    bg_nodes.push_back(std::make_shared<BgNavNode>("bg_nav_" + std::to_string(i), i, bg_topics));
  }

  rclcpp::executors::SingleThreadedExecutor exec_srv;
  rclcpp::executors::SingleThreadedExecutor exec_cli;
  exec_srv.add_node(srv_node);
  exec_cli.add_node(cli_node);

  std::atomic<int> srv_tid{0};
  std::thread th_srv([&]() {
    srv_tid.store((int)syscall(SYS_gettid), std::memory_order_release);
    exec_srv.spin();
  });
  std::atomic<int> cli_tid{0};
  std::thread th_cli([&]() {
    cli_tid.store((int)syscall(SYS_gettid), std::memory_order_release);
    exec_cli.spin();
  });

  std::printf("META mode=composed nodes=%d bg_topics=%d clients=%d idle_ms=%d vmas=%zu fds=%zu\n",
              nodes, bg_topics, clients, idle_ms, count_iox2_maps(), count_open_fds());
  std::fflush(stdout);

  while (srv_tid.load(std::memory_order_acquire) == 0 || cli_tid.load(std::memory_order_acquire) == 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (!ready_file.empty()) {
    if (FILE *rf = std::fopen(ready_file.c_str(), "w")) {
      std::fprintf(rf, "%d %d\n", srv_tid.load(), cli_tid.load());
      std::fclose(rf);
    }
    if (!go_file.empty()) {
      for (int w = 0; w < 2000; ++w) {
        if (access(go_file.c_str(), F_OK) == 0) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    }
  }
  int64_t sync_real = real_now_ns();
  int64_t sync_mono = now_ns();
  std::vector<std::string> goal_lines;
  goal_lines.reserve((size_t)(clients * goals));
  for (int c = 1; c <= clients; ++c) {
    auto client = rclcpp_action::create_client<Fibonacci>(cli_node, action_name);
    if (!client->wait_for_action_server(std::chrono::seconds(10))) {
      std::fprintf(stderr, "ERROR wait_for_action_server failed on client %d\n", c);
      exec_srv.cancel();
      exec_cli.cancel();
      th_srv.join();
      th_cli.join();
      rclcpp::shutdown();
      return 2;
    }
    if (c == 1 && idle_ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(idle_ms));
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    for (int g = 1; g <= goals; ++g) {
      Fibonacci::Goal goal;
      goal.order = 3;
      int stid = srv_tid.load(std::memory_order_acquire);
      SchedSample sc0 = sample_sched(stid);
      int64_t t0 = now_ns();
      auto fut = client->async_send_goal(goal);
      int64_t t_send = now_ns();
      auto status = fut.wait_for(std::chrono::milliseconds(timeout_ms));
      int64_t t3 = now_ns();
      SchedSample sc1 = sample_sched(stid);
      int64_t t1 = srv_node->last_handle_goal_ns();
      bool ok = false;
      if (status == std::future_status::ready) {
        auto gh = fut.get();
        ok = (gh != nullptr);
      }
      char line[384];
      std::snprintf(line, sizeof(line),
                    "GOAL c=%d g=%d ok=%d t0_ns=%lld t_send_ns=%lld t1_ns=%lld t3_ns=%lld send_us=%lld rtt_us=%lld srv_run_us=%llu srv_rq_wait_us=%llu srv_slices=%llu srv_blkio_ticks=%llu psi_cpu_us=%llu psi_io_some_us=%llu psi_io_full_us=%llu srv_minflt=%llu srv_majflt=%llu",
                    c, g, ok ? 1 : 0, (long long)t0, (long long)t_send, (long long)t1, (long long)t3,
                    (long long)((t_send - t0) / 1000), (long long)((t3 - t0) / 1000),
                    (unsigned long long)((sc1.run_ns - sc0.run_ns) / 1000ULL),
                    (unsigned long long)((sc1.rq_wait_ns - sc0.rq_wait_ns) / 1000ULL),
                    (unsigned long long)(sc1.slices - sc0.slices),
                    (unsigned long long)(sc1.blkio_ticks - sc0.blkio_ticks),
                    (unsigned long long)(sc1.psi_cpu_us - sc0.psi_cpu_us),
                    (unsigned long long)(sc1.psi_io_some_us - sc0.psi_io_some_us),
                    (unsigned long long)(sc1.psi_io_full_us - sc0.psi_io_full_us),
                    (unsigned long long)(sc1.minflt - sc0.minflt),
                    (unsigned long long)(sc1.majflt - sc0.majflt));
      goal_lines.emplace_back(line);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  size_t final_vmas = count_iox2_maps();
  size_t final_fds = count_open_fds();
  std::printf("CLOCK_SYNC real_ns=%lld mono_ns=%lld srv_tid=%d cli_tid=%d main_tid=%d\n",
              (long long)sync_real, (long long)sync_mono, srv_tid.load(), cli_tid.load(), (int)syscall(SYS_gettid));
  for (const auto &l : goal_lines) {
    std::printf("%s vmas=%zu fds=%zu\n", l.c_str(), final_vmas, final_fds);
  }
  std::fflush(stdout);

  exec_srv.cancel();
  exec_cli.cancel();
  th_srv.join();
  th_cli.join();
  rclcpp::shutdown();
  return 0;
}
