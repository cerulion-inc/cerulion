#pragma once
#include <cstddef>
#include <cstdint>
#include <dlfcn.h>
#include <string>
#include <string_view>
#include <utility>
#if defined(__linux__)
#include <link.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#endif
#if __has_include(<rclcpp/rclcpp.hpp>)
#include <rclcpp/rclcpp.hpp>
#endif

namespace cerulion_ros2_state {
class StateShape {
    std::uint64_t hash_;
    constexpr explicit StateShape(std::uint64_t h) : hash_(h) {}
    constexpr StateShape byte(unsigned char b) const {
        return StateShape((hash_ ^ b) * UINT64_C(1099511628211));
    }
    constexpr StateShape text(std::string_view s) const {
        auto h = element(s.size());
        for (auto c : s) h = h.byte(static_cast<unsigned char>(c));
        return h;
    }
public:
    static constexpr StateShape of(std::string_view name) {
        return StateShape(UINT64_C(14695981039346656037)).text(name);
    }
    constexpr StateShape element(std::uint64_t n) const {
        auto h = *this;
        for (int i = 0; i < 8; ++i, n >>= 8) h = h.byte(static_cast<unsigned char>(n));
        return h;
    }
    constexpr StateShape count(std::size_t n) const { return element(n); }
    constexpr StateShape field(std::string_view name, std::uint64_t shape) const {
        return text(name).element(shape);
    }
    constexpr std::uint64_t finish() const { return hash_; }
};

struct TimerPhase { std::int64_t period_ns, until_next_ns; };
struct StateHooks {
    std::uint32_t version;
    std::uint64_t shape;
    void* context;
    std::ptrdiff_t (*capture)(void*, std::uint8_t*, std::size_t);
    bool (*restore)(void*, const std::uint8_t*, std::size_t, const TimerPhase*, std::size_t);
    std::ptrdiff_t (*timers)(void*, TimerPhase*, std::size_t);
};

class Registration {
    using Register = bool (*)(const char*, const StateHooks*);
    using Unregister = bool (*)(const char*);
    void *handle_ = nullptr;
    Register reg_ = nullptr;
    Unregister unreg_ = nullptr;
    std::string node_;
    bool active_ = false;

    bool symbols(void* h) {
        reg_ = reinterpret_cast<Register>(dlsym(h, "cerulion_rmw_register_state_hooks"));
        unreg_ = reinterpret_cast<Unregister>(dlsym(h, "cerulion_rmw_unregister_state_hooks"));
        return reg_ && unreg_;
    }
    bool probe(const char* path) {
        if (!path) return false;
        auto h = dlopen(path, RTLD_LAZY | RTLD_NOLOAD);
        if (!h) return false;
        if (symbols(h)) { handle_ = h; return true; }
        dlclose(h);
        return false;
    }
    static bool is_rmw_image(const char* path) {
        if (!path) return false;
        std::string_view s(path);
        auto slash = s.find_last_of('/');
        auto base = (slash == std::string_view::npos) ? s : s.substr(slash + 1);
        return base == "librmw_cerulion.so" || base == "librmw_cerulion.dylib";
    }
    bool resolve() {
        if (probe("librmw_cerulion.so") || probe("librmw_cerulion.dylib")) return true;
#if defined(__linux__)
        std::string matched;
        dl_iterate_phdr([](dl_phdr_info* i, std::size_t, void* out) {
            if (!is_rmw_image(i->dlpi_name)) return 0;
            *static_cast<std::string*>(out) = i->dlpi_name;
            return 1;
        }, &matched);
        if (!matched.empty() && probe(matched.c_str())) return true;
#elif defined(__APPLE__)
        for (std::uint32_t i = 0; i < _dyld_image_count(); ++i) {
            const char* name = _dyld_get_image_name(i);
            if (is_rmw_image(name) && probe(name)) return true;
        }
#endif
        return symbols(RTLD_DEFAULT);
    }
public:
    Registration(std::string node, const StateHooks& hooks) : node_(std::move(node)) {
        active_ = resolve() && reg_(node_.c_str(), &hooks);
    }
    Registration(const Registration&) = delete;
    Registration& operator=(const Registration&) = delete;
    ~Registration() {
        bool detached = !active_ || unreg_(node_.c_str());
        if (detached && handle_) dlclose(handle_);
    }
    bool active() const { return active_; }
};

#if __has_include(<rclcpp/rclcpp.hpp>)
inline bool timer_phase(rclcpp::TimerBase& timer, TimerPhase& phase) {
    auto handle = timer.get_timer_handle();
    return rcl_timer_get_period(handle.get(), &phase.period_ns) == RCL_RET_OK &&
           rcl_timer_get_time_until_next_call(handle.get(), &phase.until_next_ns) == RCL_RET_OK;
}
#endif
}
