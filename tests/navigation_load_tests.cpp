#include "plugin/navigation_load.hpp"

#include <atomic>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace std::chrono_literals;
using namespace satnav;

static void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

static MapGraph test_graph() {
    MapGraph graph;
    graph.add({1, 2, {{0, 0, 0}, {0, 0, 100}}});
    return graph;
}

static std::unique_ptr<NavigationData> await_data(NavigationLoad& load) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
        if (auto data = load.poll()) return data;
        std::this_thread::sleep_for(1ms);
    }
    require(false, "navigation load should finish");
    return {};
}

static void check_data(NavigationData& data) {
    const NodeId route[] = {1, 2};
    const Pose truck{{0, 0, 20}, {0, 0, 1}};
    const auto trace = data.matcher.build_trace(route, truck, 30);
    require(trace.size() == 2 && trace.back().z == 50, "published matcher must use the loaded graph");
#ifdef SATNAV_ENABLE_HUD
    require(data.minimap.gpu_segments().size() == 1, "published GPU roads must be present");
    require(data.minimap.project(truck, trace).roads.size() == 1, "published lane pointers must remain valid");
#endif
}

static void check_failed_load(const std::filesystem::path& path) {
    NavigationLoad load(path);
    bool failed = false;
    try {
        await_data(load);
    } catch (const std::runtime_error&) {
        failed = true;
    }
    require(failed, "invalid cache error must reach the polling thread");
    require(!load.poll(), "failed load must not report again");
}

int main() {
    std::promise<void> entered, release;
    auto gate = release.get_future();
    std::unique_ptr<NavigationData> data;
    {
        NavigationLoad load({}, [&](const auto&) {
            entered.set_value();
            gate.wait();
            return test_graph();
        });
        require(entered.get_future().wait_for(5s) == std::future_status::ready, "worker must start independently");
        require(!load.poll(), "frame polling must return while map loading is blocked");
        release.set_value();
        data = await_data(load);
        require(!load.poll(), "navigation data must be published only once");
    }
    check_data(*data);

    {
        NavigationLoad load({}, [](const auto&) { return test_graph(); });
        check_data(*await_data(load));
    }

    check_failed_load("missing-navigation-load-test.bin");
    const std::filesystem::path incomplete_cache = "incomplete-navigation-load-test.bin";
    std::ofstream(incomplete_cache, std::ios::binary).write("ETS2NAV2", 8);
    check_failed_load(incomplete_cache);
    std::filesystem::remove(incomplete_cache);

    {
        std::promise<void> started, finish;
        auto finish_gate = finish.get_future();
        std::atomic<bool> finished = false;
        auto load = std::make_unique<NavigationLoad>(std::filesystem::path{}, [&](const auto&) {
            started.set_value();
            finish_gate.wait();
            finished = true;
            return test_graph();
        });
        require(started.get_future().wait_for(5s) == std::future_status::ready, "shutdown test worker must start");
        std::thread release_worker([&] { finish.set_value(); });
        load.reset();
        require(finished, "shutdown must join the loader before returning");
        release_worker.join();
    }
}
