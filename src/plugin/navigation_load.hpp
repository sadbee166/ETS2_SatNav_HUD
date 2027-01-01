#pragma once

#include "route/route.hpp"
#ifdef SATNAV_ENABLE_HUD
#include "hud/minimap.hpp"
#endif

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <thread>

namespace satnav {

// Keep the graph, matcher and minimap at stable addresses until shutdown.
// 图、路线匹配器和小地图的地址必须保持稳定，直至关闭插件。
struct NavigationData {
    explicit NavigationData(MapGraph loaded);
    NavigationData(const NavigationData&) = delete;
    NavigationData& operator=(const NavigationData&) = delete;

    MapGraph graph;
    RouteMatcher matcher;
#ifdef SATNAV_ENABLE_HUD
    hud::Minimap minimap;
#endif
    std::chrono::milliseconds graph_load_time{};
    std::chrono::milliseconds prepare_time{};
};

class NavigationLoad {
public:
    using Loader = std::function<MapGraph(const std::filesystem::path&)>;
    explicit NavigationLoad(std::filesystem::path path, Loader loader = MapGraph::load);

    // Returns the completed data once, or rethrows the worker's error once.
    // 完成后仅交付一次数据或异常；加载期间立即返回空指针。
    std::unique_ptr<NavigationData> poll();

private:
    std::future<std::unique_ptr<NavigationData>> result_;
    // Destroyed first, joining the worker before the future is released.
    // 先销毁线程，等待加载结束后再释放结果。
    std::jthread worker_;
};

} // namespace satnav
