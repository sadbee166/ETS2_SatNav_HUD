#include "plugin/navigation_load.hpp"

#include <utility>

namespace satnav {

NavigationData::NavigationData(MapGraph loaded)
    : graph(std::move(loaded)), matcher(graph)
#ifdef SATNAV_ENABLE_HUD
    , minimap(graph)
#endif
{}

NavigationLoad::NavigationLoad(std::filesystem::path path, Loader loader) {
    std::packaged_task<std::unique_ptr<NavigationData>()> task(
        [path = std::move(path), loader = std::move(loader)] {
            using Clock = std::chrono::steady_clock;
            using Milliseconds = std::chrono::milliseconds;
            const auto begin = Clock::now();
            auto graph = loader(path);
            const auto graph_done = Clock::now();
            auto data = std::make_unique<NavigationData>(std::move(graph));
            data->graph_load_time = std::chrono::duration_cast<Milliseconds>(graph_done - begin);
            data->prepare_time = std::chrono::duration_cast<Milliseconds>(Clock::now() - graph_done);
            return data;
        });
    result_ = task.get_future();
    worker_ = std::jthread(std::move(task));
}

std::unique_ptr<NavigationData> NavigationLoad::poll() {
    if (!result_.valid() || result_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return nullptr;
    return result_.get();
}

} // namespace satnav
