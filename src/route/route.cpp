#include "route/route.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace satnav {
namespace {

Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Point operator*(Point p, float s) { return {p.x * s, p.y * s, p.z * s}; }
float dot(Point a, Point b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float length(Point p) { return std::sqrt(dot(p, p)); }
float distance(Point a, Point b) { return length(a - b); }

struct Match {
    const Lane* lane = nullptr;
    std::size_t segment = 0;
    std::size_t next_node = 0;
    Point position{};
    float score = std::numeric_limits<float>::infinity();
};

float distance_to_path(Point position, std::span<const Point> path) {
    float result = std::numeric_limits<float>::infinity();
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto line = path[i] - path[i - 1];
        const float squared = dot(line, line);
        if (squared < 0.0001f) continue;
        const float t = std::clamp(dot(position - path[i - 1], line) / squared, 0.0f, 1.0f);
        result = std::min(result, distance(position, path[i - 1] + line * t));
    }
    return result;
}

void match_lane(Match& best, const Lane& lane, std::size_t next_node, Pose truck,
                std::span<const Point> previous) {
    for (std::size_t i = 1; i < lane.points.size(); ++i) {
        const Point a = lane.points[i - 1];
        const Point line = lane.points[i] - a;
        const float squared = dot(line, line);
        if (squared < 0.0001f) continue;
        const float heading = dot(line, truck.forward) / std::sqrt(squared);
        if (heading < 0.2f) continue;
        const float t = std::clamp(dot(truck.position - a, line) / squared, 0.0f, 1.0f);
        const Point position = a + line * t;
        const float separation = distance(position, truck.position);
        if (separation > 15.0f || std::abs(position.y - truck.position.y) > 4.0f) continue;
        float score = separation + 3.0f * (1.0f - heading);
        // Hold the current lane through minor steering corrections. A real
        // lane change wins once it brings the truck closer to the new lane.
        if (distance_to_path(position, previous) < 1.5f) score -= 1.3f;
        if (score < best.score) best = {&lane, i, next_node, position, score};
    }
}

// Junction lanes are directed. Follow the connected entrance closest to the
// chosen lane's exit, and stop at a genuine gap in the navigable geometry.
const Lane* next_lane(const MapGraph& map, NodeId from, NodeId to, Point previous) {
    const Lane* best = nullptr;
    float best_distance = 6.0f;
    for (const auto& lane : map.outgoing(from)) {
        if (lane.to != to) continue;
        const float gap = distance(previous, lane.points.front());
        if (gap < best_distance) {
            best = &lane;
            best_distance = gap;
        }
    }
    return best;
}

bool append_point(std::vector<Point>& path, Point point, float& remaining) {
    const Point last = path.back();
    const float gap = distance(last, point);
    if (gap < 0.001f) return remaining > 0;
    if (gap >= remaining) {
        path.push_back(last + (point - last) * (remaining / gap));
        remaining = 0;
        return false;
    }
    path.push_back(point);
    remaining -= gap;
    return true;
}

Point sample(std::span<const Point> path, float distance_along) {
    if (distance_along <= 0.0f) return path.front();
    for (std::size_t i = 1; i < path.size(); ++i) {
        const float gap = distance(path[i - 1], path[i]);
        if (gap > 0.001f && distance_along <= gap)
            return path[i - 1] + (path[i] - path[i - 1]) * (distance_along / gap);
        distance_along -= gap;
    }
    return path.back();
}

float path_length(std::span<const Point> path) {
    float total = 0.0f;
    for (std::size_t i = 1; i < path.size(); ++i) total += distance(path[i - 1], path[i]);
    return total;
}

std::vector<Point> resample_uniform(std::span<const Point> path, float step) {
    const float total = path_length(path);
    if (path.size() < 2 || total < 0.01f) return {path.begin(), path.end()};
    const auto count = std::max<std::size_t>(2, static_cast<std::size_t>(std::ceil(total / step)) + 1);
    std::vector<Point> out;
    out.reserve(count);
    for (std::size_t i = 0; i + 1 < count; ++i) {
        out.push_back(sample(path, std::min(static_cast<float>(i) * step, total)));
    }
    out.push_back(path.back());
    return out;
}

void smooth_spatial(std::vector<Point>& pts, int xz_passes, int y_passes) {
    if (pts.size() < 3) return;
    std::vector<Point> tmp = pts;
    const int passes = std::max(xz_passes, y_passes);
    for (int pass = 0; pass < passes; ++pass) {
        const bool do_xz = pass < xz_passes;
        const bool do_y = pass < y_passes;
        for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
            if (do_xz) {
                tmp[i].x = 0.25f * pts[i - 1].x + 0.50f * pts[i].x + 0.25f * pts[i + 1].x;
                tmp[i].z = 0.25f * pts[i - 1].z + 0.50f * pts[i].z + 0.25f * pts[i + 1].z;
            } else {
                tmp[i].x = pts[i].x;
                tmp[i].z = pts[i].z;
            }
            if (do_y) {
                tmp[i].y = 0.25f * pts[i - 1].y + 0.50f * pts[i].y + 0.25f * pts[i + 1].y;
            } else {
                tmp[i].y = pts[i].y;
            }
        }
        pts.swap(tmp);
    }
}

struct Projection {
    float along = 0.0f;
    float separation = std::numeric_limits<float>::infinity();
};

Projection project_onto_prefix(Point query, std::span<const Point> path, float max_search_along) {
    Projection best;
    float accum = 0.0f;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const Point a = path[i - 1];
        const Point seg = path[i] - a;
        const float seg_len = length(seg);
        if (seg_len > 0.0001f) {
            const float t = std::clamp(dot(query - a, seg) / (seg_len * seg_len), 0.0f, 1.0f);
            const Point proj = a + seg * t;
            const float sep = distance(query, proj);
            if (sep < best.separation) {
                best.separation = sep;
                best.along = accum + t * seg_len;
            }
        }
        accum += seg_len;
        if (accum > max_search_along) break;
    }
    return best;
}

SegmentBand band_for_curvature(float kappa) {
    // Curvature kappa = 1 / radius (rad/m) tuned for ETS2 European truck roads:
    //   R > 160 m -> blue (cruise)
    //   75..160 m -> green (gentle bend)
    //   32..75 m  -> yellow (moderate curve / lift)
    //   R <= 32 m -> red (tight corner / braking zone)
    if (kappa >= 0.031f) return SegmentBand::red;
    if (kappa >= 0.0133f) return SegmentBand::yellow;
    if (kappa >= 0.00625f) return SegmentBand::green;
    return SegmentBand::blue;
}

void assign_curvature_bands(std::vector<Segment>& segments) {
    const std::size_t n = segments.size();
    if (n < 3) return;

    // Unit horizontal (XZ) direction per 1.0 m segment.
    std::vector<float> tx(n, 0.0f), tz(n, 1.0f);
    for (std::size_t i = 0; i < n; ++i) {
        const float dx = segments[i].end.x - segments[i].start.x;
        const float dz = segments[i].end.z - segments[i].start.z;
        const float len = std::hypot(dx, dz);
        if (len > 1e-4f) {
            tx[i] = dx / len;
            tz[i] = dz / len;
        }
    }

    // Centered multi-segment curvature estimate (~4 m chord) to suppress noise.
    std::vector<float> kappa(n, 0.0f);
    constexpr std::size_t half_win = 2;
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t a = i > half_win ? i - half_win : 0;
        const std::size_t b = std::min(n - 1, i + half_win);
        if (b <= a) continue;
        const float cross = tx[a] * tz[b] - tz[a] * tx[b];
        const float dp = std::clamp(tx[a] * tx[b] + tz[a] * tz[b], -1.0f, 1.0f);
        const float angle = std::abs(std::atan2(cross, dp));
        kappa[i] = angle / static_cast<float>(b - a);
    }

    // Forza braking lead-in: project upcoming corner curvature backward along
    // the approach (~16 m) so yellow/red cues begin ahead of the turn apex.
    std::vector<float> effective(n, 0.0f);
    constexpr std::size_t lead_segments = 16;
    for (std::size_t i = 0; i < n; ++i) {
        float peak = kappa[i];
        const std::size_t end_k = std::min(n - 1, i + lead_segments);
        for (std::size_t j = i + 1; j <= end_k; ++j) {
            const float ahead = static_cast<float>(j - i);
            const float decay = ahead <= 5.0f ? 1.0f : 1.0f - 0.45f * ((ahead - 5.0f) / 11.0f);
            peak = std::max(peak, kappa[j] * decay);
        }
        effective[i] = peak;
    }

    // Short 3-tap box smooth on effective curvature to avoid single-arrow flicker.
    for (std::size_t i = 0; i < n; ++i) {
        const float prev = effective[i > 0 ? i - 1 : 0];
        const float next = effective[i + 1 < n ? i + 1 : n - 1];
        const float smoothed_k = 0.25f * prev + 0.50f * effective[i] + 0.25f * next;
        segments[i].band = band_for_curvature(smoothed_k);
    }
}

template<class T> T read(std::istream& stream) {
    T value{};
    if (!stream.read(reinterpret_cast<char*>(&value), sizeof(value)))
        throw std::runtime_error("Incomplete navigation cache");
    return value;
}

} // namespace

void MapGraph::add(Lane lane) {
    if (lane.points.size() < 2 || lane.from == lane.to) return;
    auto& sources = predecessors_[lane.to];
    if (std::find(sources.begin(), sources.end(), lane.from) == sources.end())
        sources.push_back(lane.from);
    lanes_[lane.from].push_back(std::move(lane));
    ++lane_count_;
}

const std::vector<Lane>& MapGraph::outgoing(NodeId from) const {
    static const std::vector<Lane> empty;
    const auto it = lanes_.find(from);
    return it == lanes_.end() ? empty : it->second;
}

const std::vector<NodeId>& MapGraph::predecessors(NodeId to) const {
    static const std::vector<NodeId> empty;
    const auto it = predecessors_.find(to);
    return it == predecessors_.end() ? empty : it->second;
}

MapGraph MapGraph::load(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    char magic[8]{};
    input.read(magic, sizeof(magic));
    if (!input || std::string_view(magic, sizeof(magic)) != "ETS2NAV1")
        throw std::runtime_error("Navigation cache missing or incompatible; run MapPrep");
    const auto count = read<std::uint32_t>(input);
    MapGraph map;
    for (std::uint32_t i = 0; i < count; ++i) {
        Lane lane;
        lane.from = read<NodeId>(input);
        lane.to = read<NodeId>(input);
        const auto size = read<std::uint32_t>(input);
        lane.points.reserve(size);
        for (std::uint32_t j = 0; j < size; ++j)
            lane.points.push_back({read<float>(input), read<float>(input), read<float>(input)});
        map.add(std::move(lane));
    }
    return map;
}

std::vector<Point> build_trace(const MapGraph& map, std::span<const NodeId> route,
                               Pose truck, float lookahead, std::span<const Point> previous) {
    if (route.empty() || lookahead <= 0) return {};
    Match best;
    for (std::size_t i = 1; i < route.size(); ++i) {
        for (const auto& lane : map.outgoing(route[i - 1])) {
            if (lane.to == route[i]) match_lane(best, lane, i, truck, previous);
        }
    }
    // The game can begin its route at the first node ahead of the truck.
    if (!best.lane) {
        for (NodeId from : map.predecessors(route.front())) {
            for (const auto& lane : map.outgoing(from)) {
                if (lane.to == route.front()) match_lane(best, lane, 0, truck, previous);
            }
        }
    }
    if (!best.lane) return {};

    std::vector<Point> path{best.position};
    for (std::size_t i = best.segment; i < best.lane->points.size(); ++i)
        if (!append_point(path, best.lane->points[i], lookahead)) return path;

    for (std::size_t i = best.next_node + 1; i < route.size(); ++i) {
        const Lane* lane = next_lane(map, route[i - 1], route[i], path.back());
        if (!lane) break;
        for (Point point : lane->points)
            if (!append_point(path, point, lookahead)) return path;
    }
    return path;
}

void RibbonSmoother::reset() {
    smoothed_.clear();
    phase_ = 0.0f;
}

std::vector<Point> RibbonSmoother::update(std::span<const Point> raw_path, float dt_seconds) {
    if (raw_path.size() < 2) {
        reset();
        return {};
    }

    constexpr float sample_step = 0.5f;
    std::vector<Point> target = resample_uniform(raw_path, sample_step);
    smooth_spatial(target, /*xz_passes=*/3, /*y_passes=*/5);

    if (smoothed_.size() < 2) {
        smoothed_ = target;
        phase_ = 0.0f;
        return smoothed_;
    }

    const float dt = std::clamp(dt_seconds, 0.0f, 0.25f);
    const Projection front = project_onto_prefix(target.front(), smoothed_, 25.0f);
    const float prev_total = path_length(smoothed_);

    // Check continuity across the shared overlap so a genuine GPS reroute snaps
    // cleanly rather than ghost-blending across diverging exits.
    bool continuous = front.separation <= 3.0f && front.along <= prev_total;
    if (continuous && target.size() >= 6) {
        const float check_s = std::min(20.0f, path_length(target) * 0.5f);
        if (front.along + check_s <= prev_total) {
            const Point t_mid = sample(target, check_s);
            const Point p_mid = sample(smoothed_, front.along + check_s);
            if (distance(t_mid, p_mid) > 3.5f) continuous = false;
        }
    }

    if (!continuous) {
        smoothed_ = target;
        phase_ = 0.0f;
        return smoothed_;
    }

    // World-anchor the arrow phase so chevrons stay glued to the road surface.
    phase_ = std::fmod(phase_ - front.along, 1.0f);
    if (phase_ < 0.0f) phase_ += 1.0f;

    const float alpha_xz = dt > 0.0f ? 1.0f - std::exp(-dt / 0.10f) : 1.0f;
    const float alpha_y = dt > 0.0f ? 1.0f - std::exp(-dt / 0.16f) : 1.0f;

    float accum = 0.0f;
    for (std::size_t i = 0; i < target.size(); ++i) {
        if (i > 0) accum += distance(target[i - 1], target[i]);
        const float prev_s = front.along + accum;
        if (prev_s <= prev_total) {
            const Point prev_pt = sample(smoothed_, prev_s);
            if (distance(target[i], prev_pt) < 3.0f) {
                target[i].x = prev_pt.x + (target[i].x - prev_pt.x) * alpha_xz;
                target[i].y = prev_pt.y + (target[i].y - prev_pt.y) * alpha_y;
                target[i].z = prev_pt.z + (target[i].z - prev_pt.z) * alpha_xz;
            }
        }
    }

    smooth_spatial(target, /*xz_passes=*/1, /*y_passes=*/2);
    smoothed_ = target;
    return smoothed_;
}

std::vector<Segment> ribbon_segments(std::span<const Point> path, float phase) {
    if (path.size() < 2) return {};
    const float total = path_length(path);
    if (total < 0.5f) return {};

    float start_offset = std::fmod(phase, 1.0f);
    if (start_offset < 0.0f) start_offset += 1.0f;

    std::vector<Segment> segments;
    for (float offset = start_offset; offset + 0.99f <= total; offset += 1.0f) {
        const float end = std::min(offset + 1.0f, total);
        segments.push_back({sample(path, offset), sample(path, end), SegmentBand::blue});
    }
    if (segments.empty()) {
        segments.push_back({sample(path, 0.0f), sample(path, total), SegmentBand::blue});
    }
    assign_curvature_bands(segments);
    return segments;
}

} // namespace satnav
