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

constexpr float match_radius = 15.0f;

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
        if (separation > match_radius || std::abs(position.y - truck.position.y) > 4.0f) continue;
        float score = separation + 3.0f * (1.0f - heading);
        // Hold the current lane through minor steering corrections. A real
        // lane change wins once it brings the truck closer to the new lane.
        if (distance_to_path(position, previous) < 1.5f) score -= 1.3f;
        if (score < best.score) best = {&lane, i, next_node, position, score};
    }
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

// Queries in each sampling pass advance along the path. Keep the cumulative
// distance at the current edge so each pass visits every edge at most once.
class PathCursor {
public:
    explicit PathCursor(std::span<const Point> path) : path_(path) {}

    Point at(float station) {
        if (station <= 0.0f) return path_.front();
        while (next_ < path_.size()) {
            const Point a = path_[next_ - 1], b = path_[next_];
            const float gap = distance(a, b);
            if (gap > 0.001f && station <= along_ + gap)
                return a + (b - a) * static_cast<float>((station - along_) / gap);
            along_ += gap;
            ++next_;
        }
        return path_.back();
    }
private:
    std::span<const Point> path_;
    std::size_t next_ = 1;
    double along_ = 0.0;
};

Point sample(std::span<const Point> path, float distance_along) {
    return PathCursor(path).at(distance_along);
}

float path_length(std::span<const Point> path) {
    double total = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) total += distance(path[i - 1], path[i]);
    return static_cast<float>(total);
}

std::vector<Point> resample_uniform(std::span<const Point> path, float step) {
    const float total = path_length(path);
    if (path.size() < 2 || total < 0.01f) return {path.begin(), path.end()};
    const auto count = std::max<std::size_t>(2, static_cast<std::size_t>(std::ceil(total / step)) + 1);
    std::vector<Point> out;
    out.reserve(count);
    PathCursor cursor(path);
    for (std::size_t i = 0; i + 1 < count; ++i) {
        out.push_back(cursor.at(std::min(static_cast<float>(i) * step, total)));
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
    std::size_t segment = 0;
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
                best.segment = i;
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

void assign_curvature_bands(std::vector<Segment>& segments, float interval) {
    const std::size_t n = segments.size();
    if (n < 3) return;

    // Unit horizontal (XZ) direction per arrow.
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
    const auto half_win = static_cast<std::size_t>(std::max(1.0f, std::round(2.0f / interval)));
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t a = i > half_win ? i - half_win : 0;
        const std::size_t b = std::min(n - 1, i + half_win);
        if (b <= a) continue;
        const float cross = tx[a] * tz[b] - tz[a] * tx[b];
        const float dp = std::clamp(tx[a] * tx[b] + tz[a] * tz[b], -1.0f, 1.0f);
        const float angle = std::abs(std::atan2(cross, dp));
        kappa[i] = angle / (static_cast<float>(b - a) * interval);
    }

    // Forza braking lead-in: project upcoming corner curvature backward along
    // the approach (~16 m) so yellow/red cues begin ahead of the turn apex.
    std::vector<float> effective(n, 0.0f);
    const auto lead_segments = static_cast<std::size_t>(16.0f / interval);
    for (std::size_t i = 0; i < n; ++i) {
        float peak = kappa[i];
        const std::size_t end_k = std::min(n - 1, i + lead_segments);
        for (std::size_t j = i + 1; j <= end_k; ++j) {
            const float ahead = static_cast<float>(j - i) * interval;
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
    const std::string_view version(magic, sizeof(magic));
    if (!input || (version != "ETS2NAV1" && version != "ETS2NAV2"))
        throw std::runtime_error("Navigation cache missing or incompatible; run MapPrep");
    const auto count = read<std::uint32_t>(input);
    MapGraph map;
    for (std::uint32_t i = 0; i < count; ++i) {
        Lane lane;
        lane.from = read<NodeId>(input);
        lane.to = read<NodeId>(input);
        if (version == "ETS2NAV2") lane.road = read<std::uint8_t>(input) != 0;
        const auto size = read<std::uint32_t>(input);
        lane.points.reserve(size);
        for (std::uint32_t j = 0; j < size; ++j)
            lane.points.push_back({read<float>(input), read<float>(input), read<float>(input)});
        map.add(std::move(lane));
    }
    return map;
}

namespace {

struct RoadStep {
    const Lane* lane;
    float length;
    const Lane* target = nullptr;
    float distance_to_exit = 0.0f;
    float shift_length = 0.0f;
    float settle = 0.0f;
};

// Compare corresponding road cross-sections. Parallel lanes share the road's
// stationing; intersecting or diverging prefab curves are excluded.
bool parallel_lanes(const Lane& a, const Lane& b) {
    if (!a.road || !b.road || &a == &b || a.points.size() != b.points.size()) return false;
    for (std::size_t i = 0; i < a.points.size(); ++i) {
        const Point offset = b.points[i] - a.points[i];
        const Point tangent = a.points[std::min(i + 1, a.points.size() - 1)] - a.points[i ? i - 1 : 0];
        const float width = length(offset);
        if (width < 0.8f || width > 14.0f || std::abs(offset.y) > 2.0f ||
            std::abs(dot(offset, tangent)) > 0.4f * width * length(tangent)) return false;
        if (i && dot(a.points[i] - a.points[i-1], b.points[i] - b.points[i-1]) <= 0) return false;
    }
    return true;
}

Point corresponding_point(const Lane& source, const Lane& target, float station) {
    for (std::size_t i = 1; i < source.points.size(); ++i) {
        const float segment = distance(source.points[i-1], source.points[i]);
        if (segment > 0.001f && station <= segment)
            return target.points[i-1] + (target.points[i] - target.points[i-1]) * std::max(0.0f, station / segment);
        station -= segment;
    }
    return target.points.back();
}

// A smooth junction turn has largely one direction of rotation. A lateral
// merge introduces an additional turn and counter-turn even when its endpoints
// connect perfectly. Prefer a through path when one reaches the same route.
float junction_weave(const Lane& lane) {
    if (lane.road) return 0.0f;
    float net = 0.0f, total = 0.0f;
    Point previous{};
    bool have_previous = false;
    for (std::size_t i = 1; i < lane.points.size(); ++i) {
        Point tangent = lane.points[i] - lane.points[i-1];
        const float size = std::hypot(tangent.x, tangent.z);
        if (size < 0.05f) continue;
        tangent = tangent * (1.0f / size);
        if (have_previous) {
            const float angle = std::atan2(previous.x * tangent.z - previous.z * tangent.x,
                                           previous.x * tangent.x + previous.z * tangent.z);
            total += std::abs(angle);
            net += angle;
        }
        previous = tangent;
        have_previous = true;
    }
    return std::max(0.0f, total - std::abs(net));
}

const Lane* road_exit_lane(const MapGraph& map, const Lane& source, Point entrance) {
    const Lane* target = nullptr;
    float gap = std::min(2.5f, distance(source.points.back(), entrance) - 1.0f);
    for (const auto& lane : map.outgoing(source.from)) {
        if (lane.to != source.to || !parallel_lanes(source, lane)) continue;
        const float residual = distance(lane.points.back(), entrance);
        if (residual < gap) {
            gap = residual;
            target = &lane;
        }
    }
    return target;
}

float connection_cost(const MapGraph& map, const Lane& source, const Lane& next,
                      float road_distance, float required) {
    const float gap = distance(source.points.back(), next.points.front());
    if (gap <= 1.5f) return gap * 0.1f;
    if (const Lane* target = road_exit_lane(map, source, next.points.front())) {
        const float width = distance(source.points.back(), target->points.back());
        // When possible, use an earlier approach road instead of compressing
        // the maneuver into a short connector immediately before a junction.
        const float shortage = std::max(0.0f, 1.0f - road_distance / required);
        return 1.0f + width * 0.2f + shortage * 5.0f;
    }
    // Preserve minor map discontinuities, but make them more expensive than a
    // connected lane choice; a disconnected path will still stop at the gap.
    return gap <= 6.0f ? 4.0f + gap : 1000.0f + gap;
}

struct LaneOption {
    const Lane* lane;
    float cost = 0.0f;
    std::size_t next = 0;
};

// Select a lane sequence over the whole visible route plus an approach margin.
// A backward pass evaluates every permitted lane of each directed node pair,
// including the effect of its eventual junction exit. The current lane is fixed
// by the truck match. A tie prefers continuing in that lane until a maneuver is
// necessary; the trajectory builder then spreads that maneuver over the road.
std::vector<RoadStep> select_lanes(const MapGraph& map, std::span<const NodeId> route,
                                  const Match& match, float horizon, float lead) {
    std::vector<std::vector<LaneOption>> choices{{{match.lane}}};
    std::vector<float> available_road{match.lane->road ? path_length(match.lane->points) : 0.0f};
    float planned = distance(match.position, match.lane->points[match.segment]);
    for (std::size_t i = match.segment + 1; i < match.lane->points.size(); ++i)
        planned += distance(match.lane->points[i-1], match.lane->points[i]);
    for (std::size_t i = match.next_node + 1; i < route.size() && planned < horizon; ++i) {
        std::vector<LaneOption> options;
        float shortest = std::numeric_limits<float>::infinity();
        bool road = true;
        for (const auto& lane : map.outgoing(route[i-1])) {
            if (lane.to != route[i]) continue;
            options.push_back({&lane});
            shortest = std::min(shortest, path_length(lane.points));
            road = road && lane.road;
        }
        if (options.empty()) break;
        choices.push_back(std::move(options));
        planned += shortest;
        available_road.push_back(road ? available_road.back() + shortest : 0.0f);
    }
    for (std::size_t i = choices.size(); i-- > 0;) {
        for (auto& option : choices[i]) {
            const float weave = choices[i].size() > 1 ? junction_weave(*option.lane) * 40.0f : 0.0f;
            option.cost = weave;
            if (i + 1 == choices.size()) continue;
            float best_cost = std::numeric_limits<float>::infinity();
            float best_gap = best_cost;
            for (std::size_t j = 0; j < choices[i+1].size(); ++j) {
                const auto& next = choices[i+1][j];
                const float gap = distance(option.lane->points.back(), next.lane->points.front());
                const float cost = next.cost + connection_cost(map, *option.lane, *next.lane, available_road[i], lead);
                if (cost < best_cost - 0.001f || (std::abs(cost - best_cost) <= 0.001f && gap < best_gap)) {
                    best_cost = cost;
                    best_gap = gap;
                    option.next = j;
                }
            }
            option.cost += best_cost;
        }
    }
    std::vector<RoadStep> steps;
    std::size_t selected = 0;
    for (const auto& options : choices) {
        const auto& option = options[selected];
        steps.push_back({option.lane, path_length(option.lane->points)});
        selected = option.next;
    }
    return steps;
}

void plan_lane_changes(const MapGraph& map, std::vector<RoadStep>& steps, float lead, float shift) {
    for (std::size_t i = 1; i < steps.size(); ++i) {
        const Point entrance = steps[i].lane->points.front();
        const Lane* target = road_exit_lane(map, *steps[i-1].lane, entrance);
        if (!target) continue;
        const float settle = lead - shift;
        float remaining = 0.0f;
        std::size_t first = i;
        for (std::size_t j = i; j-- > 0;) {
            auto& step = steps[j];
            if (step.target || !parallel_lanes(*step.lane, *target)) break;
            first = j;
            step.target = target;
            step.distance_to_exit = remaining;
            step.shift_length = shift;
            step.settle = settle;
            remaining += step.length;
            if (remaining >= shift + settle || j == 0) break;
            const Point start = target->points.front();
            target = nullptr;
            float best_gap = 2.5f;
            for (const auto& candidate : map.outgoing(steps[j-1].lane->from)) {
                if (candidate.to != steps[j-1].lane->to) continue;
                const float d = distance(candidate.points.back(), start);
                if (d < best_gap && parallel_lanes(*steps[j-1].lane, candidate)) {
                    best_gap = d;
                    target = &candidate;
                }
            }
            if (!target) break;
        }
        // If the parallel corridor began late, compress the shift to its available length.
        for (std::size_t j = first; j < i; ++j) {
            auto& step = steps[j];
            step.settle = std::min(settle, remaining * (settle / lead));
            step.shift_length = std::min(shift, remaining - step.settle);
        }
    }
}

Point road_direction(Point delta) {
    const float horizontal = std::hypot(delta.x, delta.z);
    return horizontal > 0.001f ? Point{delta.x / horizontal, 0, delta.z / horizontal} : Point{};
}

Point lane_start_dir(const Lane& lane) {
    for (std::size_t i = 1; i < lane.points.size(); ++i) {
        const Point dir = road_direction(lane.points[i] - lane.points[i - 1]);
        if (length(dir) > 0.001f) return dir;
    }
    return {};
}

Point lane_end_dir(const Lane& lane) {
    for (std::size_t i = lane.points.size(); i-- > 1;) {
        const Point dir = road_direction(lane.points[i] - lane.points[i - 1]);
        if (length(dir) > 0.001f) return dir;
    }
    return {};
}

float heading_angle_rad(Point a, Point b) {
    if (length(a) < 0.001f || length(b) < 0.001f) return 0.0f;
    return std::acos(std::clamp(dot(a, b), -1.0f, 1.0f));
}

bool is_interrupting_prefab(const MapGraph& map, const Lane& lane, Point approach) {
    if (lane.road || lane.points.size() < 2) return false;
    constexpr float kDegToRad = 3.14159265f / 180.0f;
    constexpr float kTurnThresholdRad = 15.0f * kDegToRad;
    constexpr float kDivergeThresholdRad = 8.0f * kDegToRad;

    const Point h_in = length(approach) > 0.001f ? approach : lane_start_dir(lane);
    if (length(h_in) < 0.001f) return false;

    const Point self_out = lane_end_dir(lane);
    const Point self_chord = road_direction(lane.points.back() - lane.points.front());
    float max_turn = std::max(heading_angle_rad(h_in, self_out), heading_angle_rad(h_in, self_chord));
    for (std::size_t i = 1; i < lane.points.size(); ++i) {
        const Point seg = lane.points[i] - lane.points[i - 1];
        if (std::hypot(seg.x, seg.z) < 0.5f) continue;
        max_turn = std::max(max_turn, heading_angle_rad(h_in, road_direction(seg)));
    }
    if (max_turn >= kTurnThresholdRad) return true;

    // Catch shallow diverging off-ramps when a straighter prefab path shares the entrance.
    const float self_chord_turn = heading_angle_rad(h_in, self_chord);
    const float self_out_turn = heading_angle_rad(h_in, self_out);
    for (const auto& alt : map.outgoing(lane.from)) {
        if (&alt == &lane || alt.road || alt.points.size() < 2) continue;
        if (distance(alt.points.front(), lane.points.front()) > 15.0f) continue;
        if (dot(lane_start_dir(alt), h_in) < 0.85f) continue;
        const Point alt_out = lane_end_dir(alt);
        const Point alt_chord = road_direction(alt.points.back() - alt.points.front());
        const float alt_chord_turn = heading_angle_rad(h_in, alt_chord);
        const float alt_out_turn = heading_angle_rad(h_in, alt_out);
        if ((alt_chord_turn < self_chord_turn && heading_angle_rad(self_chord, alt_chord) >= kDivergeThresholdRad) ||
            (alt_out_turn < self_out_turn && heading_angle_rad(self_out, alt_out) >= kDivergeThresholdRad)) {
            return true;
        }
    }
    return false;
}

constexpr float max_jog_length = 35.0f;

// Measure every segment against the same approach heading, so a densely
// sampled merge can build up its deflection a few degrees at a time.
std::size_t jog_end(std::span<const Point> path, std::size_t start, Point forward) {
    float run = 0;
    bool deflected = false;
    for (std::size_t j = start; j + 1 < path.size(); ++j) {
        const Point delta = path[j+1] - path[j];
        const float alignment = dot(road_direction(delta), forward);
        if (alignment > 0.9998f) return deflected ? j : start;
        if (deflected && alignment > 0.996f &&
            (j + 2 == path.size() || dot(road_direction(path[j+2] - path[j+1]), forward) <= alignment))
            return j; // resumed the incoming heading within five degrees
        run += length(delta);
        if (run > max_jog_length || alignment < -0.05f) break;
        if (alignment < 0.985f) deflected = true; // at least ten degrees
    }
    return start;
}

// The legacy single-path estimate is only applicable to an otherwise straight
// corridor. Classify the full selected lane, including portions behind the
// truck and beyond the visible trace. A short entry jog in a turning prefab
// must not qualify just because the entry itself returns to its heading.
bool straight_jog_corridor(const MapGraph& map, const Lane& lane, Point approach) {
    for (const auto& alternative : map.outgoing(lane.from)) {
        if (&alternative == &lane) continue;
        if (alternative.to == lane.to && (!lane.road || parallel_lanes(lane, alternative))) return false;
        // Another prefab exit reached from this entrance means a short,
        // straightening bend may be a junction exit rather than a merge.
        if (!lane.road && !alternative.road && distance(lane.points.front(), alternative.points.front()) <= 1.5f)
            return false;
    }
    const auto& points = lane.points;
    Point forward = approach;
    if (length(forward) < 0.001f) forward = road_direction(points[1] - points[0]);
    for (std::size_t i = 0; i + 1 < points.size();) {
        const Point heading = road_direction(points[i+1] - points[i]);
        if (length(heading) < 0.001f || dot(heading, forward) >= 0.996f) {
            ++i;
            continue;
        }
        const auto end = jog_end(points, i, forward);
        if (end == i) return false;
        const Point right{forward.z, 0, -forward.x};
        const float offset = std::abs(dot(points[end] - points[i], right));
        if (offset < 1.5f || offset > 14.0f) return false;
        i = end;
    }
    return true;
}

std::size_t advance_jogs(std::vector<Point>& path, std::size_t first, std::size_t lane_start,
                         Point truck, float lead, float shift) {
    for (std::size_t i = std::max(first + 1, lane_start); i + 2 < path.size(); ++i) {
        const Point forward = road_direction(path[i] - path[i-1]);
        const Point right{forward.z, 0, -forward.x};
        const auto j = jog_end(path, i, forward);
        if (j == i) continue;
        const float offset = dot(path[j] - path[i], right);
        if (std::abs(offset) < 1.5f || std::abs(offset) > 14.0f) continue;

        // Walk back along the approach, stopping at an earlier turn or maneuver.
        std::size_t begin = i;
        float available = 0;
        while (begin > first && available < lead) {
            const Point delta = path[begin] - path[begin-1];
            if (dot(road_direction(delta), forward) < 0.866f) break;
            available += length(delta);
            --begin;
        }
        const float start = std::min(lead, available);
        const float initial = begin == 0 && available < lead
            ? std::clamp(dot(truck - path.front(), right) / offset, 0.0f, 1.0f) : 0.0f;
        // Reconstruct the original approach length from the fraction already driven.
        const float settle = lead - shift;
        const float end = initial == 1 ? 0 : std::min(settle, start * settle / (lead - shift * initial));
        std::vector<Point> approach;
        float remaining = available;
        for (std::size_t k = begin; k < i; ++k) {
            const Point delta = path[k+1] - path[k];
            const float len = length(delta);
            const Point tangent = road_direction(delta);
            const Point normal{tangent.z, 0, -tangent.x};
            auto add = [&](float before) {
                const float t = std::clamp((start - before) / (start - end), 0.0f, 1.0f);
                approach.push_back(path[k] + delta * ((remaining - before) / len)
                                   + normal * (offset * (initial + (1 - initial) * t)));
            };
            add(remaining);
            for (float boundary : {start, end})
                if (boundary < remaining && boundary > remaining - len) add(boundary);
            remaining -= len;
        }
        // Remove the original lateral motion without flattening the road grade.
        for (std::size_t k = i; k < j; ++k) {
            const Point shifted = path[k] + right * dot(path[j] - path[k], right);
            if (distance(shifted, path[j]) > 0.001f && distance(approach.back(), shifted) > 0.001f)
                approach.push_back(shifted);
        }
        path.erase(path.begin() + begin, path.begin() + j);
        path.insert(path.begin() + begin, approach.begin(), approach.end());
        first = i = begin + approach.size();
    }
    return first;
}

} // namespace

std::vector<Point> build_trace(const MapGraph& map, std::span<const NodeId> route,
                               Pose truck, float lookahead, std::span<const Point> previous,
                               std::vector<LaneChange>* changes, const DrivingLine& line, RouteInfo* info) {
    return RouteMatcher(map).build_trace(route, truck, lookahead, previous, changes, line, info);
}

std::vector<Point> RouteMatcher::build_trace(std::span<const NodeId> route, Pose truck, float lookahead,
                                             std::span<const Point> previous, std::vector<LaneChange>* changes,
                                             const DrivingLine& line, RouteInfo* info) {
    if (changes) changes->clear();
    if (info) *info = {};
    if (route.empty() || lookahead <= 0) return {};
    const auto& map = map_;
    if (!std::ranges::equal(nodes_, route)) {
        nodes_.assign(route.begin(), route.end());
        candidates_.clear();
        // Keep route and lane order so ties at junctions resolve as before.
        for (std::size_t i = 1; i < route.size(); ++i) {
            for (const auto& lane : map.outgoing(route[i - 1])) {
                if (lane.to != route[i] || lane.points.size() < 2) continue;
                const auto p = lane.points.front();
                Candidate c{&lane, i, p.x, p.x, p.z, p.z};
                for (const auto point : lane.points) {
                    c.min_x = std::min(c.min_x, point.x);
                    c.max_x = std::max(c.max_x, point.x);
                    c.min_z = std::min(c.min_z, point.z);
                    c.max_z = std::max(c.max_z, point.z);
                }
                candidates_.push_back(c);
            }
        }
    }
    Match best;
    for (const auto& c : candidates_) {
        if (truck.position.x < c.min_x - match_radius || truck.position.x > c.max_x + match_radius ||
            truck.position.z < c.min_z - match_radius || truck.position.z > c.max_z + match_radius) continue;
        match_lane(best, *c.lane, c.next_node, truck, previous);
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

    const float shift = line.lane_change_distance_m;
    const float lead = std::max({line.lead_distance_m, truck.speed_mps * 10.0f, shift});
    const float margin = lead + max_jog_length;
    float budget = lookahead + margin;
    auto steps = select_lanes(map, route, best, budget, lead);
    plan_lane_changes(map, steps, lead, shift);

    std::vector<Point> path{best.position};
    float first_station = distance(best.lane->points[best.segment-1], best.position);
    for (std::size_t i = 1; i < best.segment; ++i)
        first_station += distance(best.lane->points[i-1], best.lane->points[i]);

    if (info) {
        float dist = 0.0f;
        for (std::size_t i = 0; i < steps.size(); ++i) {
            if (i > 0 && distance(steps[i - 1].lane->points.back(), steps[i].lane->points.front()) > 6.0f &&
                !steps[i].target) {
                info->next_interrupt_m = std::min(info->next_interrupt_m, dist);
                break;
            }
            const Point approach = i > 0 ? lane_end_dir(*steps[i - 1].lane) : road_direction(truck.forward);
            if (!steps[i].lane->road && is_interrupting_prefab(map, *steps[i].lane, approach)) {
                info->next_interrupt_m = std::min(info->next_interrupt_m, dist);
                break;
            }
            const float step_len = (i == 0) ? std::max(0.0f, steps[i].length - first_station) : steps[i].length;
            dist += step_len;
        }
    }
    // A driver who has not yet followed the suggested shift still needs a
    // continuous path from their current lateral position. Re-anchor only if
    // the deviation from the planned curve is significant.
    float correction_start = -1.0f;
    float correction_fraction = 0.0f;
    float correction_settle = 0.0f;
    std::size_t corrected_steps = 0;
    if (steps.front().target) {
        const auto& step = steps.front();
        const float remaining = step.length - first_station + step.distance_to_exit;
        const Point offset = corresponding_point(*step.lane, *step.target, first_station) - best.position;
        const float lateral = std::clamp(dot(truck.position - best.position, offset) / dot(offset, offset), 0.0f, 1.0f);
        const float t = std::clamp(1.0f - (remaining - step.settle) / step.shift_length, 0.0f, 1.0f);
        if (remaining > 0.01f && t > 0.0f && (t - lateral) * length(offset) > 0.5f) {
            correction_start = remaining;
            correction_fraction = lateral;
            correction_settle = std::min(step.settle, remaining * (step.settle / (step.settle + step.shift_length)));
            corrected_steps = 1;
            while (corrected_steps < steps.size() && steps[corrected_steps].target &&
                   steps[corrected_steps-1].distance_to_exit > 0.0f) ++corrected_steps;
        }
    }
    // After crossing the lane midpoint the destination lane wins the match.
    // Keep the part of the previous diagonal that converges onto that lane.
    if (!steps.front().target && best.lane->road && previous.size() >= 2) {
        const auto here = project_onto_prefix(truck.position, previous, 25.0f);
        const auto on_trace = sample(previous, here.along);
        if (here.separation < 0.5f && distance(best.position, on_trace) > 0.1f) {
            const auto& lane = best.lane->points;
            float along = here.along;
            for (std::size_t k = here.segment; k < previous.size(); ++k) {
                along += distance(k == here.segment ? on_trace : previous[k-1], previous[k]);
                if (along > here.along + shift + 1) break;
                const auto join = project_onto_prefix(previous[k], lane, steps.front().length);
                if (join.separation > 0.01f || join.along <= first_station) continue;
                path.front() = on_trace;
                if (changes) changes->push_back({on_trace, previous[k]});
                for (std::size_t j = here.segment; j <= k; ++j)
                    if (!append_point(path, previous[j], budget)) break;
                best.segment = join.segment;
                break;
            }
        }
    }
    bool changing = false;
    std::size_t unplanned = path.size() - 1;
    for (std::size_t i = 0; i < steps.size() && budget > 0; ++i) {
        const auto& step = steps[i];
        const float start = i == 0 ? first_station : 0.0f;
        if (i && distance(path.back(), step.lane->points.front()) > 6.0f && !step.target) break;
        if (!step.target) {
            if (changing) { if (changes) changes->back().end = path.back(); changing = false; }
            // An artificial gap between node pairs is not a mapped lane change.
            const bool connected = i == 0 || distance(path.back(), step.lane->points.front()) < 0.001f;
            const std::size_t lane_start = connected ? path.size() - 1 : path.size() + 1;
            Point approach{};
            if (i > 0 && connected) {
                const auto& points = steps[i-1].lane->points;
                approach = road_direction(points.back() - points[points.size()-2]);
            }
            for (std::size_t k = i == 0 ? best.segment : 0; k < step.lane->points.size(); ++k)
                if (!append_point(path, step.lane->points[k], budget)) break;
            if (straight_jog_corridor(map, *step.lane, approach)) {
                if (!connected) unplanned = lane_start - 1;
                unplanned = advance_jogs(path, unplanned, lane_start, truck.position, lead, shift);
            } else {
                unplanned = path.size() - 1;
            }
            continue;
        }
        PathCursor source_lane(step.lane->points);
        for (float station = start;; station = std::min(station + 1.0f, step.length)) {
            const float before_exit = step.length - station + step.distance_to_exit;
            const bool corrected = i < corrected_steps;
            const float t = corrected
                ? std::clamp((correction_start - before_exit) / (correction_start - correction_settle), 0.0f, 1.0f)
                : std::clamp(1.0f - (before_exit - step.settle) / step.shift_length, 0.0f, 1.0f);
            const float blend = corrected ? correction_fraction + (1.0f - correction_fraction) * t : t;
            const Point source = source_lane.at(station);
            const Point target = corresponding_point(*step.lane, *step.target, station);
            const Point point = source + (target - source) * blend;
            if (i == 0 && station == start) path.front() = point;
            if (budget > margin && t > 0.001f && t < 0.999f) {
                if (!changing && changes) changes->push_back({point, point});
                changing = true;
                if (changes) changes->back().end = point;
            } else if (changing) {
                if (changes) changes->back().end = point;
                changing = false;
            }
            if (!append_point(path, point, budget)) break;
            if (station >= step.length) break;
        }
        unplanned = path.size() - 1;
    }
    if (info && budget > 1.0f) {
        info->next_interrupt_m = std::min(info->next_interrupt_m, path_length(path));
    }
    std::vector<Point> visible{path.front()};
    for (std::size_t i = 1; i < path.size(); ++i)
        if (!append_point(visible, path[i], lookahead)) break;
    return visible;
}

void RibbonSmoother::reset() {
    smoothed_.clear();
    phase_ = 0.0f;
    first_piece_index_ = 0;
}

std::vector<Point> RibbonSmoother::update(std::span<const Point> raw_path, float dt_seconds, float interval) {
    if (interval_ != interval) {
        reset();
        interval_ = interval;
    }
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
        first_piece_index_ = 0;
        return smoothed_;
    }

    // World-anchor the arrow phase so chevrons stay glued to the road surface.
    const float shifted_phase = phase_ - front.along;
    first_piece_index_ -= static_cast<std::int64_t>(std::floor(shifted_phase / interval));
    phase_ = std::fmod(shifted_phase, interval);
    if (phase_ < 0.0f) phase_ += interval;

    const float alpha_xz = dt > 0.0f ? 1.0f - std::exp(-dt / 0.10f) : 1.0f;
    const float alpha_y = dt > 0.0f ? 1.0f - std::exp(-dt / 0.16f) : 1.0f;

    PathCursor previous(smoothed_);
    float accum = 0.0f;
    for (std::size_t i = 0; i < target.size(); ++i) {
        if (i > 0) accum += distance(target[i - 1], target[i]);
        const float prev_s = front.along + accum;
        if (prev_s <= prev_total) {
            const Point prev_pt = previous.at(prev_s);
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

std::vector<Segment> ribbon_segments(std::span<const Point> path, float phase, std::span<const LaneChange> changes, const DrivingLine& line) {
    if (path.size() < 2) return {};
    const float total = path_length(path);
    if (total < 0.5f) return {};

    const float model_length = line.arrow_length_m / 0.90f;
    const float interval = line.arrow_interval_m;
    float start_offset = std::fmod(phase, interval);
    if (start_offset < 0.0f) start_offset += interval;

    std::vector<Segment> segments;
    // A long arrow can overlap the next one, so advance the two ends separately.
    PathCursor starts(path), ends(path);
    for (float offset = start_offset; offset + model_length - 0.01f <= total; offset += interval) {
        const float end = std::min(offset + model_length, total);
        segments.push_back({starts.at(offset), ends.at(end), SegmentBand::blue, (offset + end) * 0.5f});
    }
    if (segments.empty()) {
        segments.push_back({sample(path, 0.0f), sample(path, total), SegmentBand::blue, total * 0.5f});
    }
    assign_curvature_bands(segments, interval);
    // Green chevrons announce an upcoming lateral maneuver while retaining
    // stronger yellow/red braking guidance on curves.
    for (const auto& change : changes) {
        const float start = project_onto_prefix(change.start, path, total).along;
        const float end = project_onto_prefix(change.end, path, total).along;
        for (std::size_t i = 0; i < segments.size(); ++i) {
            const float station = start_offset + static_cast<float>(i) * interval;
            if (station + model_length >= start && station <= end)
                segments[i].lane_change = true;
            if (station >= start - 20.0f && station <= end && segments[i].band == SegmentBand::blue)
                segments[i].band = SegmentBand::green;
        }
    }
    return segments;
}

} // namespace satnav
