#include "FormTransport.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <stdexcept>

namespace {
constexpr int kFeatureDimensions = 6;
constexpr int kExactLeafSize = 16;
constexpr size_t kMinimumQueryVisits = 256;
constexpr size_t kVisitsPerNeighbor = 32;
using Point = std::array<double, kFeatureDimensions>;
void Require(bool ok, const char* message) {
    if (!ok)
        throw std::invalid_argument(message);
}
void ValidateColorWeight(float weight) {
    Require(std::isfinite(weight) && weight >= 0 && weight <= FormTransportLimits::MaxColorWeight,
            "Invalid transport color weight");
}
void ValidateSettings(const FormTransportSettings& settings) {
    ValidateColorWeight(settings.colorWeight);
    Require(settings.passes >= 0 && settings.passes <= FormTransportLimits::MaxPasses &&
                settings.neighbors >= 1 && settings.neighbors <= FormTransportLimits::MaxNeighbors,
            "Invalid transport settings");
}
int WidestAxis(const Point& low, const Point& high) {
    int axis = 0;
    for (int d = 1; d < kFeatureDimensions; ++d)
        if (high[d] - low[d] > high[axis] - low[axis])
            axis = d;
    return axis;
}
std::vector<Point> Features(const std::vector<Splat>& splats, float colorWeight) {
    std::vector<Point> values;
    values.reserve(splats.size());
    for (const auto& s : splats)
        values.push_back({s.mean.x, s.mean.y, s.mean.z, colorWeight * double(s.color.r),
                          colorWeight * double(s.color.g), colorWeight * double(s.color.b)});
    return values;
}
double Cost(const Point& a, const Point& b) {
    double sum = 0;
    for (int i = 0; i < kFeatureDimensions; ++i) {
        double d = a[i] - b[i];
        sum += d * d;
    }
    return sum;
}
double Total(const std::vector<Point>& a, const std::vector<Point>& b,
             const std::vector<uint32_t>& ids) {
    double sum = 0;
    for (size_t i = 0; i < a.size(); ++i)
        sum += Cost(a[i], b[ids[i]]);
    return sum;
}

// Hungarian assignment inside bounded leaves is exact; the enclosing spatial
// partition is approximate. Tie iteration order is fixed by canonical IDs.
void AssignLeaf(const std::vector<Point>& a, const std::vector<Point>& b, uint32_t* ia,
                uint32_t* ib, int n, std::vector<uint32_t>& output) {
    std::sort(ia, ia + n);
    std::sort(ib, ib + n);
    std::vector<double> u(n + 1), v(n + 1);
    std::vector<int> p(n + 1), way(n + 1);
    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<double> minv(n + 1, std::numeric_limits<double>::infinity());
        std::vector<bool> used(n + 1, false);
        do {
            used[j0] = true;
            int i0 = p[j0], j1 = 0;
            double delta = std::numeric_limits<double>::infinity();
            for (int j = 1; j <= n; ++j)
                if (!used[j]) {
                    double current = Cost(a[ia[i0 - 1]], b[ib[j - 1]]) - u[i0] - v[j];
                    if (current < minv[j]) {
                        minv[j] = current;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            for (int j = 0; j <= n; ++j)
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else
                    minv[j] -= delta;
            j0 = j1;
        } while (p[j0] != 0);
        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0);
    }
    for (int j = 1; j <= n; ++j)
        output[ia[p[j] - 1]] = ib[j - 1];
}
void Split(const std::vector<Point>& a, const std::vector<Point>& b, uint32_t* ia, uint32_t* ib,
           int n, std::vector<uint32_t>& output) {
    if (n <= kExactLeafSize) {
        AssignLeaf(a, b, ia, ib, n, output);
        return;
    }
    Point low, high;
    low.fill(std::numeric_limits<double>::infinity());
    high.fill(-std::numeric_limits<double>::infinity());
    for (int i = 0; i < n; ++i)
        for (int d = 0; d < kFeatureDimensions; ++d) {
            low[d] = std::min({low[d], a[ia[i]][d], b[ib[i]][d]});
            high[d] = std::max({high[d], a[ia[i]][d], b[ib[i]][d]});
        }
    int axis = WidestAxis(low, high);
    int mid = n / 2;
    auto ca = [&](uint32_t x, uint32_t y) {
        return a[x][axis] != a[y][axis] ? a[x][axis] < a[y][axis] : x < y;
    };
    auto cb = [&](uint32_t x, uint32_t y) {
        return b[x][axis] != b[y][axis] ? b[x][axis] < b[y][axis] : x < y;
    };
    std::nth_element(ia, ia + mid, ia + n, ca);
    std::nth_element(ib, ib + mid, ib + n, cb);
    Split(a, b, ia, ib, mid, output);
    Split(a, b, ia + mid, ib + mid, n - mid, output);
}
struct KDTree {
    struct Node {
        uint32_t point;
        int axis, left, right;
        Point low, high;
    };
    const std::vector<Point>& points;
    std::vector<Node> nodes;
    explicit KDTree(const std::vector<Point>& values) : points(values) {
        std::vector<uint32_t> ids(points.size());
        std::iota(ids.begin(), ids.end(), 0u);
        nodes.reserve(points.size());
        Build(ids, 0, int(ids.size()));
    }
    int Build(std::vector<uint32_t>& ids, int begin, int end) {
        if (begin == end)
            return -1;
        Point low, high;
        low.fill(std::numeric_limits<double>::infinity());
        high.fill(-std::numeric_limits<double>::infinity());
        for (int i = begin; i < end; ++i)
            for (int d = 0; d < kFeatureDimensions; ++d) {
                low[d] = std::min(low[d], points[ids[i]][d]);
                high[d] = std::max(high[d], points[ids[i]][d]);
            }
        int axis = WidestAxis(low, high);
        int mid = (begin + end) / 2;
        std::nth_element(
            ids.begin() + begin, ids.begin() + mid, ids.begin() + end, [&](uint32_t x, uint32_t y) {
                return points[x][axis] != points[y][axis] ? points[x][axis] < points[y][axis]
                                                          : x < y;
            });
        int node = int(nodes.size());
        nodes.push_back({ids[mid], axis, -1, -1, low, high});
        int left = Build(ids, begin, mid), right = Build(ids, mid + 1, end);
        nodes[node].left = left;
        nodes[node].right = right;
        return node;
    }
    using Heap = std::priority_queue<std::pair<double, uint32_t>>;
    void Search(int index, const Point& point, size_t count, Heap& heap, size_t& visits) const {
        if (index < 0 || visits == 0)
            return;
        const auto& node = nodes[index];
        const auto& candidate = points[node.point];
        double bound = 0;
        for (int d = 0; d < kFeatureDimensions; ++d) {
            double delta = std::max({node.low[d] - point[d], point[d] - node.high[d], 0.0});
            bound += delta * delta;
        }
        if (heap.size() == count && bound >= heap.top().first)
            return;
        --visits;
        std::pair<double, uint32_t> item{Cost(point, candidate), node.point};
        if (heap.size() < count)
            heap.push(item);
        else if (item < heap.top()) {
            heap.pop();
            heap.push(item);
        }
        double plane = point[node.axis] - candidate[node.axis];
        int first = plane < 0 ? node.left : node.right, second = plane < 0 ? node.right : node.left;
        Search(first, point, count, heap, visits);
        if (heap.size() < count || plane * plane < heap.top().first)
            Search(second, point, count, heap, visits);
    }
    void Nearest(const Point& point, size_t count, uint32_t* output) const {
        // Bound query work even for coincident points or high-dimensional data.
        // This is approximate nearest-neighbor search; every accepted swap is
        // still tested against the exact endpoint objective.
        Heap heap;
        size_t visits = std::max(kMinimumQueryVisits, count * kVisitsPerNeighbor);
        Search(0, point, count, heap, visits);
        for (size_t i = count; i > 0; --i) {
            output[i - 1] = heap.top().second;
            heap.pop();
        }
    }
};
} // namespace

void ValidateFormTransportMap(const FormTransportMap& map, size_t expectedCount, size_t formCount) {
    const size_t count = map.permutation.size();
    Require(count > 0 && count <= FormTransportLimits::MaxSplats &&
                (!expectedCount || count == expectedCount),
            "Invalid transport map count");
    Require(formCount >= 2 && formCount <= FormTransportLimits::MaxForms && map.from < formCount &&
                map.to < formCount && map.from != map.to,
            "Invalid transport map form indices");
    std::vector<bool> used(count, false);
    for (auto id : map.permutation) {
        Require(id < count && !used[id], "Transport map must be a one-to-one permutation");
        used[id] = true;
    }
}
FormTransportMetrics MeasureFormTransport(const std::vector<Splat>& a, const std::vector<Splat>& b,
                                          const std::vector<uint32_t>& ids, float weight) {
    Require(!a.empty() && a.size() == b.size() && ids.size() == a.size(),
            "Transport endpoint counts differ");
    ValidateColorWeight(weight);
    FormTransportMap map;
    map.permutation = ids;
    ValidateFormTransportMap(map);
    double position = 0, color = 0;
    std::vector<double> distances;
    distances.reserve(a.size());
    for (size_t i = 0; i < a.size(); ++i) {
        double p = 0, c = 0;
        for (int d = 0; d < 3; ++d) {
            double dp = double(a[i].mean[d]) - b[ids[i]].mean[d];
            double dc = double(a[i].color[d]) - b[ids[i]].color[d];
            Require(std::isfinite(dp) && std::isfinite(dc), "Invalid transport position or color");
            p += dp * dp;
            c += dc * dc;
        }
        position += p;
        color += c;
        distances.push_back(std::sqrt(p));
    }
    std::sort(distances.begin(), distances.end());
    double count = double(a.size());
    return {(position + double(weight) * weight * color) / count, std::sqrt(position / count),
            distances[size_t(std::ceil(.95 * count)) - 1], std::sqrt(color / count)};
}
FormTransportMap PrepareFormTransport(const SplatFormLibrary& library, size_t from, size_t to,
                                      const FormTransportSettings& settings) {
    auto started = std::chrono::steady_clock::now();
    ValidateFormLibrary(library);
    Require(from < library.forms.size() && to < library.forms.size() && from != to,
            "Invalid transport pair");
    ValidateSettings(settings);
    const auto& source = library.forms[from];
    const auto& destination = library.forms[to];
    const size_t n = source.size();
    FormTransportMap result;
    result.from = uint32_t(from);
    result.to = uint32_t(to);
    result.colorWeight = settings.colorWeight;
    result.neighbors = settings.neighbors;
    result.permutation.resize(n);
    std::iota(result.permutation.begin(), result.permutation.end(), 0u);
    result.before =
        MeasureFormTransport(source, destination, result.permutation, settings.colorWeight);
    if (result.before.objective == 0) {
        result.after = result.before;
        result.milliseconds =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
                .count();
        return result;
    }
    const auto a = Features(source, settings.colorWeight),
               b = Features(destination, settings.colorWeight);
    std::vector<uint32_t> ia = result.permutation, ib = ia, candidate(n);
    Split(a, b, ia.data(), ib.data(), int(n), candidate);
    if (Total(a, b, candidate) < Total(a, b, result.permutation)) {
        result.permutation = std::move(candidate);
        result.usedHierarchicalStart = true;
    }
    if (settings.passes > 0 && n > 1) {
        const size_t k = std::min(n, size_t(settings.neighbors));
        KDTree tree(b);
        std::vector<uint32_t> neighbors(n * k);
        for (size_t i = 0; i < n; ++i)
            tree.Nearest(a[i], k, neighbors.data() + i * k);
        std::vector<uint32_t> owner(n);
        for (size_t i = 0; i < n; ++i)
            owner[result.permutation[i]] = uint32_t(i);
        for (int pass = 0; pass < settings.passes; ++pass) {
            uint64_t swaps = 0;
            // Alternate sweep order to avoid always favoring low canonical IDs.
            for (size_t step = 0; step < n; ++step) {
                size_t i = (pass % 2) ? n - 1 - step : step;
                for (size_t q = 0; q < k; ++q) {
                    uint32_t target = neighbors[i * k + q], other = owner[target],
                             current = result.permutation[i];
                    if (other == i)
                        continue;
                    double before = Cost(a[i], b[current]) + Cost(a[other], b[target]);
                    double after = Cost(a[i], b[target]) + Cost(a[other], b[current]);
                    if (after < before - 1e-14 * std::max(1.0, before)) {
                        result.permutation[i] = target;
                        result.permutation[other] = current;
                        owner[target] = uint32_t(i);
                        owner[current] = other;
                        ++swaps;
                    }
                }
            }
            result.swaps += swaps;
            result.passes = pass + 1;
            if (swaps == 0)
                break;
        }
    }
    ValidateFormTransportMap(result, n, library.forms.size());
    result.after =
        MeasureFormTransport(source, destination, result.permutation, settings.colorWeight);
    // The shared mapping is always available as an exact fallback, including at
    // extreme numerical scales where a sum might round differently after swaps.
    if (result.after.objective > result.before.objective) {
        std::iota(result.permutation.begin(), result.permutation.end(), 0u);
        result.after = result.before;
        result.usedHierarchicalStart = false;
        result.swaps = 0;
    }
    result.milliseconds =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
            .count();
    return result;
}
FormTransportMap InvertFormTransport(const FormTransportMap& map) {
    ValidateFormTransportMap(map);
    auto inverse = map;
    std::swap(inverse.from, inverse.to);
    for (size_t i = 0; i < map.permutation.size(); ++i)
        inverse.permutation[map.permutation[i]] = uint32_t(i);
    return inverse;
}
std::vector<Splat> ApplyFormTransport(const std::vector<Splat>& destination,
                                      const FormTransportMap& map) {
    ValidateFormTransportMap(map, destination.size());
    std::vector<Splat> output;
    output.reserve(destination.size());
    for (auto id : map.permutation)
        output.push_back(destination[id]);
    return output;
}
