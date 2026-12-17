// Offline Q4 lower bound. Distances are in km. See README.md for the proof.
// Input rows: n followed by n pairs of Cartesian coordinates, in km.
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

namespace {
constexpr double radius = 1.7999999;
constexpr double beta = 0.50710;
constexpr double pi = 3.141592653589793;
constexpr int bins = 600;
constexpr double step = beta / bins;
constexpr int max_n = 15;
const double endpoint = radius * (1 / std::cos(beta) - beta);
const double tangent_limit = radius * std::tan(beta);
constexpr double inf = 1e20;

struct Point {
    double x, y;
    double r() const { return std::hypot(x, y); }
    double angle() const { return std::atan2(y, x); }
    double distance(Point p) const { return std::hypot(x - p.x, y - p.y); }
};

// Minimum adjusted distance from a visit to the end of an outer arc.
// Use lower estimates of both terms over the final bisection bracket.
double support(double r, double s) {
    const double z = radius - r * std::cos(s), w = r * std::sin(s);
    double lo = std::max(0., radius * std::tan(s)), hi = tangent_limit;
    for (int i = 0; i < 28; ++i) {
        const double t = (lo + hi) / 2;
        if ((t - w) * (1 + (t / radius) * (t / radius)) < std::hypot(z, t - w))
            lo = t;
        else
            hi = t;
    }
    return std::hypot(z, lo - w) - radius * std::atan(hi / radius) - 1e-9;
}

int lowest(int bits) { return __builtin_ctz(static_cast<unsigned>(bits)); }

double lower(const std::vector<Point>& points) {
    const int n = static_cast<int>(points.size()), size = 1 << n;
    double dist[max_n][max_n], link[max_n][max_n];
    std::array<std::array<double, 2 * bins + 1>, max_n> g;
    for (int i = 0; i < n; ++i) {
        for (int k = -bins; k <= bins; ++k)
            g[i][bins + k] = support(points[i].r(), k * step);
        for (int j = 0; j <= i; ++j) {
            dist[j][i] = dist[i][j] = points[i].distance(points[j]);
            double angle = std::abs(points[i].angle() - points[j].angle());
            if (angle > pi) angle = 2 * pi - angle;
            // Round BOTH arguments upward. A negative share is possible.
            const int gap = std::min(2 * bins, 1 + int(std::ceil((angle + 1e-10) / step)));
            double best = inf;
            for (int k = gap - bins; k <= bins; ++k)
                best = std::min(best, g[i][bins + k] + g[j][bins + gap - k]);
            link[i][j] = link[j][i] = best;
        }
    }

    // A block is a consecutive list of meals between two outer listens,
    // before the first such listen, or after the last one.
    std::vector<double> inside(size, inf), first(size, inf), last(size, inf);
    std::vector<double> dp(size * n);
    for (int start = 0; start < n; ++start) {
        std::fill(dp.begin(), dp.end(), inf);
        const int bit = 1 << start;
        dp[bit * n + start] = 0;
        for (int mask = bit; mask < size; mask = (mask + 1) | bit) {
            for (int a = mask; a; a &= a - 1) {
                const int j = lowest(a);
                const double cost = dp[mask * n + j];
                inside[mask] = std::min(inside[mask], cost + link[start][j]);
                first[mask] = std::min(first[mask],
                    points[start].r() + cost + endpoint - points[j].r());
                last[mask] = std::min(last[mask], endpoint - points[start].r() + cost);
                for (int b = (size - 1) ^ mask; b; b &= b - 1) {
                    const int k = lowest(b);
                    double& next = dp[(mask | (1 << k)) * n + k];
                    next = std::min(next, cost + dist[j][k]);
                }
            }
        }
    }
    first[0] = endpoint;
    last[0] = -radius * beta;
    // Relax compatibility across blocks, including the number of blocks.
    for (int mask = 1; mask < size; ++mask)
        for (int subset = mask; subset; subset = (subset - 1) & mask)
            first[mask] = std::min(first[mask], inside[subset] + first[mask ^ subset]);

    double adjusted = inf;
    for (int mask = 0; mask < size; ++mask)
        adjusted = std::min(adjusted, first[mask] + last[(size - 1) ^ mask]);
    return 2 * pi * radius + adjusted - 1e-4;
}
}  // namespace

int main() {
    int n;
    std::cout << std::setprecision(15);
    while (std::cin >> n) {
        if (n < 1 || n > max_n) return 1;
        std::vector<Point> points(n);
        for (auto& p : points) {
            if (!(std::cin >> p.x >> p.y) || !(p.r() <= 1.800000001)) return 1;
            const double scale = radius / 1.800000001;
            p.x *= scale;
            p.y *= scale;
        }
        std::cout << lower(points) << '\n';
    }
    return std::cin.eof() ? 0 : 1;
}
