// Standalone C++17 port of the archived Python follower's target selection
// and steering mapping. The CLI only prints calculations.
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct Point {
    double x;
    double y;
};

struct Parameters {
    double lookahead;
    int minimum_points;
    double wheelbase;
    double sign;
    double max_angle;
    double common_gain;
    double positive_gain;
    double negative_gain;
    double curve_lookahead;
    double curve_gain;
};

struct Steering {
    Point target;
    double curvature;
    double raw_degrees;
    double gain;
    double unclamped;
    double command;
    bool saturated;
};

bool finite(Point point) {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

bool same_point(Point a, Point b) {
    return a.x == b.x && a.y == b.y;
}

constexpr double front_cutoff = 0.05;
constexpr double crossing_tolerance = 1e-12;
constexpr double radians_to_degrees = 57.2957795130823208768;

double distance(Point a, Point b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

std::optional<double> turn_degrees(Point a, Point b, Point c) {
    const double ux = b.x - a.x;
    const double uy = b.y - a.y;
    const double vx = c.x - b.x;
    const double vy = c.y - b.y;
    if (std::min(std::hypot(ux, uy), std::hypot(vx, vy)) <= 1e-6) {
        return std::nullopt;
    }
    return std::atan2(ux * vy - uy * vx, ux * vx + uy * vy) * radians_to_degrees;
}

double curve_blend(const std::vector<Point>& path) {
    if (path.size() < 3 || !std::all_of(path.begin(), path.end(), finite)) {
        return 0.0;
    }
    std::array<Point, 5> samples{path.front()};
    std::size_t sample_count = 1;
    double arc = 0.0;
    for (std::size_t i = 1; i < path.size() && sample_count < samples.size(); ++i) {
        const Point a = path[i - 1];
        const Point b = path[i];
        const double length = distance(a, b);
        if (length <= 1e-6) {
            return 0.0;
        }
        while (sample_count < samples.size() && 1.5 * sample_count <= arc + length) {
            const double fraction = (1.5 * sample_count - arc) / length;
            samples[sample_count++] = {a.x + fraction * (b.x - a.x),
                                       a.y + fraction * (b.y - a.y)};
        }
        arc += length;
    }
    if (sample_count != samples.size()) {
        return 0.0;
    }
    const auto angle = turn_degrees(samples[0], samples[2], samples[4]);
    if (!angle || std::abs(*angle) <= 3.0) {
        return 0.0;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        const auto local = turn_degrees(samples[i], samples[i + 1], samples[i + 2]);
        if (!local || *local * *angle <= 0.0) {
            return 0.0;
        }
    }
    const double fraction = std::clamp((std::abs(*angle) - 3.0) / 3.0, 0.0, 1.0);
    return fraction * fraction * (3.0 - 2.0 * fraction);
}

std::size_t nearest_sample(const std::vector<Point>& path,
                           const std::vector<std::size_t>& ahead, double radius) {
    return *std::min_element(ahead.begin(), ahead.end(), [&](auto left, auto right) {
        return std::abs(std::hypot(path[left].x, path[left].y) - radius)
             < std::abs(std::hypot(path[right].x, path[right].y) - radius);
    });
}

std::optional<Point> select_target(const std::vector<Point>& path,
                                   const Parameters& parameters, double blend) {
    const double base = parameters.lookahead;
    if (!std::isfinite(base) || base <= 0.0) {
        return std::nullopt;
    }

    std::vector<std::size_t> ahead;
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (!finite(path[i])) {
            return std::nullopt;
        }
        if (path[i].x > front_cutoff) {
            ahead.push_back(i);
        }
    }
    if (ahead.empty() || (parameters.minimum_points > 0
                         && ahead.size() < static_cast<std::size_t>(parameters.minimum_points))) {
        return std::nullopt;
    }

    auto fallback = nearest_sample(path, ahead, base);
    const double radius = base + blend * (parameters.curve_lookahead > base
                                         && parameters.curve_lookahead <= 5.0
                                         ? parameters.curve_lookahead - base : 0.0);
    if (radius > base) {
        const auto candidate = nearest_sample(path, ahead, radius);
        double arc = 0.0;
        for (std::size_t i = 1; i <= candidate; ++i) {
            arc += distance(path[i - 1], path[i]);
        }
        if (arc <= 6.0 + 1e-9) {
            fallback = candidate;
        }
    }

    bool reached_forward = false;
    double arc = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const Point a = path[i - 1];
        const Point b = path[i];
        if (reached_forward && a.x <= front_cutoff) {
            break;
        }
        reached_forward = reached_forward || a.x > front_cutoff;
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double length = std::hypot(dx, dy);
        if (length <= 1e-9) {
            continue;
        }
        const double aa = dx * dx + dy * dy;
        const double bb = 2.0 * (a.x * dx + a.y * dy);
        const double cc = a.x * a.x + a.y * a.y - radius * radius;
        const double discriminant = bb * bb - 4.0 * aa * cc;
        if (discriminant >= 0.0) {
            const double root = std::sqrt(discriminant);
            const std::array<double, 2> crossings{
                (-bb - root) / (2.0 * aa), (-bb + root) / (2.0 * aa)
            };
            for (double fraction : crossings) {
                if (!(fraction >= -crossing_tolerance && fraction <= 1.0 + crossing_tolerance)) {
                    continue;
                }
                fraction = std::clamp(fraction, 0.0, 1.0);
                const Point target{a.x + fraction * dx, a.y + fraction * dy};
                if (target.x <= front_cutoff || target.x * dx + target.y * dy <= crossing_tolerance) {
                    continue;
                }
                if (radius == base || arc + fraction * length <= 6.0 + 1e-9) {
                    return target;
                }
            }
        }
        arc += length;
    }
    return path[fallback];
}

std::optional<Point> terminal_target(const std::vector<Point>& path, double radius, Point endpoint) {
    if (path.size() < 2 || !std::isfinite(radius) || radius <= 0.0 || !finite(endpoint)
        || !std::all_of(path.begin(), path.end(), finite) || !same_point(path.back(), endpoint)) {
        return std::nullopt;
    }
    const Point previous = path[path.size() - 2];
    if (endpoint.x <= front_cutoff || std::hypot(endpoint.x, endpoint.y) > radius
        || endpoint.x <= previous.x || distance(previous, endpoint) <= 1e-6) {
        return std::nullopt;
    }
    return endpoint;
}

Point shift_target(const std::vector<Point>& path, Point target, double shift) {
    if (!std::isfinite(shift)) {
        return target;
    }
    if (std::none_of(path.begin(), path.end(), [&](Point p) { return same_point(p, target); })) {
        for (std::size_t i = 1; i < path.size(); ++i) {
            const Point a = path[i - 1];
            const double dx = path[i].x - a.x;
            const double dy = path[i].y - a.y;
            const double length_sq = dx * dx + dy * dy;
            if (!std::isfinite(length_sq) || length_sq < 1e-12
                || target.x * dx + target.y * dy <= crossing_tolerance) {
                continue;
            }
            const double fraction = ((target.x - a.x) * dx + (target.y - a.y) * dy) / length_sq;
            if (!(fraction >= -crossing_tolerance && fraction <= 1.0 + crossing_tolerance)) {
                continue;
            }
            const double clamped = std::clamp(fraction, 0.0, 1.0);
            const double offset_x = target.x - (a.x + clamped * dx);
            const double offset_y = target.y - (a.y + clamped * dy);
            if (offset_x * offset_x + offset_y * offset_y <= 1e-18 * std::max(1.0, length_sq)) {
                const double length = std::sqrt(length_sq);
                return {target.x - dy / length * shift, target.y + dx / length * shift};
            }
        }
    }

    std::vector<Point> ahead;
    std::copy_if(path.begin(), path.end(), std::back_inserter(ahead),
                 [](Point p) { return p.x > front_cutoff; });
    if (ahead.size() < 2) {
        return target;
    }
    const auto nearest = std::min_element(ahead.begin(), ahead.end(), [&](Point a, Point b) {
        return distance(a, target) < distance(b, target);
    });
    const auto index = static_cast<std::size_t>(nearest - ahead.begin());
    const Point a = ahead[index == 0 ? 0 : index - 1];
    const Point b = ahead[std::min(ahead.size() - 1, index + 1)];
    const double length = distance(a, b);
    if (!std::isfinite(length) || length < 1e-6) {
        return target;
    }
    return {target.x - (b.y - a.y) / length * shift, target.y + (b.x - a.x) / length * shift};
}

std::optional<Steering> steering_for_target(std::optional<Point> target, const Parameters& parameters) {
    if (!target || !finite(*target)) {
        return std::nullopt;
    }
    const auto [x, y] = *target;
    const double curvature = 2.0 * y / std::max(0.01, x * x + y * y);
    const double raw = std::atan(parameters.wheelbase * curvature)
                       * radians_to_degrees * parameters.sign;
    const double directional_gain = raw >= 0.0 ? parameters.positive_gain
                                               : parameters.negative_gain;
    const double gain = directional_gain == 0.0 ? parameters.common_gain : directional_gain;
    const double unclamped = raw * gain;
    const double limit = std::abs(parameters.max_angle);
    if (!std::isfinite(unclamped) || !std::isfinite(gain) || gain <= 0.0
        || !std::isfinite(limit)) {
        return std::nullopt;
    }
    return Steering{*target, curvature, raw, gain, unclamped,
                    std::clamp(unclamped, -limit, limit), std::abs(unclamped) > limit};
}

std::optional<Steering> calculate(const std::vector<Point>& path, Parameters parameters,
                                  double shift, std::optional<Point> endpoint) {
    if (endpoint) {
        return steering_for_target(terminal_target(path, parameters.lookahead, *endpoint), parameters);
    }
    const bool preview = parameters.lookahead > 0.0 && parameters.lookahead < parameters.curve_lookahead
                         && parameters.curve_lookahead <= 5.0;
    const double blend = preview ? curve_blend(path) : 0.0;
    auto target = select_target(path, parameters, blend);
    if (target && shift != 0.0) {
        target = shift_target(path, *target, shift);
    }
    if (blend > 0.0 && std::isfinite(parameters.curve_gain) && parameters.common_gain > 0.0
        && parameters.common_gain < parameters.curve_gain
        && parameters.positive_gain == 0.0 && parameters.negative_gain == 0.0) {
        parameters.common_gain += (parameters.curve_gain - parameters.common_gain) * blend;
    }
    return steering_for_target(target, parameters);
}

double read_number() {
    std::string token;
    if (!(std::cin >> token)) {
        throw std::runtime_error("incomplete input");
    }
    std::size_t end = 0;
    const double value = std::stod(token, &end);
    if (end != token.size()) {
        throw std::runtime_error("invalid number: " + token);
    }
    return value;
}

}  // namespace

int main() {
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    try {
        std::string mode;
        while (std::cin >> mode) {
            int point_count;
            if ((mode != "path" && mode != "terminal") || !(std::cin >> point_count)
                || point_count < 0) {
                throw std::runtime_error("invalid case header");
            }
            const double lookahead = read_number();
            int minimum_points;
            if (!(std::cin >> minimum_points)) {
                throw std::runtime_error("invalid minimum point count");
            }
            const Parameters parameters{
                lookahead, minimum_points, read_number(), read_number(),
                read_number(), read_number(), read_number(), read_number(),
                read_number(), read_number()
            };
            const double shift = read_number();
            std::optional<Point> endpoint;
            if (mode == "terminal") {
                const double x = read_number();
                endpoint = Point{x, read_number()};
            }
            std::vector<Point> path;
            for (int i = 0; i < point_count; ++i) {
                const double x = read_number();
                path.push_back({x, read_number()});
            }
            const auto result = calculate(path, parameters, shift, endpoint);
            if (!result) {
                std::cout << "invalid 0 0\n";
                continue;
            }
            std::cout << "valid " << result->command << ' ' << result->saturated << ' '
                      << result->target.x << ' ' << result->target.y << ' '
                      << result->curvature << ' ' << result->raw_degrees << ' '
                      << result->gain << ' ' << result->unclamped << '\n';
        }
        if (!std::cin.eof()) {
            throw std::runtime_error("invalid case header");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
