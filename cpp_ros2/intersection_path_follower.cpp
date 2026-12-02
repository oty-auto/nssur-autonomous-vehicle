#include "steering_core.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>

namespace {
namespace steering = nssur::steering;
using Json = nlohmann::json;
using Path = nav_msgs::msg::Path;
using String = std_msgs::msg::String;
using SteadyClock = std::chrono::steady_clock;

constexpr auto no_receipt = SteadyClock::time_point::min();

std::int64_t stamp_ns(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
}

bool source_fresh(std::int64_t current, std::int64_t stamp, double timeout) {
    if (stamp <= 0 || current < stamp) {
        return false;
    }
    return static_cast<double>(current - stamp) * 1e-9 <= timeout;
}

bool receipt_fresh(SteadyClock::time_point receipt, double timeout) {
    if (receipt == no_receipt) {
        return false;
    }
    return std::chrono::duration<double>(SteadyClock::now() - receipt).count() <= timeout;
}

bool within_source_skew(std::int64_t a, std::int64_t b, double seconds) {
    return static_cast<double>(std::max(a, b) - std::min(a, b)) * 1e-9 <= seconds;
}

Json parse_packet(const std::string& text) {
    std::vector<std::unordered_set<std::string>> keys;
    const auto callback = [&](int depth, Json::parse_event_t event, Json& value) {
        if (depth > 256) {
            throw std::invalid_argument("JSON nesting limit exceeded");
        }
        if (event == Json::parse_event_t::object_start) {
            keys.emplace_back();
        } else if (event == Json::parse_event_t::key) {
            if (!keys.back().insert(value.get<std::string>()).second) {
                throw std::invalid_argument("duplicate JSON key");
            }
        } else if (event == Json::parse_event_t::object_end) {
            keys.pop_back();
        }
        return true;
    };
    return Json::parse(text, callback);
}

std::int64_t positive_stamp(const Json& value) {
    if (!value.is_number_integer() || value <= 0 ||
        (value.is_number_unsigned() &&
         value.get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()))) {
        return 0;
    }
    return value.get<std::int64_t>();
}

bool finite_number(const Json& value) {
    return value.is_number() && std::isfinite(value.get<double>());
}

Json diagnostic_number(double value) {
    return std::isfinite(value) ? Json(value) : Json(nullptr);
}

Json geometry_packet(const steering::CurveGeometry& curve) {
    return {{"qualified", curve.qualified},
            {"turn_deg", curve.turn_deg ? diagnostic_number(*curve.turn_deg) : Json(nullptr)},
            {"local_turns_deg", curve.local_turns_deg}, {"blend", curve.blend},
            {"reason", std::string(curve.reason)}};
}

class IntersectionPathFollower final : public rclcpp::Node {
public:
    IntersectionPathFollower() : Node("intersection_path_follower") {
        const auto path_topic = declare_parameter<std::string>("path_topic", "/planning/intersection/path");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
        const double hz = declare_parameter<double>("control_hz", 20.0);
        path_timeout_ = declare_parameter<double>("path_timeout_sec", 0.75);
        params_ = {
            declare_parameter<double>("lookahead_m", 3.0),
            declare_parameter<int>("minimum_points", 3),
            declare_parameter<double>("wheelbase_m", 1.20),
            declare_parameter<double>("steering_sign", 1.0),
            declare_parameter<double>("max_steer_deg", 55.0),
            declare_parameter<double>("steering_actuator_gain", 4.0),
            declare_parameter<double>("steering_positive_gain", 0.0),
            declare_parameter<double>("steering_negative_gain", 0.0),
            declare_parameter<double>("curve_lookahead_m", 0.0),
            declare_parameter<double>("curve_steering_gain", 0.0),
        };
        const auto terminal_topic = declare_parameter<std::string>(
            "terminal_segment_topic", "/planning/intersection/terminal_segment");
        const auto guide_topic = declare_parameter<std::string>(
            "guideline_topic", "/planning/guide_shadow/selection");
        guide_enabled_ = declare_parameter<bool>("guideline_fusion_enabled", false);
        guide_timeout_ = declare_parameter<double>("guideline_timeout_sec", 0.35);
        guide_gain_ = declare_parameter<double>("guideline_gain", 0.35);
        guide_max_correction_ = declare_parameter<double>("guideline_max_correction_m", 0.30);
        guide_max_skew_ = declare_parameter<double>("guideline_max_source_skew_sec", 0.20);
        validate_parameters();

        const rclcpp::QoS qos(10);
        path_sub_ = create_subscription<Path>(path_topic, qos,
            [this](Path::ConstSharedPtr message) { accept_path(std::move(message)); });
        terminal_sub_ = create_subscription<String>(terminal_topic, qos,
            [this](String::ConstSharedPtr message) { accept_terminal(message->data); });
        guide_sub_ = create_subscription<String>(guide_topic, qos,
            [this](String::ConstSharedPtr message) { accept_guide(message->data); });
        valid_pub_ = create_publisher<std_msgs::msg::Bool>("/planning/intersection/valid", qos);
        steer_pub_ = create_publisher<std_msgs::msg::Float32>("/planning/intersection/steering_deg", qos);
        solution_pub_ = create_publisher<String>("/planning/intersection/solution", qos);
        snapshot_pub_ = create_publisher<String>("/planning/intersection/control_snapshot", qos);
        diagnostics_pub_ = create_publisher<String>("/planning/intersection/steering_diagnostics", qos);
        model_pub_ = create_publisher<String>("/planning/intersection/steering_model_status", qos);
        guide_pub_ = create_publisher<String>("/planning/intersection/guideline_fusion", qos);
        timer_ = rclcpp::create_timer(this, get_clock(),
            rclcpp::Duration::from_seconds(1.0 / std::max(1.0, hz)), [this] { tick(); });
    }

private:
    struct Terminal {
        std::int64_t stamp;
        steering::Point endpoint;
        SteadyClock::time_point receipt;
    };
    struct Guide {
        std::int64_t image_stamp;
        std::int64_t route_stamp;
        double correction;
        SteadyClock::time_point receipt;
    };

    void validate_parameters() const {
        const double preview = params_.curve_lookahead;
        if (!std::isfinite(preview) || (preview != 0.0 &&
            !(params_.lookahead <= preview && preview <= 5.0))) {
            throw std::invalid_argument("curve_lookahead_m must be zero or between base lookahead and 5 m");
        }
        if (!std::isfinite(params_.common_gain) || params_.common_gain <= 0.0
            || !std::isfinite(params_.positive_gain) || params_.positive_gain < 0.0
            || !std::isfinite(params_.negative_gain) || params_.negative_gain < 0.0) {
            throw std::invalid_argument("steering gains must be finite and common gain must be positive");
        }
        const double curve = params_.curve_gain;
        if (!std::isfinite(curve) || curve < 0.0 || (curve > 0.0 && curve < params_.common_gain)) {
            throw std::invalid_argument("curve_steering_gain must be zero or at least common gain");
        }
    }

    void accept_path(Path::ConstSharedPtr message) {
        const auto stamp = stamp_ns(message->header.stamp);
        if (stamp <= last_path_stamp_ || message->header.frame_id != base_frame_
            || !source_fresh(now().nanoseconds(), stamp, path_timeout_)) {
            path_.reset();
            path_receipt_ = no_receipt;
            terminal_.reset();
            return;
        }
        path_ = std::move(message);
        path_receipt_ = SteadyClock::now();
        last_path_stamp_ = stamp;
    }

    void accept_terminal(const std::string& data) {
        terminal_.reset();
        if (data.size() > 4096) {
            return;
        }
        try {
            const auto packet = parse_packet(data);
            if (!packet.is_object() || packet.size() != 6 || positive_stamp(packet.at("version")) != 1
                || packet.at("frame_id") != base_frame_ || !packet.at("terminal_approach").is_boolean()
                || !packet.contains("endpoint_x_m") || !packet.contains("endpoint_y_m")) {
                return;
            }
            const auto stamp = positive_stamp(packet.at("path_stamp_ns"));
            if (stamp <= last_terminal_stamp_ || !source_fresh(now().nanoseconds(), stamp, path_timeout_)) {
                return;
            }
            const bool approach = packet.at("terminal_approach").get<bool>();
            const auto& x = packet.at("endpoint_x_m");
            const auto& y = packet.at("endpoint_y_m");
            if (approach && (!finite_number(x) || !finite_number(y))) {
                return;
            }
            last_terminal_stamp_ = stamp;
            if (approach) {
                terminal_ = Terminal{stamp, {x.get<double>(), y.get<double>()}, SteadyClock::now()};
            }
        } catch (const Json::exception&) {
        } catch (const std::invalid_argument&) {
        }
    }

    void accept_guide(const std::string& data) {
        const auto previous_receipt = guide_ ? guide_->receipt : no_receipt;
        guide_.reset();
        if (base_frame_ != "base_link" || !guide_enabled_ || data.size() > 2 * 1024 * 1024) {
            return;
        }
        try {
            auto packet = parse_packet(data);
            if (!packet.is_object() || positive_stamp(packet.at("version")) != 1
                || packet.at("mode") != "shadow" || packet.at("status") != "SELECTED"
                || packet.at("selection_valid") != Json(true)
                || packet.at("vehicle_command_authorized") != Json(false)) {
                return;
            }
            const auto image = positive_stamp(packet.at("image_stamp_ns"));
            const auto route = positive_stamp(packet.at("route_stamp_ns"));
            const auto& correction = packet.at("lateral_correction_m");
            const auto current = now().nanoseconds();
            if (!finite_number(correction) || std::abs(correction.get<double>()) > guide_max_correction_
                || image < last_guide_stamp_ || !source_fresh(current, image, guide_timeout_)
                || !source_fresh(current, route, guide_timeout_)
                || !within_source_skew(image, route, guide_max_skew_)) {
                return;
            }
            if (image == last_guide_stamp_ && packet != last_guide_packet_) {
                return;
            }
            const auto receipt = image == last_guide_stamp_ ? previous_receipt : SteadyClock::now();
            guide_ = Guide{image, route, correction.get<double>(), receipt};
            last_guide_stamp_ = image;
            last_guide_packet_ = std::move(packet);
        } catch (const Json::exception&) {
        } catch (const std::invalid_argument&) {
        }
    }

    std::optional<double> guide_correction(std::int64_t current, std::int64_t stamp) const {
        if (!guide_ || !source_fresh(current, guide_->image_stamp, guide_timeout_)
            || !source_fresh(current, guide_->route_stamp, guide_timeout_)
            || !receipt_fresh(guide_->receipt, guide_timeout_)
            || !within_source_skew(stamp, guide_->route_stamp, guide_max_skew_)) {
            return std::nullopt;
        }
        const double limit = std::abs(guide_max_correction_);
        return std::clamp(guide_->correction, -limit, limit) * guide_gain_;
    }

    static void publish_json(const rclcpp::Publisher<String>::SharedPtr& publisher, const Json& packet) {
        String message;
        message.data = packet.dump();
        publisher->publish(message);
    }

    void tick() {
        const auto stamp = path_ ? stamp_ns(path_->header.stamp) : 0;
        const auto frame = path_ ? path_->header.frame_id : "";
        const auto current = now().nanoseconds();
        const bool fresh = frame == base_frame_ && source_fresh(current, stamp, path_timeout_)
                           && receipt_fresh(path_receipt_, path_timeout_);
        std::optional<steering::Point> target;
        std::optional<double> correction;
        std::optional<steering::CurveGeometry> geometry;
        bool terminal_active = false;
        if (fresh) {
            std::vector<steering::Point> points;
            points.reserve(path_->poses.size());
            for (const auto& pose : path_->poses) {
                points.push_back({pose.pose.position.x, pose.pose.position.y});
            }
            geometry = steering::curve_geometry(points);
            target = steering::select_target(points, params_, geometry->blend);
            if (!target && terminal_ && terminal_->stamp == stamp &&
                receipt_fresh(terminal_->receipt, path_timeout_)) {
                target = steering::terminal_target(points, params_.lookahead, terminal_->endpoint);
                terminal_active = target.has_value();
            }
            if (target && !terminal_active) {
                correction = guide_correction(current, stamp);
                if (correction) {
                    target = steering::shift_target(points, *target, *correction);
                }
            }
        }
        const auto calculation = steering::steering_for_target(target,
            steering::schedule_gain(params_, geometry && !terminal_active ? geometry->blend : 0.0));
        publish_outputs(stamp, frame, calculation, geometry, terminal_active, correction);
    }

    void publish_outputs(std::int64_t stamp, const std::string& frame,
                         const std::optional<steering::Steering>& result,
                         const std::optional<steering::CurveGeometry>& geometry,
                         bool terminal_active, std::optional<double> correction) const {
        const bool valid = result.has_value();
        const double command = valid ? result->command : 0.0;
        std_msgs::msg::Bool validity;
        validity.data = valid;
        valid_pub_->publish(validity);
        std_msgs::msg::Float32 steering_angle;
        steering_angle.data = static_cast<float>(command);
        steer_pub_->publish(steering_angle);

        const Json solution = {{"version", 1}, {"path_stamp_ns", stamp}, {"frame_id", frame},
                               {"valid", valid}, {"steering_deg", command}};
        const Json diagnostics = {{"version", 1}, {"path_stamp_ns", stamp}, {"valid", valid},
            {"raw_pp_deg", valid ? Json(result->raw_degrees) : Json(nullptr)},
            {"applied_gain", valid ? Json(result->gain) : Json(nullptr)},
            {"unclamped_actuator_deg", valid ? Json(result->unclamped) : Json(nullptr)},
            {"steering_deg", command}, {"saturated", valid && result->saturated},
            {"target_x_m", valid ? Json(result->target.x) : Json(nullptr)},
            {"target_y_m", valid ? Json(result->target.y) : Json(nullptr)},
            {"terminal_target_active", valid && terminal_active}};
        publish_json(solution_pub_, solution);
        publish_json(diagnostics_pub_, diagnostics);
        publish_json(snapshot_pub_, {{"version", 1}, {"solution", solution}, {"target", diagnostics}});
        publish_json(model_pub_, {{"version", 1}, {"diagnostic_only", true},
            {"path_stamp_ns", stamp}, {"frame_id", frame}, {"valid", valid},
            {"wheelbase_m", diagnostic_number(params_.wheelbase)}, {"steering_sign", diagnostic_number(params_.sign)},
            {"common_gain", diagnostic_number(params_.common_gain)}, {"curve_max_gain", diagnostic_number(params_.curve_gain)},
            {"applied_gain", valid ? Json(result->gain) : Json(nullptr)},
            {"positive_gain", diagnostic_number(params_.positive_gain)}, {"negative_gain", diagnostic_number(params_.negative_gain)},
            {"base_lookahead_m", diagnostic_number(params_.lookahead)}, {"curve_lookahead_m", diagnostic_number(params_.curve_lookahead)},
            {"max_encoder_angle_deg", diagnostic_number(params_.max_angle)},
            {"target_distance_m", valid ? diagnostic_number(std::hypot(result->target.x, result->target.y)) : Json(nullptr)},
            {"curvature_inv_m", valid ? Json(result->curvature) : Json(nullptr)},
            {"curve_geometry", geometry ? geometry_packet(*geometry) : Json(nullptr)},
            {"terminal_target_active", valid && terminal_active}});
        publish_json(guide_pub_, {{"version", 1}, {"path_stamp_ns", stamp},
            {"enabled", guide_enabled_}, {"used", correction.has_value()},
            {"applied_lateral_correction_m", correction.value_or(0.0)}});
    }

    steering::Parameters params_{};
    std::string base_frame_;
    double path_timeout_;
    bool guide_enabled_;
    double guide_timeout_;
    double guide_gain_;
    double guide_max_correction_;
    double guide_max_skew_;
    Path::ConstSharedPtr path_;
    SteadyClock::time_point path_receipt_ = no_receipt;
    std::int64_t last_path_stamp_ = 0;
    std::int64_t last_terminal_stamp_ = 0;
    std::int64_t last_guide_stamp_ = 0;
    std::optional<Terminal> terminal_;
    std::optional<Guide> guide_;
    Json last_guide_packet_;
    rclcpp::Subscription<Path>::SharedPtr path_sub_;
    rclcpp::Subscription<String>::SharedPtr terminal_sub_, guide_sub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steer_pub_;
    rclcpp::Publisher<String>::SharedPtr solution_pub_, snapshot_pub_, diagnostics_pub_, model_pub_, guide_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<IntersectionPathFollower>());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("intersection_path_follower"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
}
