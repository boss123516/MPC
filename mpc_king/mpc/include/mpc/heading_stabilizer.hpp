#ifndef MPC_HEADING_STABILIZER_HPP
#define MPC_HEADING_STABILIZER_HPP

#include <algorithm>
#include <cmath>
#include <limits>

namespace mpc {

struct HeadingStabilizerConfig {
    // FTG-style distance weighting: local heading weight ~= gap_alpha / d_min.
    // In this MPC integration we additionally fade the effect out when obstacles are far.
    double gap_alpha = 2.0;
    double min_distance = 0.35;
    double influence_distance = 6.5;

    // Heading post-processing for stability.
    double lpf_alpha = 0.28;       // 0~1, larger = faster response, smaller = smoother
    double rate_limit = 2.4;       // [rad/s]
    double deadband = 0.012;       // [rad]
    double max_heading = 1.10;     // [rad], relative heading clamp

    // Horizon blending: near MPC steps follow stable heading more than far steps.
    double mix_near = 0.75;
    double mix_far = 0.15;
};

class HeadingStabilizer {
public:
    HeadingStabilizer() = default;

    explicit HeadingStabilizer(const HeadingStabilizerConfig& config)
        : config_(config) {}

    void setConfig(const HeadingStabilizerConfig& config) {
        config_ = config;
    }

    const HeadingStabilizerConfig& config() const {
        return config_;
    }

    void reset(double heading = 0.0) {
        prev_heading_ = clampHeading(normalizeAngle(heading));
        initialized_ = true;
    }

    /**
     * Update stable vehicle-relative heading.
     *
     * path_heading_rel  : desired path heading in vehicle frame [rad]
     * local_heading_rel : local safe/desired heading in vehicle frame [rad]
     * obstacle_distance : minimum front/near obstacle distance [m]
     * speed             : current speed [m/s]
     * dt                : controller period [s]
     *
     * This borrows the FTG idea:
     *   theta_final = ((alpha / d_min) * theta_local + theta_goal)
     *                 / ((alpha / d_min) + 1)
     * but performs angle-safe blending and adds low-pass/rate-limit filtering.
     */
    double update(double path_heading_rel,
                  double local_heading_rel,
                  double obstacle_distance,
                  double speed,
                  double dt) {
        (void)speed;

        path_heading_rel = clampHeading(normalizeAngle(path_heading_rel));
        local_heading_rel = clampHeading(normalizeAngle(local_heading_rel));

        if (!std::isfinite(obstacle_distance)) {
            obstacle_distance = config_.influence_distance;
        }
        obstacle_distance = std::max(obstacle_distance, config_.min_distance);

        // FTG-style local heading weight. The effect gradually disappears when the track is clear.
        double proximity = 0.0;
        const double denom = std::max(config_.influence_distance - config_.min_distance, 1e-6);
        proximity = clamp((config_.influence_distance - obstacle_distance) / denom, 0.0, 1.0);

        double local_weight = (config_.gap_alpha / obstacle_distance) * proximity;
        double blended = blendAngle(path_heading_rel, local_heading_rel, 1.0, local_weight);

        if (std::abs(blended) < config_.deadband) {
            blended = 0.0;
        }

        if (!initialized_) {
            prev_heading_ = blended;
            initialized_ = true;
            return prev_heading_;
        }

        // Low-pass filtering in angular space.
        double filtered = normalizeAngle(prev_heading_ + config_.lpf_alpha * normalizeAngle(blended - prev_heading_));

        // Rate limit to prevent heading target from jumping left/right.
        const double safe_dt = std::max(dt, 1e-3);
        const double max_delta = std::max(0.0, config_.rate_limit) * safe_dt;
        double delta = normalizeAngle(filtered - prev_heading_);
        delta = clamp(delta, -max_delta, max_delta);

        prev_heading_ = clampHeading(normalizeAngle(prev_heading_ + delta));
        return prev_heading_;
    }

    /** Blend path yaw with stable target yaw for a given horizon ratio [0,1]. */
    double targetYaw(double path_yaw_world,
                     double current_yaw_world,
                     double horizon_ratio) const {
        horizon_ratio = clamp(horizon_ratio, 0.0, 1.0);
        const double stable_yaw_world = normalizeAngle(current_yaw_world + prev_heading_);
        const double mix = config_.mix_near + (config_.mix_far - config_.mix_near) * horizon_ratio;
        return blendAngle(path_yaw_world, stable_yaw_world, 1.0 - mix, mix);
    }

    double heading() const {
        return prev_heading_;
    }

    static double normalizeAngle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    static double blendAngle(double a, double b, double wa, double wb) {
        if (!std::isfinite(wa) || wa < 0.0) wa = 0.0;
        if (!std::isfinite(wb) || wb < 0.0) wb = 0.0;
        if (wa + wb < 1e-9) return normalizeAngle(a);

        const double x = wa * std::cos(a) + wb * std::cos(b);
        const double y = wa * std::sin(a) + wb * std::sin(b);
        return normalizeAngle(std::atan2(y, x));
    }

private:
    HeadingStabilizerConfig config_;
    double prev_heading_ = 0.0;
    bool initialized_ = false;

    static double clamp(double value, double lo, double hi) {
        return std::max(lo, std::min(hi, value));
    }

    double clampHeading(double heading) const {
        return clamp(heading, -std::abs(config_.max_heading), std::abs(config_.max_heading));
    }
};

}  // namespace mpc

#endif  // MPC_HEADING_STABILIZER_HPP
