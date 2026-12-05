#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <vector>

#include <control_input_msgs/msg/inputs.hpp>
#include <controller_common/FSM/FSMState.h>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <sysu219_guide_controller/control/ContactCoordinator.hpp>
#include <sysu219_guide_controller/control/ConvexMpcSolver.h>
#include <sysu219_guide_controller/control/LowPassFilter.h>
#include <sysu219_guide_controller/control/OnlineTuning.h>
#include <sysu219_guide_controller/debug/TrottingDebug.h>
#include <sysu219_guide_controller/debug/foot_marker_publisher.hpp>
#include <sysu219_guide_controller/gait/GaitGenerator.h>

class StateSuspending final : public FSMState {
public:
    struct Settings {
        double gait_period_s{};
        double stance_ratio{};
        double mpc_prediction_dt_s{};
        double body_velocity_cutoff_hz{};
        bool motor_gain_transition{};
        bool planned_liftoff_unloading{};
        bool contact_feedback{};
        GaitLandingSettings landing;
    };

    static void declareParameters(rclcpp_lifecycle::LifecycleNode& node);
    [[nodiscard]] static Settings readSettings(const rclcpp_lifecycle::LifecycleNode& node, int frequency);
    [[nodiscard]] static std::shared_ptr<ConvexMpcSolver> createMpcSolver(const rclcpp_lifecycle::LifecycleNode& node);

    StateSuspending(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component,
                    const std::shared_ptr<ConvexMpcSolver>& solver, const Settings& settings);

    void enter() override;
    void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    void exit() override;
    FSMStateName checkChange() override;

    void applyOnlineTuning() noexcept;
    void stopOnlineTuning() noexcept;
    void recordDebug(const rclcpp::Time& time, const rclcpp::Duration& period,
                     std::chrono::steady_clock::time_point update_begin, long long system_begin);

    [[nodiscard]] bool contactFeedbackEnabled() const noexcept;
    [[nodiscard]] bool contactControlFault() const noexcept { return contact_fault_; }
    [[nodiscard]] const Vec3& bodyVelocity() const noexcept { return vel_body_; }
    [[nodiscard]] double getFilteredYawRateGlobal() const {
        return (B2P_RotMat * gyro_control_B_)(2);
    }

private:
    void calcCmd();
    void calcTau();
    void calcQQd();
    void calcGain();

    std::shared_ptr<Estimator>& estimator_;
    std::shared_ptr<QuadrupedRobot>& robot_model_;
    std::shared_ptr<WaveGenerator>& wave_generator_;
    const std::shared_ptr<ConvexMpcSolver> convex_mpc_;
    const Settings settings_;
    const double dt_;

    GaitGenerator gait_generator_;
    CtrlComponent& ctrl_component_;
    sysu219_guide_controller::ContactCoordinator contact_coordinator_;
    VecInt4 control_contact_ = VecInt4::Ones();
    Vec4 control_phase_ = Vec4::Constant(0.5);
    bool contact_control_enabled_ = false;
    bool contact_fault_ = false;
    bool allocation_ok_ = false;
    std::vector<Vec4> contact_fz_preview_;
    std::vector<Vec4> contact_fz_min_preview_;

    Vec3 pos_body_ = Vec3::Zero(), vel_body_ = Vec3::Zero();
    std::optional<std::array<LowPassFilter, 3>> body_velocity_filters_;
    Vec3 gyro_control_B_ = Vec3::Zero();
    Vec3 gyro_raw_history1_ = Vec3::Zero(), gyro_raw_history2_ = Vec3::Zero();
    Vec3 gyro_filtered_history1_ = Vec3::Zero(), gyro_filtered_history2_ = Vec3::Zero();
    RotMat B2P_RotMat = RotMat::Identity(), P2B_RotMat = RotMat::Identity();

    struct MotionInput {
        double ly = 0.0;
        double rx = 0.0;
        std::chrono::steady_clock::time_point received_at{};
    };
    std::shared_ptr<realtime_tools::RealtimeBuffer<MotionInput>> motion_input_ =
        std::make_shared<realtime_tools::RealtimeBuffer<MotionInput>>();
    rclcpp::Subscription<control_input_msgs::msg::Inputs>::SharedPtr motion_subscription_;
    std::chrono::steady_clock::time_point motion_entry_at_{};
    Vec3 pcd_ = Vec3::Zero(), vel_target_ = Vec3::Zero(), w_cmd_global_ = Vec3::Zero();
    RotMat Rd = RotMat::Identity();
    RotMat pitch_ref_rotation_ = RotMat::Identity();
    double yaw_cmd_ = 0.0;
    double height_start_ = 0.0, height_target_ = 0.0;
    double height_ramp_elapsed_ = 0.0, height_ramp_duration_ = 0.0;
    Vec34 pos_feet_goal_G = Vec34::Zero(), vel_feet_goal_G = Vec34::Zero();
    bool first_run = true;
    bool gait_targets_ready_ = false;

    double hip_q_range, hip_qd_range;
    double gait_height_;
    double max_forward_speed_, max_yaw_rate_;
    Mat3 Kp_swing_, Kd_swing_;
    Vec3 swing_force_limit;
    double tau_ff_scale;
    double tau_ff_limit_hip, tau_ff_limit_thigh, tau_ff_limit_calf;
    double Kp_motor_stance, Kd_motor_stance;
    double Kp_motor_swing, Kd_motor_swing;
    double hip_stance_kp_override_ = 0.0;
    double hip_swing_kp_override_ = 0.0;
    double hip_stance_kd_override_ = 0.0;
    double hip_swing_kd_override_ = 0.0;
    Vec4 motor_stance_blend_ = Vec4::Ones();

    Vec34 mpc_foot_hold_G_ = Vec34::Zero(), mpc_force_P_ = Vec34::Zero();
    VecInt4 mpc_contact_last_ = VecInt4::Zero();
    bool mpc_foot_hold_initialized_ = false;
    bool mpc_frame_valid_ = false;
    int mpc_cycle_ = 0;

    std::unique_ptr<quadruped_controller::FootMarkerPublisher> foot_marker_pub_;
    int publish_counter_ = 0;
    sysu219::tuning::Parameters tuning_update_{sysu219::tuning::Profile::MpcIk};
    std::uint64_t tuning_revision_ = 0, tuning_effective_cycle_ = 0;
    std::array<double, TrottingDebug::kContextSize> diagnostic_settings_{};
    bool diagnostic_use_sim_time_ = false;
    std::unique_ptr<sysu219::tuning::OnlineTuning> online_tuning_;
    TrottingDebug::Frame debug_frame_;
    std::uint64_t debug_cycle_ = 0;
    std::unique_ptr<TrottingDebug> trotting_debug_;
};
