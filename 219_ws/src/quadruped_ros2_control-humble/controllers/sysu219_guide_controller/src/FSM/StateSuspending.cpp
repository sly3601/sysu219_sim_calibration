#include "sysu219_guide_controller/FSM/StateSuspending.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include <sysu219_guide_controller/common/mathTools.h>
#include <sysu219_guide_controller/control/CtrlComponent.h>
#include <sysu219_guide_controller/control/Estimator.h>
#include <sysu219_guide_controller/debug/DebugConfig.h>
#include <sysu219_guide_controller/gait/WaveGenerator.h>

namespace {

// 5 号 Suspending 参数区

// 步态、速度和反馈
constexpr double kGaitPeriodS = 0.650;
constexpr double kStanceRatio = 0.5;               // 支撑和摆动各 325 ms
constexpr double kBodyVelocityCutoffHz = 10.0;   // InEKF 线速度低通，0 旁路
constexpr double kGyroCutoffHz = 20.0;            // 角速度低通
constexpr double kGaitHeightM = 0.083;            // 仿真足底实抬约 0.07 m
constexpr double kMaxForwardSpeedMps = 0.3;
constexpr double kMaxYawRateRadps = 0.3;
constexpr auto kMotionInputTimeout = std::chrono::milliseconds(250);

constexpr GaitLandingSettings kLanding{
     0.50,    // X 速度反馈增益
     0.40,    // Y 速度反馈增益
     0.005,   // 偏航反馈时间，s
     0.005,   // 额外速度补偿时间，s
     0.10,    // 原地偏航落点限幅，rad
     0.01,    // 名义足点前向偏移，m
     0.04,    // 原地 XY 单轴落点限幅，m
     1.20,    // 有速度指令时的落点限幅扩展系数
    10.135,   // XY 速度预测项单轴限幅，m
     0.50     // 更新 XY 落点的摆动相进度上限
};

// 普通 IK、摆足 PD 和力矩前馈
constexpr double kHipPositionLimitRad = 16.16;     // 与模型关节限位取交集
constexpr double kHipVelocityLimitRadps = 10.0;
const Vec3 kSwingKp(100.0, 120.0, 600.0);         // X、Y、Z
const Vec3 kSwingKd(  0.1,   0.1,   8.0);
const Vec3 kSwingForceLimitN(5.0, 5.0, 18.0);
constexpr double kTorqueFeedforwardScale = 1.0;
const Vec3 kTorqueFeedforwardLimitNm(100.0, 100.0, 100.0); // 髋、大腿、小腿

// MIT 大腿、小腿增益
constexpr double kStanceKp     =  8.0;
constexpr double kStanceKd     =  4.65;
constexpr double kSwingMotorKp = 15.0;
constexpr double kSwingMotorKd =  3.10;

// MIT 髋关节增益
constexpr double kHipStanceKp = 12.0;
constexpr double kHipStanceKd =  4.65;
constexpr double kHipSwingKp  = 38.0;
constexpr double kHipSwingKd  =  3.10;
constexpr double kSwingHipKpScale = 3.0;            // 摆动髋 Kp 在线设为 0 时沿用原比例

// 电机增益换相
constexpr bool kMotorGainTransitionEnabled = true;
constexpr double kMotorGainTransitionS = 0.04;
constexpr bool kPlannedLiftoffUnloadingEnabled = false;
constexpr int kLiftoffPreviewTicks = 4;             // 含当前帧
constexpr double kLiftoffMinLimitN = 1.0;
constexpr bool kContactFeedbackEnabled = true;    // 同时受控制器 contact_feedback_control 开关控制

// MPC 时序
constexpr int kMpcSolveIntervalTicks = 2;         // 250 Hz 主控制时通常每 8 ms 求解
constexpr int kMpcPredictionSteps = 15;
constexpr double kMpcPredictionDtS = 0.0;         // 0 按下列控制帧数计算预测步长
constexpr int kMpcPredictionTicks = 5;            // 250 Hz 主控制时每步预测 20 ms
constexpr bool kMpcEnforceHalfGaitHorizon = true;
constexpr bool kTransferDiagonalNormalReference = true;
constexpr int kFootMarkerIntervalTicks = 10;

// MPC 模型、足力约束与权重
ConvexMpcSolver::Settings suspendingMpcSettings() {
    ConvexMpcSolver::Settings mpc;
    mpc.mass = 41.5;                              // kg
    mpc.inertia_B <<
         1.064, 0.000, -0.183,
         0.000, 2.985,  0.000,
        -0.183, 0.000,  3.322;                  // kg·m²，固定站立时的整机质心惯量，机身轴
    mpc.com_offset_B = Vec3(-0.021, 0.0, -0.026);   // m，按 Gazebo URDF 和固定站立姿态估算
    mpc.gravity_G = Vec3(0.0, 0.0, -9.81);        // m/s²
    mpc.friction = 0.35;
    mpc.normal_force_min = 0.0;                  // N，单只支撑脚
    mpc.normal_force_max = 350.0;                // N，单只支撑脚
    mpc.enforce_half_gait_horizon = kMpcEnforceHalfGaitHorizon;
    mpc.regularization = 1e-8;
    mpc.fallback_to_last = true;
    mpc.verbose = false;
    mpc.transfer_diagonal_normal_reference = kTransferDiagonalNormalReference;

    // 5 号独立权重。行列顺序和原 ConvexMpcSolver 一致。
    auto& Q = mpc.q;
    auto& R = mpc.r;
    auto& S = mpc.s;

    Q.setZero();
    R.setZero();
    S.setZero();
    Q.diagonal() << 40.0, 40.0,   10.0,  // 3轴角度
                    343.0,         343.0, 257.0,  // 3轴位置
                    19.0,  16.0,    5.0,  // 3轴角速度
                    150.0,         150.0, 105.0,  // 3轴速度
                      0.0;                         // 重力

    // R/S 最终权重，仿真和实机共用。
    R.diagonal() << 1e-4, 1e-4, 1e-6,  // FR: fx, fy, fz
                    1e-4, 1e-4, 1e-6,  // FL
                    1e-4, 1e-4, 1e-6,  // RR
                    1e-4, 1e-4, 1e-6;  // RL
    // 各腿 fx/fy/fz 的最终对角权重，已计入原来的 2.5 倍缩放及 fz 耦合对角项。
    S.diagonal() << 0.0020, 0.002, 0.0035,  // FR: fx, fy, fz
                    0.0020, 0.002, 0.0035,  // FL
                    0.0020, 0.002, 0.0035,  // RR
                    0.0020, 0.002, 0.0035;  // RL

    // 总竖直承重变化惩罚的跨腿耦合；对应的对角项已包含在上面的 fz 中。
    S(2, 5) = S(5, 2) = 0.0025;    // FR / FL
    S(2, 8) = S(8, 2) = 0.0025;    // FR / RR
    S(2, 11) = S(11, 2) = 0.0025;  // FR / RL
    S(5, 8) = S(8, 5) = 0.0025;    // FL / RR
    S(5, 11) = S(11, 5) = 0.0025;  // FL / RL
    S(8, 11) = S(11, 8) = 0.0025;  // RR / RL
    return mpc;
}

// 参数区结束

using RowMajorQ = Eigen::Matrix<double, 13, 13, Eigen::RowMajor>;
using RowMajorForce = Eigen::Matrix<double, 12, 12, Eigen::RowMajor>;
constexpr std::size_t kROffset = sysu219::tuning::Parameters::kQSize;
constexpr std::size_t kSOffset = kROffset + sysu219::tuning::Parameters::kForceSize;

} // namespace

void StateSuspending::declareParameters(rclcpp_lifecycle::LifecycleNode& node) {
    const auto declare = [&node](const char* name, auto value) {
        const std::string key = std::string("suspending.") + name;
        if (!node.has_parameter(key)) node.declare_parameter(key, value);
    };
    declare("gait_period_s", kGaitPeriodS);
    declare("stance_ratio", kStanceRatio);
    declare("mpc_prediction_dt_s", kMpcPredictionDtS);
    declare("mpc_prediction_steps", kMpcPredictionSteps);
    declare("body_velocity_cutoff_hz", kBodyVelocityCutoffHz);
    declare("motor_gain_transition", kMotorGainTransitionEnabled);
    declare("planned_liftoff_unloading", kPlannedLiftoffUnloadingEnabled);
    declare("contact_feedback", kContactFeedbackEnabled);
    declare("landing.velocity_gain_x", kLanding.velocity_gain_x);
    declare("landing.velocity_gain_y", kLanding.velocity_gain_y);
    declare("landing.yaw_gain_s", kLanding.yaw_gain_s);
    declare("landing.extra_velocity_time_s", kLanding.extra_velocity_time_s);
    declare("landing.idle_yaw_limit_rad", kLanding.idle_yaw_limit_rad);
    declare("landing.nominal_foot_x_offset_m", kLanding.nominal_foot_x_offset_m);
    declare("landing.idle_step_limit_xy_m", kLanding.idle_step_limit_xy_m);
    declare("landing.commanded_step_extension", kLanding.commanded_step_extension);
}

StateSuspending::Settings StateSuspending::readSettings(const rclcpp_lifecycle::LifecycleNode& node,
                                                         int frequency) {
    if (frequency <= 0) throw std::invalid_argument("update_rate 必须大于 0");
    const auto number = [&node](const char* name) {
        const std::string key = std::string("suspending.") + name;
        const double value = node.get_parameter(key).as_double();
        if (!std::isfinite(value)) throw std::invalid_argument(key + " 必须是有限数值");
        return value;
    };
    Settings settings;
    settings.gait_period_s = number("gait_period_s");
    settings.stance_ratio = number("stance_ratio");
    settings.body_velocity_cutoff_hz = number("body_velocity_cutoff_hz");
    const double prediction_dt = number("mpc_prediction_dt_s");
    settings.mpc_prediction_dt_s = prediction_dt == 0.0 ? kMpcPredictionTicks * (1.0 / frequency) : prediction_dt;
    if (settings.stance_ratio < 0.5 || settings.stance_ratio >= 1.0 ||
        settings.gait_period_s <= 0.0 || settings.mpc_prediction_dt_s <= 0.0 ||
        (kMpcEnforceHalfGaitHorizon && 0.5 * settings.gait_period_s < settings.mpc_prediction_dt_s) ||
        settings.body_velocity_cutoff_hz < 0.0 || settings.body_velocity_cutoff_hz >= 0.5 * frequency) {
        throw std::invalid_argument("suspending 相长、预测步长或机身速度截止频率无效");
    }
    settings.motor_gain_transition = node.get_parameter("suspending.motor_gain_transition").as_bool();
    settings.planned_liftoff_unloading = node.get_parameter("suspending.planned_liftoff_unloading").as_bool();
    settings.contact_feedback = node.get_parameter("suspending.contact_feedback").as_bool();
    settings.landing = {
        number("landing.velocity_gain_x"), number("landing.velocity_gain_y"), number("landing.yaw_gain_s"),
        number("landing.extra_velocity_time_s"), number("landing.idle_yaw_limit_rad"),
        number("landing.nominal_foot_x_offset_m"), number("landing.idle_step_limit_xy_m"),
        number("landing.commanded_step_extension"), kLanding.velocity_prediction_limit_m,
        kLanding.replan_swing_phase_limit
    };
    const auto& landing = settings.landing;
    if (landing.velocity_gain_x < 0.0 || landing.velocity_gain_y < 0.0 ||
        landing.yaw_gain_s < 0.0 || landing.extra_velocity_time_s < 0.0 ||
        landing.idle_yaw_limit_rad <= 0.0 || landing.idle_step_limit_xy_m <= 0.0 ||
        landing.commanded_step_extension < 0.0) {
        throw std::invalid_argument("suspending.landing 落点反馈增益或限幅无效");
    }
    return settings;
}

std::shared_ptr<ConvexMpcSolver> StateSuspending::createMpcSolver(const rclcpp_lifecycle::LifecycleNode& node) {
    const auto steps = node.get_parameter("suspending.mpc_prediction_steps").as_int();
    if (steps < 1 || steps > 128)
        throw std::invalid_argument("suspending.mpc_prediction_steps 必须在 1 到 128 之间");
    return std::make_shared<ConvexMpcSolver>(static_cast<int>(steps), suspendingMpcSettings());
}

StateSuspending::StateSuspending(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component,
                                 const std::shared_ptr<ConvexMpcSolver>& solver, const Settings& settings)
    : FSMState(FSMStateName::SUSPENDING, "suspending", ctrl_interfaces),
      estimator_(ctrl_component.estimator_), robot_model_(ctrl_component.robot_model_),
      wave_generator_(ctrl_component.wave_generator_), convex_mpc_(solver), settings_(settings),
      dt_(1.0 / ctrl_interfaces.frequency_),
      gait_generator_(ctrl_component, this, settings_.landing), ctrl_component_(ctrl_component) {
    if (!convex_mpc_) throw std::invalid_argument("Suspending 需要独立的 MPC 求解器");

    hip_q_range = kHipPositionLimitRad;
    hip_qd_range = kHipVelocityLimitRadps;
    gait_height_ = kGaitHeightM;
    max_forward_speed_ = kMaxForwardSpeedMps;
    max_yaw_rate_ = kMaxYawRateRadps;
    Kp_swing_ = kSwingKp.asDiagonal();
    Kd_swing_ = kSwingKd.asDiagonal();
    swing_force_limit = kSwingForceLimitN;
    tau_ff_scale = kTorqueFeedforwardScale;
    tau_ff_limit_hip = kTorqueFeedforwardLimitNm(0);
    tau_ff_limit_thigh = kTorqueFeedforwardLimitNm(1);
    tau_ff_limit_calf = kTorqueFeedforwardLimitNm(2);
    Kp_motor_stance = kStanceKp;
    Kd_motor_stance = kStanceKd;
    Kp_motor_swing = kSwingMotorKp;
    Kd_motor_swing = kSwingMotorKd;
    hip_stance_kp_override_ = kHipStanceKp;
    hip_swing_kp_override_ = kHipSwingKp;
    hip_stance_kd_override_ = kHipStanceKd;
    hip_swing_kd_override_ = kHipSwingKd;

    contact_fz_preview_.reserve(128);
    contact_fz_min_preview_.reserve(128);
    motion_subscription_ = ctrl_interfaces_.node->create_subscription<control_input_msgs::msg::Inputs>(
        "/trotting_motion_input", rclcpp::QoS(1), [motion_input = motion_input_](const control_input_msgs::msg::Inputs& input) {
            motion_input->writeFromNonRT({input.ly, input.rx, std::chrono::steady_clock::now()});
        });

    // 旧 KF 的速度已做逐轴 10 Hz 低通。仅为配置了截止频率的 InEKF 消费者补上这一步。
    if (ctrl_component_.odometry_mode != 0 && settings_.body_velocity_cutoff_hz > 0.0) {
        const LowPassFilter filter(dt_, settings_.body_velocity_cutoff_hz);
        body_velocity_filters_.emplace(std::array<LowPassFilter, 3>{filter, filter, filter});
    }

    if (quadruped_debug::Csv_DebugMode) {
        trotting_debug_ = std::make_unique<TrottingDebug>(dt_, TrottingDebug::RunKind::Suspending);
        diagnostic_settings_ = {dt_, settings_.gait_period_s,
            settings_.gait_period_s * (1.0 - settings_.stance_ratio),
            settings_.gait_period_s * settings_.stance_ratio, gait_height_,
            0.0, 0.0, Kp_motor_stance, Kd_motor_stance, Kp_motor_swing, Kd_motor_swing, 0.0,
            convex_mpc_->frictionCoefficient(), convex_mpc_->normalForceMin(), convex_mpc_->normalForceMax(),
            tau_ff_scale, tau_ff_limit_hip, tau_ff_limit_thigh, tau_ff_limit_calf, settings_.mpc_prediction_dt_s,
            static_cast<double>(settings_.motor_gain_transition),
            static_cast<double>(settings_.planned_liftoff_unloading),
            static_cast<double>(convex_mpc_->maxPredictionSteps()),
            ctrl_component_.odometry_mode == 0 ? 10.0 : settings_.body_velocity_cutoff_hz,
            settings_.landing.velocity_gain_x, settings_.landing.velocity_gain_y, settings_.landing.yaw_gain_s,
            settings_.landing.extra_velocity_time_s, settings_.landing.idle_yaw_limit_rad,
            settings_.landing.nominal_foot_x_offset_m, settings_.landing.idle_step_limit_xy_m,
            settings_.landing.commanded_step_extension,
            kSwingHipKpScale, static_cast<double>(kTransferDiagonalNormalReference)};
        diagnostic_use_sim_time_ = ctrl_interfaces_.node->get_parameter("use_sim_time").as_bool();
    }

    // 初始化足底可视化发布器
    foot_marker_pub_ = std::make_unique<quadruped_controller::FootMarkerPublisher>(this->ctrl_interfaces_.node);

    // 窗口与诊断快照从该实例已生效的参数初始化。
    try {
        using sysu219::tuning::Parameters;
        using sysu219::tuning::Profile;
        Parameters initial(Profile::MpcIk);
        Eigen::Map<RowMajorQ> q(initial.values.data());
        Eigen::Map<RowMajorForce> r(initial.values.data() + kROffset);
        Eigen::Map<RowMajorForce> s(initial.values.data() + kSOffset);
        q = convex_mpc_->stateWeights();
        r = convex_mpc_->forceWeights();
        s = convex_mpc_->forceRateWeights();
        std::size_t offset = Parameters::kMotorOffset;
        initial.values[offset++] = Kp_motor_stance;
        initial.values[offset++] = Kd_motor_stance;
        initial.values[offset++] = Kp_motor_swing;
        initial.values[offset] = Kd_motor_swing;
        const std::array<double, 18> gait_and_ik = {
            gait_height_, max_forward_speed_, max_yaw_rate_, hip_q_range, hip_qd_range,
            Kp_swing_(0, 0), Kp_swing_(1, 1), Kp_swing_(2, 2),
            Kd_swing_(0, 0), Kd_swing_(1, 1), Kd_swing_(2, 2),
            swing_force_limit(0), swing_force_limit(1), swing_force_limit(2),
            tau_ff_scale, tau_ff_limit_hip, tau_ff_limit_thigh, tau_ff_limit_calf
        };
        std::copy(gait_and_ik.begin(), gait_and_ik.end(), initial.values.begin() + Parameters::kLocomotionOffset);
        offset = Parameters::kMpcLimitsOffset;
        initial.values[offset++] = convex_mpc_->frictionCoefficient();
        initial.values[offset++] = convex_mpc_->normalForceMin();
        initial.values[offset]   = convex_mpc_->normalForceMax();
        initial.values[Parameters::kHipMotorOffset] = hip_stance_kp_override_;
        initial.values[Parameters::kHipMotorOffset + 1] = hip_swing_kp_override_;
        initial.values[Parameters::kHipMotorOffset + 2] = hip_stance_kd_override_;
        initial.values[Parameters::kHipMotorOffset + 3] = hip_swing_kd_override_;
        tuning_update_ = initial; // 即使窗口不可用，诊断也保留算法实际初值。
        online_tuning_ = std::make_unique<sysu219::tuning::OnlineTuning>(initial);
    } catch (const std::exception& error) {
        RCLCPP_WARN(ctrl_interfaces_.node->get_logger(),
            "[ONLINE_TUNING] %s 窗口未启动：%s", state_name_string.c_str(), error.what());
    }
}

void StateSuspending::applyOnlineTuning() noexcept {
    if (!online_tuning_) return;
    std::uint64_t revision = 0;
    if (!online_tuning_->tryReadUpdate(tuning_update_, revision)) return;

    const auto* values = tuning_update_.values.data();
    const Mat13 q = Eigen::Map<const RowMajorQ>(values);
    const Mat12 r = Eigen::Map<const RowMajorForce>(values + kROffset);
    const Mat12 s = Eigen::Map<const RowMajorForce>(values + kSOffset);
    using sysu219::tuning::Parameters;
    // 固定长度拷贝和已分配缓存原地更新；不校验特征值、不等待、不写日志。
    // MPC 权重改变则令该周期同步求解，不继续输出旧权重下缓存的力。
    if (convex_mpc_->updateCostWeights(q, r, s)) mpc_cycle_ = 0;
    const auto* force_limits = values + Parameters::kMpcLimitsOffset;
    if (convex_mpc_->updateForceLimits(force_limits[0], force_limits[1], force_limits[2])) mpc_cycle_ = 0;
    diagnostic_settings_[12] = force_limits[0];
    diagnostic_settings_[13] = force_limits[1];
    diagnostic_settings_[14] = force_limits[2];
    const auto* gait_and_ik = values + Parameters::kLocomotionOffset;
    gait_height_ = gait_and_ik[0];
    max_forward_speed_ = gait_and_ik[1];
    max_yaw_rate_ = gait_and_ik[2];
    hip_q_range = gait_and_ik[3];
    hip_qd_range = gait_and_ik[4];
    Kp_swing_.diagonal() = Eigen::Map<const Vec3>(gait_and_ik + 5);
    Kd_swing_.diagonal() = Eigen::Map<const Vec3>(gait_and_ik + 8);
    swing_force_limit = Eigen::Map<const Vec3>(gait_and_ik + 11);
    tau_ff_scale = gait_and_ik[14];
    tau_ff_limit_hip = gait_and_ik[15];
    tau_ff_limit_thigh = gait_and_ik[16];
    tau_ff_limit_calf = gait_and_ik[17];
    diagnostic_settings_[4] = gait_height_;
    std::copy_n(gait_and_ik + 14, 4, diagnostic_settings_.begin() + 15);
    std::size_t offset = Parameters::kMotorOffset;
    Kp_motor_stance = tuning_update_.values[offset++];
    Kd_motor_stance = tuning_update_.values[offset++];
    Kp_motor_swing = tuning_update_.values[offset++];
    Kd_motor_swing = tuning_update_.values[offset];
    hip_stance_kp_override_ = values[Parameters::kHipMotorOffset];
    hip_swing_kp_override_ = values[Parameters::kHipMotorOffset + 1];
    hip_stance_kd_override_ = values[Parameters::kHipMotorOffset + 2];
    hip_swing_kd_override_ = values[Parameters::kHipMotorOffset + 3];
    diagnostic_settings_[7] = Kp_motor_stance;
    diagnostic_settings_[8] = Kd_motor_stance;
    diagnostic_settings_[9] = Kp_motor_swing;
    diagnostic_settings_[10] = Kd_motor_swing;
    tuning_revision_ = revision;
    tuning_effective_cycle_ = debug_cycle_;
    online_tuning_->finishUpdate(revision, true);
}

void StateSuspending::stopOnlineTuning() noexcept {
    if (online_tuning_) online_tuning_->requestStop();
}

bool StateSuspending::contactFeedbackEnabled() const noexcept {
    return settings_.contact_feedback && ctrl_component_.contact_feedback_enabled;
}

void StateSuspending::enter() {
    contact_fault_ = false;
    allocation_ok_ = false;
    contact_control_enabled_ = contactFeedbackEnabled();
    wave_generator_->setTiming(settings_.gait_period_s, settings_.stance_ratio);
    control_contact_.setOnes();
    control_phase_.setConstant(0.5);

    const Vec34 feet_G = estimator_->getFeetPos();
    contact_coordinator_.reset(feet_G);
    pos_body_ = estimator_->getPosition();
    vel_body_ = estimator_->getVelocity();
    B2P_RotMat = estimator_->getRotation();
    P2B_RotMat = B2P_RotMat.transpose();
    pos_feet_goal_G = feet_G;
    vel_feet_goal_G.setZero();
    if (body_velocity_filters_)
        for (auto& filter : *body_velocity_filters_) filter.clear();

    if (trotting_debug_) trotting_debug_->reset();
    debug_cycle_ = 0;
    tuning_effective_cycle_ = 0;
    motor_stance_blend_.setOnes();
    pcd_ = pos_body_;
    height_target_ = pcd_(2);
    height_ramp_elapsed_ = 0.0;
    height_ramp_duration_ = std::max(dt_, wave_generator_->getGaitPeriod());

    const Vec3 stand_rpy = rotMatToRPY(B2P_RotMat);
    // 俯仰只用于 MPC 参考，名义落足仍用原来的偏航坐标系。
    pitch_ref_rotation_ = roty(stand_rpy(1));
    yaw_cmd_ = stand_rpy(2);
    Rd = rotz(yaw_cmd_);
    gait_generator_.setNominalStand(ctrl_interfaces_.node->get_parameter("stand_pos").as_double_array(),
                                    rotz(yaw_cmd_).transpose() * Rd);
    vel_target_.setZero();
    w_cmd_global_.setZero();
    first_run = true;
    gait_targets_ready_ = false;
    wave_generator_->status_ = WaveStatus::STANCE_ALL;
    ctrl_interfaces_.control_inputs_.command = 0;
    gait_generator_.restart();

    mpc_foot_hold_G_.setZero();
    mpc_contact_last_.setZero();
    mpc_foot_hold_initialized_ = false;
    mpc_cycle_ = 0;
    mpc_force_P_.setZero();
    mpc_frame_valid_ = false;
    gyro_control_B_ = estimator_->getGyro();
    gyro_raw_history1_ = gyro_raw_history2_ = gyro_filtered_history1_ = gyro_filtered_history2_ = gyro_control_B_;
    convex_mpc_->reset();
}

void StateSuspending::run(const rclcpp::Time&, const rclcpp::Duration&) {
    if (first_run) wave_generator_->startTrotFromStand();
    if (quadruped_debug::Csv_DebugMode) {
        debug_frame_ = TrottingDebug::Frame{};
        debug_frame_.transition = wave_generator_->getSwitchStatus();
        debug_frame_.meta[TrottingDebug::WAVE] = static_cast<int>(wave_generator_->status_);
    }
    if (contact_control_enabled_) {
        const bool ok = contact_coordinator_.update(wave_generator_->getControlDt(), *wave_generator_,
            ctrl_component_.contact_observation, ctrl_component_.contact_observation_ready,
            estimator_->getFeetPos(), convex_mpc_->normalForceMax(), convex_mpc_->nominalWeight(), allocation_ok_);
        if (!ok) {
            contact_fault_ = true;
            RCLCPP_ERROR(ctrl_interfaces_.node->get_logger(), "[CONTACT_CONTROL] %s leg=%d (FR=0 FL=1 RR=2 RL=3)",
                contact_coordinator_.reason(), contact_coordinator_.faultLeg());
            return;
        }
        control_contact_ = contact_coordinator_.support();
        control_phase_ = contact_coordinator_.phase();
    } else {
        control_contact_ = wave_generator_->contact_;
        control_phase_ = wave_generator_->phase_;
    }

    pos_body_ = estimator_->getPosition();
    vel_body_ = estimator_->getVelocity();
    if (body_velocity_filters_) {
        if (vel_body_.allFinite()) {
            for (int axis = 0; axis < 3; ++axis) {
                auto& filter = (*body_velocity_filters_)[axis];
                filter.addValue(vel_body_(axis));
                vel_body_(axis) = filter.getValue();
            }
        } else {
            for (auto& filter : *body_velocity_filters_) filter.clear();
        }
    }
    B2P_RotMat = estimator_->getRotation();
    P2B_RotMat = B2P_RotMat.transpose();

    // 控制器使用二阶 Butterworth 角速度，与状态估计的角速度分开。
    const Vec3 gyro = estimator_->getGyro();
    const double k = std::tan(M_PI * kGyroCutoffHz * dt_);
    const double a0 = 1.0 + std::sqrt(2.0) * k + k * k;
    const double b0 = k * k / a0;
    const double a1 = 2.0 * (k * k - 1.0) / a0;
    const double a2 = (1.0 - std::sqrt(2.0) * k + k * k) / a0;
    gyro_control_B_ = b0 * (gyro + 2.0 * gyro_raw_history1_ + gyro_raw_history2_)
                    - a1 * gyro_filtered_history1_ - a2 * gyro_filtered_history2_;
    gyro_raw_history2_ = gyro_raw_history1_;
    gyro_raw_history1_ = gyro;
    gyro_filtered_history2_ = gyro_filtered_history1_;
    gyro_filtered_history1_ = gyro_control_B_;

    calcCmd();
    if (height_ramp_elapsed_ < height_ramp_duration_) {
        if (first_run) height_start_ = pos_body_(2);
        const double u = std::min(1.0, height_ramp_elapsed_ / height_ramp_duration_);
        const double blend = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
        const double height_delta = height_target_ - height_start_;
        pcd_(2) = height_start_ + height_delta * blend;
        vel_target_(2) = height_delta * 30.0 * u * u * (1.0 - u) * (1.0 - u) / height_ramp_duration_;
        height_ramp_elapsed_ = std::min(height_ramp_duration_,
            height_ramp_elapsed_ + wave_generator_->getControlDt());
    }

    gait_generator_.setGait(vel_target_.head<2>(), w_cmd_global_(2), gait_height_);
    gait_generator_.generate(pos_feet_goal_G, vel_feet_goal_G,
        contact_control_enabled_ ? &contact_coordinator_.motionContact() : nullptr,
        contact_control_enabled_ ? &control_phase_ : nullptr);
    gait_targets_ready_ = true;
    if (contact_control_enabled_) {
        contact_coordinator_.filterTargets(pos_feet_goal_G, vel_feet_goal_G);
        if (contact_coordinator_.fault()) {
            contact_fault_ = true;
            RCLCPP_ERROR(ctrl_interfaces_.node->get_logger(), "[CONTACT_CONTROL] %s leg=%d",
                contact_coordinator_.reason(), contact_coordinator_.faultLeg());
            return;
        }
    }

    calcTau();
    if (contact_control_enabled_ && !mpc_frame_valid_) {
        contact_fault_ = true;
        return;
    }
    calcQQd();
    allocation_ok_ = mpc_frame_valid_;
    first_run = false;
    calcGain();

    if (++publish_counter_ >= kFootMarkerIntervalTicks) {
        std::array<geometry_msgs::msg::Point, 4> foot_positions;
        for (int leg = 0; leg < 4; ++leg) {
            foot_positions[leg].x = pos_feet_goal_G(0, leg);
            foot_positions[leg].y = pos_feet_goal_G(1, leg);
            foot_positions[leg].z = pos_feet_goal_G(2, leg);
        }
        foot_marker_pub_->update(foot_positions);
        foot_marker_pub_->publish();
        publish_counter_ = 0;
    }
}

void StateSuspending::exit() {
    if (trotting_debug_) trotting_debug_->finish();
    wave_generator_->status_ = WaveStatus::STANCE_ALL;
}

void StateSuspending::recordDebug(const rclcpp::Time& time, const rclcpp::Duration& period,
                              std::chrono::steady_clock::time_point update_begin, long long system_begin) {
    if (!quadruped_debug::Csv_DebugMode || !trotting_debug_) return;
    auto& f = debug_frame_;
    f.odometry_mode = ctrl_component_.odometry_mode;
    f.contact_feedback = contact_control_enabled_;
    f.contact_control_fault = contact_fault_;
    if (contact_fault_) f.meta[TrottingDebug::FLAGS] = 2;
    f.planned_contact = wave_generator_->contact_; f.planned_phase = wave_generator_->phase_;
    f.contact = control_contact_; f.phase = control_phase_;
    if (ctrl_component_.contact_observation_ready) {
        for (int leg = 0; leg < 4; ++leg) f.observed_contact(leg) = ctrl_component_.contact_observation.contact[leg];
        f.contact_observation_age_s = (time.nanoseconds() - ctrl_component_.contact_observation.stamp_ns) * 1e-9;
    }
    if (contact_control_enabled_) {
        f.contact_stage = contact_coordinator_.stage(); f.contact_load = contact_coordinator_.load();
        f.contact_preload_N = contact_coordinator_.minimumForce();
        f.contact_blocked_s = contact_coordinator_.blockedTime();
        f.contact_fault_leg = contact_coordinator_.faultLeg();
    }
    f.meta[TrottingDebug::CYCLE] = debug_cycle_++;
    f.meta[TrottingDebug::ROS_S] = time.seconds();
    f.meta[TrottingDebug::STEADY_S] = std::chrono::duration<double>(update_begin.time_since_epoch()).count();
    f.meta[TrottingDebug::SYSTEM_S] = system_begin * 1e-6;
    f.meta[TrottingDebug::PHASE_CONTROL_S] = wave_generator_->getPhaseControlTime();
    f.meta[TrottingDebug::PERIOD_S] = period.seconds();
    f.meta[TrottingDebug::MODE] = 1.0; // 脚力求解器类型为 MPC。
    f.meta[TrottingDebug::PARAM_REVISION] = tuning_revision_;
    f.meta[TrottingDebug::PARAM_EFFECTIVE_CYCLE] = tuning_effective_cycle_;
    f.meta[TrottingDebug::USE_SIM_TIME] = diagnostic_use_sim_time_ ? 1.0 : 0.0;
    f.applied_parameters = tuning_update_;
    f.settings = diagnostic_settings_;
    f.hardware_debug_interface_count = 0;
    for (size_t joint = 0; joint < 12; ++joint) {
        for (size_t field = 0; field < TrottingDebug::motor_debug_fields.size(); ++field) {
            const auto* interface = ctrl_interfaces_.motor_debug_state_interfaces_[joint][field];
            f.motor_debug(joint, field) = interface ? interface->get_value() : std::nan("");
            if (interface) ++f.hardware_debug_interface_count;
        }
    }
    for (size_t field = 0; field < TrottingDebug::imu_debug_fields.size(); ++field) {
        const auto* interface = ctrl_interfaces_.imu_debug_state_interfaces_[field];
        f.imu_debug(field) = interface ? interface->get_value() : std::nan("");
        if (interface) ++f.hardware_debug_interface_count;
    }
    f.inekf_debug = f.odometry_mode != 0 ? estimator_->debugInEKFControl()
        : sysu219_guide_controller::ShadowInEKF::ControlDebug{};
    const auto& solver = convex_mpc_->debugInfo();
    f.meta[TrottingDebug::SOLVER_ID] = solver.id;
    f.meta[TrottingDebug::SOLVER_STATUS] = solver.status;
    f.meta[TrottingDebug::SOLVER_ITER] = solver.iter;
    f.meta[TrottingDebug::SOLVER_RESULT] = solver.result;
    for (int i = 0; i < 10; ++i) f.imu(i) = ctrl_interfaces_.imu_state_interface_[i].get().get_value();
    f.rpy = rotMatToRPY(B2P_RotMat);
    f.rpy_ref = rotMatToRPY(Rd * pitch_ref_rotation_);
    f.gyro_G = B2P_RotMat * gyro_control_B_;
    f.p = pos_body_; f.v = vel_body_; f.p_ref = pcd_; f.v_ref = vel_target_;
    f.com_p = pos_body_ + B2P_RotMat * convex_mpc_->comOffsetBody();
    f.feet_G = estimator_->getFeetPos();
    f.feet_v_G = estimator_->getFeetVel(vel_body_);
    f.acc_G = estimator_->debugAcceleration();
    f.goal_G = pos_feet_goal_G; f.vgoal_G = vel_feet_goal_G;
    f.start_G = gait_targets_ready_ ? gait_generator_.getStartFeetPos() : pos_feet_goal_G;
    f.end_G = gait_targets_ready_ ? gait_generator_.getEndFeetPos() : pos_feet_goal_G;
    f.hold_G = mpc_foot_hold_G_;
    for (int leg = 0; leg < 4; ++leg) {
        f.feet_B.col(leg) = Vec3(robot_model_->getFeet2BPositions(leg).p.data);
        f.q.segment<3>(3 * leg) = robot_model_->current_joint_pos_[leg].data;
        f.qd.segment<3>(3 * leg) = robot_model_->current_joint_vel_[leg].data;
    }
    for (int j = 0; j < 12; ++j) {
        if (static_cast<size_t>(j) < ctrl_interfaces_.joint_effort_state_interface_.size())
            f.tau_feedback(j) = ctrl_interfaces_.joint_effort_state_interface_[j].get().get_value();
        f.q_cmd(j) = ctrl_interfaces_.joint_position_command_interface_[j].get().get_value();
        f.qd_cmd(j) = ctrl_interfaces_.joint_velocity_command_interface_[j].get().get_value();
        f.tau_ff_cmd(j) = ctrl_interfaces_.joint_torque_command_interface_[j].get().get_value();
        f.kp_cmd(j) = ctrl_interfaces_.joint_kp_command_interface_[j].get().get_value();
        f.kd_cmd(j) = ctrl_interfaces_.joint_kd_command_interface_[j].get().get_value();
        // 保留实际发送的前馈、增益和目标；MIT力矩及相对原输出的变化可离线重算。
    }
    // 仅记录电机反馈力矩对应的力代理，不能当作实测接触力或用于提前分配支撑力。
    f.touchdown_fz_threshold_N = 0.15 * robot_model_->mass_ * 9.81;
    for (int leg = 0; leg < 4; ++leg) {
        const Mat3 jacobian_G = B2P_RotMat * robot_model_->getJacobian(leg).data.topRows(3);
        if (!jacobian_G.allFinite()) continue;
        const Eigen::FullPivLU<Mat3> lu(jacobian_G.transpose());
        if (lu.isInvertible() && lu.rcond() > 1e-3 && f.tau_feedback.segment<3>(3 * leg).allFinite()) {
            const Vec3 force_proxy = lu.solve(-f.tau_feedback.segment<3>(3 * leg));
            f.touchdown_fz_proxy(leg) = force_proxy(2);
        }
    }
    f.meta[TrottingDebug::UPDATE_MS] = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - update_begin).count();
    trotting_debug_->push(f);
}

FSMStateName StateSuspending::checkChange() {
    switch (ctrl_interfaces_.control_inputs_.command) {
        case 1:
            return FSMStateName::PASSIVE;
        case 2:
            return FSMStateName::FIXEDSTAND;
        default:
            return state_name;
    }
}

void StateSuspending::calcCmd() {
    vel_target_.setZero();
    w_cmd_global_(2) = 0.0;
    const auto now = std::chrono::steady_clock::now();
    if (first_run) motion_entry_at_ = now;
    if (contact_control_enabled_ && contact_coordinator_.recovering()) return;
    const auto& motion = *motion_input_->readFromRT();
    if (motion.received_at < motion_entry_at_ ||
        now - motion.received_at > kMotionInputTimeout) return;

    // ly/rx 是上位机提供的归一化指令，偏航沿用 rx 取反的约定。
    const double ly = motion.ly;
    const double rx = motion.rx;

    if (std::isfinite(ly) && ly != 0.0)
    {
        const double yaw = estimator_->getYaw();
        if (std::isfinite(yaw))
        {
            const double vx = max_forward_speed_ * std::clamp(ly, -1.0, 1.0);
            vel_target_ = rotz(yaw) * Vec3(vx, 0.0, 0.0);
            pcd_.head<2>() += vel_target_.head<2>() * dt_;
        }
    }

    if (std::isfinite(rx) && rx != 0.0)
    {
        const double wz = -max_yaw_rate_ * std::clamp(rx, -1.0, 1.0);
        w_cmd_global_(2) = wz;
        yaw_cmd_ += wz * dt_;
        Rd = rotz(yaw_cmd_);
    }
}

void StateSuspending::calcTau() {
    mpc_frame_valid_ = false;
    const Vec34 pos_feet_G = estimator_->getFeetPos();
    const Vec34 vel_feet_G = estimator_->getFeetVel(vel_body_);
    if (!B2P_RotMat.allFinite() || !pos_feet_G.allFinite() || !vel_feet_G.allFinite()) {
        if (quadruped_debug::Csv_DebugMode) debug_frame_.meta[TrottingDebug::FLAGS] = 1;
        for (int joint = 0; joint < 12; ++joint)
            ctrl_interfaces_.joint_torque_command_interface_[joint].get().set_value(0.0);
        return;
    }

    if (!mpc_foot_hold_initialized_) {
        mpc_foot_hold_G_ = pos_feet_G;
        mpc_contact_last_ = control_contact_;
        mpc_foot_hold_initialized_ = true;
    }
    const bool mpc_contact_changed = (mpc_contact_last_ != control_contact_);
    mpc_contact_last_ = control_contact_;

    try {
        Vec4 liftoff_fz_limit = Vec4::Constant(1e19);
        bool liftoff_pending = false;
        if (contact_control_enabled_) {
            liftoff_fz_limit = contact_coordinator_.load() * convex_mpc_->normalForceMax();
            for (int leg = 0; leg < 4; ++leg)
                liftoff_pending = liftoff_pending || (control_contact_(leg) && contact_coordinator_.load()(leg) < 1.0);
        } else if (settings_.planned_liftoff_unloading && control_contact_.sum() == 4) {
            const auto near_contact = wave_generator_->getMpcContactTable(kLiftoffPreviewTicks, wave_generator_->getControlDt());
            for (int leg = 0; leg < 4; ++leg) {
                for (int tick = 1; tick < static_cast<int>(near_contact.size()); ++tick) {
                    if (near_contact[tick][leg] != 0) continue;
                    liftoff_fz_limit(leg) = std::max(kLiftoffMinLimitN,
                        -mpc_force_P_(2, leg) * static_cast<double>(tick - 1) / tick);
                    liftoff_pending = true;
                    break;
                }
            }
        }

        // 接触集合变化或限力接载时，当帧追加求解。
        if (mpc_cycle_ == 0 || mpc_contact_changed || liftoff_pending) {
            for (int leg = 0; leg < 4; ++leg)
                if (control_contact_(leg)) mpc_foot_hold_G_.col(leg) = pos_feet_G.col(leg);
            const double gait_period = wave_generator_->getGaitPeriod();
            const double prediction_dt = settings_.mpc_prediction_dt_s;
            const auto mpc_begin = quadruped_debug::Csv_DebugMode ? std::chrono::steady_clock::now()
                : std::chrono::steady_clock::time_point{};
            auto contact_table = wave_generator_->getMpcContactTable(
                convex_mpc_->predictionSteps(prediction_dt, gait_period), prediction_dt);
            if (contact_control_enabled_)
                contact_coordinator_.preview(contact_table, contact_fz_preview_, contact_fz_min_preview_,
                                             prediction_dt, convex_mpc_->normalForceMax());

            // 求解器返回地面对机身的力，关节映射使用足端对地的力。
            mpc_force_P_ = -convex_mpc_->solveFromDogWrench(
                pcd_, mpc_foot_hold_G_, gait_generator_.getEndFeetPos(), control_contact_, contact_table,
                prediction_dt, gait_period, pos_body_, vel_body_, B2P_RotMat, B2P_RotMat * gyro_control_B_,
                Rd * pitch_ref_rotation_, vel_target_, liftoff_fz_limit,
                contact_control_enabled_ ? &contact_fz_preview_ : nullptr,
                contact_control_enabled_ ? &contact_fz_min_preview_ : nullptr);
            if (quadruped_debug::Csv_DebugMode) {
                debug_frame_.meta[TrottingDebug::MPC_TOTAL_MS] = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - mpc_begin).count();
            }
        }
        mpc_cycle_ = (mpc_cycle_ + 1) % kMpcSolveIntervalTicks;
    } catch (...) {
        if (quadruped_debug::Csv_DebugMode) debug_frame_.meta[TrottingDebug::FLAGS] = 2;
        for (int joint = 0; joint < 12; ++joint)
            ctrl_interfaces_.joint_torque_command_interface_[joint].get().set_value(0.0);
        return;
    }

    Vec34 force_feet_P = mpc_force_P_;
    if (quadruped_debug::Csv_DebugMode) debug_frame_.ground_force_P = -force_feet_P;

    for (int leg = 0; leg < 4; ++leg) {
        if (control_contact_(leg)) continue;
        Vec3 swing_force = Kp_swing_ * (pos_feet_goal_G.col(leg) - pos_feet_G.col(leg)) +
                          Kd_swing_ * (vel_feet_goal_G.col(leg) - vel_feet_G.col(leg));
        for (int axis = 0; axis < 3; ++axis)
            swing_force(axis) = saturation(swing_force(axis), Vec2(-swing_force_limit(axis), swing_force_limit(axis)));
        force_feet_P.col(leg) = swing_force;
    }

    const Vec34 force_feet_B = P2B_RotMat * force_feet_P;
    const std::array<double, 3> torque_limits{tau_ff_limit_hip, tau_ff_limit_thigh, tau_ff_limit_calf};
    for (int leg = 0; leg < 4; ++leg) {
        const KDL::JntArray torque = robot_model_->getTorque(force_feet_B.col(leg), leg);
        for (int joint = 0; joint < 3; ++joint) {
            const double limit = torque_limits[joint];
            const double tau_cmd = saturation(tau_ff_scale * torque(joint), Vec2(-limit, limit));
            ctrl_interfaces_.joint_torque_command_interface_[3 * leg + joint].get().set_value(tau_cmd);
        }
    }
    mpc_frame_valid_ = true;
}

void StateSuspending::calcQQd() {
    // 逆运动学准备
    Vec12 q_goal;
    Vec12 qd_goal;
    q_goal.setZero();
    qd_goal.setZero();

    Vec34 pos_feet_target_B, vel_feet_target_B;
    const Vec3& omega_B = gyro_control_B_;

    // 将足端目标位置和速度从G系转换为B系
    for (int i = 0; i < 4; ++i) {
        pos_feet_target_B.col(i) = P2B_RotMat * (pos_feet_goal_G.col(i) - pos_body_);
        // 对 r_B = R_G2B * (p_foot_G - p_body_G) 求导，须扣除机身转动项。
        vel_feet_target_B.col(i) = P2B_RotMat * (vel_feet_goal_G.col(i) - vel_body_)
                                 - omega_B.cross(pos_feet_target_B.col(i));
    }
    const bool debug = quadruped_debug::Csv_DebugMode;
    q_goal = robot_model_->getQ(pos_feet_target_B,
        debug ? &debug_frame_.ik_q : nullptr, debug ? &debug_frame_.fk_q : nullptr);
    const Vec12 debug_q_raw = q_goal;
    const Vec34 debug_vgoal_B = vel_feet_target_B;


    // 关节边界检查和速度限幅
    Vec12 lower = robot_model_->joint_lower_, upper = robot_model_->joint_upper_;
    Vec12 velocity_limit = robot_model_->joint_velocity_limit_;
    for (int leg = 0; leg < 4; ++leg)
    {
        const int hip = 3 * leg;
        lower(hip) = std::max(lower(hip), -hip_q_range);
        upper(hip) = std::min(upper(hip), hip_q_range);
        velocity_limit(hip) = std::min(velocity_limit(hip), hip_qd_range);
        // 非有限逆解保持该腿当前角度，并取消该腿速度目标。
        if (!q_goal.segment<3>(hip).allFinite()) {
            q_goal.segment<3>(hip) = robot_model_->current_joint_pos_[leg].data;
            vel_feet_target_B.col(leg).setZero();
        }
        for (int j = hip; j < hip + 3; ++j) {
            if (!std::isfinite(q_goal(j))) q_goal(j) = 0.5 * (lower(j) + upper(j));
            q_goal(j) = std::clamp(q_goal(j), lower(j), upper(j));
        }
    }

    // 速度使用同一组限位后的角度，避免重复 IK 把膝关节推向伸直奇异点。
    qd_goal = robot_model_->getQd(q_goal, vel_feet_target_B,
        debug ? &debug_frame_.sigma_qd : nullptr);
    const Vec12 debug_qd_raw = qd_goal;

    // 速度限幅和关节边界检查
    for (int j = 0; j < 12; ++j) {
        qd_goal(j) = std::clamp(qd_goal(j), -velocity_limit(j), velocity_limit(j));
        if ((q_goal(j) <= lower(j) && qd_goal(j) < 0.0) ||
            (q_goal(j) >= upper(j) && qd_goal(j) > 0.0)) qd_goal(j) = 0.0;
    }
    // 将关节目标位置和速度赋值给控制接口
    for (int i = 0; i < 12; i++) {
        ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(q_goal(i));
        ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(qd_goal(i));
    }

    if (debug) {
        debug_frame_.goal_B = pos_feet_target_B;
        debug_frame_.vgoal_B = debug_vgoal_B;
        debug_frame_.q_raw = debug_q_raw;
        debug_frame_.qd_raw = debug_qd_raw;
        // 保留 CSV 列名：此处不再有第二次 IK，记录实际用于速度求解的 q 的误差。
        debug_frame_.ik_qd = debug_frame_.ik_q;
        for (int leg = 0; leg < 4; ++leg) {
            KDL::JntArray leg_q(3);
            leg_q.data = q_goal.segment<3>(3 * leg);
            const auto foot = robot_model_->calcPEe2B_four_feet(leg, leg_q);
            debug_frame_.fk_qd(leg) = (Vec3(foot.p.data) - pos_feet_target_B.col(leg)).norm();
        }
        debug_frame_.q_cmd = q_goal;
        debug_frame_.qd_cmd = qd_goal;
    }
}

void StateSuspending::calcGain() {
    const double step = std::clamp(wave_generator_->getControlDt() / kMotorGainTransitionS, 0.0, 1.0);
    const double hip_stance_kp = hip_stance_kp_override_ > 0.0 ? hip_stance_kp_override_ : Kp_motor_stance;
    const double hip_swing_kp = hip_swing_kp_override_ > 0.0 ? hip_swing_kp_override_ : kSwingHipKpScale * Kp_motor_swing;
    const double hip_stance_kd = hip_stance_kd_override_ > 0.0 ? hip_stance_kd_override_ : Kd_motor_stance;
    const double hip_swing_kd = hip_swing_kd_override_ > 0.0 ? hip_swing_kd_override_ : Kd_motor_swing;
    for (int i = 0; i < 4; ++i) {
        const double target = contact_control_enabled_ ?
            (control_contact_(i) ? contact_coordinator_.load()(i) : 0.0) : (control_contact_(i) == 1 ? 1.0 : 0.0);
        if (settings_.motor_gain_transition)
            motor_stance_blend_(i) += std::clamp(target - motor_stance_blend_(i), -step, step);
        else
            motor_stance_blend_(i) = target; // 默认直接使用当前相位增益。
        for (int j = 0; j < 3; ++j) {
            const double stance_kp = j == 0 ? hip_stance_kp : Kp_motor_stance;
            const double swing_kp = j == 0 ? hip_swing_kp : Kp_motor_swing;
            const double stance_kd = j == 0 ? hip_stance_kd : Kd_motor_stance;
            const double swing_kd = j == 0 ? hip_swing_kd : Kd_motor_swing;
            const double kp = swing_kp + motor_stance_blend_(i) * (stance_kp - swing_kp);
            const double kd = swing_kd + motor_stance_blend_(i) * (stance_kd - swing_kd);
            ctrl_interfaces_.joint_kp_command_interface_[i * 3 + j].get().set_value(kp);
            ctrl_interfaces_.joint_kd_command_interface_[i * 3 + j].get().set_value(kd);
        }
    }
}
