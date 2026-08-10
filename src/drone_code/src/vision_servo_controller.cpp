// 功能：视觉伺服控制器，将像素误差转换为位置或速度修正。

#include "electronic_fly/vision_servo_controller.h"

#include <algorithm>
#include <cmath>

namespace electronic_fly
{

namespace
{



//限制修改量大小,确保不让修改量过大
double clampValue(double value, double min_value, double max_value)
{
    return std::max(min_value, std::min(value, max_value));
}

// 四元数转偏航角 用于固定航向角
double quaternionToYaw(const geometry_msgs::Quaternion& q)
{
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

// 读取当前位置  锁定在此处  触发条件  视觉丢失或者不起作用了确保安全
mavros_msgs::PositionTarget makeHoldPositionTargetLocal(const geometry_msgs::PoseStamped& pose)
{
    mavros_msgs::PositionTarget target;
    target.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    // type_mask 告诉飞控忽略速度、加速度和偏航速率，仅使用位置和偏航角
    target.type_mask =
        mavros_msgs::PositionTarget::IGNORE_VX |
        mavros_msgs::PositionTarget::IGNORE_VY |
        mavros_msgs::PositionTarget::IGNORE_VZ |
        mavros_msgs::PositionTarget::IGNORE_AFX |
        mavros_msgs::PositionTarget::IGNORE_AFY |
        mavros_msgs::PositionTarget::IGNORE_AFZ |
        mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    target.position.x = pose.pose.position.x;
    target.position.y = pose.pose.position.y;
    target.position.z = pose.pose.position.z;
    target.yaw = quaternionToYaw(pose.pose.orientation);
    return target;
}

// 锁住高度和yaw  仅修正x速度和y速度
mavros_msgs::PositionTarget makeVelocityTargetLocal(
    const geometry_msgs::PoseStamped& hold_pose,
    double velocity_x,
    double velocity_y)
{
    mavros_msgs::PositionTarget target;
    target.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    target.type_mask =
        mavros_msgs::PositionTarget::IGNORE_PX |
        mavros_msgs::PositionTarget::IGNORE_PY |
        mavros_msgs::PositionTarget::IGNORE_VZ |
        mavros_msgs::PositionTarget::IGNORE_AFX |
        mavros_msgs::PositionTarget::IGNORE_AFY |
        mavros_msgs::PositionTarget::IGNORE_AFZ |
        mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    target.position.z = hold_pose.pose.position.z;          // 保持当前高度
    target.velocity.x = velocity_x;
    target.velocity.y = velocity_y;
    target.velocity.z = 0.0;
    target.yaw = quaternionToYaw(hold_pose.pose.orientation);
    return target;
}

// 每个周期的位置修正量
double velocityCommandToPositionStep(const VisionServoConfig& config, double command)
{
    const double dt = std::max(1e-3, config.update_period);
    return command * dt;
}

// 适配位置模式
double adaptVelocityFeedbackCommand(
    const VisionServoConfig& config,
    bool velocity_control,
    double velocity_command)
{
    if (velocity_control)
    {
        return velocity_command;
    }
    return velocityCommandToPositionStep(config, velocity_command);
}

}  // namespace

// 从 ROS 参数服务器加载视觉伺服的所有配置参数，并填入 VisionServoConfig 结构体。
// 每个参数都有默认值，使 YAML 文件可省略部分参数。
VisionServoConfig loadVisionServoConfig(ros::NodeHandle& pnh)
{
    VisionServoConfig config;

    // 1. 总开关和基本模式
    config.enable = pnh.param("VisionServo/enable", false);
    config.use_primary_target = pnh.param("VisionServo/use_primary_target", true);
    config.mode = pnh.param<std::string>("VisionServo/mode", "jacobian");
    config.control_mode = pnh.param<std::string>("VisionServo/control_mode", "velocity");
    config.control_axis = pnh.param<std::string>("VisionServo/control_axis", "both");
    config.use_yaw_compensation = pnh.param("VisionServo/use_yaw_compensation", true);

    // 2. 目标像素和尺度系数
    config.target_pixel_x = pnh.param("VisionServo/target_pixel_x", -9.5);
    config.target_pixel_y = pnh.param("VisionServo/target_pixel_y", 0.0);
    config.pixel_to_world_x = pnh.param("VisionServo/pixel_to_world_x", 0.002278);
    config.pixel_to_world_y = pnh.param("VisionServo/pixel_to_world_y", 0.002267);
    config.world_to_pixel_scale_x = pnh.param("VisionServo/world_to_pixel_scale_x", 439.02628474);
    config.world_to_pixel_scale_y = pnh.param("VisionServo/world_to_pixel_scale_y", 441.04615938);

    // 3. 雅可比矩阵（2×2 图像雅可比，由标定飞行获得）
    config.jacobian_sign_x = pnh.param("VisionServo/jacobian_sign_x", 1.0);
    config.jacobian_sign_y = pnh.param("VisionServo/jacobian_sign_y", -1.0);
    config.jacobian_jxx = pnh.param("VisionServo/jacobian_jxx", -61.78);
    config.jacobian_jxy = pnh.param("VisionServo/jacobian_jxy", 301.47);
    config.jacobian_jyx = pnh.param("VisionServo/jacobian_jyx", 220.72);
    config.jacobian_jyy = pnh.param("VisionServo/jacobian_jyy", -63.73);
    config.jacobian_damping = pnh.param("VisionServo/jacobian_damping", 150.0);

    // 4. 高度和增益
    config.min_effective_altitude = pnh.param("VisionServo/min_effective_altitude", 0.10);
    config.kp_x = pnh.param("VisionServo/kp_x", 0.10);
    config.kp_y = pnh.param("VisionServo/kp_y", 0.07);
    config.kd_x = pnh.param("VisionServo/kd_x", 0.04);
    config.kd_y = pnh.param("VisionServo/kd_y", 0.03);

    // 5. 误差滤波与跳变检测
    config.error_filter_alpha = clampValue(pnh.param("VisionServo/error_filter_alpha", 0.0), 0.0, 0.98);

    // 6. 指令限幅
    config.max_step_xy = pnh.param("VisionServo/max_step_xy", 0.005);
    config.max_velocity_xy = pnh.param("VisionServo/max_velocity_xy", 0.020);
    config.max_command_delta_xy = pnh.param("VisionServo/max_command_delta_xy", 0.006);
    config.max_error_jump_px = pnh.param("VisionServo/max_error_jump_px", 0.0);
    config.reject_error_jump = pnh.param("VisionServo/reject_error_jump", false);

    // 7. 日志与调试
    config.verbose_log = pnh.param("VisionServo/verbose_log", false);
    config.tune_log_enable = pnh.param("VisionServo/tune_log_enable", true);
    config.tune_log_period = pnh.param("VisionServo/tune_log_period", 0.25);

    // 8. 死区、更新周期、锚点保护
    config.deadband_px = pnh.param("VisionServo/deadband_px", 22.0);
    config.update_period = pnh.param("VisionServo/update_period", 0.20);
    config.max_total_offset_xy = pnh.param("VisionServo/max_total_offset_xy", 0.45);
    config.settle_time = pnh.param("VisionServo/settle_time", 1.5);

    // 9. 接近段和制动段
    config.hold_brake_enable = pnh.param("VisionServo/hold_brake_enable", true);
    config.hold_release_px = pnh.param("VisionServo/hold_release_px", 40.0);
    config.hold_velocity_xy = pnh.param("VisionServo/hold_velocity_xy", 0.010);
    config.velocity_damping_gain = pnh.param("VisionServo/velocity_damping_gain", 0.65);
    config.velocity_damping_max_xy = pnh.param("VisionServo/velocity_damping_max_xy", 0.010);
    config.brake_velocity_gain = pnh.param("VisionServo/brake_velocity_gain", 1.2);
    config.brake_max_velocity_xy = pnh.param("VisionServo/brake_max_velocity_xy", 0.014);
    config.brake_velocity_timeout = pnh.param("VisionServo/brake_velocity_timeout", 1.2);

    // 10. 稳定判断
    config.stable_speed_xy = pnh.param("VisionServo/stable_speed_xy", 0.034);
    config.stable_time = pnh.param("VisionServo/stable_time", 0.6);

    // 11. 中心锁定外层（过渡区）
    config.center_lock_enable = pnh.param("VisionServo/center_lock_enable", true);
    config.center_lock_time = pnh.param("VisionServo/center_lock_time", 0.35);
    config.center_lock_release_px = pnh.param("VisionServo/center_lock_release_px", 40.0);
    config.center_lock_velocity_xy = pnh.param("VisionServo/center_lock_velocity_xy", 0.010);
    config.center_lock_pull_gain = pnh.param("VisionServo/center_lock_pull_gain", 0.22);
    config.center_lock_exit_speed_xy = pnh.param("VisionServo/center_lock_exit_speed_xy", 0.050);
    config.center_lock_exit_speed_frames = pnh.param("VisionServo/center_lock_exit_speed_frames", 5);
    config.center_lock_history_frames = pnh.param("VisionServo/center_lock_history_frames", 5);

    // 12. 中心锁定内层
    config.center_lock_inner_pull_px = pnh.param("VisionServo/center_lock_inner_pull_px", 14.0);
    config.center_lock_inner_velocity_xy = pnh.param("VisionServo/center_lock_inner_velocity_xy", 0.010);
    config.center_lock_inner_pull_gain = pnh.param("VisionServo/center_lock_inner_pull_gain", 0.12);
    config.center_lock_inner_brake_speed_xy = pnh.param("VisionServo/center_lock_inner_brake_speed_xy", 0.040);

    // 13. 中心连续控制
    config.center_continuous_enable = pnh.param("VisionServo/center_continuous_enable", true);
    config.center_continuous_radius_px = pnh.param("VisionServo/center_continuous_radius_px", 40.0);
    config.center_soft_error_px = pnh.param("VisionServo/center_soft_error_px", 20.0);
    config.center_soft_pull_gain = pnh.param("VisionServo/center_soft_pull_gain", 0.28);
    config.center_soft_velocity_xy = pnh.param("VisionServo/center_soft_velocity_xy", 0.010);
    config.center_damping_gain = pnh.param("VisionServo/center_damping_gain", 1.10);
    config.center_damping_max_xy = pnh.param("VisionServo/center_damping_max_xy", 0.018);
    config.center_command_filter_alpha = clampValue(pnh.param("VisionServo/center_command_filter_alpha", 0.40), 0.0, 0.98);

    // 14. 外圈慢速环
    config.outer_slowdown_enable = pnh.param("VisionServo/outer_slowdown_enable", true);
    config.outer_slowdown_inner_px = pnh.param("VisionServo/outer_slowdown_inner_px", 40.0);
    config.outer_slowdown_outer_px = pnh.param("VisionServo/outer_slowdown_outer_px", 90.0);
    config.outer_slowdown_min_velocity_xy = pnh.param("VisionServo/outer_slowdown_min_velocity_xy", 0.010);
    config.outer_slowdown_damping_gain = pnh.param("VisionServo/outer_slowdown_damping_gain", 0.55);
    config.outer_slowdown_damping_max_xy = pnh.param("VisionServo/outer_slowdown_damping_max_xy", 0.010);

    // 15. 雅可比自动标定
    config.calibration_step_xy = pnh.param("VisionServo/calibration_step_xy", 0.04);
    config.calibration_hold_time = pnh.param("VisionServo/calibration_hold_time", 3.0);

    // 16. 相机和传感器安装偏移
    config.camera_offset_x = pnh.param("VisionServo/camera_offset_x", 0.0);
    config.camera_offset_y = pnh.param("VisionServo/camera_offset_y", 0.0);
    config.camera_offset_z = pnh.param("VisionServo/camera_offset_z", 0.0);
    config.laser_offset_x = pnh.param("VisionServo/laser_offset_x", 0.0);
    config.laser_offset_y = pnh.param("VisionServo/laser_offset_y", 0.0);
    config.laser_offset_z = pnh.param("VisionServo/laser_offset_z", 0.0);

    // 17. CSV 日志
    config.log_enable = pnh.param("VisionServo/log_enable", false);
    config.log_path = pnh.param<std::string>("VisionServo/log_path", "/tmp/vision_servo_log.csv");

    return config;
}

// 根据激光与相机的安装偏移和当前高度，计算出激光落点对应的期望像素坐标
std::pair<double, double> computeLaserTargetPixelOffset(
    const VisionServoConfig& config,
    double current_altitude)
{
    const double relative_x = config.laser_offset_x - config.camera_offset_x;//x方向 偏多少
    const double relative_y = config.laser_offset_y - config.camera_offset_y;
    const double relative_z = config.laser_offset_z - config.camera_offset_z;

    // 激光点对应像素
    const double effective_altitude = std::max(
        config.min_effective_altitude,
        current_altitude - relative_z);

    const double target_x =
        config.target_pixel_x +
        (relative_x / effective_altitude) * config.world_to_pixel_scale_x;
    const double target_y =
        config.target_pixel_y +
        (relative_y / effective_altitude) * config.world_to_pixel_scale_y;

    return std::make_pair(target_x, target_y);
}

// 核心解算：将像素误差转换为飞机在 XY 平面的速度/位移指令
std::pair<double, double> computeVisionServoStep(
    const VisionServoConfig& config,
    double error_x_px,
    double error_y_px,
    double current_altitude,
    double current_yaw)
{
    // 初版 不用雅克比 参数选择liner
    if (config.mode != "jacobian")
    {
        return std::make_pair(
            -error_x_px * config.pixel_to_world_x * config.kp_x,
            -error_y_px * config.pixel_to_world_y * config.kp_y);
    }

    // Jacobian 模式
    const double relative_z = config.laser_offset_z - config.camera_offset_z;
    const double effective_altitude = std::max(
        config.min_effective_altitude,
        current_altitude - relative_z);

    // 如果 YAML 填入了实测 Jacobian，则优先使用；否则退化为高度相关的对角近似
    const bool use_calibrated_jacobian =
        std::abs(config.jacobian_jxx) > 1e-9 ||
        std::abs(config.jacobian_jxy) > 1e-9 ||
        std::abs(config.jacobian_jyx) > 1e-9 ||
        std::abs(config.jacobian_jyy) > 1e-9;

    double j00 = config.jacobian_jxx;
    double j01 = config.jacobian_jxy;
    double j10 = config.jacobian_jyx;
    double j11 = config.jacobian_jyy;

    if (!use_calibrated_jacobian)
    {
        j00 = config.jacobian_sign_x * config.world_to_pixel_scale_x / effective_altitude;
        j01 = 0.0;
        j10 = 0.0;
        j11 = config.jacobian_sign_y * config.world_to_pixel_scale_y / effective_altitude;
    }

    // 阻尼最小二乘反解：dp = -(J^T J + λ^2 I)^-1 J^T e
    const double lambda = std::max(0.0, config.jacobian_damping);
    const double a00 = j00 * j00 + j10 * j10 + lambda * lambda;
    const double a01 = j00 * j01 + j10 * j11;
    const double a10 = j01 * j00 + j11 * j10;
    const double a11 = j01 * j01 + j11 * j11 + lambda * lambda;
    const double det = a00 * a11 - a01 * a10;

    if (std::abs(det) < 1e-9) // 矩阵接近不可逆时，输出 0，安全起见
    {
        return std::make_pair(0.0, 0.0);//速度给0
    }
    //逆矩阵
    const double inv00 = a11 / det;
    const double inv01 = -a01 / det;
    const double inv10 = -a10 / det;
    const double inv11 = a00 / det;

    const double jt_error_x = j00 * error_x_px + j10 * error_y_px;
    const double jt_error_y = j01 * error_x_px + j11 * error_y_px;

    // 机体坐标系下的修正量（带上 kp 增益） -k * 矩阵的逆 * 像素误差
    double body_step_x = -config.kp_x * (inv00 * jt_error_x + inv01 * jt_error_y);
    double body_step_y = -config.kp_y * (inv10 * jt_error_x + inv11 * jt_error_y);

    // 使用标定矩阵时，通常认为是机体系下的结果，可直接使用
    if (use_calibrated_jacobian || !config.use_yaw_compensation)
    {
        return std::make_pair(body_step_x, body_step_y);
    }

    // 使用高度近似矩阵时，需要根据偏航角旋转到世界坐标系
    const double cy = std::cos(current_yaw);
    const double sy = std::sin(current_yaw);
    return std::make_pair(
        cy * body_step_x - sy * body_step_y,
        sy * body_step_x + cy * body_step_y);
}

// 视觉丢失之后 在本地悬停
mavros_msgs::PositionTarget makeHoldPositionTarget(
    const geometry_msgs::PoseStamped& pose,
    double yaw)
{

    return makeHoldPositionTargetLocal(pose);
}

// 发雅克比算出来的指令  通过mavros发送
mavros_msgs::PositionTarget makeVelocityTarget(
    const geometry_msgs::PoseStamped& hold_pose,
    double velocity_x,
    double velocity_y,
    double yaw)
{
    return makeVelocityTargetLocal(hold_pose, velocity_x, velocity_y);
}

// 兼容旧接口  有些旧接口不用传yaw 重载函数
mavros_msgs::PositionTarget makeHoldPositionTarget(const geometry_msgs::PoseStamped& pose)
{
    return makeHoldPositionTargetLocal(pose);
}

mavros_msgs::PositionTarget makeVelocityTarget(
    const geometry_msgs::PoseStamped& hold_pose,
    double velocity_x,
    double velocity_y)
{
    return makeVelocityTargetLocal(hold_pose, velocity_x, velocity_y);
}

// 重置视觉伺服控制器的运行时状态，通常在进入新航点前调用
void VisionServoController::resetRuntimeState(
    VisionServoRuntimeState& state,
    geometry_msgs::PoseStamped& target_pose,
    const geometry_msgs::PoseStamped& current_pose,
    bool hold_current_pose) const
{
    if (hold_current_pose)
    {
        target_pose = current_pose;
    }

    state.velocity_servo_active = false;
    state.velocity_servo_target = makeHoldPositionTargetLocal(target_pose);
    state.servo_offset_x = 0.0;
    state.servo_offset_y = 0.0;
    state.last_servo_update_time = ros::Time(0);
    state.servo_filtered_error_x_px = 0.0;
    state.servo_filtered_error_y_px = 0.0;
    state.servo_previous_error_x_px = 0.0;
    state.servo_previous_error_y_px = 0.0;
    state.servo_previous_raw_error_x_px = 0.0;
    state.servo_previous_raw_error_y_px = 0.0;
    state.servo_previous_command_x = 0.0;
    state.servo_previous_command_y = 0.0;
    state.servo_history_valid = false;
    state.vision_stable_since = ros::Time(0);
    state.vision_stable_logged = false;
    state.vision_center_lock_active = false;
    state.vision_center_lock_speed_over_count = 0;
    state.vision_center_lock_error_history_px.clear();
    state.vision_center_lock_speed_history_xy.clear();
}

// 视觉伺服控制器每次更新的核心入口：根据当前像素误差和飞机速度，输出控制指令
void VisionServoController::updateRuntime(
    const VisionServoConfig& config,   //读取yaml配置文件
    bool vision_servo_velocity_control,//位置 还是 速度控制
    const VisionServoStepInput& input,
    VisionServoRuntimeState& state,
    geometry_msgs::PoseStamped& target_pose,
    VisionServoStepOutput& output) const
{
    output = VisionServoStepOutput{};
    output.servo_phase = "hold";

    // 初始化所有参数 确保为默认值
    if (!input.tracking_valid || !config.enable)
    {
        state.velocity_servo_active = false;
        state.velocity_servo_target = makeHoldPositionTargetLocal(target_pose);
        state.servo_history_valid = false;
        state.vision_stable_since = ros::Time(0);
        state.vision_stable_logged = false;
        state.vision_center_lock_active = false;
        state.vision_center_lock_speed_over_count = 0;
        state.vision_center_lock_error_history_px.clear();
        state.vision_center_lock_speed_history_xy.clear();
        return;
    }

    // 1. 计算像素误差和死区判断
    const auto target_pixel = computeLaserTargetPixelOffset(config, input.current_altitude);
    const double error_x_px = input.measured_dx - target_pixel.first;
    const double error_y_px = input.measured_dy - target_pixel.second;
    const double error_norm_px = std::hypot(error_x_px, error_y_px);
    const bool outside_deadband =
        std::abs(error_x_px) > config.deadband_px ||
        std::abs(error_y_px) > config.deadband_px;

    // 仅在死区外且单轴误差超限时，伺服误差才非零（死区内则认为误差可忽略）
    const double servo_error_x_px =
        outside_deadband && std::abs(error_x_px) > config.deadband_px ? error_x_px : 0.0;
    const double servo_error_y_px =
        outside_deadband && std::abs(error_y_px) > config.deadband_px ? error_y_px : 0.0;

    output.error_x_px = error_x_px;
    output.error_y_px = error_y_px;
    output.error_norm_px = error_norm_px;
    output.servo_error_x_px = servo_error_x_px;
    output.servo_error_y_px = servo_error_y_px;

    // 2. 清零所有局部控制变量,飞之前初始化
    double command_x = 0.0;
    double command_y = 0.0;
    double raw_command_x = 0.0;
    double raw_command_y = 0.0;
    double damping_command_x = 0.0;
    double damping_command_y = 0.0;
    double outer_slowdown_log_x = 0.0;
    double outer_slowdown_log_y = 0.0;
    double derivative_error_x_px = 0.0;
    double derivative_error_y_px = 0.0;
    double damped_error_x_px = 0.0;
    double damped_error_y_px = 0.0;
    double error_jump_px = 0.0;
    bool error_jump_rejected = false;
    std::string servo_phase = "hold";


    const bool position_servo_with_velocity_feedback =
        !vision_servo_velocity_control && input.velocity_fresh;
    const bool servo_velocity_feedback_available =
        vision_servo_velocity_control || position_servo_with_velocity_feedback;
    const double hold_release_px = std::max(config.deadband_px + 15.0, config.hold_release_px);
    const double hold_velocity_limit = std::max(0.0, config.hold_velocity_xy);
    const bool can_brake =
        config.hold_brake_enable &&
        servo_velocity_feedback_available &&
        input.velocity_fresh;
    const double stable_speed_limit = std::max(0.0, config.stable_speed_xy);
    const bool still_moving = can_brake && input.actual_speed_xy > stable_speed_limit;
    const double center_lock_release_px = std::max(config.center_lock_release_px, config.deadband_px + 6.0);
    const double center_lock_time = std::max(0.0, config.center_lock_time);
    const bool center_lock_enabled =
        config.center_lock_enable &&
        config.hold_brake_enable &&
        servo_velocity_feedback_available &&
        center_lock_time > 1e-6;

    const double center_lock_exit_speed_limit = std::max(stable_speed_limit, std::max(0.0, config.center_lock_exit_speed_xy));
    const int center_lock_exit_speed_frames = std::max(1, config.center_lock_exit_speed_frames);

    // 当中心锁定不可用或未激活时，清除历史计数
    if (!center_lock_enabled)
    {
        state.vision_center_lock_active = false;
        state.vision_center_lock_speed_over_count = 0;
        state.vision_center_lock_error_history_px.clear();
        state.vision_center_lock_speed_history_xy.clear();
    }

    // 中心锁定激活后，检查是否应该退出（误差超限或连续超速）
    if (state.vision_center_lock_active)
    {
        const bool center_lock_speed_fast =
            input.velocity_fresh && input.actual_speed_xy > center_lock_exit_speed_limit;

        if (error_norm_px > center_lock_release_px)
        {
            state.vision_center_lock_active = false;
            state.vision_center_lock_speed_over_count = 0;
            state.vision_center_lock_error_history_px.clear();
            state.vision_center_lock_speed_history_xy.clear();
        }
        else if (center_lock_speed_fast)
        {
            state.vision_center_lock_speed_over_count++;
            if (state.vision_center_lock_speed_over_count >= center_lock_exit_speed_frames)
            {
                state.vision_center_lock_active = false;
                state.vision_center_lock_speed_over_count = 0;
                state.vision_center_lock_error_history_px.clear();
                state.vision_center_lock_speed_history_xy.clear();
            }
        }
        else
        {
            state.vision_center_lock_speed_over_count = 0;
        }
    }
    else
    {
        state.vision_center_lock_speed_over_count = 0;
        state.vision_center_lock_error_history_px.clear();
        state.vision_center_lock_speed_history_xy.clear();
    }

    // 中心锁定保持：死区外但误差仍在释放范围内，启用缓和刹车/回拉
    const bool center_lock_holding =
        center_lock_enabled && state.vision_center_lock_active && outside_deadband && error_norm_px <= center_lock_release_px;

    // 中心连续控制激活条件：误差在连续控制半径内，且速度反馈可用
    const double center_continuous_radius_px = std::max(config.deadband_px, config.center_continuous_radius_px);
    const bool center_continuous_active =
        config.center_continuous_enable &&
        config.hold_brake_enable &&
        servo_velocity_feedback_available &&
        input.velocity_fresh &&
        center_continuous_radius_px > 1e-6 &&
        error_norm_px <= center_continuous_radius_px;

    // 4. 主控制逻辑决策树
    //状态机 ：track -> approach -> center_continuous_damp -> center_continuous_pull -> center_continuous_hold

    const bool normal_tracking_active =
        outside_deadband && !center_continuous_active && !center_lock_holding;

    if (normal_tracking_active)
    {
        // 追踪
        servo_phase = "track";
        state.vision_stable_since = ros::Time(0);
        state.vision_stable_logged = false;
        const double dt_servo = state.servo_history_valid
            ? std::max(1e-3, (input.now - state.last_servo_update_time).toSec())
            : std::max(1e-3, config.update_period);
        const double alpha = config.error_filter_alpha;
        //像素误差  低通滤波 和 检测并拒绝异常跳变
        if (!state.servo_history_valid)
        {
            state.servo_filtered_error_x_px = servo_error_x_px;
            state.servo_filtered_error_y_px = servo_error_y_px;
            state.servo_previous_error_x_px = servo_error_x_px;
            state.servo_previous_error_y_px = servo_error_y_px;
            state.servo_previous_raw_error_x_px = servo_error_x_px;
            state.servo_previous_raw_error_y_px = servo_error_y_px;
        }
        else
        {
            error_jump_px = std::hypot(
                servo_error_x_px - state.servo_previous_raw_error_x_px,
                servo_error_y_px - state.servo_previous_raw_error_y_px);
            const double max_error_jump = std::max(0.0, config.max_error_jump_px);
            error_jump_rejected = config.reject_error_jump && max_error_jump > 1e-9 && error_jump_px > max_error_jump;

            if (!error_jump_rejected)
            {
                //像素低通滤波
                state.servo_filtered_error_x_px = alpha * state.servo_filtered_error_x_px + (1.0 - alpha) * servo_error_x_px;
                state.servo_filtered_error_y_px = alpha * state.servo_filtered_error_y_px + (1.0 - alpha) * servo_error_y_px;
                state.servo_previous_raw_error_x_px = servo_error_x_px;
                state.servo_previous_raw_error_y_px = servo_error_y_px;
            }
        }

        derivative_error_x_px = (state.servo_filtered_error_x_px - state.servo_previous_error_x_px) / dt_servo;
        derivative_error_y_px = (state.servo_filtered_error_y_px - state.servo_previous_error_y_px) / dt_servo;
        damped_error_x_px = state.servo_filtered_error_x_px + config.kd_x * derivative_error_x_px;
        damped_error_y_px = state.servo_filtered_error_y_px + config.kd_y * derivative_error_y_px;

        const auto servo_command = computeVisionServoStep(config, damped_error_x_px, damped_error_y_px, input.current_altitude, input.current_yaw);
        raw_command_x = servo_command.first;
        raw_command_y = servo_command.second;

        const double command_limit = vision_servo_velocity_control ? config.max_velocity_xy : config.max_step_xy;
        double active_command_limit = command_limit;


        if (servo_velocity_feedback_available && input.velocity_fresh && config.outer_slowdown_enable)
        {
            const double slowdown_inner_px = std::max(config.center_continuous_radius_px, config.outer_slowdown_inner_px);
            const double slowdown_outer_px = std::max(slowdown_inner_px + 1.0, config.outer_slowdown_outer_px);
            if (error_norm_px > slowdown_inner_px && error_norm_px <= slowdown_outer_px)
            {
                const double ring_alpha = clampValue((error_norm_px - slowdown_inner_px) / (slowdown_outer_px - slowdown_inner_px), 0.0, 1.0);
                const double slow_limit = clampValue(config.outer_slowdown_min_velocity_xy, 0.0, command_limit);
                active_command_limit = slow_limit + ring_alpha * (command_limit - slow_limit);
                const double slowdown_damping_limit = std::max(0.0, config.outer_slowdown_damping_max_xy);
                const double slowdown_damping_gain = std::max(0.0, config.outer_slowdown_damping_gain);
                outer_slowdown_log_x = clampValue(
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -slowdown_damping_gain * input.actual_vx),
                    -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, slowdown_damping_limit),
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, slowdown_damping_limit));
                outer_slowdown_log_y = clampValue(
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -slowdown_damping_gain * input.actual_vy),
                    -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, slowdown_damping_limit),
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, slowdown_damping_limit));
            }
        }

        command_x = clampValue(servo_command.first, -active_command_limit, active_command_limit);
        command_y = clampValue(servo_command.second, -active_command_limit, active_command_limit);
        command_x += outer_slowdown_log_x;
        command_y += outer_slowdown_log_y;
        command_x = clampValue(command_x, -active_command_limit, active_command_limit);
        command_y = clampValue(command_y, -active_command_limit, active_command_limit);

        const double command_delta_limit = std::max(0.0, config.max_command_delta_xy);
        if (state.servo_history_valid && command_delta_limit > 1e-9)
        {
            command_x = state.servo_previous_command_x + clampValue(command_x - state.servo_previous_command_x, -command_delta_limit, command_delta_limit);
            command_y = state.servo_previous_command_y + clampValue(command_y - state.servo_previous_command_y, -command_delta_limit, command_delta_limit);
        }

        if (config.hold_brake_enable && servo_velocity_feedback_available && hold_velocity_limit > 1e-9 && error_norm_px <= hold_release_px)
        {
            // PHASE: approach
            // Target is close to the center-continuous area, so slow down and add velocity damping.
            servo_phase = "approach";
            if (input.velocity_fresh)
            {
                const double damping_limit = std::max(0.0, config.velocity_damping_max_xy);
                const double damping_gain = std::max(0.0, config.velocity_damping_gain);
                damping_command_x = clampValue(
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -damping_gain * input.actual_vx),
                    -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit),
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit));
                damping_command_y = clampValue(
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -damping_gain * input.actual_vy),
                    -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit),
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit));
                command_x += damping_command_x;
                command_y += damping_command_y;
            }
            command_x = clampValue(command_x, -hold_velocity_limit, hold_velocity_limit);
            command_y = clampValue(command_y, -hold_velocity_limit, hold_velocity_limit);
        }

        state.servo_previous_error_x_px = state.servo_filtered_error_x_px;
        state.servo_previous_error_y_px = state.servo_filtered_error_y_px;
        state.servo_history_valid = true;
    }
    else if (center_continuous_active)
    {
        //清空状态机
        state.servo_history_valid = false;
        state.vision_center_lock_active = false;
        state.vision_center_lock_speed_over_count = 0;
        state.vision_center_lock_error_history_px.clear();
        state.vision_center_lock_speed_history_xy.clear();

        // 中心区位置 用微小的速度回拉
        state.servo_filtered_error_x_px = error_x_px;
        state.servo_filtered_error_y_px = error_y_px;
        damped_error_x_px = error_x_px;
        damped_error_y_px = error_y_px;

        // 使用雅可比矩阵计算初步的拉力（速度指令）
        const auto center_pull_command = computeVisionServoStep(
            config, error_x_px, error_y_px, input.current_altitude, input.current_yaw);

        // 连续变增益计算：拉力增益随误差减小而降低，但在误差很小时仍保持极小值
        const double soft_error_px = std::max(1.0, config.center_soft_error_px);
        const double soft_pull_gain = clampValue(config.center_soft_pull_gain, 0.0, 1.0);
        const double adaptive_pull_gain =
            soft_pull_gain * error_norm_px / (error_norm_px + soft_error_px);
        const double pull_limit = std::max(0.0, config.center_soft_velocity_xy);
        const double damping_gain = std::max(0.0, config.center_damping_gain);
        const double damping_limit = std::max(0.0, config.center_damping_max_xy);

        // 计算拉力命令并限幅
        const double pull_command_x = clampValue(
            adaptive_pull_gain * center_pull_command.first, -pull_limit, pull_limit);
        const double pull_command_y = clampValue(
            adaptive_pull_gain * center_pull_command.second, -pull_limit, pull_limit);

        // 计算速度阻尼命令（与当前飞机速度反向）
        damping_command_x = clampValue(
            adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -damping_gain * input.actual_vx),
            -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit),
            adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit));
        damping_command_y = clampValue(
            adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -damping_gain * input.actual_vy),
            -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit),
            adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit));

        // 合成最终命令 = 拉力 + 阻尼
        command_x = pull_command_x + damping_command_x;
        command_y = pull_command_y + damping_command_y;
        raw_command_x = command_x;
        raw_command_y = command_y;

        // 中心连续控制指令的总体限幅和低通滤波，使输出更平滑
        const double center_command_limit =
            std::max(pull_limit, adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, damping_limit));
        if (center_command_limit > 1e-9)
        {
            command_x = clampValue(command_x, -center_command_limit, center_command_limit);
            command_y = clampValue(command_y, -center_command_limit, center_command_limit);
        }

        const double center_filter_alpha = config.center_command_filter_alpha;
        if (center_filter_alpha > 1e-6)
        {
            command_x = center_filter_alpha * state.servo_previous_command_x + (1.0 - center_filter_alpha) * command_x;
            command_y = center_filter_alpha * state.servo_previous_command_y + (1.0 - center_filter_alpha) * command_y;
        }

        if (center_command_limit > 1e-9)
        {
            command_x = clampValue(command_x, -center_command_limit, center_command_limit);
            command_y = clampValue(command_y, -center_command_limit, center_command_limit);
        }

        // 根据速度和误差状态更新伺服阶段
        if (input.actual_speed_xy > stable_speed_limit)
        {
            // PHASE: center_continuous_damp
            // Near the center, but the UAV is still moving too fast, so damping/braking dominates.
            servo_phase = "center_continuous_damp";
            state.vision_stable_since = ros::Time(0);
            state.vision_stable_logged = false;
        }
        else if (error_norm_px > config.deadband_px)
        {
            // PHASE: center_continuous_pull
            // Near the center and speed is acceptable, but pixel error still needs a small pull-back.
            servo_phase = "center_continuous_pull";
            state.vision_stable_since = ros::Time(0);
            state.vision_stable_logged = false;
        }
        else
        {
            // PHASE: center_continuous_hold
            // Near the center, inside deadband, and slow enough to start stable-hold timing.
            servo_phase = "center_continuous_hold";
            if (state.vision_stable_since.isZero())
            {
                state.vision_stable_since = input.now;
            }
            output.stable_elapsed = state.vision_stable_since.isZero() ? 0.0 : (input.now - state.vision_stable_since).toSec();
            if (!state.vision_stable_logged && output.stable_elapsed >= std::max(0.0, config.stable_time))
            {
                ROS_INFO("vision_servo: stable target hold %.2fs err=(%.1f, %.1f) speed=%.3f m/s",
                         output.stable_elapsed, error_x_px, error_y_px, input.actual_speed_xy);
                state.vision_stable_logged = true;
            }
        }
    }
    else if (center_lock_holding)
    {
        // 误差已超出死区但仍小于释放阈值，采用缓和刹车或拉力，防止直接跳回全速跟踪
        state.servo_history_valid = false;
        const double lock_velocity_limit = std::max(0.0, config.center_lock_velocity_xy);
        const double lock_pull_gain = clampValue(config.center_lock_pull_gain, 0.0, 1.0);
        const auto lock_pull_command = computeVisionServoStep(config, error_x_px, error_y_px, input.current_altitude, input.current_yaw);
        const double brake_limit = std::max(0.0, config.brake_max_velocity_xy);
        const double brake_gain = std::max(0.0, config.brake_velocity_gain);
        double lock_pull_x = 0.0, lock_pull_y = 0.0;
        double lock_brake_x = 0.0, lock_brake_y = 0.0;

        if (input.velocity_fresh)
        {
            lock_brake_x = clampValue(
                adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -brake_gain * input.actual_vx),
                -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit),
                adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit));
            lock_brake_y = clampValue(
                adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -brake_gain * input.actual_vy),
                -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit),
                adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit));
        }

        if (still_moving) // 速度偏快，优先刹车
        {
            servo_phase = "lock_brake";
            state.vision_stable_since = ros::Time(0);
            state.vision_stable_logged = false;
            command_x = lock_brake_x;
            command_y = lock_brake_y;
        }
        else if (input.velocity_fresh) // 速度已稳，轻微回拉
        {
            servo_phase = "lock_hold";
            state.vision_stable_since = ros::Time(0);
            state.vision_stable_logged = false;
            lock_pull_x = lock_pull_gain * lock_pull_command.first;
            lock_pull_y = lock_pull_gain * lock_pull_command.second;
            command_x = lock_pull_x;
            command_y = lock_pull_y;
        }
        else // 没有速度数据，保持静默
        {
            servo_phase = "lock_no_velocity";
            state.vision_stable_since = ros::Time(0);
            state.vision_stable_logged = false;
        }

        raw_command_x = command_x;
        raw_command_y = command_y;
        const double hold_lock_limit = lock_velocity_limit > 1e-9 ? lock_velocity_limit : adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit);
        const double lock_limit = still_moving ? adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit) : hold_lock_limit;
        command_x = clampValue(command_x, -lock_limit, lock_limit);
        command_y = clampValue(command_y, -lock_limit, lock_limit);
    }
    else
    {
        // 到卡片里面保持稳定的逻辑
        state.servo_history_valid = false;
        const bool center_lock_centered = center_lock_enabled && state.vision_center_lock_active && !outside_deadband;

        if (center_lock_centered)
        {
            // ---------- 中心锁定子状态机（基于短历史窗口的微操决策）----------
            const size_t center_lock_history_limit = static_cast<size_t>(std::max(1, config.center_lock_history_frames));
            const double center_lock_inner_pull_px = std::max(0.0, config.center_lock_inner_pull_px);
            const double center_lock_inner_brake_speed_xy = std::max(0.0, config.center_lock_inner_brake_speed_xy);
            const double center_lock_inner_velocity_limit = std::max(0.0, config.center_lock_inner_velocity_xy);
            const double center_lock_inner_pull_gain = clampValue(config.center_lock_inner_pull_gain, 0.0, 1.0);
            const double brake_limit = std::max(0.0, config.brake_max_velocity_xy);
            const double brake_gain = std::max(0.0, config.brake_velocity_gain);
            double center_lock_pull_x = 0.0, center_lock_pull_y = 0.0;
            double center_lock_brake_x = 0.0, center_lock_brake_y = 0.0;

            // 维护误差模值和速度模值的历史滑动窗口
            state.vision_center_lock_error_history_px.push_back(error_norm_px);
            while (state.vision_center_lock_error_history_px.size() > center_lock_history_limit)
                state.vision_center_lock_error_history_px.pop_front();
            state.vision_center_lock_speed_history_xy.push_back(input.actual_speed_xy);
            while (state.vision_center_lock_speed_history_xy.size() > center_lock_history_limit)
                state.vision_center_lock_speed_history_xy.pop_front();

            const auto historyMean = [](const std::deque<double>& history) -> double {
                if (history.empty()) return 0.0;
                double sum = 0.0;
                for (const double value : history) sum += value;
                return sum / static_cast<double>(history.size());
            };

            const double center_lock_error_mean_px = historyMean(state.vision_center_lock_error_history_px);
            const double center_lock_speed_mean_xy = historyMean(state.vision_center_lock_speed_history_xy);
            const bool center_lock_speed_fast_mean = input.velocity_fresh && center_lock_speed_mean_xy > center_lock_inner_brake_speed_xy;
            const bool center_lock_needs_pull = center_lock_error_mean_px > center_lock_inner_pull_px;

            // 根据平均速度和平均误差做决策
            if (center_lock_speed_fast_mean) // 平均速度快 → 微刹车
            {
                servo_phase = "center_locked_brake";
                state.vision_stable_since = ros::Time(0);
                state.vision_stable_logged = false;
                center_lock_brake_x = clampValue(
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -brake_gain * input.actual_vx),
                    -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit),
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit));
                center_lock_brake_y = clampValue(
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -brake_gain * input.actual_vy),
                    -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit),
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit));
                command_x = center_lock_brake_x;
                command_y = center_lock_brake_y;
                raw_command_x = command_x;
                raw_command_y = command_y;
            }
            else if (center_lock_needs_pull) // 平均误差偏大 → 微拉力
            {
                servo_phase = "center_locked_pull";
                state.vision_stable_since = ros::Time(0);
                state.vision_stable_logged = false;
                const auto center_lock_pull_command = computeVisionServoStep(config, error_x_px, error_y_px, input.current_altitude, input.current_yaw);
                center_lock_pull_x = center_lock_inner_pull_gain * center_lock_pull_command.first;
                center_lock_pull_y = center_lock_inner_pull_gain * center_lock_pull_command.second;
                command_x = clampValue(center_lock_pull_x, -center_lock_inner_velocity_limit, center_lock_inner_velocity_limit);
                command_y = clampValue(center_lock_pull_y, -center_lock_inner_velocity_limit, center_lock_inner_velocity_limit);
                raw_command_x = command_x;
                raw_command_y = command_y;
            }
            else // 静默锁定，不施加额外力
            {
                servo_phase = "center_locked";
                if (state.vision_stable_since.isZero())
                    state.vision_stable_since = input.now;
                output.stable_elapsed = state.vision_stable_since.isZero() ? 0.0 : (input.now - state.vision_stable_since).toSec();
                if (!state.vision_stable_logged && output.stable_elapsed >= std::max(0.0, config.stable_time))
                {
                    ROS_INFO("vision_servo: stable target hold %.2fs err=(%.1f, %.1f) speed=%.3f m/s",
                             output.stable_elapsed, error_x_px, error_y_px, input.actual_speed_xy);
                    state.vision_stable_logged = true;
                }
                raw_command_x = 0.0; raw_command_y = 0.0;
                command_x = 0.0; command_y = 0.0;
            }
        }
        else
        {
            // 死区内但未激活中心锁定，处理刹车/保持/稳定
            if (still_moving)
            {
                servo_phase = center_lock_enabled ? "capture_brake" : "brake";
                state.vision_center_lock_active = false;
                state.vision_center_lock_speed_over_count = 0;
                state.vision_stable_since = ros::Time(0);
                state.vision_stable_logged = false;
                const double brake_limit = std::max(0.0, config.brake_max_velocity_xy);
                const double brake_gain = std::max(0.0, config.brake_velocity_gain);
                command_x = clampValue(
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -brake_gain * input.actual_vx),
                    -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit),
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit));
                command_y = clampValue(
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, -brake_gain * input.actual_vy),
                    -adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit),
                    adaptVelocityFeedbackCommand(config, vision_servo_velocity_control, brake_limit));
                raw_command_x = command_x;
                raw_command_y = command_y;
            }
            else
            {
                if (!input.velocity_fresh && config.hold_brake_enable)
                {
                    servo_phase = "hold_no_velocity";
                    state.vision_center_lock_active = false;
                    state.vision_center_lock_speed_over_count = 0;
                    state.vision_stable_since = ros::Time(0);
                    state.vision_stable_logged = false;
                }
                else
                {
                    if (state.vision_stable_since.isZero())
                        state.vision_stable_since = input.now;
                    output.stable_elapsed = state.vision_stable_since.isZero() ? 0.0 : (input.now - state.vision_stable_since).toSec();

                    // 稳定时间达标后，可进入中心锁定激活状态
                    if (center_lock_enabled && input.velocity_fresh && output.stable_elapsed >= center_lock_time)
                    {
                        state.vision_center_lock_active = true;
                        state.vision_center_lock_speed_over_count = 0;
                        servo_phase = "center_locked";
                    }
                    else
                    {
                        servo_phase = center_lock_enabled && input.velocity_fresh ? "capture_hold" : "stable_hold";
                    }

                    if (!state.vision_stable_logged && output.stable_elapsed >= std::max(0.0, config.stable_time))
                    {
                        ROS_INFO("vision_servo: stable target hold %.2fs err=(%.1f, %.1f) speed=%.3f m/s",
                                 output.stable_elapsed, error_x_px, error_y_px, input.actual_speed_xy);
                        state.vision_stable_logged = true;
                    }
                }
            }
        }
    }

    // 5. 根据控制模式发布指令
    if (vision_servo_velocity_control)
    {
        // 速度模式：构造速度指令
        const double anchor_delta_x = input.pose_for_log.pose.position.x - state.hover_anchor_pose.pose.position.x;
        const double anchor_delta_y = input.pose_for_log.pose.position.y - state.hover_anchor_pose.pose.position.y;
        const double max_offset = std::max(0.0, config.max_total_offset_xy);

        // 锚点保护：如果飞机已经偏离锚点太远，且指令仍要求往外飞，则清零该方向指令
        if ((anchor_delta_x >= max_offset && command_x > 0.0) || (anchor_delta_x <= -max_offset && command_x < 0.0))
            command_x = 0.0;
        if ((anchor_delta_y >= max_offset && command_y > 0.0) || (anchor_delta_y <= -max_offset && command_y < 0.0))
            command_y = 0.0;

        state.velocity_servo_target = makeVelocityTargetLocal(state.hover_anchor_pose, command_x, command_y);
        state.velocity_servo_active = true;
        state.servo_offset_x = anchor_delta_x;
        state.servo_offset_y = anchor_delta_y;
    }
    else if (outside_deadband || std::abs(command_x) > 1e-9 || std::abs(command_y) > 1e-9)
    {
        // 位置模式：将速度指令转化为位置偏移量，累加到锚点上，发送位置修正
        const double next_servo_offset_x = clampValue(state.servo_offset_x + command_x, -config.max_total_offset_xy, config.max_total_offset_xy);
        const double next_servo_offset_y = clampValue(state.servo_offset_y + command_y, -config.max_total_offset_xy, config.max_total_offset_xy);
        command_x = next_servo_offset_x - state.servo_offset_x;
        command_y = next_servo_offset_y - state.servo_offset_y;
        state.servo_offset_x = next_servo_offset_x;
        state.servo_offset_y = next_servo_offset_y;

        state.velocity_servo_active = false;
        state.velocity_servo_target = makeHoldPositionTargetLocal(target_pose);
        target_pose.pose.position.x = state.hover_anchor_pose.pose.position.x + state.servo_offset_x;
        target_pose.pose.position.y = state.hover_anchor_pose.pose.position.y + state.servo_offset_y;
        target_pose.pose.position.z = state.hover_anchor_pose.pose.position.z;
        target_pose.pose.orientation = state.hover_anchor_pose.pose.orientation;
    }
    else
    {
        // 无偏差，保持位置不变
        state.velocity_servo_active = false;
        state.velocity_servo_target = makeHoldPositionTargetLocal(target_pose);
    }

    // 6. 填充输出结构体，用于日志和上层监控
    output.servo_phase = servo_phase;
    output.servo_filtered_error_x_px = state.servo_filtered_error_x_px;
    output.servo_filtered_error_y_px = state.servo_filtered_error_y_px;
    output.derivative_error_x_px = derivative_error_x_px;
    output.derivative_error_y_px = derivative_error_y_px;
    output.damped_error_x_px = damped_error_x_px;
    output.damped_error_y_px = damped_error_y_px;
    output.raw_command_x = raw_command_x;
    output.raw_command_y = raw_command_y;
    output.damping_command_x = damping_command_x;
    output.damping_command_y = damping_command_y;
    output.outer_slowdown_log_x = outer_slowdown_log_x;
    output.outer_slowdown_log_y = outer_slowdown_log_y;
    output.command_x = command_x;
    output.command_y = command_y;
    output.error_jump_px = error_jump_px;
    output.error_jump_rejected = error_jump_rejected;
    output.stable_elapsed = std::max(output.stable_elapsed, 0.0);

    state.last_servo_update_time = input.now;
    state.servo_previous_command_x = command_x;
    state.servo_previous_command_y = command_y;
}

}  // namespace electronic_fly
