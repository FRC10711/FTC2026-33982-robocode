package org.firstinspires.ftc.teamcode;

import android.util.Log;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.ArrayList;
import java.util.List;

/**
 * 2026 赛季主 TeleOp。
 *
 * <p>硬件：四轮麦轮底盘 + goBILDA Pinpoint 里程计 + 双 shooter 电机 + intake，
 * 以及 servo 0 上的炮台舵机（{@code shooter_servo}）。炮台是 360° 位置型舵机、
 * 无拖链线缆，所以不做软件限位：0.0–1.0 线性映射 0°–360°，任意角度都可直接指令。</p>
 *
 * <p>坐标约定（全文一致）：</p>
 * <ul>
 *   <li>场地坐标系：X 沿场地长边，Y 逆时针 90°，航向逆时针为正（Pinpoint 默认）。</li>
 *   <li>{@code drive_field_relative(forward, right, rotate)} 的 forward 是场地 +X 分量，
 *       right 是场地 -Y 分量；rotate 大于 0 表示顺时针（右转），与电机混控一致。</li>
 * </ul>
 */
@TeleOp(name = "Teleop 1145 test", group = "Robot")
public class TeleopMain2 extends OpMode {

    private static final String TAG = "TeleopMain2";

    // ==================== 场地常量 ====================

    /** 场地 12 ft = 144 in，按 6 格划分。 */
    private static final double FIELD_SIZE_INCHES = 144.0;
    private static final int FIELD_ZONE_COUNT = 6;
    private static final double ZONE_SIZE_INCHES = FIELD_SIZE_INCHES / FIELD_ZONE_COUNT; // 24 in

    // ==================== 机器人几何（mm） ====================

    private static final double PINPOINT_X_POT_OFFSET_LEFT_MM = 104.9;
    private static final double PINPOINT_Y_POT_OFFSET_FORWARD_MM = 72.311;

    /** 炮台转轴相对底盘旋转中心的位置：+X 指向车头。 */
    private static final double TURRET_OFFSET_X_MM = -110.737;
    private static final double TURRET_OFFSET_Y_MM = 0.0;

    // ==================== 炮台（servo 0，360° 行程，无软件限位） ====================

    /** 舵机 0.0–1.0 对应的机械行程。 */
    private static final double TURRET_TRAVEL_DEGREES = 360.0;
    /** 舵机位置增大时炮台顺时针转；实际装反就改成 true。 */
    private static final boolean TURRET_SERVO_REVERSED = false;
    /** dpad 点动步长（每循环），50 Hz 下约 100°/s。 */
    private static final double TURRET_JOG_DEGREES_PER_LOOP = 2.0;
    /** 舵机行程时间估计：指令变化后先等这么久再允许开炮。 */
    private static final double TURRET_SETTLE_SECONDS = 0.25;

    // ==================== 驾驶手感（13 kg 重车） ====================

    private static final double JOYSTICK_DEADZONE = 0.05;
    /** 摇杆立方曲线混合系数：0 线性，1 纯三次方。重车低速段需要更细的分辨率。 */
    private static final double INPUT_EXPO = 0.40;
    private static final double MAX_TRANSLATE_POWER = 0.90;
    private static final double MAX_ROTATE_POWER = 0.85;

    /**
     * 轮端功率爬升/下降限幅（每循环）。13 kg 惯性大，功率突变会让麦轮打滑、
     * 并拉低主电池电压触发欠压保护，所以把加速度限制在约 2.5 满量程/秒。
     */
    private static final double POWER_ACCEL_PER_LOOP = 0.05;
    private static final double POWER_DECEL_PER_LOOP = 0.12;

    // ==================== 直线轨迹纠偏（仅纯平移时生效） ====================

    private static final double CROSS_TRACK_KP = 0.0012;   // 横向残差增益 1/mm
    private static final double TRAJECTORY_HEADING_KP = 0.60;
    private static final double TRAJECTORY_HEADING_KD = 0.08;
    private static final double MAX_CORRECTION_POWER = 0.15; // 纠偏权限上限
    private static final double JOYSTICK_DIRECTION_CHANGE_THRESHOLD = 0.15;

    /** 机械跑偏补偿：恒定偏置（正 = 向右修），抵消整车重心造成的固定偏航。 */
    private static final double YAW_TRIM_POWER = 0.0;
    /** 角速度低通系数（0–1，越小越平滑），抑制里程计噪声引起的抖动。 */
    private static final double HEADING_RATE_FILTER = 0.25;
    /** 调试日志间隔（循环数），0 = 关闭。 */
    private static final int DEBUG_LOG_EVERY_LOOPS = 25;

    // ==================== 松杆阻尼制动 ====================

    private static final double BRAKE_VELOCITY_KV = 0.00030; // 1/(mm/s)
    private static final double BRAKE_ROTATE_KD = 0.10;      // 1/(rad/s)
    private static final double MAX_BRAKE_POWER = 0.25;
    private static final double BRAKE_STOP_SPEED_MM_S = 15.0;
    private static final double BRAKE_STOP_RATE_RAD_S = 0.05;

    // ==================== 瞄准 ====================

    private static final double AIM_HEADING_TOLERANCE_DEGREES = 1.0;

    // ==================== 机构（shooter / intake） ====================

    private static final double SHOOTER_POWER = 1.0;
    private static final double INTAKE_POWER = 1.0;
    private static final double INTAKE_HELPER_SHOOTER_POWER = -0.5;
    private static final double FEED_PREP_REVERSE_SECONDS = 0.1; // 起步先反转理球
    private static final double FEED_NEUTRAL_SECONDS = 5.0;      // 空转等 shooter 起转速

    /** 炮台距离(m) → shooter 功率 标定表（分段线性插值）。 */
    private static final double[] SHOOT_DISTANCES_M = {2.00, 2.05, 2.12, 2.25};
    private static final double[] SHOOT_POWERS = {0.80, 0.81, 0.816, 0.82};

    // ==================== 自动路径 ====================

    private static final double PATH_WAYPOINT_THRESHOLD_MM = 300;
    private static final double PATH_FINAL_THRESHOLD_MM = 200;
    private static final double PATH_FINAL_THRESHOLD_DEGREES = 2.0;
    private static final double DRIVE_KP = 1.0 / 500.0;
    private static final double TURN_KP = 1.0 / 2.0;

    // ==================== 场地图 ====================
    // zone 坐标 (x, y) 取 {-2, 0, 2}，对应 6 格划分中每格中心

    /** 得分口（炮台瞄准点）位置。 */
    private final Pose2D hiveRed0Pose = zone_pose(0.5, 0.5, 180);
    private final Pose2D hiveRed1Pose = zone_pose(-0.5, 0.5, 0);
    private final Pose2D hiveBlue0Pose = zone_pose(0.5, -0.5, 180);
    private final Pose2D hiveBlue1Pose = zone_pose(-0.5, -0.5, 0);

    /** 站位（底盘要开到的位置）。 */
    private final DriveTarget scoreTargetRed0 =
            new DriveTarget(zone_pose(2, 0.5, 180), PATH_FINAL_THRESHOLD_MM, PATH_FINAL_THRESHOLD_DEGREES);
    private final DriveTarget scoreTargetRed1 =
            new DriveTarget(zone_pose(-2, 0.5, 0), PATH_FINAL_THRESHOLD_MM, PATH_FINAL_THRESHOLD_DEGREES);
    private final DriveTarget scoreTargetBlue0 =
            new DriveTarget(zone_pose(2, -0.5, 180), PATH_FINAL_THRESHOLD_MM, PATH_FINAL_THRESHOLD_DEGREES);
    private final DriveTarget scoreTargetBlue1 =
            new DriveTarget(zone_pose(-2, -0.5, 0), PATH_FINAL_THRESHOLD_MM, PATH_FINAL_THRESHOLD_DEGREES);

    // ==================== 硬件 ====================

    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;
    private DcMotor leftShooter;
    private DcMotor rightShooter;
    private DcMotor intake;
    private GoBildaPinpointDriver pinpoint;
    private Servo turret_servo;

    // ==================== 运行状态 ====================

    private static final int FL = 0;
    private static final int FR = 1;
    private static final int BL = 2;
    private static final int BR = 3;

    private final double[] wheel_target = new double[4];
    private final double[] wheel_output = new double[4];

    private final ElapsedTime shooter_timer = new ElapsedTime();
    private double shooter_power = 0;
    private boolean intake_requested = false;

    private final ElapsedTime turret_move_timer = new ElapsedTime();
    private double last_turret_command_degrees = 0;
    /** 零位：init 时舵机所在位置即"炮台正朝车头"，所有角度以它为基准。 */
    private double turret_home_position = 0.0;

    private List<DriveTarget> current_path = null;

    // 直线轨迹锁存
    private Pose2D trajectory_origin = null;
    private double trajectory_direction_rad = 0;
    private double trajectory_heading_rad = 0;
    private double last_command_forward = 0;
    private double last_command_right = 0;
    private double heading_rate_filtered = 0;
    private int loop_count = 0;

    // 里程计
    private boolean odometry_ok = true;
    private Pose2D last_pose = new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.RADIANS, 0);

    // ==================== 生命周期 ====================

    @Override
    public void init() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");   // 控制 Hub motor 0
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive"); // 扩展 Hub motor 0
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");     // 控制 Hub motor 1
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");   // 扩展 Hub motor 1
        leftShooter = hardwareMap.get(DcMotor.class, "left_shooter");          // 控制 Hub motor 2
        rightShooter = hardwareMap.get(DcMotor.class, "right_shooter");        // 扩展 Hub motor 2
        intake = hardwareMap.get(DcMotor.class, "intake");                     // 控制 Hub motor 3
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");   // 控制 I2C 1
        turret_servo = hardwareMap.get(Servo.class, "shooter_servo");          // 控制 servo 0

        // 左右两侧电机镜像安装，方向统一由代码设定，Driver Station 上不要再勾反向
        frontLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setPower(0);
        }
        for (DcMotor motor : new DcMotor[]{leftShooter, rightShooter, intake}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0);
        }

        init_odometry();
        reset_drive_output();

        // 记录零位：此刻舵机所在位置即"炮台正朝车头"，开机不主动拨动炮台
        turret_home_position = turret_servo.getPosition();
        turret_move_timer.reset();
        Log.i(TAG, "turret home position = " + turret_home_position);
    }

    @Override
    public void start() {
        shooter_timer.reset();
        shooter_power = 0;
        intake_requested = false;
        clear_trajectory_lock();
        reset_drive_output();
    }

    @Override
    public void loop() {
        Pose2D robot_pose = read_pose();

        // 自动路径：按住对应按键由底盘接管（默认关闭，需要时取消注释）
        // auto_drive_run_with_condition(gamepad1.a, scoreTargetRed0, robot_pose);
        // auto_drive_run_with_condition(gamepad1.b, scoreTargetRed1, robot_pose);
        // auto_drive_run_with_condition(gamepad1.x, scoreTargetBlue0, robot_pose);
        // auto_drive_run_with_condition(gamepad1.y, scoreTargetBlue1, robot_pose);

        // 自动对靶：按住某个键让炮台跟踪得分口（默认关闭，需要时取消注释）
        // shoot_at_target(hiveBlue0Pose, robot_pose);

        if (current_path == null) {
            update_manual_drive(gamepad1, robot_pose);
        }

        // 炮台点动（dpad 左/右）；自动对靶见 shoot_at_target
        update_turret(gamepad1);

        update_intake_and_shooter(gamepad1);
        update_telemetry(robot_pose);
        loop_count++;
    }

    @Override
    public void stop() {
        reset_drive_output();
        set_power_safely(intake, 0);
        set_power_safely(leftShooter, 0);
        set_power_safely(rightShooter, 0);
    }

    /** init 因硬件缺失而中断时，字段可能为 null，停电机时不能直接调。 */
    private static void set_power_safely(DcMotor motor, double power) {
        if (motor != null) {
            motor.setPower(power);
        }
    }

    // ==================== 里程计 ====================

    /**
     * resetPosAndIMU 是异步的：设备复位完成前写入的位姿会被清掉，所以复位后等一小段，
     * 期间在 init 阶段阻塞无副作用。
     */
    private void init_odometry() {
        pinpoint.setOffsets(PINPOINT_X_POT_OFFSET_LEFT_MM, PINPOINT_Y_POT_OFFSET_FORWARD_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
        pause(250);
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
    }

    /** init 阶段阻塞等待（OpMode 本身没有 sleep，那是 LinearOpMode 的）。 */
    private static void pause(long milliseconds) {
        try {
            Thread.sleep(milliseconds);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** 读取位姿；里程计掉线时保留上一帧并把驾驶退回车体系，避免整局停摆。 */
    private Pose2D read_pose() {
        try {
            pinpoint.update();
            last_pose = pinpoint.getPosition();
            odometry_ok = true;
        } catch (RuntimeException e) {
            odometry_ok = false;
        }
        return last_pose;
    }

    // ==================== 驾驶 ====================

    private void update_manual_drive(Gamepad gamepad, Pose2D robot_pose) {
        double forward = apply_input_curve(-gamepad.left_stick_y) * MAX_TRANSLATE_POWER;
        double right = apply_input_curve(gamepad.left_stick_x) * MAX_TRANSLATE_POWER;
        double rotate = apply_input_curve(gamepad.right_stick_x) * MAX_ROTATE_POWER;

        boolean translating = forward != 0 || right != 0;
        boolean rotating = rotate != 0;

        if (!translating && !rotating) {
            clear_trajectory_lock();
            apply_damping_brake(robot_pose);
            return;
        }

        if (rotating || !odometry_ok) {
            // 主动旋转或里程计不可用时不再叠加纠偏
            clear_trajectory_lock();
        } else {
            rotate = compute_trajectory_correction(robot_pose, forward, right);
        }

        if (odometry_ok) {
            drive_field_relative(forward, right, rotate, robot_pose.getHeading(AngleUnit.RADIANS));
        } else {
            drive(forward, right, rotate); // 车体系兜底
        }
    }

    /** 死区重标定 + 三次方曲线，让重车在低速段有可用分辨率。 */
    private static double apply_input_curve(double value) {
        double magnitude = Math.abs(value);
        if (magnitude <= JOYSTICK_DEADZONE) {
            return 0;
        }
        magnitude = (magnitude - JOYSTICK_DEADZONE) / (1.0 - JOYSTICK_DEADZONE);
        magnitude = (1.0 - INPUT_EXPO) * magnitude + INPUT_EXPO * magnitude * magnitude * magnitude;
        return Math.copySign(Math.min(magnitude, 1.0), value);
    }

    /** 把场地坐标系的指令旋转到车体系后下发。 */
    private void drive_field_relative(double forward, double right, double rotate, double heading_radians) {
        double theta = Math.atan2(forward, right);
        double magnitude = Math.hypot(forward, right);
        theta = AngleUnit.normalizeRadians(theta - heading_radians);
        drive(magnitude * Math.sin(theta), magnitude * Math.cos(theta), rotate);
    }

    private void drive(double forward, double right, double rotate) {
        wheel_target[FL] = forward + right + rotate;
        wheel_target[FR] = forward - right - rotate;
        wheel_target[BL] = forward - right + rotate;
        wheel_target[BR] = forward + right - rotate;

        double max = 1.0; // 保证四轮功率保持比例且不越界
        for (double power : wheel_target) {
            max = Math.max(max, Math.abs(power));
        }

        for (int i = 0; i < 4; i++) {
            wheel_output[i] = ramp_towards(wheel_output[i], wheel_target[i] / max);
        }

        frontLeftDrive.setPower(wheel_output[FL]);
        frontRightDrive.setPower(wheel_output[FR]);
        backLeftDrive.setPower(wheel_output[BL]);
        backRightDrive.setPower(wheel_output[BR]);
    }

    private static double ramp_towards(double current, double target) {
        double delta = target - current;
        if (Math.abs(delta) < 1e-6) {
            return target;
        }
        double step;
        if (current * target < 0) {
            step = POWER_DECEL_PER_LOOP;      // 换向先过零，避免瞬间反向冲击
        } else if (Math.abs(target) > Math.abs(current)) {
            step = POWER_ACCEL_PER_LOOP;
        } else {
            step = POWER_DECEL_PER_LOOP;
        }
        return current + Math.copySign(Math.min(Math.abs(delta), step), delta);
    }

    private void reset_drive_output() {
        for (int i = 0; i < 4; i++) {
            wheel_target[i] = 0;
            wheel_output[i] = 0;
        }
        set_power_safely(frontLeftDrive, 0);
        set_power_safely(frontRightDrive, 0);
        set_power_safely(backLeftDrive, 0);
        set_power_safely(backRightDrive, 0);
    }

    // ==================== 直线轨迹纠偏 ====================

    private void clear_trajectory_lock() {
        trajectory_origin = null;
        trajectory_direction_rad = 0;
        trajectory_heading_rad = 0;
        last_command_forward = 0;
        last_command_right = 0;
        heading_rate_filtered = 0;
    }

    /**
     * 纯平移时锁存一条理想直线，用里程计算横向残差并叠加小幅转向修正。
     * 位移在轨迹法线 (-sinα, cosα) 上的投影即横向误差；α 为锁存瞬间的场地运动方向。
     */
    private double compute_trajectory_correction(Pose2D robot_pose, double forward, double right) {
        double heading = robot_pose.getHeading(AngleUnit.RADIANS);

        boolean relock = trajectory_origin == null
                || Math.hypot(forward - last_command_forward, right - last_command_right)
                > JOYSTICK_DIRECTION_CHANGE_THRESHOLD;
        if (relock) {
            trajectory_origin = robot_pose;
            trajectory_direction_rad = field_direction_radians(forward, right, heading);
            trajectory_heading_rad = heading;
        }

        last_command_forward = forward;
        last_command_right = right;

        double dx = robot_pose.getX(DistanceUnit.MM) - trajectory_origin.getX(DistanceUnit.MM);
        double dy = robot_pose.getY(DistanceUnit.MM) - trajectory_origin.getY(DistanceUnit.MM);

        double lateral_error_mm = -dx * Math.sin(trajectory_direction_rad)
                + dy * Math.cos(trajectory_direction_rad);
        double heading_error_rad = AngleUnit.normalizeRadians(heading - trajectory_heading_rad);

        double heading_rate_raw = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        heading_rate_filtered += HEADING_RATE_FILTER * (heading_rate_raw - heading_rate_filtered);

        // 三项同号：左偏 / 左转 / 逆时针角速度都为正，对应顺时针修正
        double correction = YAW_TRIM_POWER
                + CROSS_TRACK_KP * lateral_error_mm
                + TRAJECTORY_HEADING_KP * heading_error_rad
                + TRAJECTORY_HEADING_KD * heading_rate_filtered;

        if (DEBUG_LOG_EVERY_LOOPS > 0 && loop_count % DEBUG_LOG_EVERY_LOOPS == 0) {
            Log.d(TAG, String.format(java.util.Locale.US,
                    "corr hdg=%.1f h0=%.1f lat=%.0fmm spread=%.1fdeg rate=%.2f cmd=(%.2f,%.2f) corr=%.3f",
                    AngleUnit.DEGREES.fromRadians(heading),
                    AngleUnit.DEGREES.fromRadians(trajectory_heading_rad),
                    lateral_error_mm,
                    AngleUnit.DEGREES.fromRadians(heading_error_rad),
                    heading_rate_filtered,
                    forward, right, correction));
        }

        return clamp(correction, MAX_CORRECTION_POWER);
    }

    /** (forward, right) 在场地坐标系中的运动方向角。 */
    private static double field_direction_radians(double forward, double right, double heading) {
        double vx = forward * Math.cos(heading) + right * Math.sin(heading);
        double vy = forward * Math.sin(heading) - right * Math.cos(heading);
        return Math.atan2(vy, vx);
    }

    // ==================== 松杆阻尼制动 ====================

    /**
     * 顺着残余速度单向施加阻尼，速度归零即停。方向由里程计速度反推：
     * 场地速度 (vx, vy) 对应指令 (forward, right) = (-vx, +vy)，再交给场地坐标系驱动。
     */
    private void apply_damping_brake(Pose2D robot_pose) {
        if (!odometry_ok) {
            drive(0, 0, 0);
            return;
        }

        double vx = pinpoint.getVelX(DistanceUnit.MM);
        double vy = pinpoint.getVelY(DistanceUnit.MM);
        double heading_rate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        if (Math.hypot(vx, vy) < BRAKE_STOP_SPEED_MM_S && Math.abs(heading_rate) < BRAKE_STOP_RATE_RAD_S) {
            drive(0, 0, 0); // 残余速度已很小，交给电机 BRAKE 锁住
            return;
        }

        double forward = clamp(-vx * BRAKE_VELOCITY_KV, MAX_BRAKE_POWER);
        double right = clamp(vy * BRAKE_VELOCITY_KV, MAX_BRAKE_POWER);
        double rotate = clamp(heading_rate * BRAKE_ROTATE_KD, MAX_BRAKE_POWER);

        drive_field_relative(forward, right, rotate, robot_pose.getHeading(AngleUnit.RADIANS));
    }

    // ==================== shooter / intake ====================

    private void update_intake_and_shooter(Gamepad gamepad) {
        set_shooter_power(gamepad.right_bumper ? SHOOTER_POWER : 0);
        intake_requested = gamepad.b;
        apply_intake_and_shooter();
    }

    /** 只在 0 → 正 的瞬间重置计时，按住扳机期间分段逻辑不受影响。 */
    private void set_shooter_power(double power) {
        if (power > 0 && shooter_power <= 0) {
            shooter_timer.reset();
        }
        shooter_power = power;
    }

    private void apply_intake_and_shooter() {
        if (shooter_power > 0) {
            double elapsed = shooter_timer.seconds();
            if (elapsed < FEED_PREP_REVERSE_SECONDS) {
                intake.setPower(-INTAKE_POWER);   // 先反转理球
            } else if (elapsed < FEED_NEUTRAL_SECONDS) {
                intake.setPower(0);               // 停，等 shooter 起转速
            } else {
                intake.setPower(INTAKE_POWER);    // 正转供球
            }
            leftShooter.setPower(shooter_power);
            rightShooter.setPower(shooter_power);
        } else if (intake_requested) {
            intake.setPower(INTAKE_POWER);
            leftShooter.setPower(INTAKE_HELPER_SHOOTER_POWER);
            rightShooter.setPower(INTAKE_HELPER_SHOOTER_POWER);
        } else {
            intake.setPower(0);
            leftShooter.setPower(0);
            rightShooter.setPower(0);
        }
    }

    // ==================== 炮台与瞄准 ====================

    /** 由舵机位置换算出炮台相对车头的角度（弧度），基准是 init 时登记的零位。 */
    private double turret_heading_radians() {
        double offset = turret_servo.getPosition() - turret_home_position;
        if (TURRET_SERVO_REVERSED) {
            offset = -offset;
        }
        return AngleUnit.RADIANS.fromDegrees(wrap_degrees_360(offset * TURRET_TRAVEL_DEGREES));
    }

    /** 指令炮台转到相对车头的指定角度。360° 行程只做归一，不做限位。 */
    private void turret_set_heading_radians(double heading_radians) {
        double degrees = wrap_degrees_360(AngleUnit.DEGREES.fromRadians(heading_radians));
        double offset = degrees / TURRET_TRAVEL_DEGREES;
        if (TURRET_SERVO_REVERSED) {
            offset = -offset;
        }
        turret_servo.setPosition(wrap01(turret_home_position + offset));

        if (Math.abs(wrap_degrees_180(degrees - last_turret_command_degrees)) > 1.0) {
            last_turret_command_degrees = degrees; // 指令变化，重新计时
            turret_move_timer.reset();
        }
    }

    /**
     * dpad 左右点动炮台。只在点动时下发指令：
     * 位置型舵机的 PWM 会由 RC 持续保持，无需每循环重发；
     * 万一是连续旋转型舵机，每循环重发反而会让它一直转。
     */
    private void update_turret(Gamepad gamepad) {
        if (gamepad.dpad_right) {
            turret_set_heading_radians(turret_heading_radians()
                    + Math.toRadians(TURRET_JOG_DEGREES_PER_LOOP));
        } else if (gamepad.dpad_left) {
            turret_set_heading_radians(turret_heading_radians()
                    - Math.toRadians(TURRET_JOG_DEGREES_PER_LOOP));
        }
    }

    /**
     * 炮台转轴（发射口）的场地位姿：底盘中心 + 装车偏移按航向旋转，
     * 航向为底盘航向加炮台相对转角（修正了原先 Y 轴漏乘 sin 的问题）。
     */
    private Pose2D turret_pose(Pose2D robot_pose) {
        double heading = robot_pose.getHeading(AngleUnit.RADIANS);
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double x = robot_pose.getX(DistanceUnit.MM) + cos * TURRET_OFFSET_X_MM - sin * TURRET_OFFSET_Y_MM;
        double y = robot_pose.getY(DistanceUnit.MM) + sin * TURRET_OFFSET_X_MM + cos * TURRET_OFFSET_Y_MM;
        return new Pose2D(DistanceUnit.MM, x, y, AngleUnit.RADIANS,
                AngleUnit.normalizeRadians(heading + turret_heading_radians()));
    }

    /**
     * 把炮台对准目标，到位且稳定后按距离给定 shooter 功率。
     * 默认不接入 loop（发射由 right_bumper 手动触发）；需要自动对靶时在 loop 里按键调用。
     */
    @SuppressWarnings("unused")
    private void shoot_at_target(Pose2D target_pose, Pose2D robot_pose) {
        Pose2D turret = turret_pose(robot_pose);
        double dx = target_pose.getX(DistanceUnit.MM) - turret.getX(DistanceUnit.MM);
        double dy = target_pose.getY(DistanceUnit.MM) - turret.getY(DistanceUnit.MM);

        double robot_heading = robot_pose.getHeading(AngleUnit.RADIANS);
        double target_field_heading = Math.atan2(dy, dx);
        turret_set_heading_radians(AngleUnit.normalizeRadians(target_field_heading - robot_heading));

        double turret_field_degrees = AngleUnit.DEGREES.fromRadians(
                AngleUnit.normalizeRadians(robot_heading + turret_heading_radians()));
        double target_field_degrees = AngleUnit.DEGREES.fromRadians(target_field_heading);
        double aimed_error = Math.abs(AngleUnit.normalizeDegrees(turret_field_degrees - target_field_degrees));

        boolean settled = turret_move_timer.seconds() >= TURRET_SETTLE_SECONDS;
        if (settled && aimed_error < AIM_HEADING_TOLERANCE_DEGREES) {
            set_shooter_power(get_shooter_power_from_target_distance(Math.hypot(dx, dy)));
        } else {
            set_shooter_power(0); // 没对准不要一直转
        }
    }

    private static double get_shooter_power_from_target_distance(double distance_mm) {
        double meters = distance_mm / 1000.0;
        int last = SHOOT_DISTANCES_M.length - 1;

        if (meters <= SHOOT_DISTANCES_M[0]) {
            return SHOOT_POWERS[0];
        }
        if (meters >= SHOOT_DISTANCES_M[last]) {
            return SHOOT_POWERS[last];
        }
        for (int i = 0; i < last; i++) {
            if (meters <= SHOOT_DISTANCES_M[i + 1]) {
                double t = (meters - SHOOT_DISTANCES_M[i])
                        / (SHOOT_DISTANCES_M[i + 1] - SHOOT_DISTANCES_M[i]);
                return SHOOT_POWERS[i] + t * (SHOOT_POWERS[i + 1] - SHOOT_POWERS[i]);
            }
        }
        return SHOOT_POWERS[last];
    }

    // ==================== 自动路径 ====================

    private void auto_drive_run_with_condition(boolean condition, DriveTarget target, Pose2D robot_pose) {
        if (condition) {
            if (at_target(target, robot_pose)) {
                current_path = null; // 到位后交还手动控制，否则手动驾驶会被永久屏蔽
                return;
            }
            if (final_target_of(current_path) != target) {
                current_path = auto_drive_build_path(robot_pose, target);
            }
            drive_along_path(current_path, robot_pose);
        } else if (final_target_of(current_path) == target) {
            current_path = null; // 松键立即退出
        }
    }

    private static DriveTarget final_target_of(List<DriveTarget> path) {
        if (path == null || path.isEmpty()) {
            return null;
        }
        return path.get(path.size() - 1);
    }

    private void drive_along_path(List<DriveTarget> path, Pose2D robot_pose) {
        while (!path.isEmpty() && at_target(path.get(0), robot_pose)) {
            path.remove(0);
        }
        if (path.isEmpty()) {
            current_path = null;
            return;
        }
        drive_to_pose(path.get(0).pose, robot_pose);
    }

    private void drive_to_pose(Pose2D target_pose, Pose2D current_pose) {
        double dx = target_pose.getX(DistanceUnit.MM) - current_pose.getX(DistanceUnit.MM);
        double dy = target_pose.getY(DistanceUnit.MM) - current_pose.getY(DistanceUnit.MM);
        double dz = AngleUnit.normalizeRadians(target_pose.getHeading(AngleUnit.RADIANS)
                - current_pose.getHeading(AngleUnit.RADIANS));

        // 场地系位移 (dx, dy) 对应指令 (forward, right) = (dx, -dy)
        drive_field_relative(dx * DRIVE_KP, -dy * DRIVE_KP, -dz * TURN_KP,
                current_pose.getHeading(AngleUnit.RADIANS));
    }

    private List<DriveTarget> auto_drive_build_path(Pose2D current_pose, DriveTarget target) {
        List<DriveTarget> path = new ArrayList<>();
        if (target == null || target.pose == null) {
            telemetry.addLine("AutoDrive: target is null");
            return path;
        }

        double half_field = FIELD_SIZE_INCHES / 2.0;
        if (Math.abs(target.pose.getX(DistanceUnit.INCH)) > half_field
                || Math.abs(target.pose.getY(DistanceUnit.INCH)) > half_field) {
            telemetry.addData("AutoDrive", "target outside field: %.1f, %.1f in",
                    target.pose.getX(DistanceUnit.INCH), target.pose.getY(DistanceUnit.INCH));
        }

        Zone start = field_zone(current_pose);
        Zone goal = field_zone(target.pose);
        double heading_degrees = target.pose.getHeading(AngleUnit.DEGREES);

        for (Zone waypoint : plan_route(start, goal)) {
            path.add(new DriveTarget(zone_pose(waypoint.x, waypoint.y, heading_degrees),
                    PATH_WAYPOINT_THRESHOLD_MM));
        }
        path.add(target);
        return path;
    }

    /**
     * 生成拐点序列：每段只沿单一坐标轴走，并绕开场地中央区域。
     * 返回的 Zone 不含起点，不含终点（终点由调用方追加）。
     */
    private static List<Zone> plan_route(Zone start, Zone goal) {
        List<Zone> route = new ArrayList<>();

        if (start.x == goal.x && start.y == goal.y) {
            return route;
        }
        if (start.x == goal.x || start.y == goal.y) {
            return leg_crosses_center(start, goal) ? side_detour(start, goal) : route;
        }

        // 行列都不同：走 L 形，优先选不落在中央区域的拐点
        Zone corner_a = new Zone(start.x, goal.y);
        Zone corner_b = new Zone(goal.x, start.y);
        Zone corner = is_center(corner_a) ? corner_b : corner_a;

        if (leg_crosses_center(start, corner) || leg_crosses_center(corner, goal)) {
            return side_detour(start, goal);
        }
        route.add(corner);
        return route;
    }

    /** 直线被中央区域挡住时，从侧翼通道绕行。 */
    private static List<Zone> side_detour(Zone start, Zone goal) {
        List<Zone> route = new ArrayList<>();
        int side = start.x != 0 ? start.x : (goal.x != 0 ? goal.x : 2);

        if (start.x == goal.x) {
            route.add(new Zone(side, start.y));
            route.add(new Zone(side, goal.y));
        } else if (start.y == goal.y) {
            route.add(new Zone(start.x, side));
            route.add(new Zone(goal.x, side));
        } else {
            route.add(new Zone(start.x, goal.y));
        }
        return route;
    }

    private static boolean leg_crosses_center(Zone from, Zone to) {
        if (is_center(from) || is_center(to)) {
            return true;
        }
        if (from.x == to.x) {
            return from.x == 0 && from.y * to.y < 0;
        }
        if (from.y == to.y) {
            return from.y == 0 && from.x * to.x < 0;
        }
        return true; // 非正交段
    }

    private static boolean is_center(Zone zone) {
        return zone.x == 0 && zone.y == 0;
    }

    // ==================== 数据类与工具 ====================

    private static final class DriveTarget {
        final Pose2D pose;
        final double position_threshold_mm;
        final double angular_threshold_degrees;

        DriveTarget(Pose2D pose, double position_threshold_mm, double angular_threshold_degrees) {
            this.pose = pose;
            this.position_threshold_mm = position_threshold_mm;
            this.angular_threshold_degrees = angular_threshold_degrees;
        }

        DriveTarget(Pose2D pose, double position_threshold_mm) {
            this(pose, position_threshold_mm, Double.POSITIVE_INFINITY);
        }
    }

    /**
     * 场地分区编号（6 格划分，中心点为 0 / ±2）：
     * <pre>
     *   y=+2 : (-2,+2) (0,+2) (+2,+2)
     *   y= 0 : (-2,  0) (0,  0) (+2,  0)
     *   y=-2 : (-2,-2) (0,-2) (+2,-2)
     *              x=-2   x=0    x=+2
     * </pre>
     */
    private static final class Zone {
        final int x;
        final int y;

        Zone(int x, int y) {
            this.x = x;
            this.y = y;
        }
    }

    private static Pose2D zone_pose(double x, double y, double heading_degrees) {
        return new Pose2D(DistanceUnit.INCH, x * ZONE_SIZE_INCHES, y * ZONE_SIZE_INCHES,
                AngleUnit.DEGREES, heading_degrees);
    }

    private static Zone field_zone(Pose2D pose) {
        return new Zone(quantize_zone(pose.getX(DistanceUnit.INCH)),
                quantize_zone(pose.getY(DistanceUnit.INCH)));
    }

    /** 以 0 / ±2 三个区域中心划分，边界在 ±1 倍格宽处。 */
    private static int quantize_zone(double inches) {
        double zones = inches / ZONE_SIZE_INCHES;
        if (zones < -1) {
            return -2;
        }
        return zones > 1 ? 2 : 0;
    }

    private static boolean at_target(DriveTarget target, Pose2D robot_pose) {
        if (target == null || target.pose == null) {
            return true;
        }
        double dx = Math.abs(target.pose.getX(DistanceUnit.MM) - robot_pose.getX(DistanceUnit.MM));
        double dy = Math.abs(target.pose.getY(DistanceUnit.MM) - robot_pose.getY(DistanceUnit.MM));
        double dz = Math.abs(AngleUnit.normalizeDegrees(
                target.pose.getHeading(AngleUnit.DEGREES) - robot_pose.getHeading(AngleUnit.DEGREES)));
        return dx < target.position_threshold_mm
                && dy < target.position_threshold_mm
                && dz < target.angular_threshold_degrees;
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }

    /** 归一化到 [0, 1)。 */
    private static double wrap01(double value) {
        double wrapped = value % 1.0;
        return wrapped < 0 ? wrapped + 1.0 : wrapped;
    }

    /** 归一化到 [0, 360)。 */
    private static double wrap_degrees_360(double degrees) {
        double wrapped = degrees % 360.0;
        return wrapped < 0 ? wrapped + 360.0 : wrapped;
    }

    /** 归一化到 (-180, 180]。 */
    private static double wrap_degrees_180(double degrees) {
        double wrapped = wrap_degrees_360(degrees);
        return wrapped > 180.0 ? wrapped - 360.0 : wrapped;
    }

    // ==================== Telemetry ====================

    private void update_telemetry(Pose2D robot_pose) {
        telemetry.addData("pose", "x=%.1f in  y=%.1f in  hdg=%.1f deg",
                robot_pose.getX(DistanceUnit.INCH),
                robot_pose.getY(DistanceUnit.INCH),
                robot_pose.getHeading(AngleUnit.DEGREES));

        if (odometry_ok) {
            double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.MM), pinpoint.getVelY(DistanceUnit.MM));
            double heading_rate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            telemetry.addData("speed", "%.0f mm/s  turn=%.2f rad/s", speed, heading_rate);
            telemetry.addData("drive", current_path != null ? "AUTO_PATH" : "MANUAL");
        } else {
            telemetry.addData("odometry", "LOST - robot relative driving");
        }

        telemetry.addData("turret", "%.0f deg  servo=%.3f",
                wrap_degrees_360(AngleUnit.DEGREES.fromRadians(turret_heading_radians())),
                turret_servo.getPosition());
        telemetry.addData("shooter", "power=%.2f  intake=%.2f  t=%.1fs",
                shooter_power, intake.getPower(), shooter_timer.seconds());
    }
}
