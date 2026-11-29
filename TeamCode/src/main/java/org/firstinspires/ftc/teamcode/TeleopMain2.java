package org.firstinspires.ftc.teamcode;

import android.util.Log;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 2026 赛季主 TeleOp。
 *
 * <p>硬件：四轮麦轮底盘 + goBILDA Pinpoint 里程计 + 双 shooter + intake + servo 0 上的 360° 炮台。</p>
 *
 * <p><b>驾驶模型：无头（field-centric）模式。</b>左摇杆给定的是场地平面上的平移方向，
 * 与底盘朝向无关；底盘朝向由右摇杆单独控制。为了让操作手"平移时车不自己歪"，
 * 平移期间启用航向锁定 PD 环（见 {@link #computeHeadingCorrection}）：
 * 锁定开始平移那一刻的航向，只用旋转量把偏差拉回来。
 * 这正是各队处理麦轮打滑偏航的通行做法——麦轮的对角矢量永远抵消不干净
 * （重心偏移、泡沫地板、滚子差异），只能靠闭环把偏航摁住。</p>
 *
 * <p><b>坐标约定（全文一致）：</b></p>
 * <ul>
 *   <li>场地坐标系 X 沿场地长边、Y 逆时针 90°，航向逆时针为正（Pinpoint 默认）。</li>
 *   <li>{@code driveFieldRelative(forward, right, rotate)}：forward 取场地 +X 分量，
 *       right 取场地 -Y 分量；rotate &gt; 0 为顺时针（右转），与电机混控一致。</li>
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
    /** 舵机到位时间估计：指令变化后先等这么久再允许开炮。 */
    private static final double TURRET_SETTLE_SECONDS = 0.25;

    // ==================== 驾驶手感（13 kg 重车） ====================

    private static final double JOYSTICK_DEADZONE = 0.05;
    /** 摇杆立方曲线混合系数：0 线性，1 纯三次方。重车低速段需要更细的分辨率。 */
    private static final double INPUT_EXPO = 0.40;
    private static final double MAX_TRANSLATE_POWER = 0.90;
    private static final double MAX_ROTATE_POWER = 0.85;

    /**
     * 轮端功率爬升/下降限幅（每循环）。13 kg 惯性大，功率突变会让麦轮打滑、
     * 拉低电池电压；实测急加速时电池从 13.0 V 掉到 9.1 V，必须限加速度。
     */
    private static final double POWER_ACCEL_PER_LOOP = 0.05;
    private static final double POWER_DECEL_PER_LOOP = 0.12;

    // ==================== 航向锁定（无头模式的核心） ====================

    /** 航向误差增益：10° 偏差约给出 0.21 的旋转量。 */
    private static final double HEADING_KP = 1.20;
    /** 角速度阻尼，抑制来回摆。 */
    private static final double HEADING_KD = 0.10;
    /** 角速度低通系数（0–1，越小越平滑）。 */
    private static final double HEADING_RATE_FILTER = 0.35;
    /** 航向修正的最大权限；13 kg 车实测 0.15 会长期顶到上限，放到 0.35。 */
    private static final double MAX_HEADING_CORRECTION = 0.35;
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

    /**
     * shooter 基准功率（供球起始值）。
     * <p>实测：满功率/近满功率连射 4 发时，第 1 发高约 10 cm、第 2–3 发正常、第 4 发低约 3 cm，
     * 说明工作点已经压在命中窗口上沿，且连射过程中飞轮被逐颗球带慢。</p>
     */
    private static final double SHOOTER_POWER = 0.92;
    private static final double INTAKE_POWER = 1.0;
    private static final double INTAKE_HELPER_SHOOTER_POWER = -0.5;

    // ==================== 电源分配与续航（双 shooter 带配重飞轮） ====================
    // 双 6000 转电机带配重飞轮，起转浪涌大、电池会被拉到 9 V 附近，所以：
    //   1) 软启动限流，避免 0→1 的电流尖峰；
    //   2) 用编码器实测转速判断"到速"，替掉原来固定 5 s 的空转（这是最大的浪费）；
    //   3) 按电池电压动态补偿指令，掉压时把转速顶回去，保证弹道一致；
    //   4) 电压过低时按比例限制驱动功率，把电留给机构、也避免欠压保护。

    /** 电池标称电压：高于它不做补偿。 */
    private static final double NOMINAL_BATTERY_VOLTAGE = 12.6;
    /** 低于此电压开始给驱动降功率。 */
    private static final double BROWNOUT_VOLTAGE = 9.8;
    /** 临界电压：驱动功率压到最低比例。 */
    private static final double CRITICAL_VOLTAGE = 8.8;
    /** 欠压时驱动功率保留的比例。 */
    private static final double LOW_VOLTAGE_DRIVE_SCALE = 0.55;

    /** shooter 软启动步长（每循环），约 1 s 到满功率，压住浪涌电流。 */
    private static final double SHOOTER_SOFT_START_STEP = 0.03;
    /** 判稳：连续 N 个循环转速变化小于容差即认为到速。 */
    private static final int SHOOTER_STABLE_LOOPS_REQUIRED = 5;
    private static final double SHOOTER_STABLE_TOLERANCE = 0.02;
    /** 到速后到开始供球的机械延迟。 */
    private static final double SHOOTER_READY_TO_FEED_SECONDS = 0.15;
    /** 起转初段反转理球的时间。 */
    private static final double SHOOTER_CLEAR_JAM_SECONDS = 0.12;
    /** 硬超时：无论判据如何，超过这个时间都必须能发射。 */
    private static final double SHOOTER_MAX_SPINUP_SECONDS = 5.0;

    /**
     * shooter 是否接了编码器。没接时用<b>电流跌落</b>判到速：
     * 飞轮加速阶段电流大，接近稳态后电流明显回落，这是比"电压回落"直接得多的信号
     * （实测电压在起转 3 s 内一直趴在 -1.6 V，根本等不到回升）。
     */
    private static final boolean SHOOTER_ENCODER_AVAILABLE = false;
    /** 拿不到电流反馈时退回的时间模型。 */
    private static final double SHOOTER_SPINUP_SECONDS = 3.5;
    /** 起转后至少转这么久才判稳态，避免开头电流本来就低导致误判。 */
    private static final double SHOOTER_MIN_SPINUP_SECONDS = 0.8;
    /** 电流从峰值跌到该比例以下，视为飞轮加速完成。 */
    private static final double SHOOTER_CURRENT_DROP_RATIO = 0.45;
    /** 峰值电流低于该值说明该 hub 不报电流，判据自动退回时间模型。 */
    private static final double SHOOTER_PEAK_CURRENT_MIN_AMPS = 2.0;

    /**
     * 静置电压低通系数。电压补偿必须用"shooter 不转时"的电压：
     * 瞬时压降是 shooter 自己造成的，拿它补偿会把功率越推越高（实测把 0.80 推到了 0.95–1.00）。
     */
    private static final double REST_VOLTAGE_FILTER = 0.02;
    /** 供球期间功率爬升（每秒）：抵消连射时飞轮被逐颗球带慢造成的逐发变矮。 */
    private static final double FEED_POWER_RAMP_PER_SECOND = 0.020;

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
    private final Pose2D hiveRed0Pose = zonePose(0.5, 0.5, 180);
    private final Pose2D hiveRed1Pose = zonePose(-0.5, 0.5, 0);
    private final Pose2D hiveBlue0Pose = zonePose(0.5, -0.5, 180);
    private final Pose2D hiveBlue1Pose = zonePose(-0.5, -0.5, 0);

    /** 站位（底盘要开到的位置）。 */
    private final DriveTarget scoreTargetRed0 =
            new DriveTarget(zonePose(2, 0.5, 180), PATH_FINAL_THRESHOLD_MM, PATH_FINAL_THRESHOLD_DEGREES);
    private final DriveTarget scoreTargetRed1 =
            new DriveTarget(zonePose(-2, 0.5, 0), PATH_FINAL_THRESHOLD_MM, PATH_FINAL_THRESHOLD_DEGREES);
    private final DriveTarget scoreTargetBlue0 =
            new DriveTarget(zonePose(2, -0.5, 180), PATH_FINAL_THRESHOLD_MM, PATH_FINAL_THRESHOLD_DEGREES);
    private final DriveTarget scoreTargetBlue1 =
            new DriveTarget(zonePose(-2, -0.5, 0), PATH_FINAL_THRESHOLD_MM, PATH_FINAL_THRESHOLD_DEGREES);

    // ==================== 硬件 ====================

    private DcMotor frontLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backLeftDrive;
    private DcMotor backRightDrive;
    private DcMotor leftShooter;
    private DcMotor rightShooter;
    private DcMotor intake;
    private GoBildaPinpointDriver pinpoint;
    private Servo turretServo;

    // ==================== 运行状态 ====================

    private static final int FL = 0;
    private static final int FR = 1;
    private static final int BL = 2;
    private static final int BR = 3;

    private final double[] wheelTarget = new double[4];
    private final double[] wheelOutput = new double[4];

    private final ElapsedTime shooterTimer = new ElapsedTime();
    private final ElapsedTime jamTimer = new ElapsedTime();
    private VoltageSensor battery;
    private ShooterState shooterState = ShooterState.IDLE;
    private double shooterPower = 0;
    private boolean intakeRequested = false;
    /** 自动对靶时置位：视为扣下扳机，并把按距离算出的功率作为基准。 */
    private boolean autoFire = false;
    private double autoFirePower = -1;

    // shooter 转速：编码器位置差分得到 ticks/s，用于判断是否到速
    private int lastShooterTicks = 0;
    private double lastShooterTickTime = 0;
    private double shooterVelocity = 0;
    private double shooterVelocityPrev = 0;
    private int shooterStableLoops = 0;
    /** 起转瞬间的电池电压基准，用于判断电压是否已从跌落中回升。 */
    private double spinUpVoltageBase = NOMINAL_BATTERY_VOLTAGE;
    /** 静置电压（shooter 不转时测得），用于电压补偿。 */
    private double restVoltage = NOMINAL_BATTERY_VOLTAGE;
    /** shooter 电流反馈（无编码器时用它判断飞轮是否加速完成）。 */
    private DcMotorEx leftShooterEx;
    private double shooterCurrent = 0;
    private double shooterCurrentPeak = 0;

    private final ElapsedTime turretMoveTimer = new ElapsedTime();
    private double lastTurretCommandDegrees = 0;
    /** 零位：init 时舵机所在位置即"炮台正朝车头"，所有角度以它为基准。 */
    private double turretHomePosition = 0.0;

    // 航向锁定
    private boolean headingHoldActive = false;
    private double headingHoldRad = 0;
    private double headingRateFiltered = 0;
    private int loopCount = 0;

    private List<DriveTarget> currentPath = null;

    // 里程计
    private boolean odometryOk = true;
    private Pose2D lastPose = new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.RADIANS, 0);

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
        turretServo = hardwareMap.get(Servo.class, "shooter_servo");           // 控制 servo 0
        battery = firstVoltageSensor();
        leftShooterEx = leftShooter instanceof DcMotorEx ? (DcMotorEx) leftShooter : null;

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

        initOdometry();
        resetDriveOutput();

        // 记录零位：此刻舵机所在位置即"炮台正朝车头"，开机不主动拨动炮台
        turretHomePosition = turretServo.getPosition();
        turretMoveTimer.reset();
        Log.i(TAG, "turret home position = " + turretHomePosition);
    }

    @Override
    public void start() {
        shooterTimer.reset();
        shooterPower = 0;
        intakeRequested = false;
        resetHeadingHold();
        resetDriveOutput();
    }

    @Override
    public void loop() {
        Pose2D robotPose = readPose();

        // 自动路径：按住对应按键由底盘接管（默认关闭，需要时取消注释）
        // autoDriveRunWithCondition(gamepad1.a, scoreTargetRed0, robotPose);
        // autoDriveRunWithCondition(gamepad1.b, scoreTargetRed1, robotPose);
        // autoDriveRunWithCondition(gamepad1.x, scoreTargetBlue0, robotPose);
        // autoDriveRunWithCondition(gamepad1.y, scoreTargetBlue1, robotPose);

        // 自动对靶：按住某个键让炮台跟踪得分口（默认关闭，需要时取消注释）
        // shootAtTarget(hiveBlue0Pose, robotPose);

        if (currentPath == null) {
            updateManualDrive(gamepad1, robotPose);
        }

        updateTurret(gamepad1);
        updateIntakeAndShooter(gamepad1);
        updateTelemetry(robotPose);
        loopCount++;
    }

    @Override
    public void stop() {
        resetDriveOutput();
        setPowerSafely(intake, 0);
        setPowerSafely(leftShooter, 0);
        setPowerSafely(rightShooter, 0);
    }

    // ==================== 里程计 ====================

    /**
     * resetPosAndIMU 是异步的：设备复位完成前写入的位姿会被清掉。
     * Pinpoint 的 IMU 零偏标定要求机器人静止约 0.25 s，这里正好等这段时间。
     */
    private void initOdometry() {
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
    private Pose2D readPose() {
        try {
            pinpoint.update();
            lastPose = pinpoint.getPosition();
            odometryOk = true;
        } catch (RuntimeException e) {
            odometryOk = false;
        }
        return lastPose;
    }

    // ==================== 驾驶 ====================

    private void updateManualDrive(Gamepad gamepad, Pose2D robotPose) {
        // 欠压时按比例给驱动让电，优先保证机构与操纵性
        double powerScale = drivePowerScale();
        double forward = applyInputCurve(-gamepad.left_stick_y) * MAX_TRANSLATE_POWER * powerScale;
        double right = applyInputCurve(gamepad.left_stick_x) * MAX_TRANSLATE_POWER * powerScale;
        double rotateInput = applyInputCurve(gamepad.right_stick_x) * MAX_ROTATE_POWER * powerScale;

        boolean translating = forward != 0 || right != 0;
        boolean rotating = rotateInput != 0;

        if (!translating && !rotating) {
            resetHeadingHold(); // 松杆结束一次平移，下次平移重新锁定航向
            applyDampingBrake(robotPose);
            return;
        }

        double rotate = rotateInput;
        if (rotating) {
            resetHeadingHold(); // 手动旋转优先，不叠加航向保持
        } else if (odometryOk) {
            rotate = computeHeadingCorrection(robotPose);
        }

        if (odometryOk) {
            driveFieldRelative(forward, right, rotate, robotPose.getHeading(AngleUnit.RADIANS));
        } else {
            drive(forward, right, rotate); // 车体系兜底
        }
    }

    /** 死区重标定 + 三次方曲线，让重车在低速段有可用分辨率。 */
    private static double applyInputCurve(double value) {
        double magnitude = Math.abs(value);
        if (magnitude <= JOYSTICK_DEADZONE) {
            return 0;
        }
        magnitude = (magnitude - JOYSTICK_DEADZONE) / (1.0 - JOYSTICK_DEADZONE);
        magnitude = (1.0 - INPUT_EXPO) * magnitude + INPUT_EXPO * magnitude * magnitude * magnitude;
        return Math.copySign(Math.min(magnitude, 1.0), value);
    }

    /** 把场地坐标系的指令旋转到车体系后下发。 */
    private void driveFieldRelative(double forward, double right, double rotate, double headingRadians) {
        double theta = Math.atan2(forward, right);
        double magnitude = Math.hypot(forward, right);
        theta = AngleUnit.normalizeRadians(theta - headingRadians);
        drive(magnitude * Math.sin(theta), magnitude * Math.cos(theta), rotate);
    }

    /**
     * 麦轮混控：FL=正面+右+旋，FR=正面-右-旋，BL=正面-右+旋，BR=正面+右-旋。
     * 功率按最大轮归一化，保持三角形比例——归一化不会把修正量吃掉。
     */
    private void drive(double forward, double right, double rotate) {
        wheelTarget[FL] = forward + right + rotate;
        wheelTarget[FR] = forward - right - rotate;
        wheelTarget[BL] = forward - right + rotate;
        wheelTarget[BR] = forward + right - rotate;

        double max = 1.0;
        for (double power : wheelTarget) {
            max = Math.max(max, Math.abs(power));
        }

        for (int i = 0; i < 4; i++) {
            wheelOutput[i] = rampTowards(wheelOutput[i], wheelTarget[i] / max);
        }

        setPowerSafely(frontLeftDrive, wheelOutput[FL]);
        setPowerSafely(frontRightDrive, wheelOutput[FR]);
        setPowerSafely(backLeftDrive, wheelOutput[BL]);
        setPowerSafely(backRightDrive, wheelOutput[BR]);
    }

    private static double rampTowards(double current, double target) {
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

    private void resetDriveOutput() {
        for (int i = 0; i < 4; i++) {
            wheelTarget[i] = 0;
            wheelOutput[i] = 0;
        }
        setPowerSafely(frontLeftDrive, 0);
        setPowerSafely(frontRightDrive, 0);
        setPowerSafely(backLeftDrive, 0);
        setPowerSafely(backRightDrive, 0);
    }

    /** init 因硬件缺失而中断时，字段可能为 null，停电机时不能直接调。 */
    private static void setPowerSafely(DcMotor motor, double power) {
        if (motor != null) {
            motor.setPower(power);
        }
    }

    // ==================== 电源分配 ====================

    /** 控制 Hub 内置的电池电压传感器。 */
    private VoltageSensor firstVoltageSensor() {
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            return sensor;
        }
        return null;
    }

    private double batteryVoltage() {
        return battery != null ? battery.getVoltage() : NOMINAL_BATTERY_VOLTAGE;
    }

    /**
     * 驱动功率比例：电压正常时为 1；掉到 9.8 V 以下按线性往 0.55 收，
     * 避免大电流把电池拉到欠压保护，也把电优先留给 shooter。
     */
    private double drivePowerScale() {
        double voltage = batteryVoltage();
        if (voltage >= BROWNOUT_VOLTAGE) {
            return 1.0;
        }
        if (voltage <= CRITICAL_VOLTAGE) {
            return LOW_VOLTAGE_DRIVE_SCALE;
        }
        double t = (voltage - CRITICAL_VOLTAGE) / (BROWNOUT_VOLTAGE - CRITICAL_VOLTAGE);
        return LOW_VOLTAGE_DRIVE_SCALE + (1.0 - LOW_VOLTAGE_DRIVE_SCALE) * t;
    }

    // ==================== 航向锁定（无头模式） ====================

    private void resetHeadingHold() {
        headingHoldActive = false;
        headingRateFiltered = 0;
    }

    /**
     * 平移期间的航向保持：第一次进入平移时锁存当前航向，之后只输出旋转量把偏差拉回。
     * 偏差为正（逆时针偏了）时给顺时针（正 rotate），配合角速度阻尼抑制摆动。
     */
    private double computeHeadingCorrection(Pose2D robotPose) {
        double heading = robotPose.getHeading(AngleUnit.RADIANS);

        if (!headingHoldActive) {
            headingHoldRad = heading;
            headingHoldActive = true;
            headingRateFiltered = 0;
        }

        double errorRad = AngleUnit.normalizeRadians(heading - headingHoldRad);
        double rateRaw = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        headingRateFiltered += HEADING_RATE_FILTER * (rateRaw - headingRateFiltered);

        double correction = HEADING_KP * errorRad + HEADING_KD * headingRateFiltered;

        if (DEBUG_LOG_EVERY_LOOPS > 0 && loopCount % DEBUG_LOG_EVERY_LOOPS == 0) {
            Log.d(TAG, String.format(Locale.US,
                    "hold hdg=%.1f target=%.1f err=%.2fdeg rate=%.2f corr=%.3f (raw %.3f)",
                    AngleUnit.DEGREES.fromRadians(heading),
                    AngleUnit.DEGREES.fromRadians(headingHoldRad),
                    AngleUnit.DEGREES.fromRadians(errorRad),
                    headingRateFiltered,
                    clamp(correction, MAX_HEADING_CORRECTION),
                    correction));
        }

        return clamp(correction, MAX_HEADING_CORRECTION);
    }

    // ==================== 松杆阻尼制动 ====================

    /**
     * 顺着残余速度单向施加阻尼，速度归零即停。方向由里程计速度反推：
     * 场地速度 (vx, vy) 对应指令 (forward, right) = (-vx, +vy)，再交给场地坐标系驱动。
     */
    private void applyDampingBrake(Pose2D robotPose) {
        if (!odometryOk) {
            drive(0, 0, 0);
            return;
        }

        double vx = pinpoint.getVelX(DistanceUnit.MM);
        double vy = pinpoint.getVelY(DistanceUnit.MM);
        double headingRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        if (Math.hypot(vx, vy) < BRAKE_STOP_SPEED_MM_S && Math.abs(headingRate) < BRAKE_STOP_RATE_RAD_S) {
            drive(0, 0, 0); // 残余速度已很小，交给电机 BRAKE 锁住
            return;
        }

        double forward = clamp(-vx * BRAKE_VELOCITY_KV, MAX_BRAKE_POWER);
        double right = clamp(vy * BRAKE_VELOCITY_KV, MAX_BRAKE_POWER);
        double rotate = clamp(headingRate * BRAKE_ROTATE_KD, MAX_BRAKE_POWER);

        driveFieldRelative(forward, right, rotate, robotPose.getHeading(AngleUnit.RADIANS));
    }

    // ==================== shooter / intake ====================

    /**
     * 供球时序状态机：IDLE → SPINNING_UP（软启动 + 理球）→ READY（判定到速）→ FEEDING。
     * 用编码器实测转速判断"到速"，替代原来固定 5 s 的空转——这是本机最大的待机耗电来源。
     */
    private void updateIntakeAndShooter(Gamepad gamepad) {
        updateShooterVelocity();
        updateShooterLoad();
        updateRestVoltage();
        intakeRequested = gamepad.b;

        boolean trigger = gamepad.right_bumper || autoFire;
        if (!trigger) {
            setShooterState(ShooterState.IDLE);
            shooterPower = 0;
            autoFire = false;
            applyIdleOrIntake();
            return;
        }

        if (shooterState == ShooterState.IDLE) {
            jamTimer.reset();
            spinUpVoltageBase = batteryVoltage();
            shooterStableLoops = 0;
            shooterVelocityPrev = 0;
            shooterCurrentPeak = 0;
            setShooterState(ShooterState.SPINNING_UP);
        }

        shooterPower = rampShooterPower(shooterPower, shooterTargetPower());

        if (shooterState == ShooterState.SPINNING_UP && loopCount % 5 == 0) {
            Log.d(TAG, String.format(Locale.US, "spin t=%.2fs cur=%.2fA peak=%.2fA sag=%.2fV pwr=%.2f",
                    jamTimer.seconds(), shooterCurrent, shooterCurrentPeak,
                    spinUpVoltageBase - batteryVoltage(), shooterPower));
        }

        if (shooterState == ShooterState.FEEDING && loopCount % 5 == 0) {
            Log.d(TAG, String.format(Locale.US, "feed t=%.2fs cur=%.2fA pwr=%.2f rest=%.2fV",
                    shooterTimer.seconds(), shooterCurrent, shooterPower, restVoltage));
        }

        if (shooterState == ShooterState.SPINNING_UP && shooterAtSpeed()) {
            setShooterState(ShooterState.READY);
            shooterTimer.reset();
        } else if (shooterState == ShooterState.READY
                && shooterTimer.seconds() >= SHOOTER_READY_TO_FEED_SECONDS) {
            setShooterState(ShooterState.FEEDING);
        }

        leftShooter.setPower(shooterPower);
        rightShooter.setPower(shooterPower);

        if (shooterState == ShooterState.SPINNING_UP) {
            // 起转初段先反转理球，之后停转等待到速
            intake.setPower(jamTimer.seconds() < SHOOTER_CLEAR_JAM_SECONDS ? -INTAKE_POWER : 0);
        } else if (shooterState == ShooterState.FEEDING) {
            intake.setPower(INTAKE_POWER);
        } else {
            intake.setPower(0);
        }
    }

    /** 状态迁移打点，便于事后从 logcat 标定真实起转时间。 */
    private void setShooterState(ShooterState next) {
        if (shooterState == next) {
            return;
        }
        Log.i(TAG, String.format(Locale.US, "shooter %s -> %s  t=%.2fs  sag=%.2fV  pwr=%.2f",
                shooterState, next, jamTimer.seconds(),
                spinUpVoltageBase - batteryVoltage(), shooterPower));
        shooterState = next;
    }

    /**
     * shooter 目标功率 = 基准功率 × 电压补偿 + 供球期间的功率爬升。
     * <p>补偿只跟静置电压（电池真实衰减），不跟负载压降；供球期间按时间线性补功率，
     * 用于抵消连射时飞轮被逐颗球带慢。</p>
     */
    private double shooterTargetPower() {
        double base = autoFirePower >= 0 ? autoFirePower : SHOOTER_POWER;
        double compensated = base * (NOMINAL_BATTERY_VOLTAGE / Math.max(restVoltage, 6.0));
        if (restVoltage < CRITICAL_VOLTAGE) {
            compensated *= 0.7;
        }
        if (shooterState == ShooterState.FEEDING) {
            compensated += FEED_POWER_RAMP_PER_SECOND * shooterTimer.seconds();
        }
        return clamp01(compensated);
    }

    /** 静置电压：只在 shooter 不转时更新，避免把负载压降当成电池衰减。 */
    private void updateRestVoltage() {
        if (shooterPower > 0.01) {
            return;
        }
        double voltage = batteryVoltage();
        if (voltage > 6.0) {
            restVoltage += REST_VOLTAGE_FILTER * (voltage - restVoltage);
        }
    }

    /** 软启动：功率按固定步长爬升，避免飞轮起转的电流尖峰；回落则走快速通道。 */
    private static double rampShooterPower(double current, double target) {
        double delta = target - current;
        if (Math.abs(delta) < 1e-6) {
            return target;
        }
        double step = target > current ? SHOOTER_SOFT_START_STEP : POWER_DECEL_PER_LOOP;
        return current + Math.copySign(Math.min(Math.abs(delta), step), delta);
    }

    /** 用编码器位置差分算转速（ticks/s），不依赖 motor type 的 CPR 换算。 */
    private void updateShooterVelocity() {
        int ticks = leftShooter.getCurrentPosition();
        double now = getRuntime();
        double dt = now - lastShooterTickTime;
        if (dt > 1e-3) {
            shooterVelocity = (ticks - lastShooterTicks) / dt;
        }
        lastShooterTicks = ticks;
        lastShooterTickTime = now;
    }

    /** 连续若干循环转速几乎不再上升，即认为飞轮到速（仅在接了编码器时使用）。 */
    private boolean isShooterAtSpeed() {
        double reference = Math.max(Math.abs(shooterVelocity), 1.0);
        double change = Math.abs(shooterVelocity - shooterVelocityPrev);
        shooterStableLoops = change / reference < SHOOTER_STABLE_TOLERANCE
                ? shooterStableLoops + 1 : 0;
        shooterVelocityPrev = shooterVelocity;
        return shooterStableLoops >= SHOOTER_STABLE_LOOPS_REQUIRED;
    }

    /**
     * 飞轮到速判定，按可用反馈分三种情况：
     * <ul>
     *   <li>接了编码器：转速不再上升；</li>
     *   <li>没接编码器：电流从起转峰值明显回落（飞轮加速完成）；</li>
     *   <li>该 hub 不报电流：退回时间模型；</li>
     *   <li>无论哪种，超过 {@link #SHOOTER_MAX_SPINUP_SECONDS} 一律放行。</li>
     * </ul>
     */
    private boolean shooterAtSpeed() {
        double elapsed = jamTimer.seconds();
        if (elapsed >= SHOOTER_MAX_SPINUP_SECONDS) {
            return true;
        }
        if (SHOOTER_ENCODER_AVAILABLE) {
            return isShooterAtSpeed();
        }
        if (shooterCurrentPeak < SHOOTER_PEAK_CURRENT_MIN_AMPS) {
            return elapsed >= SHOOTER_SPINUP_SECONDS; // 读不到电流，用时间模型
        }
        if (elapsed < SHOOTER_MIN_SPINUP_SECONDS) {
            return false;
        }
        return shooterCurrent < shooterCurrentPeak * SHOOTER_CURRENT_DROP_RATIO;
    }

    /** 采集 shooter 电流；拿不到就退化成时间模型。 */
    private void updateShooterLoad() {
        if (leftShooterEx == null) {
            return;
        }
        try {
            shooterCurrent = leftShooterEx.getCurrent(CurrentUnit.AMPS);
            shooterCurrentPeak = Math.max(shooterCurrentPeak, shooterCurrent);
        } catch (RuntimeException e) {
            leftShooterEx = null; // 该 hub 不提供电流反馈
        }
    }

    private void applyIdleOrIntake() {
        if (intakeRequested) {
            intake.setPower(INTAKE_POWER);
            leftShooter.setPower(INTAKE_HELPER_SHOOTER_POWER);
            rightShooter.setPower(INTAKE_HELPER_SHOOTER_POWER);
        } else {
            intake.setPower(0);
            leftShooter.setPower(0);
            rightShooter.setPower(0);
        }
        shooterStableLoops = 0;
        shooterVelocityPrev = 0;
    }

    // ==================== 炮台与瞄准 ====================

    /** 由舵机位置换算出炮台相对车头的角度（弧度），基准是 init 时登记的零位。 */
    private double turretHeadingRadians() {
        double offset = turretServo.getPosition() - turretHomePosition;
        if (TURRET_SERVO_REVERSED) {
            offset = -offset;
        }
        return AngleUnit.RADIANS.fromDegrees(wrapDegrees360(offset * TURRET_TRAVEL_DEGREES));
    }

    /** 指令炮台转到相对车头的指定角度。360° 行程只做归一，不做限位。 */
    private void turretSetHeadingRadians(double headingRadians) {
        double degrees = wrapDegrees360(AngleUnit.DEGREES.fromRadians(headingRadians));
        double offset = degrees / TURRET_TRAVEL_DEGREES;
        if (TURRET_SERVO_REVERSED) {
            offset = -offset;
        }
        turretServo.setPosition(wrap01(turretHomePosition + offset));

        if (Math.abs(wrapDegrees180(degrees - lastTurretCommandDegrees)) > 1.0) {
            lastTurretCommandDegrees = degrees; // 指令变化，重新计时
            turretMoveTimer.reset();
        }
    }

    /**
     * dpad 左右点动炮台。只在点动时下发指令：
     * 位置型舵机的 PWM 由 RC 持续保持，无需每循环重发；
     * 万一是连续旋转型舵机，每循环重发反而会让它一直转。
     */
    private void updateTurret(Gamepad gamepad) {
        if (gamepad.dpad_right) {
            turretSetHeadingRadians(turretHeadingRadians()
                    + Math.toRadians(TURRET_JOG_DEGREES_PER_LOOP));
        } else if (gamepad.dpad_left) {
            turretSetHeadingRadians(turretHeadingRadians()
                    - Math.toRadians(TURRET_JOG_DEGREES_PER_LOOP));
        }
    }

    /** 炮台转轴（发射口）的场地位姿：底盘中心 + 装车偏移按航向旋转，再叠加炮台转角。 */
    private Pose2D turretPose(Pose2D robotPose) {
        double heading = robotPose.getHeading(AngleUnit.RADIANS);
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double x = robotPose.getX(DistanceUnit.MM) + cos * TURRET_OFFSET_X_MM - sin * TURRET_OFFSET_Y_MM;
        double y = robotPose.getY(DistanceUnit.MM) + sin * TURRET_OFFSET_X_MM + cos * TURRET_OFFSET_Y_MM;
        return new Pose2D(DistanceUnit.MM, x, y, AngleUnit.RADIANS,
                AngleUnit.normalizeRadians(heading + turretHeadingRadians()));
    }

    /**
     * 把炮台对准目标，到位且稳定后按距离给定 shooter 功率。
     * 默认不接入 loop（发射由 right_bumper 手动触发）；需要自动对靶时在 loop 里按键调用。
     */
    @SuppressWarnings("unused")
    private void shootAtTarget(Pose2D targetPose, Pose2D robotPose) {
        Pose2D turret = turretPose(robotPose);
        double dx = targetPose.getX(DistanceUnit.MM) - turret.getX(DistanceUnit.MM);
        double dy = targetPose.getY(DistanceUnit.MM) - turret.getY(DistanceUnit.MM);

        double robotHeading = robotPose.getHeading(AngleUnit.RADIANS);
        double targetFieldHeading = Math.atan2(dy, dx);
        turretSetHeadingRadians(AngleUnit.normalizeRadians(targetFieldHeading - robotHeading));

        double turretFieldDegrees = AngleUnit.DEGREES.fromRadians(
                AngleUnit.normalizeRadians(robotHeading + turretHeadingRadians()));
        double targetFieldDegrees = AngleUnit.DEGREES.fromRadians(targetFieldHeading);
        double aimedError = Math.abs(AngleUnit.normalizeDegrees(turretFieldDegrees - targetFieldDegrees));

        boolean aimed = aimedError < AIM_HEADING_TOLERANCE_DEGREES
                && turretMoveTimer.seconds() >= TURRET_SETTLE_SECONDS;
        // 只决定"要不要开火"和"按距离给多少功率"；供球时序仍交给状态机
        autoFire = aimed;
        autoFirePower = aimed ? shooterPowerForDistance(Math.hypot(dx, dy)) : -1;
    }

    private static double shooterPowerForDistance(double distanceMm) {
        double meters = distanceMm / 1000.0;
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

    private void autoDriveRunWithCondition(boolean condition, DriveTarget target, Pose2D robotPose) {
        if (condition) {
            if (atTarget(target, robotPose)) {
                currentPath = null; // 到位后交还手动控制，否则手动驾驶会被永久屏蔽
                return;
            }
            if (finalTargetOf(currentPath) != target) {
                currentPath = buildPath(robotPose, target);
            }
            driveAlongPath(currentPath, robotPose);
        } else if (finalTargetOf(currentPath) == target) {
            currentPath = null; // 松键立即退出
        }
    }

    private static DriveTarget finalTargetOf(List<DriveTarget> path) {
        if (path == null || path.isEmpty()) {
            return null;
        }
        return path.get(path.size() - 1);
    }

    private void driveAlongPath(List<DriveTarget> path, Pose2D robotPose) {
        while (!path.isEmpty() && atTarget(path.get(0), robotPose)) {
            path.remove(0);
        }
        if (path.isEmpty()) {
            currentPath = null;
            return;
        }
        driveToPose(path.get(0).pose, robotPose);
    }

    private void driveToPose(Pose2D targetPose, Pose2D currentPose) {
        double dx = targetPose.getX(DistanceUnit.MM) - currentPose.getX(DistanceUnit.MM);
        double dy = targetPose.getY(DistanceUnit.MM) - currentPose.getY(DistanceUnit.MM);
        double dz = AngleUnit.normalizeRadians(targetPose.getHeading(AngleUnit.RADIANS)
                - currentPose.getHeading(AngleUnit.RADIANS));

        // 场地系位移 (dx, dy) 对应指令 (forward, right) = (dx, -dy)
        driveFieldRelative(dx * DRIVE_KP, -dy * DRIVE_KP, -dz * TURN_KP,
                currentPose.getHeading(AngleUnit.RADIANS));
    }

    private List<DriveTarget> buildPath(Pose2D currentPose, DriveTarget target) {
        List<DriveTarget> path = new ArrayList<>();
        if (target == null || target.pose == null) {
            telemetry.addLine("AutoDrive: target is null");
            return path;
        }

        double halfField = FIELD_SIZE_INCHES / 2.0;
        if (Math.abs(target.pose.getX(DistanceUnit.INCH)) > halfField
                || Math.abs(target.pose.getY(DistanceUnit.INCH)) > halfField) {
            telemetry.addData("AutoDrive", "target outside field: %.1f, %.1f in",
                    target.pose.getX(DistanceUnit.INCH), target.pose.getY(DistanceUnit.INCH));
        }

        Zone start = fieldZone(currentPose);
        Zone goal = fieldZone(target.pose);
        double headingDegrees = target.pose.getHeading(AngleUnit.DEGREES);

        for (Zone waypoint : planRoute(start, goal)) {
            path.add(new DriveTarget(zonePose(waypoint.x, waypoint.y, headingDegrees),
                    PATH_WAYPOINT_THRESHOLD_MM));
        }
        path.add(target);
        return path;
    }

    /**
     * 生成拐点序列：每段只沿单一坐标轴走，并绕开场地中央区域。
     * 返回的 Zone 不含起点，不含终点（终点由调用方追加）。
     */
    private static List<Zone> planRoute(Zone start, Zone goal) {
        List<Zone> route = new ArrayList<>();

        if (start.x == goal.x && start.y == goal.y) {
            return route;
        }
        if (start.x == goal.x || start.y == goal.y) {
            return legCrossesCenter(start, goal) ? sideDetour(start, goal) : route;
        }

        // 行列都不同：走 L 形，优先选不落在中央区域的拐点
        Zone cornerA = new Zone(start.x, goal.y);
        Zone cornerB = new Zone(goal.x, start.y);
        Zone corner = isCenter(cornerA) ? cornerB : cornerA;

        if (legCrossesCenter(start, corner) || legCrossesCenter(corner, goal)) {
            return sideDetour(start, goal);
        }
        route.add(corner);
        return route;
    }

    /** 直线被中央区域挡住时，从侧翼通道绕行。 */
    private static List<Zone> sideDetour(Zone start, Zone goal) {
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

    private static boolean legCrossesCenter(Zone from, Zone to) {
        if (isCenter(from) || isCenter(to)) {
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

    private static boolean isCenter(Zone zone) {
        return zone.x == 0 && zone.y == 0;
    }

    // ==================== 数据类与工具 ====================

    /** 供球时序状态。 */
    private enum ShooterState {
        /** 不发射，机构静止。 */
        IDLE,
        /** 软启动爬升中，等待飞轮到速。 */
        SPINNING_UP,
        /** 已到速，等待供球机械延迟。 */
        READY,
        /** 供球中。 */
        FEEDING
    }

    private static final class DriveTarget {        final Pose2D pose;
        final double positionThresholdMm;
        final double angularThresholdDegrees;

        DriveTarget(Pose2D pose, double positionThresholdMm, double angularThresholdDegrees) {
            this.pose = pose;
            this.positionThresholdMm = positionThresholdMm;
            this.angularThresholdDegrees = angularThresholdDegrees;
        }

        DriveTarget(Pose2D pose, double positionThresholdMm) {
            this(pose, positionThresholdMm, Double.POSITIVE_INFINITY);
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

    private static Pose2D zonePose(double x, double y, double headingDegrees) {
        return new Pose2D(DistanceUnit.INCH, x * ZONE_SIZE_INCHES, y * ZONE_SIZE_INCHES,
                AngleUnit.DEGREES, headingDegrees);
    }

    private static Zone fieldZone(Pose2D pose) {
        return new Zone(quantizeZone(pose.getX(DistanceUnit.INCH)),
                quantizeZone(pose.getY(DistanceUnit.INCH)));
    }

    /** 以 0 / ±2 三个区域中心划分，边界在 ±1 倍格宽处。 */
    private static int quantizeZone(double inches) {
        double zones = inches / ZONE_SIZE_INCHES;
        if (zones < -1) {
            return -2;
        }
        return zones > 1 ? 2 : 0;
    }

    private static boolean atTarget(DriveTarget target, Pose2D robotPose) {
        if (target == null || target.pose == null) {
            return true;
        }
        double dx = Math.abs(target.pose.getX(DistanceUnit.MM) - robotPose.getX(DistanceUnit.MM));
        double dy = Math.abs(target.pose.getY(DistanceUnit.MM) - robotPose.getY(DistanceUnit.MM));
        double dz = Math.abs(AngleUnit.normalizeDegrees(
                target.pose.getHeading(AngleUnit.DEGREES) - robotPose.getHeading(AngleUnit.DEGREES)));
        return dx < target.positionThresholdMm
                && dy < target.positionThresholdMm
                && dz < target.angularThresholdDegrees;
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }

    private static double clamp01(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }

    /** 归一化到 [0, 1)。 */
    private static double wrap01(double value) {
        double wrapped = value % 1.0;
        return wrapped < 0 ? wrapped + 1.0 : wrapped;
    }

    /** 归一化到 [0, 360)。 */
    private static double wrapDegrees360(double degrees) {
        double wrapped = degrees % 360.0;
        return wrapped < 0 ? wrapped + 360.0 : wrapped;
    }

    /** 归一化到 (-180, 180]。 */
    private static double wrapDegrees180(double degrees) {
        double wrapped = wrapDegrees360(degrees);
        return wrapped > 180.0 ? wrapped - 360.0 : wrapped;
    }

    // ==================== Telemetry ====================

    private void updateTelemetry(Pose2D robotPose) {
        telemetry.addData("pose", "x=%.1f in  y=%.1f in  hdg=%.1f deg",
                robotPose.getX(DistanceUnit.INCH),
                robotPose.getY(DistanceUnit.INCH),
                robotPose.getHeading(AngleUnit.DEGREES));

        if (odometryOk) {
            double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.MM), pinpoint.getVelY(DistanceUnit.MM));
            telemetry.addData("speed", "%.0f mm/s", speed);
            telemetry.addData("drive", currentPath != null ? "AUTO_PATH" : "MANUAL");

            if (headingHoldActive) {
                double error = AngleUnit.DEGREES.fromRadians(AngleUnit.normalizeRadians(
                        robotPose.getHeading(AngleUnit.RADIANS) - headingHoldRad));
                telemetry.addData("heading hold", "err=%.1f deg", error);
            } else {
                telemetry.addData("heading hold", "off");
            }
        } else {
            telemetry.addData("odometry", "LOST - robot relative driving");
        }

        telemetry.addData("turret", "%.0f deg  servo=%.3f",
                wrapDegrees360(AngleUnit.DEGREES.fromRadians(turretHeadingRadians())),
                turretServo.getPosition());
        telemetry.addData("battery", "%.2f V  drive=%.0f%%", batteryVoltage(), drivePowerScale() * 100);
        telemetry.addData("shooter", "%s  pwr=%.2f  t=%.1fs  cur=%.1fA  intake=%.2f",
                shooterState, shooterPower, jamTimer.seconds(), shooterCurrent, intake.getPower());
    }
}
