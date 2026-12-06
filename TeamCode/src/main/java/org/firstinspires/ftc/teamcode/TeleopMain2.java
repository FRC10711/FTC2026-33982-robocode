package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Teleop 1129 Test", group = "Robot")
public class TeleopMain2 extends OpMode {

    enum Aliance {
        RED,
        BLUE,
    }

    static final Aliance aliance = Aliance.BLUE;

    // Hardware
    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;
    DcMotorEx leftShooter;
    DcMotorEx rightShooter;
    DcMotor intake;
    DcMotorEx indexer;
    GoBildaPinpointDriver pinpoint;
    Servo turretServo;
    Servo intakeServo;

    // Constants
    static final double PINPOINT_X_POT_OFFSET_LEFT_MM = 104.9;
    static final double PINPOINT_Y_POT_OFFSET_FORWARD_MM = 72.311;

    static final double TURRET_OFFSET_X_MM = -110.737;
    static final double TURRET_OFFSET_Y_MM = 0;
    static final double TURRET_MIN_HEADING_DEGREES = 0;
    static final double TURRET_MAX_HEADING_DEGREES = 240;

    static final boolean USE_INDEXER = false;

    static final double SHOOTER_PRE_CLEAR_TIME_SECONDS = 0.10;
    // static final double SHOOTER_MOTOR_MAX_VELOCITY_TPS = 2400;   // 6000 (rpm) / 60 (sec) * 28 (ppr) * (24 / 28) (gear ratio)
    static final double SHOOTER_MOTOR_MAX_VELOCITY_TPS = 1600;   // based on encoder reading
    // 左右飞轮转速都 >= (目标转速 - SHOOTER_ENTER_SHOOT_TOLERANCE_TPS) 时进入 SHOOT 供弹
    static final double SHOOTER_ENTER_SHOOT_TOLERANCE_TPS = 60;
    // SHOOT 状态下任一飞轮转速 < (目标转速 - SHOOTER_EXIT_SHOOT_DROP_TPS) 时退回 ACCELERATE 停供弹回速
    static final double SHOOTER_EXIT_SHOOT_DROP_TPS = 120;
    // 带前馈 F 的速度闭环参数（消除纯积分超调，加快连发掉速后的回速响应）
    final PIDFCoefficients SHOOTER_PIDF = new PIDFCoefficients(40.0, 1.5, 3.0, 20.5);

    static final double TARGET_AIM_HEADING_TOLERANCE_DEGREES = 1;

    static final double DRIVE_TO_POSE_DRIVE_KP = 1.0 / 300.0;
    static final double DRIVE_TO_POSE_DRIVE_KD = 0.0007;
    static final double DRIVE_TO_POSE_TURN_KP  = 1.0 / 2.0;

    static final double AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM = 200;

    final Pose2D START_POSE_RED0  = new Pose2D(DistanceUnit.MM,  1640,  1620, AngleUnit.DEGREES, 180);
    final Pose2D START_POSE_RED1  = new Pose2D(DistanceUnit.MM, -1640,  1620, AngleUnit.DEGREES, 0);
    final Pose2D START_POSE_BLUE0 = new Pose2D(DistanceUnit.MM,  1640, -1620, AngleUnit.DEGREES, 180);
    final Pose2D START_POSE_BLUE1 = new Pose2D(DistanceUnit.MM, -1640, -1620, AngleUnit.DEGREES, 0);

    final Pose2D GAME_START_POSE = START_POSE_BLUE1;

    final Pose2D HIVE_RED0_POSE  = get_zone_pose( 0.5,  0.5, 180);
    final Pose2D HIVE_RED1_POSE  = get_zone_pose(-0.5,  0.5, 0);
    final Pose2D HIVE_BLUE0_POSE = get_zone_pose( 0.5, -0.5, 180);
    final Pose2D HIVE_BLUE1_POSE = get_zone_pose(-0.5, -0.5, 0);

    final DriveTarget DRIVE_TARGET_ORIGIN = new DriveTarget(new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0), 2, 2);
    final DriveTarget SCORE_TARGET_RED0  = new DriveTarget(get_zone_pose( 2.5, 0.499, 180), HIVE_RED0_POSE,  200, 1);
    final DriveTarget SCORE_TARGET_RED1  = new DriveTarget(get_zone_pose(-2.5, 0.499,   0), HIVE_RED1_POSE, 200, 1);
    final DriveTarget SCORE_TARGET_BLUE0 = new DriveTarget(get_zone_pose( 2.5, -0.499, 180), HIVE_BLUE0_POSE, 200, 1);
    final DriveTarget SCORE_TARGET_BLUE1 = new DriveTarget(get_zone_pose(-2.5, -0.499,   0), HIVE_BLUE1_POSE, 200, 1);

    final DriveTarget GARDEN_RED  = new DriveTarget(new Pose2D(DistanceUnit.MM, -1560,  1620, AngleUnit.DEGREES, 180), 150, 30);
    final DriveTarget GARDEN_BLUE = new DriveTarget(new Pose2D(DistanceUnit.MM,  1560, -1620, AngleUnit.DEGREES, 0), 150, 30);

    final DriveTarget LOADING_ZONE_RED  = new DriveTarget(get_zone_pose( 1.5,  2.5, 0), 50);
    final DriveTarget LOADING_ZONE_BLUE0 = new DriveTarget(get_zone_pose(-1.5, -2.5, 180), 50);
    final DriveTarget LOADING_ZONE_BLUE1 = new DriveTarget(get_zone_pose(-1.0, -2.5, 180), 50);
    final DriveTarget LOADING_ZONE_BLUE2 = new DriveTarget(get_zone_pose(-1.0, -2.5, 180), 50);

    final Task AUTO_BLUE1 = new SequentialTasks(
        new AutoDriveToTarget(SCORE_TARGET_BLUE0),
        new RunShooterVelocitySeconds(1000, 3),
        new AutoDriveToTarget(GARDEN_BLUE),
        new RunIntakeSeconds(3),
        new AutoDriveToTarget(SCORE_TARGET_BLUE1),
        new RunShooterVelocitySeconds(1000, 3),
        new AutoDriveToTarget(LOADING_ZONE_BLUE1)
    );

    final Task AUTO_BLUE2 = new SequentialTasks(
            new WaitSeconds(15),
            new AutoDriveToTarget(SCORE_TARGET_BLUE1),
            new RunShooterVelocitySeconds(1000, 3),
        new AutoDriveToTarget(LOADING_ZONE_BLUE2)
    );

    final Task SELECTED_AUTO = AUTO_BLUE2;

    // Robot dimension
    //
    //     -------------------------------------
    //     |                 ^                 |
    //     |                 |                 |
    //     | |-|             |            |-|  |
    //     | | |            262           | |  |
    //     | |_|             |            |-|  |
    //     |                 v                 |
    //     |                 . <---  207  ---> |
    //     |                 ^                 |
    //     | |-|             |            |-|  |
    //     | | |           185.45         | |  |
    //     | |-|             |            |-|  |
    //     |                 v                 |
    //     -------------------------------------
    //

    // State variables
    class State {
        double dt = 0;
        double left_shooter_tps = 0;
        double right_shooter_tps = 0;
        double left_shooter_vel_tps = 0;
        double right_shooter_vel_tps = 0;
        double vel_x = 0;
        double vel_y = 0;
        Pose2D robot_pose;

        double prev_time = 0;
        int left_shooter_prev_ticks = 0;
        int right_shooter_prev_ticks = 0;

        void update() {
            pinpoint.update();

            dt = prev_time != 0 ? time - prev_time : 0;

            int left_shooter_ticks  = leftShooter.getCurrentPosition();
            int right_shooter_ticks = rightShooter.getCurrentPosition();
            left_shooter_vel_tps  = leftShooter.getVelocity();
            right_shooter_vel_tps = rightShooter.getVelocity();

            if (dt > 0) {
                left_shooter_tps  = (left_shooter_ticks  - left_shooter_prev_ticks)  / dt;
                right_shooter_tps = (right_shooter_ticks - right_shooter_prev_ticks) / dt;
            } else {
                left_shooter_tps  = 0;
                right_shooter_tps = 0;
            }

            vel_x = pinpoint.getVelX(DistanceUnit.MM);
            vel_y = pinpoint.getVelY(DistanceUnit.MM);
            robot_pose = pinpoint.getPosition();

            prev_time = time;
            left_shooter_prev_ticks  = left_shooter_ticks;
            right_shooter_prev_ticks = right_shooter_ticks;
        }
    }

    boolean pinpoint_position_is_set = false;
    final State state = new State();
    final AutoDrive auto_drive = new AutoDrive();
    final IntakeShooter intake_shooter = new IntakeShooter();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");        // control motor 0
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");      // expansion motor 0
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");          // control motor 1
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");        // expansion motor 1

        leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");             // control motor 2
        rightShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");           // expansion motor 2
        intake = hardwareMap.get(DcMotor.class, "intake");                          // control motor 3
        indexer = hardwareMap.tryGet(DcMotorEx.class, "indexer");                   // expansion motor 3 (optional)

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");        // control I2C 1

        turretServo = hardwareMap.get(Servo.class, "shooter_servo");                // control servo 0
        intakeServo = hardwareMap.tryGet(Servo.class, "intake_servo");              // control servo 1 (optional)

        frontLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        if (indexer != null) {
            indexer.setDirection(DcMotorSimple.Direction.REVERSE);
            indexer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

//        PIDFCoefficients pidf_left  = leftShooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
//        PIDFCoefficients pidf_right = rightShooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
//        telemetry.addData("pidf left", pidf_left);
//        telemetry.addData("pidf right", pidf_right);

        leftShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);
        rightShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);

        // init pinpoint
        pinpoint.setOffsets(PINPOINT_X_POT_OFFSET_LEFT_MM, PINPOINT_Y_POT_OFFSET_FORWARD_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();
    }

    @Override
    public void init_loop() {
        loop_update_state_variables();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        if (!pinpoint_position_is_set && status == GoBildaPinpointDriver.DeviceStatus.READY) {
            // set robot position
            pinpoint.setPosition(GAME_START_POSE);
            pinpoint_position_is_set = true;
        }
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        Gamepad gamepad = gamepad1;
        loop_update_state_variables();

        if (gamepad.leftTriggerWasPressed()) {
            SELECTED_AUTO.run(true);
        } else if (gamepad.left_trigger_pressed) {
            SELECTED_AUTO.run(false);
            auto_drive.run();
            intake_shooter.apply_motor_control();
        } else {
            if (gamepad.leftTriggerWasReleased()) {
                auto_drive.stop();
                intake_shooter.stop_all();
            }

            auto_drive.run_with_condition(gamepad.a, SCORE_TARGET_RED0);
            auto_drive.run_with_condition(gamepad.b, SCORE_TARGET_RED1);
            auto_drive.run_with_condition(gamepad.x, SCORE_TARGET_BLUE0);
            auto_drive.run_with_condition(gamepad.y, SCORE_TARGET_BLUE1);

//            auto_drive.run_with_condition(gamepad.right_bumper, DRIVE_TARGET_ORIGIN);

            intake_run_with_condition(gamepad.left_bumper);

            double target_shooter_tps = 0;
            if (gamepad.dpad_up) {
                target_shooter_tps = 1150;
            } else if (gamepad.dpad_down) {
                target_shooter_tps = 1100;
            } else if (gamepad.dpad_left) {
                target_shooter_tps = 1200;
            } else if (gamepad.dpad_right) {
                target_shooter_tps = 1250;
            } else if (gamepad.right_bumper) {
                target_shooter_tps = 935;
            }
            intake_shooter.shooter_set_velocity(target_shooter_tps);

            intake_shooter.apply_motor_control();

            if (auto_drive.current_target == null) {
                double x;
                double y;
                double z = gamepad.right_stick_x;

                // alliance based control
                if (aliance == Aliance.RED) {
                    x = -gamepad.left_stick_x;
                    y = -gamepad.left_stick_y;
                } else {
                    x = gamepad.left_stick_x;
                    y = gamepad.left_stick_y;
                }

                if (gamepad.right_trigger > 0.5) {
                    Pose2D aim_target;
                    if (aliance == Aliance.RED) {
                        aim_target = state.robot_pose.getX(DistanceUnit.MM) > 0 ? HIVE_RED0_POSE : HIVE_RED1_POSE;
                    } else {
                        aim_target = state.robot_pose.getX(DistanceUnit.MM) > 0 ? HIVE_BLUE0_POSE : HIVE_BLUE1_POSE;
                    }
                    drive_field_relative_aiming_at_target(x, y, aim_target.getX(DistanceUnit.MM), aim_target.getY(DistanceUnit.MM), state.robot_pose);
                } else {
                    driveFieldRelative(x, y, z * z * z, state.robot_pose.getHeading(AngleUnit.RADIANS));
                }
            }
        }

        telemetry.addData("shooter state", intake_shooter.shooter_state);
        telemetry.addData("shot count", intake_shooter.shot_count);
    }

    void loop_update_state_variables() {
        state.update();
        telemetry.addData("t", time);
        telemetry.addData("left shooter TPS", state.left_shooter_tps);
        telemetry.addData("left velocity TPS", state.left_shooter_vel_tps);
        telemetry.addData("right shooter TPS", state.right_shooter_tps);
        telemetry.addData("right velocity TPS", state.right_shooter_vel_tps);
        telemetry.addData("robot pose", state.robot_pose);
    }

    class AutoDriveToTarget implements Task {
        final DriveTarget target;

        AutoDriveToTarget(DriveTarget target) {
            this.target = target;
        }

        public boolean run(boolean start) {
            if (start) auto_drive.set_target(target);
            return at_target(target, state.robot_pose);
        }
    }

    class RunShooterVelocitySeconds implements Task {
        final double velocity_tps;
        final double seconds;

        final ElapsedTime timer = new ElapsedTime();
        boolean at_velocity = false;

        RunShooterVelocitySeconds(double velocity_tps, double seconds) {
            this.velocity_tps = velocity_tps;
            this.seconds = seconds;
        }

        public boolean run(boolean start) {
            if (start) at_velocity = false;
            intake_shooter.shooter_set_velocity(velocity_tps);
            if (!at_velocity) {
                if (intake_shooter.is_in_shoot_state()) {
                    at_velocity = true;
                    timer.reset();
                }
            } else if (timer.seconds() > seconds) {
                intake_shooter.shooter_set_velocity(0);
                return true;
            }
            return false;
        }
    }

    class WaitSeconds implements Task {
        final ElapsedTime timer = new ElapsedTime();

        final double seconds;

        WaitSeconds(double seconds) {
            this.seconds = seconds;
        }

        public boolean run(boolean start) {
            if (start) timer.reset();
            return timer.seconds() > seconds;
        }
    }

    class RunIntakeSeconds implements Task {
        final double seconds;
        final ElapsedTime timer = new ElapsedTime();

        RunIntakeSeconds(double seconds) {
            this.seconds = seconds;
        }

        public boolean run(boolean start) {
            if (start) timer.reset();
            intake_shooter.intake_request_start();
            if (timer.seconds() > seconds) {
                intake_shooter.intake_request_stop();
                return true;
            }
            return false;
        }
    }

    @FunctionalInterface
    public interface Task {
        boolean run(boolean start);
    }

    class SequentialTasks implements Task {
        Task[] tasks;
        int index = 0;
        boolean finished = false;

        SequentialTasks(Task ...tasks) {
            this.tasks = tasks;
        }

        public boolean run(boolean start) {
            if (start) {
                finished = false;
                index = 0;
            }
            run_current_task(start);
            return finished;
        }

        void run_current_task(boolean start) {
            if (finished) return;

            Task task = get_task();
            if (task != null) {
                boolean result = task.run(start);
                if (result) {
                    ++index;
                    run_current_task(true);
                }
            } else {
                finished = true;
            }
        }

        Task get_task() {
            if (index >= 0 && index < tasks.length) {
                return tasks[index];
            }
            return null;
        }
    }

    double distance_mm(Pose2D p0, Pose2D p1) {
        double x0 = p0.getX(DistanceUnit.MM);
        double y0 = p0.getY(DistanceUnit.MM);
        double x1 = p1.getX(DistanceUnit.MM);
        double y1 = p1.getY(DistanceUnit.MM);
        return Math.hypot(x0-x1, y0-y1);
    }

    void intake_run_with_condition(boolean condition) {
        if (condition) {
            intake_shooter.intake_request_start();
        } else {
            intake_shooter.intake_request_stop();
        }
    }

    void shooter_run_with_condition(boolean condition, double velocity) {
        if (condition) {
            intake_shooter.shooter_set_velocity(velocity);
        } else if (velocity == intake_shooter.shooter_velocity_tps) {
            intake_shooter.shooter_set_velocity(0);
        }
    }

    void shoot_at_target(Pose2D target_pose, Pose2D robot_pose) {
        Pose2D turret_pose = turret_get_pose(get_turret_heading_radians());
        double turret_field_heading_degrees = turret_pose.getHeading(AngleUnit.DEGREES);
        double target_field_heading_degrees = AngleUnit.DEGREES.fromRadians(
                get_field_relative_heading_from_pose_radians(turret_pose, target_pose.getX(DistanceUnit.MM), target_pose.getY(DistanceUnit.MM)));

        double d_heading = AngleUnit.normalizeDegrees(target_field_heading_degrees - turret_field_heading_degrees);
        // shoot if we are within tolerance
        if (Math.abs(d_heading) < TARGET_AIM_HEADING_TOLERANCE_DEGREES) {
            double target_distance = distance_mm(target_pose, turret_pose);
            double velocity = get_shooter_velocity_from_target_distance(target_distance);
            intake_shooter.shooter_set_velocity(velocity);
        }

        // keep aiming at target
        double robot_heading_degrees = robot_pose.getHeading(AngleUnit.DEGREES);
        turret_set_angle_degrees(AngleUnit.normalizeDegrees(target_field_heading_degrees - robot_heading_degrees));
    }

    void turret_set_angle_degrees(double degrees) {
        if (degrees >= TURRET_MIN_HEADING_DEGREES && degrees <= TURRET_MAX_HEADING_DEGREES) {
            double output = (degrees - TURRET_MIN_HEADING_DEGREES) / (TURRET_MAX_HEADING_DEGREES - TURRET_MIN_HEADING_DEGREES);
            turretServo.setPosition(output);
        }
    }

    double get_shooter_velocity_from_target_distance(double distance_mm) {
        // TODO: not implemented
        return 0;
    }

    double get_turret_heading_radians() {
        // TODO: not implemented
        return 0;
    }

    Pose2D turret_get_pose(double turret_heading_radians) {
        double robot_heading = state.robot_pose.getHeading(AngleUnit.RADIANS);
        double cos = Math.cos(robot_heading);
        double sin = Math.sin(robot_heading);
        double x = state.robot_pose.getX(DistanceUnit.MM) + TURRET_OFFSET_X_MM * cos - TURRET_OFFSET_Y_MM * sin;
        double y = state.robot_pose.getY(DistanceUnit.MM) + TURRET_OFFSET_X_MM * sin + TURRET_OFFSET_Y_MM * cos;
        return new Pose2D(DistanceUnit.MM, x, y, AngleUnit.RADIANS, robot_heading + turret_heading_radians);
    }

    void drive_field_relative_aiming_at_target(double forward, double right, double target_x_mm, double target_y_mm, Pose2D robot_pose) {
        double target_heading = get_field_relative_heading_from_pose_radians(robot_pose, target_x_mm, target_y_mm);
        double robot_heading_radians = robot_pose.getHeading(AngleUnit.RADIANS);
        double dz = AngleUnit.normalizeRadians(target_heading - robot_heading_radians);
        driveFieldRelative(forward, right, -dz * DRIVE_TO_POSE_TURN_KP, robot_heading_radians);
    }

    class AutoDrive {
        List<DriveTarget> current_path = null;
        DriveTarget current_target = null;

        void set_target(DriveTarget target) {
            current_path = get_path_to_target(state.robot_pose, target);
            this.current_target = target;
        }

        void run_with_condition(boolean condition, DriveTarget target) {
            if (condition) {
                if (current_target != target) {
                    set_target(target);
                }
                run();
            } else if (current_target == target) {
                this.current_target = null;
            }
        }

        void stop() {
            current_path = null;
            current_target = null;
            drive(0, 0, 0);
        }

        void run() {
            DriveTarget target = get_next_target();
            if (target == null) {
                drive(0, 0, 0);
                return;
            }
            if (target.aim_at != null) {
                drive_to_pose_while_aiming_at_target(target.pose, target.aim_at);
            } else {
                drive_to_pose(target.pose);
            }
        }

        DriveTarget get_next_target() {
            if (current_path == null || current_path.isEmpty()) return current_target;
            DriveTarget target = current_path.get(0);
            if (at_target(target, state.robot_pose)) {
                current_path.remove(0);
                target = get_next_target();
            }
            return target;
        }

        List<DriveTarget> get_path_to_target(Pose2D current_pose, DriveTarget target) {
            // TODO: log message when target pose is not valid (e.g. near the hive or field wall)

            Zone current_zone = get_field_zone(current_pose); // 读取当前所在位置的区域
            Zone target_zone  = get_field_zone(target.pose);  // 读取目标所在位置的区域

            List<DriveTarget> waypoints = new ArrayList<>();

            if (!(current_zone.x == target_zone.x && current_zone.y == target_zone.y)) {
                double target_heading_degrees = target.pose.getHeading(AngleUnit.DEGREES);

                Pose2D current_zone_center = get_zone_pose(current_zone.x, current_zone.y, target_heading_degrees);
                waypoints.add(new DriveTarget(current_zone_center, AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));

                if (current_zone.y != target_zone.y) { // 当前和目标不在同一列
                    if (current_zone.x == 0) {  // 如果当前在中间这一行（需要先上下移动绕过柱子）
                        int new_x = target_zone.x;
                        if (new_x == 0) new_x = -2;  // 如果目标在中间的行（不能直接动需要绕，我们直接向下绕过）
                        // 使用新的位置移动
                        Pose2D target_row = get_zone_pose(new_x, current_zone.y, target_heading_degrees);  // 新位置的行是目标的行（除了在中间时需要绕过），列是当前位置的列（上下运动）
                        waypoints.add(new DriveTarget(target_row, AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));
                        // 移动到目标同一列
                        Pose2D target_col = get_zone_pose(new_x, target_zone.y, target_heading_degrees); // 新位置的行是当前的行，列是目标位置的列（左右横向移动）
                        waypoints.add(new DriveTarget(target_col, AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));
                    } else {
                        // 移动到目标同一列
                        Pose2D target_col = get_zone_pose(current_zone.x, target_zone.y, target_heading_degrees); // 新位置的行是当前的行，列是目标位置的列（左右横向移动）
                        waypoints.add(new DriveTarget(target_col, AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));
                    }
                }

                // 移动到目标格子中央
                waypoints.add(new DriveTarget(get_zone_pose(target_zone.x, target_zone.y, target_heading_degrees), AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));
            }

            waypoints.add(target); // add the final target

            return waypoints;
        }
    }

    enum ShooterState {
        IDLE,        // 未发射（待机或吸球）
        PRE_CLEAR,   // 启动前短暂反转 intake 退球防卡飞轮
        ACCELERATE,  // 飞轮加速/回速阶段，停止供弹
        SHOOT        // 双飞轮达速，开启供弹；掉速低于下限则退回 ACCELERATE
    }

    class IntakeShooter {
        boolean intake_requested = false;
        double shooter_velocity_tps = 0;
        ShooterState shooter_state = ShooterState.IDLE;
        int shot_count = 0;
        final ElapsedTime shooter_start_timer = new ElapsedTime();

        void intake_request_start() {
            intake_requested = true;
        }

        void intake_request_stop() {
            intake_requested = false;
        }

        boolean shooter_is_running() {
            return shooter_velocity_tps > 0;
        }

        boolean is_in_shoot_state() {
            return shooter_state == ShooterState.SHOOT;
        }

        void stop_all() {
            intake_requested = false;
            shooter_set_velocity(0);
            apply_motor_control();
        }

        void shooter_set_velocity(double velocity_tps) {
            if (velocity_tps <= 0) {
                shooter_velocity_tps = 0;
                shooter_state = ShooterState.IDLE;
                return;
            }

            if (shooter_state == ShooterState.IDLE) {
                shooter_start_timer.reset();
                double min_vel = Math.min(state.left_shooter_vel_tps, state.right_shooter_vel_tps);
                // 飞轮静止或反转时先短暂退球防卡；已在正向旋转时直接进入 ACCELERATE
                shooter_state = (min_vel < 200) ? ShooterState.PRE_CLEAR : ShooterState.ACCELERATE;
            }
            shooter_velocity_tps = velocity_tps;
        }

        void apply_motor_control() {
            if (shooter_is_running()) {
                leftShooter.setVelocity(shooter_velocity_tps);
                rightShooter.setVelocity(shooter_velocity_tps);

                double left_vel = state.left_shooter_vel_tps;
                double right_vel = state.right_shooter_vel_tps;
                double enter_shoot_vel = shooter_velocity_tps - SHOOTER_ENTER_SHOOT_TOLERANCE_TPS;
                double exit_shoot_vel  = shooter_velocity_tps - SHOOTER_EXIT_SHOOT_DROP_TPS;

                switch (shooter_state) {
                    case IDLE:
                        shooter_start_timer.reset();
                        shooter_state = (Math.min(left_vel, right_vel) < 200)
                                ? ShooterState.PRE_CLEAR
                                : ShooterState.ACCELERATE;
                        intake.setPower(shooter_state == ShooterState.PRE_CLEAR ? -1 : 0);
                        break;

                    case PRE_CLEAR:
                        if (shooter_start_timer.seconds() >= SHOOTER_PRE_CLEAR_TIME_SECONDS) {
                            shooter_state = ShooterState.ACCELERATE;
                            intake.setPower(0);
                        } else {
                            intake.setPower(-1);    // 理球防卡
                        }
                        break;

                    case ACCELERATE:
                        // 左右飞轮转速都超过进入阈值 -> 进入 SHOOT 开始供弹
                        if (left_vel >= enter_shoot_vel && right_vel >= enter_shoot_vel) {
                            shooter_state = ShooterState.SHOOT;
                            intake.setPower(1);     // 供弹
                        } else {
                            intake.setPower(0);     // 停供弹等飞轮回速
                        }
                        break;

                    case SHOOT:
                        // 任一飞轮掉速低于下限阈值 -> 退回 ACCELERATE 停供弹回速
                        if (left_vel < exit_shoot_vel || right_vel < exit_shoot_vel) {
                            shooter_state = ShooterState.ACCELERATE;
                            shot_count++;
                            intake.setPower(0);
                        } else {
                            intake.setPower(1);     // 持续供弹
                        }
                        break;
                }

                if (USE_INDEXER && indexer != null) {
                    if (shooter_state == ShooterState.PRE_CLEAR) {
                        indexer.setVelocity(-2800);
                    } else if (shooter_state == ShooterState.SHOOT) {
                        indexer.setVelocity(1400);
                    } else {
                        indexer.setVelocity(0);
                    }
                }
            } else if (intake_requested) {
                shooter_state = ShooterState.IDLE;
                intake.setPower(1);
                if (USE_INDEXER && indexer != null) {
                    leftShooter.setVelocity(0);
                    rightShooter.setVelocity(0);
                    indexer.setVelocity(-1400);   // max 2800 ~ 3000rpm
                } else {
                    leftShooter.setVelocity(-500);
                    rightShooter.setVelocity(-500);
                }
            } else {
                shooter_state = ShooterState.IDLE;
                intake.setPower(0);
                leftShooter.setPower(0);
                rightShooter.setPower(0);
                if (USE_INDEXER && indexer != null) {
                    indexer.setVelocity(0);
                }
            }
        }
    }

    static class DriveTarget {
        final Pose2D pose;
        final Pose2D aim_at;
        final double position_threshold_mm;
        final double angular_threshold_degrees;

        DriveTarget(Pose2D pose, Pose2D aim_at, double position_threshold_mm, double angular_threshold_degrees) {
            this.pose = pose;
            this.aim_at = aim_at;
            this.position_threshold_mm = position_threshold_mm;
            this.angular_threshold_degrees = angular_threshold_degrees;
        }

        DriveTarget(Pose2D pose, double position_threshold_mm, double angular_threshold_degrees) {
            this(pose, null, position_threshold_mm, angular_threshold_degrees);
        }

        DriveTarget(Pose2D pose, double position_threshold_mm) {
            this(pose, position_threshold_mm, Double.POSITIVE_INFINITY);
        }
    }

    boolean aimed_at(Pose2D target_pose, Pose2D current_pose, double aimed_at_target_threshold_degrees) {
        double target_heading_degrees = AngleUnit.DEGREES.fromRadians(
                get_field_relative_heading_from_pose_radians(current_pose, target_pose.getX(DistanceUnit.MM), target_pose.getY(DistanceUnit.MM)));
        return Math.abs(AngleUnit.normalizeDegrees(target_heading_degrees - current_pose.getHeading(AngleUnit.DEGREES))) < aimed_at_target_threshold_degrees;
    }

    boolean at_target(DriveTarget target, Pose2D current_pose) {
        if (target.aim_at != null) {
            return at_target(target.pose, current_pose, target.position_threshold_mm, Double.POSITIVE_INFINITY) && 
                aimed_at(target.aim_at, current_pose, target.angular_threshold_degrees);
        } else {
            return at_target(target.pose, current_pose, target.position_threshold_mm, target.angular_threshold_degrees);
        }
    }

    double get_field_relative_heading_from_pose_radians(Pose2D pose, double target_x_mm, double target_y_mm) {
        double dx = target_x_mm - pose.getX(DistanceUnit.MM);
        double dy = target_y_mm - pose.getY(DistanceUnit.MM);
        return Math.atan2(dy, dx);
    }

    void drive_to_pose_while_aiming_at_target(Pose2D drive_target, Pose2D aim_target) {
        double heading = get_field_relative_heading_from_pose_radians(state.robot_pose, aim_target.getX(DistanceUnit.MM), aim_target.getY(DistanceUnit.MM));
        Pose2D target = new Pose2D(DistanceUnit.MM, drive_target.getX(DistanceUnit.MM), drive_target.getY(DistanceUnit.MM), AngleUnit.RADIANS, heading);
        drive_to_pose(target);
    }

    void drive_to_pose(Pose2D target_pose) {
        double current_heading = state.robot_pose.getHeading(AngleUnit.RADIANS);

        double dx = target_pose.getX(DistanceUnit.MM) - state.robot_pose.getX(DistanceUnit.MM);
        double dy = target_pose.getY(DistanceUnit.MM) - state.robot_pose.getY(DistanceUnit.MM);
        double dz = AngleUnit.normalizeRadians(target_pose.getHeading(AngleUnit.RADIANS) - current_heading);

        double forward =  (dx * DRIVE_TO_POSE_DRIVE_KP - state.vel_x * DRIVE_TO_POSE_DRIVE_KD);
        double right   = -(dy * DRIVE_TO_POSE_DRIVE_KP - state.vel_y * DRIVE_TO_POSE_DRIVE_KD);
        double rotate  = -(dz * DRIVE_TO_POSE_TURN_KP);

        driveFieldRelative(forward, right, rotate, current_heading);
    }

    boolean at_target(Pose2D target_pose, Pose2D current_pose, double position_threshold_mm, double angular_threshold_degrees) {
        double dx = Math.abs(target_pose.getX(DistanceUnit.MM) - current_pose.getX(DistanceUnit.MM));
        double dy = Math.abs(target_pose.getY(DistanceUnit.MM) - current_pose.getY(DistanceUnit.MM));
        double dz = Math.abs(AngleUnit.normalizeDegrees(target_pose.getHeading(AngleUnit.DEGREES) - current_pose.getHeading(AngleUnit.DEGREES)));
        return dx < position_threshold_mm && dy < position_threshold_mm && dz < angular_threshold_degrees;
    }

    class PIDController {
        double last_t = 0;
        double last_error = 0;

        double integral = 0;

        final double kp, ki, kd;

        PIDController(double kp, double ki, double kd) {
            this.kp = kp;
            this.ki = ki;
            this.kd = kd;
        }

        double calculate(double error) {
            double output = 0;
            if (last_t != 0) {
                double dt = time - last_t;
                integral += error * dt;
                double derivative = (error - last_error) / dt;
                output = kp * error + ki * integral + kd * derivative;
            }
            last_error = error;
            last_t = time;
            return output;
        }
    }

    // zone id:
    //
    //  | 2,2 | 2,0 | 2,-2|
    //  | --- | --- | --- |
    //  |  2  |  0  | -2  |  <- y
    //  | --- | --- | --- |
    //  |     | -2  |     |
    //           ^
    //           |
    //           x

    static class Zone {
        final int x, y;
        Zone(int x, int y) {
            this.x = x;
            this.y = y;
        }
        static final double ZONE_SIZE_INCHES = 144.0 / 6;  // playing field is 12ft
    }

    Pose2D get_zone_pose(double x, double y, double heading_degrees) {
        return new Pose2D(DistanceUnit.INCH, x * Zone.ZONE_SIZE_INCHES, y * Zone.ZONE_SIZE_INCHES, AngleUnit.DEGREES, heading_degrees);
    }

    Zone get_field_zone(Pose2D pose) {
        double x = pose.getX(DistanceUnit.INCH) / Zone.ZONE_SIZE_INCHES;
        double y = pose.getY(DistanceUnit.INCH) / Zone.ZONE_SIZE_INCHES;

        int zone_x = x < -1 ? -2 : x > 1 ? 2 : 0;
        int zone_y = y < -1 ? -2 : y > 1 ? 2 : 0;

        return new Zone(zone_x, zone_y);
    }

    // This routine drives the robot field relative
    private void driveFieldRelative(double forward, double right, double rotate, double robot_heading_radians) {
        // First, convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta - robot_heading_radians);

        // Third, convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        // Finally, call the drive method with robot relative forward and right amounts
        drive(newForward, newRight, rotate);
    }

    // Thanks to FTC16072 for sharing this code!!
    public void drive(double forward, double right, double rotate) {
        // This calculates the power needed for each wheel based on the amount of forward,
        // strafe right, and rotate
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower = forward + right - rotate;
        double backLeftPower = forward - right + rotate;

        double maxPower = 1.0;
        double maxSpeed = 1.0;  // make this slower for outreaches

        // This is needed to make sure we don't pass > 1.0 to any wheel
        // It allows us to keep all of the motors in proportion to what they should
        // be and not get clipped
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        // We multiply by maxSpeed so that it can be set lower for outreaches
        // When a young child is driving the robot, we may not want to allow full
        // speed.
        frontLeftDrive.setPower(maxSpeed * (frontLeftPower / maxPower));
        frontRightDrive.setPower(maxSpeed * (frontRightPower / maxPower));
        backLeftDrive.setPower(maxSpeed * (backLeftPower / maxPower));
        backRightDrive.setPower(maxSpeed * (backRightPower / maxPower));
    }

}