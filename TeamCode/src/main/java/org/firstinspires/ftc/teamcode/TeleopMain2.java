package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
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
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Teleop 1129 Test", group = "Robot")
public class TeleopMain2 extends OpMode {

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

    static final double SHOOTER_MOTOR_RAMP_UP_TIME = 4;
    static final double SHOOTER_MOTOR_NEEDS_RAMPING_CURRENT_THRESHOLD = 0.15;
//    static final double SHOOTER_MOTOR_MAX_VELOCITY_TPS = 2400;   // 6000 (rpm) / 60 (sec) * 28 (ppr) * (24 / 28) (gear ratio)
    static final double SHOOTER_MOTOR_MAX_VELOCITY_TPS = 1600;   // based on encoder reading
    final PIDFCoefficients SHOOTER_PIDF = new PIDFCoefficients(20, 3, 1, 0);  // default values are 10, 3, 0, 0

    static final double TARGET_AIM_HEADING_TOLERANCE_DEGREES = 1;

    static final double DRIVE_TO_POSE_DRIVE_KP = 1.0 / 300.0;
    static final double DRIVE_TO_POSE_DRIVE_KD = 0.0007;
    static final double DRIVE_TO_POSE_TURN_KP  = 1.0 / 3.0;

    static final double AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM = 200;

    final Pose2D START_POSE_RED0 = new Pose2D(DistanceUnit.MM, 1600, 1600, AngleUnit.DEGREES, 180);
    final Pose2D START_POSE_RED1 = new Pose2D(DistanceUnit.MM, -1600, 1600, AngleUnit.DEGREES, 0);

    final Pose2D HIVE_RED0_POSE  = get_zone_pose( 0.5,  0.5, 180);
    final Pose2D HIVE_RED1_POSE  = get_zone_pose(-0.5,  0.5, 0);
    final Pose2D HIVE_BLUE0_POSE = get_zone_pose( 0.5, -0.5, 180);
    final Pose2D HIVE_BLUE1_POSE = get_zone_pose(-0.5, -0.5, 0);

    final DriveTarget SCORE_TARGET_RED0  = new DriveTarget(get_zone_pose( 2, 0.499, 180), 200, 2);
    final DriveTarget SCORE_TARGET_RED1  = new DriveTarget(get_zone_pose(-2, 0.499,   0), 200, 2);
    final DriveTarget SCORE_TARGET_BLUE0 = new DriveTarget(get_zone_pose( 2, -0.499, 180), 200, 2);
    final DriveTarget SCORE_TARGET_BLUE1 = new DriveTarget(get_zone_pose(-2, -0.499,   0), 200, 2);

    // State variables
    static class State {
        double dt = 0;
        double left_shooter_tps = 0;
        double right_shooter_tps = 0;
        double d_left_current = 0;

        double prev_time = 0;
        int left_shooter_prev_ticks = 0;
        int right_shooter_prev_ticks = 0;
        double prev_left_current = 0;

        void update(double current_time, int left_shooter_ticks, int right_shooter_ticks, double left_current) {
            dt = prev_time != 0 ? current_time - prev_time : 0;
            left_shooter_tps  = (left_shooter_ticks  - left_shooter_prev_ticks)  / dt;
            right_shooter_tps = (right_shooter_ticks - right_shooter_prev_ticks) / dt;

            d_left_current = left_current - prev_left_current;

            prev_time = current_time;
            left_shooter_prev_ticks  = left_shooter_ticks;
            right_shooter_prev_ticks = right_shooter_ticks;
            prev_left_current = left_current;
        }
    }

    final State state = new State();
    final DriveToPose drive_to_pose = new DriveToPose();
    List<DriveTarget> current_path = null;
    final IntakeShooter intake_shooter = new IntakeShooter();

    @Override
    public void init() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");        // control motor 0
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");      // expansion motor 0
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");          // control motor 1
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");        // expansion motor 1

        leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");             // control motor 2
        rightShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");           // expansion motor 2
        intake = hardwareMap.get(DcMotor.class, "intake");                          // control motor 3
        indexer = hardwareMap.get(DcMotorEx.class, "indexer");                      // expansion motor 3

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");        // control I2C 1

        turretServo = hardwareMap.get(Servo.class, "shooter_servo");                // control servo 0
        intakeServo = hardwareMap.get(Servo.class, "intake_servo");                 // control servo 1

        frontLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        indexer.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        indexer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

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

        // set robot position
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
    }

    @Override
    public void init_loop() {
//        loop_update_state_variables();
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        Gamepad gamepad = gamepad1;
        loop_update_state_variables();

        auto_drive_run_with_condition(gamepad.a, SCORE_TARGET_RED0, drive_to_pose);
        auto_drive_run_with_condition(gamepad.b, SCORE_TARGET_RED1, drive_to_pose);
        auto_drive_run_with_condition(gamepad.x, SCORE_TARGET_BLUE0, drive_to_pose);
        auto_drive_run_with_condition(gamepad.y, SCORE_TARGET_BLUE1, drive_to_pose);

        intake_run_with_condition(gamepad.left_bumper);

        shooter_run_with_condition(gamepad.dpad_up,     SHOOTER_MOTOR_MAX_VELOCITY_TPS * 1.00);
        shooter_run_with_condition(gamepad.dpad_down,   SHOOTER_MOTOR_MAX_VELOCITY_TPS * 0.90);
        shooter_run_with_condition(gamepad.dpad_left,   SHOOTER_MOTOR_MAX_VELOCITY_TPS * 0.85);
        shooter_run_with_condition(gamepad.dpad_right,  SHOOTER_MOTOR_MAX_VELOCITY_TPS * 0.80);

        intake_shooter.apply_motor_control();

        if (current_path == null) {
            double x = -gamepad.left_stick_y;
            double y =  gamepad.left_stick_x;
            double z =  gamepad.right_stick_x;
            driveFieldRelative(x, y, z*z*z, drive_to_pose.current_pose.getHeading(AngleUnit.RADIANS));
        }

        telemetry.addData("needs ramping", intake_shooter.shooter_needs_ramping);
    }

    void loop_update_state_variables() {
        pinpoint.update();

        int left_shooter_ticks  = leftShooter.getCurrentPosition();
        int right_shooter_ticks = rightShooter.getCurrentPosition();
        double left_current = leftShooter.getCurrent(CurrentUnit.AMPS);
        state.update(time, left_shooter_ticks, right_shooter_ticks, left_current);

        double vel_x = pinpoint.getVelX(DistanceUnit.MM);
        double vel_y = pinpoint.getVelY(DistanceUnit.MM);
        Pose2D robot_pose = pinpoint.getPosition();
        drive_to_pose.update(robot_pose, vel_x, vel_y);

        telemetry.addData("t", time);
        telemetry.addData("left shooter ticks", left_shooter_ticks);
        telemetry.addData("left shooter TPS", state.left_shooter_tps);
        telemetry.addData("left velocity TPS", leftShooter.getVelocity());
        telemetry.addData("right shooter ticks", right_shooter_ticks);
        telemetry.addData("right shooter TPS", state.right_shooter_tps);
        telemetry.addData("right velocity TPS", rightShooter.getVelocity());
        telemetry.addData("robot", robot_pose);
        telemetry.addData("d left current", state.d_left_current);
    }

    /*
    @FunctionalInterface
    public interface Task {
        boolean run(boolean start);
    }

    static class SequentialTasks implements Task {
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
     */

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
        Pose2D turret_pose = turret_get_pose(robot_pose, get_turret_heading_radians());
        double turret_field_heading_degrees = turret_pose.getHeading(AngleUnit.DEGREES);

        double dx = target_pose.getX(DistanceUnit.MM) - turret_pose.getX(DistanceUnit.MM);
        double dy = target_pose.getY(DistanceUnit.MM) - turret_pose.getY(DistanceUnit.MM);
        double target_field_heading_degrees = AngleUnit.DEGREES.fromRadians(Math.atan2(dy, dx));

        // shoot if we are within tolerance
        double d_heading =  AngleUnit.normalizeDegrees(turret_field_heading_degrees - target_field_heading_degrees);
        if (Math.abs(d_heading) < TARGET_AIM_HEADING_TOLERANCE_DEGREES) {
            double target_distance = distance_mm(target_pose, turret_pose);
            double power = get_shooter_power_from_target_distance(target_distance);
            intake_shooter.shooter_set_power(power);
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

    double get_shooter_power_from_target_distance(double distance_mm) {
        // TODO: not implemented
        return 0;
    }

    double get_turret_heading_radians() {
        // TODO: not implemented
        return 0;
    }

    Pose2D turret_get_pose(Pose2D robot_pose, double turret_heading_radians) {
        double robot_heading = robot_pose.getHeading(AngleUnit.RADIANS);
        double x = robot_pose.getX(DistanceUnit.MM) + Math.cos(robot_heading) * TURRET_OFFSET_X_MM;
        double y = robot_pose.getY(DistanceUnit.MM) + Math.sin(robot_heading) * TURRET_OFFSET_Y_MM;
        return new Pose2D(DistanceUnit.MM, x, y, AngleUnit.RADIANS, robot_heading + turret_heading_radians);
    }

    DriveTarget auto_drive_get_current_target() {
        if (current_path != null && !current_path.isEmpty()) {
            return current_path.get(current_path.size() - 1);
        }
        return null;
    }

    void auto_drive_set_target(DriveTarget target) {
        current_path = auto_drive_get_path_to_target(drive_to_pose.current_pose, target);
    }

    void auto_drive_run_with_condition(boolean condition, DriveTarget target, DriveToPose driveToPose) {
        DriveTarget current_target = auto_drive_get_current_target();
        if (condition) {
            if (!at_target(target, driveToPose.current_pose)) {
                if (current_target != target) {
                    auto_drive_set_target(target);
                }
                drive_along_path(current_path, driveToPose);
            }
        } else if (current_target == target) {
            current_path = null;
        }
    }

    List<DriveTarget> auto_drive_get_path_to_target(Pose2D current_pose, DriveTarget target) {
        // TODO: log message when target pose is not valid (e.g. near the hive or field wall)

        Zone current_zone = get_field_zone(current_pose); // 读取当前所在位置的区域
        Zone target_zone  = get_field_zone(target.pose);  // 读取目标所在位置的区域

        List<DriveTarget> waypoints = new ArrayList<>();

        if (!(current_zone.x == target_zone.x && current_zone.y == target_zone.y)) {
            double target_heading_degrees = target.pose.getHeading(AngleUnit.DEGREES);

            Pose2D current_zone_center = get_zone_pose(current_zone.x, current_zone.y, target_heading_degrees);
            waypoints.add(new DriveTarget(current_zone_center, AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));

            if (current_zone.y != target_zone.y) { // 当前和目标不在同一列
                int new_x = target_zone.x;   // 移动到目标的同一行
                if (current_zone.x == 0) {  // 如果当前在中间这一行（需要先上下移动绕过柱子）
                    if (new_x == 0) new_x = -2;  // 如果目标在中间的行（不能直接动需要绕，我们直接向下绕过）
                    // 使用新的位置移动
                    Pose2D target_row = get_zone_pose(new_x, current_zone.y, target_heading_degrees);  // 新位置的行是目标的行（除了在中间时需要绕过），列是当前位置的列（上下运动）
                    waypoints.add(new DriveTarget(target_row, AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));
                }

                // 移动到目标同一列
                Pose2D target_col = get_zone_pose(new_x, target_zone.y, target_heading_degrees); // 新位置的行是当前的行，列是目标位置的列（左右横向移动）
                waypoints.add(new DriveTarget(target_col, AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));
            }

            // 移动到目标格子中央
            waypoints.add(new DriveTarget(get_zone_pose(target_zone.x, target_zone.y, target_heading_degrees), AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));
        }

        waypoints.add(target); // add the final target

        return waypoints;
    }

    class IntakeShooter {
        boolean intake_requested = false;
        double shooter_power = -1;
        double shooter_velocity_tps = -1;
        boolean shooter_needs_ramping = false;
        final ElapsedTime shooter_start_timer = new ElapsedTime();

        void intake_request_start() {
            intake_requested = true;
        }

        void intake_request_stop() {
            intake_requested = false;
        }

        boolean shooter_is_running() {
            return shooter_power > 0 || shooter_velocity_tps > 0;
        }

        void shooter_set_velocity(double velocity_tps) {
            if (!shooter_is_running()) {
                shooter_start_timer.reset();
                shooter_needs_ramping = false;
            }
            shooter_velocity_tps = velocity_tps;
        }

        void shooter_set_power(double power) {
            if (shooter_power <= 0) {
                shooter_start_timer.reset();
                shooter_needs_ramping = false;
            }
            shooter_power = power;
        }

        void apply_motor_control() {
            if (shooter_is_running()) {
                // calculate indexer velocity based on shooter
                // index_velocity_tps * (1.0 / 2.0) * 80.0 = shooter_velocity_tps * (24.0 / 28.0) * 88.0
//                double index_velocity_tps = shooter_velocity_tps * (24.0 / 28.0) * 88.0 / ((1.0 / 2.0) * 85.0);

                double index_velocity_tps = 1400;  // run indexer the same speed as intake

                double run_time = shooter_start_timer.seconds();

                if (run_time < 0.1) {
                    intake.setPower(-1);    // 理球
                    indexer.setVelocity(-2800);
                } else if (run_time < SHOOTER_MOTOR_RAMP_UP_TIME) {
                    intake.setPower(0);     // 停
                    indexer.setVelocity(index_velocity_tps);
                } else {
                    intake.setPower(1);     // 供球
                    indexer.setVelocity(index_velocity_tps);
                }

                leftShooter.setVelocity(shooter_velocity_tps);
                rightShooter.setVelocity(shooter_velocity_tps);

                /*
                // power base control
                if (run_time > SHOOTER_MOTOR_RAMP_UP_TIME && state.d_left_current > SHOOTER_MOTOR_NEEDS_RAMPING_CURRENT_THRESHOLD) {
                    shooter_needs_ramping = true;
                }
                if (shooter_needs_ramping) {
                    leftShooter.setPower(1);
                    rightShooter.setPower(1);
                } else {
                    leftShooter.setPower(shooter_power);
                    rightShooter.setPower(shooter_power);
                }
                 */
            } else if (intake_requested) {
                intake.setPower(1);
                leftShooter.setVelocity(0);
                rightShooter.setVelocity(0);
                indexer.setVelocity(-1400);   // max 2800 ~ 3000rpm
            } else {
                intake.setPower(0);
                leftShooter.setPower(0);
                rightShooter.setPower(0);
                indexer.setVelocity(0);
            }
        }
    }

    static class DriveTarget {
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

    boolean at_target(DriveTarget target, Pose2D current_pose) {
        return at_target(target.pose, current_pose, target.position_threshold_mm, target.angular_threshold_degrees);
    }

    void drive_along_path(List<DriveTarget> waypoints, DriveToPose driveToPose) {
        if (waypoints != null && !waypoints.isEmpty()) {
            DriveTarget target = waypoints.get(0);
            if (at_target(target, driveToPose.current_pose)) {
                waypoints.remove(0);
            } else {
                driveToPose.run(target.pose);
            }
        }
    }

    boolean at_target(Pose2D target_pose, Pose2D current_pose, double position_threshold_mm, double angular_threshold_degrees) {
        double dx = Math.abs(target_pose.getX(DistanceUnit.MM) - current_pose.getX(DistanceUnit.MM));
        double dy = Math.abs(target_pose.getY(DistanceUnit.MM) - current_pose.getY(DistanceUnit.MM));
        double dz = Math.abs(AngleUnit.normalizeDegrees(target_pose.getHeading(AngleUnit.DEGREES) - current_pose.getHeading(AngleUnit.DEGREES)));
        return dx < position_threshold_mm && dy < position_threshold_mm && dz < angular_threshold_degrees;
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

    class DriveToPose {
        double vel_x = 0;
        double vel_y = 0;
        Pose2D current_pose;

        void update(Pose2D current_pose, double vel_x, double vel_y) {
            this.current_pose = current_pose;
            this.vel_x = vel_x;
            this.vel_y = vel_y;
        }

        void run(Pose2D target_pose) {
            double current_heading = current_pose.getHeading(AngleUnit.RADIANS);

            double dx = target_pose.getX(DistanceUnit.MM) - current_pose.getX(DistanceUnit.MM);
            double dy = target_pose.getY(DistanceUnit.MM) - current_pose.getY(DistanceUnit.MM);
            double dz = AngleUnit.normalizeRadians(target_pose.getHeading(AngleUnit.RADIANS) - current_heading);

            double forward =  (dx * DRIVE_TO_POSE_DRIVE_KP - vel_x * DRIVE_TO_POSE_DRIVE_KD);
            double right   = -(dy * DRIVE_TO_POSE_DRIVE_KP - vel_y * DRIVE_TO_POSE_DRIVE_KD);
            double rotate  = -(dz * DRIVE_TO_POSE_TURN_KP);

            driveFieldRelative(forward, right, rotate, current_heading);
        }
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