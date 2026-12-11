package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.matrices.OpenGLMatrix;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

@TeleOp(name = "Teleop 1129 Test", group = "Robot")
public class TeleopMain2 extends OpMode {

    enum Alliance {
        RED,
        BLUE,
    }

    static final Alliance alliance = Alliance.BLUE;
    static final boolean USE_INDEXER = true;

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
    Limelight3A limelight;

    // Constants
    static final double PINPOINT_X_POT_OFFSET_LEFT_MM = 104.9;
    static final double PINPOINT_Y_POT_OFFSET_FORWARD_MM = 72.311;

    static final double TURRET_OFFSET_X_MM = -110.737;
    static final double TURRET_OFFSET_Y_MM = 0;
    static final double TURRET_OFFSET_Z_MM = 253;

    static final double TURRET_SERVO_RANGE_DEGREES = 270;
    static final double TURRET_MIN_HEADING_DEGREES = -TURRET_SERVO_RANGE_DEGREES / 2 * (67.0 / 86.0);
    static final double TURRET_MAX_HEADING_DEGREES =  TURRET_SERVO_RANGE_DEGREES / 2 * (67.0 / 86.0);
    static final double TURRET_SERVO_BIAS_DEGREES = -1.5;   // used to compensate assembly error

    static final double INTAKE_SERVO_RANGE_DEGREES = 270;
    static final double INTAKE_SERVO_SHOVEL_DOWN_DEGREES = 125;

    static final double SHOOTER_MOTOR_RAMP_UP_TIME = 4;
    static final double SHOOTER_MOTOR_NEEDS_RAMPING_CURRENT_THRESHOLD = 0.15;
//    static final double SHOOTER_MOTOR_MAX_VELOCITY_TPS = 2400;   // 6000 (rpm) / 60 (sec) * 28 (ppr) * (24 / 28) (gear ratio)
    static final double SHOOTER_MOTOR_MAX_VELOCITY_TPS = 1600;   // based on encoder reading
    // static final double SHOOTER_AT_VELOCITY_TOLERANCE_TPS = 80;
    // 左右飞轮转速都 >= (目标转速 - SHOOTER_ENTER_SHOOT_TOLERANCE_TPS) 时进入 SHOOT 供弹
    static final double SHOOTER_ENTER_SHOOT_TOLERANCE_TPS = 40;
    // SHOOT 状态下任一飞轮转速 < (目标转速 - SHOOTER_EXIT_SHOOT_DROP_TPS) 时退回 ACCELERATE 停供弹回速
    static final double SHOOTER_EXIT_SHOOT_DROP_TPS = 120;
    static final double SHOOTER_AT_SPEED_TIMER_SECONDS = 0.15;
    final PIDFCoefficients SHOOTER_PIDF = new PIDFCoefficients(40, 2, 1, 20);  // default values are 10, 3, 0, 0

    static final double TARGET_AIM_HEADING_TOLERANCE_DEGREES = 1;

    static final float CAMERA_FROM_TURRET_X_MM = 42.095f;
    static final float CAMERA_FROM_TURRET_Y_MM = -131.848f;
    static final float CAMERA_FROM_TURRET_Z_MM = 13.048f;
    static final float CAMERA_PITCH_DEGREES = 45.461f;

    static final OpenGLMatrix TURRET_FROM_CAMERA = turret_from_camera(CAMERA_FROM_TURRET_X_MM, CAMERA_FROM_TURRET_Y_MM, CAMERA_FROM_TURRET_Z_MM, CAMERA_PITCH_DEGREES);

    static final float HIVE_PIVOT_HEIGHT_MM = 1116.5f;
    static final float HIVE_CENTER_TO_CENTER_MM = 647.5f;

    static final VectorF HIVE_PIVOT_RED_FIELD_POSITION_MM  = new VectorF(0,  HIVE_CENTER_TO_CENTER_MM / 2, HIVE_PIVOT_HEIGHT_MM);
    static final VectorF HIVE_PIVOT_BLUE_FIELD_POSITION_MM = new VectorF(0, -HIVE_CENTER_TO_CENTER_MM / 2, HIVE_PIVOT_HEIGHT_MM);

    // These are when the cells are level, not tipped
    static final float HIVE_PIVOT_TO_CELL_Z_MM = (float)DistanceUnit.MM.fromInches(5.622 - 1.498);   // cell center to tag 5.622in, pivot to tag 1.468in
    static final float HIVE_PIVOT_TO_CELL_X_MM = 1090.0f / 2.0f;

    static final double CELL_UP_ANGLE_RADIANS = AngleUnit.RADIANS.fromDegrees(30);
    static final float CELL_POSITION_WHEN_UP_X_MM = HIVE_PIVOT_TO_CELL_X_MM * (float)Math.cos(CELL_UP_ANGLE_RADIANS) - HIVE_PIVOT_TO_CELL_Z_MM * (float)Math.sin(CELL_UP_ANGLE_RADIANS);
    static final float CELL_POSITION_WHEN_UP_Z_MM = HIVE_PIVOT_TO_CELL_X_MM * (float)Math.sin(CELL_UP_ANGLE_RADIANS) + HIVE_PIVOT_TO_CELL_Z_MM * (float)Math.cos(CELL_UP_ANGLE_RADIANS) + HIVE_PIVOT_HEIGHT_MM;
    static final float CELL_POSITION_WHEN_UP_Y_MM = HIVE_CENTER_TO_CENTER_MM / 2;

    static final VectorF CELL_RED0_UP_POSITION_MM  = new VectorF( CELL_POSITION_WHEN_UP_X_MM,  CELL_POSITION_WHEN_UP_Y_MM, CELL_POSITION_WHEN_UP_Z_MM, 1);
    static final VectorF CELL_RED1_UP_POSITION_MM  = new VectorF(-CELL_POSITION_WHEN_UP_X_MM,  CELL_POSITION_WHEN_UP_Y_MM, CELL_POSITION_WHEN_UP_Z_MM, 1);
    static final VectorF CELL_BLUE0_UP_POSITION_MM = new VectorF( CELL_POSITION_WHEN_UP_X_MM, -CELL_POSITION_WHEN_UP_Y_MM, CELL_POSITION_WHEN_UP_Z_MM, 1);
    static final VectorF CELL_BLUE1_UP_POSITION_MM = new VectorF(-CELL_POSITION_WHEN_UP_X_MM, -CELL_POSITION_WHEN_UP_Y_MM, CELL_POSITION_WHEN_UP_Z_MM, 1);

    static final double DRIVE_TO_POSE_DRIVE_KP = 1.0 / 250.0;
    static final double DRIVE_TO_POSE_DRIVE_KD = 0.0007;
    static final double DRIVE_TO_POSE_DRIVE_KF = 0.1;
    static final double DRIVE_TO_POSE_TURN_KP  = 1.0 / 2.0;

    static final double AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM = 200;

    final Pose2D START_POSE_RED0  = new Pose2D(DistanceUnit.MM,  1640,  1620, AngleUnit.DEGREES, 180);
    final Pose2D START_POSE_RED1  = new Pose2D(DistanceUnit.MM, -1640,  1620, AngleUnit.DEGREES, 0);
    final Pose2D START_POSE_BLUE0 = new Pose2D(DistanceUnit.MM,  1640, -1620, AngleUnit.DEGREES, 180);
    final Pose2D START_POSE_BLUE1 = new Pose2D(DistanceUnit.MM, -1640, -1620, AngleUnit.DEGREES, 0);

    final Pose2D HIVE_RED0_POSE  = new Pose2D(DistanceUnit.MM, CELL_RED0_UP_POSITION_MM.get(0), CELL_RED0_UP_POSITION_MM.get(1), AngleUnit.DEGREES, 180);
    final Pose2D HIVE_RED1_POSE  = new Pose2D(DistanceUnit.MM, CELL_RED1_UP_POSITION_MM.get(0), CELL_RED1_UP_POSITION_MM.get(1), AngleUnit.DEGREES, 0);
    final Pose2D HIVE_BLUE0_POSE = new Pose2D(DistanceUnit.MM, CELL_BLUE0_UP_POSITION_MM.get(0), CELL_BLUE0_UP_POSITION_MM.get(1), AngleUnit.DEGREES, 180);
    final Pose2D HIVE_BLUE1_POSE = new Pose2D(DistanceUnit.MM, CELL_BLUE1_UP_POSITION_MM.get(0), CELL_BLUE1_UP_POSITION_MM.get(1), AngleUnit.DEGREES, 0);

    final DriveTarget DRIVE_TARGET_ORIGIN = new DriveTarget(new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0), 2, 2);

    final DriveTarget SCORE_TARGET_RED0  = new DriveTarget(get_zone_pose( 2.6, 0.5, 180), HIVE_RED0_POSE,  200, 30);
    final DriveTarget SCORE_TARGET_RED1  = new DriveTarget(get_zone_pose(-2.6, 0.5,   0), HIVE_RED1_POSE, 200, 30);
    final DriveTarget SCORE_TARGET_BLUE0 = new DriveTarget(get_zone_pose( 2.6, -0.5, 180), HIVE_BLUE0_POSE, 200, 30);
    final DriveTarget SCORE_TARGET_BLUE1 = new DriveTarget(get_zone_pose(-2.6, -0.5,   0), HIVE_BLUE1_POSE, 200, 30);

    final DriveTarget GARDEN_RED  = new DriveTarget(new Pose2D(DistanceUnit.MM, -1300,  1620, AngleUnit.DEGREES, 180), 150, 30);
    final DriveTarget GARDEN_BLUE = new DriveTarget(new Pose2D(DistanceUnit.MM,  1300, -1620, AngleUnit.DEGREES, 0), 150, 30);

    final DriveTarget LOADING_ZONE_NEAR_RED0  = new DriveTarget(get_zone_pose( 2.5,  2.0, 0), 50);
    final DriveTarget LOADING_ZONE_NEAR_RED1  = new DriveTarget(get_zone_pose( 0.5,  2.0, 0), 50);
    final DriveTarget LOADING_ZONE_NEAR_BLUE0 = new DriveTarget(get_zone_pose(-0.5, -2.0, 180), 50);
    final DriveTarget LOADING_ZONE_NEAR_BLUE1 = new DriveTarget(get_zone_pose(-2.5, -2.0, 180), 50);

    final DriveTarget LOADING_ZONE_RED0  = new DriveTarget(get_zone_pose( 2.2,  2.5, 0), 50);
    final DriveTarget LOADING_ZONE_RED1  = new DriveTarget(get_zone_pose( 0.8,  2.5, 0), 50);
    final DriveTarget LOADING_ZONE_BLUE0 = new DriveTarget(get_zone_pose(-0.8, -2.5, 180), 50);
    final DriveTarget LOADING_ZONE_BLUE1 = new DriveTarget(get_zone_pose(-2.2, -2.5, 180), 50);

    final Pose2D FLOWER_POSE_RED0  = get_zone_pose( 3,  1,   0);
    final Pose2D FLOWER_POSE_RED1  = get_zone_pose(-1,  3,  90);
    final Pose2D FLOWER_POSE_BLUE0 = get_zone_pose( 1, -3, -90);
    final Pose2D FLOWER_POSE_BLUE1 = get_zone_pose(-3, -1, 180);

    final DriveTarget DRIVE_NEAR_FLOWER_RED0  = new DriveTarget(get_zone_pose(   2,  1.1,   0), FLOWER_POSE_RED0,  30, 10);
    final DriveTarget DRIVE_NEAR_FLOWER_RED1  = new DriveTarget(get_zone_pose(-1.1,    2,  90), FLOWER_POSE_RED1,  30, 10);
    final DriveTarget DRIVE_NEAR_FLOWER_BLUE0 = new DriveTarget(get_zone_pose( 1.1,   -2, -90), FLOWER_POSE_BLUE0, 30, 10);
    final DriveTarget DRIVE_NEAR_FLOWER_BLUE1 = new DriveTarget(get_zone_pose(  -2, -1.1, 180), FLOWER_POSE_BLUE1, 30, 10);

    final DriveTarget DRIVE_ALIGN_FLOWER_RED0  = new DriveTarget(new Pose2D(DistanceUnit.MM,  1450,   630, AngleUnit.DEGREES,   0), 20, 5);
    final DriveTarget DRIVE_ALIGN_FLOWER_RED1  = new DriveTarget(new Pose2D(DistanceUnit.MM,  -630,  1450, AngleUnit.DEGREES,  90), 20, 5);
    final DriveTarget DRIVE_ALIGN_FLOWER_BLUE0 = new DriveTarget(new Pose2D(DistanceUnit.MM,   630, -1450, AngleUnit.DEGREES, -90), 20, 5);
    final DriveTarget DRIVE_ALIGN_FLOWER_BLUE1 = new DriveTarget(new Pose2D(DistanceUnit.MM, -1450,  -630, AngleUnit.DEGREES, 180), 20, 5);

    final DriveTarget WAIT_SCORE_TARGET_RED0  = new DriveTarget(get_zone_pose( 2.6, 1.6, -135), HIVE_RED0_POSE,  200, 30);
    final DriveTarget WAIT_SCORE_TARGET_BLUE1 = new DriveTarget(get_zone_pose(-2.6, -1.6,   45), HIVE_BLUE1_POSE, 200, 30);

    final Task COLLECT_FLOWER_RED0  = TakePollenFromFlower(DRIVE_NEAR_FLOWER_RED0,  DRIVE_ALIGN_FLOWER_RED0);
    final Task COLLECT_FLOWER_RED1  = TakePollenFromFlower(DRIVE_NEAR_FLOWER_RED1,  DRIVE_ALIGN_FLOWER_RED1);
    final Task COLLECT_FLOWER_BLUE0 = TakePollenFromFlower(DRIVE_NEAR_FLOWER_BLUE0, DRIVE_ALIGN_FLOWER_BLUE0);
    final Task COLLECT_FLOWER_BLUE1 = TakePollenFromFlower(DRIVE_NEAR_FLOWER_BLUE1, DRIVE_ALIGN_FLOWER_BLUE1);

    final Task COLLECT_GARDEN_RED  = TakePollenFromGarden(GARDEN_RED);
    final Task COLLECT_GARDEN_BLUE = TakePollenFromGarden(GARDEN_BLUE);

    final Task PARK_RED0  = ParkAtLoadingZone(LOADING_ZONE_NEAR_RED0, LOADING_ZONE_RED0);
    final Task PARK_RED1  = ParkAtLoadingZone(LOADING_ZONE_NEAR_RED1, LOADING_ZONE_RED1);
    final Task PARK_BLUE0 = ParkAtLoadingZone(LOADING_ZONE_NEAR_BLUE0, LOADING_ZONE_BLUE0);
    final Task PARK_BLUE1 = ParkAtLoadingZone(LOADING_ZONE_NEAR_BLUE1, LOADING_ZONE_BLUE1);

    final Task AUTO_RED_FLOWER0_PARK0 = AutoRedScore(COLLECT_FLOWER_RED0, PARK_RED0);
    final Task AUTO_RED_FLOWER1_PARK0 = AutoRedScore(COLLECT_FLOWER_RED1, PARK_RED0);
    final Task AUTO_RED_FLOWER0_PARK1 = AutoRedScore(COLLECT_FLOWER_RED0, PARK_RED1);
    final Task AUTO_RED_FLOWER1_PARK1 = AutoRedScore(COLLECT_FLOWER_RED1, PARK_RED1);
    final Task AUTO_RED_GARDEN_PARK0  = AutoRedScore(COLLECT_GARDEN_RED,  PARK_RED0);
    final Task AUTO_RED_GARDEN_PARK1  = AutoRedScore(COLLECT_GARDEN_RED,  PARK_RED1);

    final Task AUTO_BLUE_FLOWER0_PARK0 = AutoBlueScore(COLLECT_FLOWER_BLUE0, PARK_BLUE0);
    final Task AUTO_BLUE_FLOWER1_PARK0 = AutoBlueScore(COLLECT_FLOWER_BLUE1, PARK_BLUE0);
    final Task AUTO_BLUE_FLOWER0_PARK1 = AutoBlueScore(COLLECT_FLOWER_BLUE0, PARK_BLUE1);
    final Task AUTO_BLUE_FLOWER1_PARK1 = AutoBlueScore(COLLECT_FLOWER_BLUE1, PARK_BLUE1);
    final Task AUTO_BLUE_GARDEN_PARK0  = AutoBlueScore(COLLECT_GARDEN_BLUE,  PARK_BLUE0);
    final Task AUTO_BLUE_GARDEN_PARK1  = AutoBlueScore(COLLECT_GARDEN_BLUE,  PARK_BLUE1);

    final Task AUTO_RED_WAIT_PARK0  = AutoWaitAndScore(WAIT_SCORE_TARGET_RED0, PARK_RED0);
    final Task AUTO_RED_WAIT_PARK1  = AutoWaitAndScore(WAIT_SCORE_TARGET_RED0, PARK_RED1);
    final Task AUTO_BLUE_WAIT_PARK0 = AutoWaitAndScore(WAIT_SCORE_TARGET_BLUE1, PARK_BLUE0);
    final Task AUTO_BLUE_WAIT_PARK1 = AutoWaitAndScore(WAIT_SCORE_TARGET_BLUE1, PARK_BLUE1);

    final Pose2D GAME_START_POSE = START_POSE_BLUE0;

    //
    // States
    //

    boolean pinpoint_position_is_set = false;
    final State state = new State();
    final AutoDrive auto_drive = new AutoDrive();
    final IntakeShooter intake_shooter = new IntakeShooter();
    final VisionResults vision = new VisionResults();
    final Drivetrain drivetrain = new Drivetrain();
    boolean shovel_is_down = false;
    final AutoRunner auto_runner = new AutoRunner();

    Task AutoWaitAndScore(DriveTarget score_target, Task park) {
        return new SequentialTasks(
                WaitSeconds(15),
                new AutoDriveToTarget(score_target),
                WaitSeconds(0.5),
                new RunShooterVelocitySeconds(950, 3),
                park
            );
    }

    Task ParkAtLoadingZone(DriveTarget park_near, DriveTarget park_align) {
        return new SequentialTasks(
            new AutoDriveToTarget(park_near),
            DriveToPose(park_align)
        );
    }

    Task AutoRedScore(Task collect, Task park) {
        return new SequentialTasks(
                new AutoDriveToTarget(SCORE_TARGET_RED1),
                WaitSeconds(0.5),
                new RunShooterVelocitySeconds(950, 2),
                collect,
                new AutoDriveToTarget(SCORE_TARGET_RED0),
                WaitSeconds(0.5),
                new RunShooterVelocitySeconds(950, 2),
                park
            );
    }

    Task AutoBlueScore(Task collect, Task park) {
        return new SequentialTasks(
                new AutoDriveToTarget(SCORE_TARGET_BLUE0),
                WaitSeconds(0.5),
                new RunShooterVelocitySeconds(950, 2),
                collect,
                new AutoDriveToTarget(SCORE_TARGET_BLUE1),
                WaitSeconds(0.5),
                new RunShooterVelocitySeconds(950, 2),
                park
            );
    }

    Task TakePollenFromGarden(DriveTarget garden) {
        return new SequentialTasks(
                new AutoDriveToTarget(garden),
                new RunSeconds(3, () -> {
                    drivetrain.drive_request(0.3, 0.1, 0);
                    intake_shooter.intake_request_start();
                })
        );
    }

    Task TakePollenFromFlower(DriveTarget drive_near, DriveTarget drive_align) {
        return new SequentialTasks(
                new AutoDriveToTarget(drive_near),
                new RunOnce(() -> shovel_down()),
                WaitSeconds(0.5),
                new WithDeadline(DriveToPose(drive_align), 2),
                WaitSeconds(2),
                DriveSeconds(0.5, -0.4, 0, 0),
//                DriveSeconds(0.8, 0.2, 0, 0),
                new RunOnce(() -> shovel_up())
        );
    }

    Task DriveToPose(DriveTarget target) {
        return new RunUntil(() -> drive_to_pose(target), () -> {
            boolean at_target = at_target(target, state.robot_pose);
            telemetry.addData("Drive at target", at_target);
            telemetry.addData("target", "%f, %f, %f",  target.pose.getX(DistanceUnit.MM), target.pose.getY(DistanceUnit.MM), target.pose.getHeading(AngleUnit.DEGREES));
            return at_target;
        });
    }

    boolean is_blocked() {
        telemetry.addData("power", "x %f, y %f, sum %f", drivetrain.last_forward, drivetrain.last_right, Math.hypot(drivetrain.last_forward, drivetrain.last_right));
        telemetry.addData("vel", "x %f, y %f, sum %f", state.vel_x, state.vel_y, Math.hypot(state.vel_x, state.vel_y));
        return Math.hypot(drivetrain.last_forward, drivetrain.last_right) > 0.1 &&
            Math.hypot(state.vel_x, state.vel_y) < 5;
    }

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
        double d_left_current = 0;
        double vel_x = 0;
        double vel_y = 0;
        Pose2D robot_pose;
        double heading_degrees = 0;
        double d_heading_degrees = 0;

        double prev_time = 0;
        int left_shooter_prev_ticks = 0;
        int right_shooter_prev_ticks = 0;
        double prev_left_current = 0;
        double prev_heading_degrees = Double.NaN;

        void update() {
            pinpoint.update();

            dt = prev_time != 0 ? time - prev_time : 0;

            int left_shooter_ticks  = leftShooter.getCurrentPosition();
            int right_shooter_ticks = rightShooter.getCurrentPosition();
            double left_current = leftShooter.getCurrent(CurrentUnit.AMPS);

            if (dt != 0) {
                left_shooter_tps  = (left_shooter_ticks  - left_shooter_prev_ticks)  / dt;
                right_shooter_tps = (right_shooter_ticks - right_shooter_prev_ticks) / dt;
            } else {
                left_shooter_tps = 0;
                right_shooter_tps = 0;
            }

            vel_x = pinpoint.getVelX(DistanceUnit.MM);
            vel_y = pinpoint.getVelY(DistanceUnit.MM);
            robot_pose = pinpoint.getPosition();
            heading_degrees = robot_pose.getHeading(AngleUnit.DEGREES);
            d_heading_degrees = Double.isNaN(prev_heading_degrees) ? 0 : heading_degrees - prev_heading_degrees;

            d_left_current = left_current - prev_left_current;

            prev_time = time;
            left_shooter_prev_ticks  = left_shooter_ticks;
            right_shooter_prev_ticks = right_shooter_ticks;
            prev_left_current = left_current;
            prev_heading_degrees = heading_degrees;
        }
    }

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

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        frontLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        indexer.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        indexer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

//        PIDFCoefficients pidf_left  = leftShooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
//        PIDFCoefficients pidf_right = rightShooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
//        telemetry.addData("pidf left", pidf_left);
//        telemetry.addData("pidf right", pidf_right);

        leftShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);
        rightShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);

        turret_set_angle_degrees(0);
        shovel_up();

        // init pinpoint
        pinpoint.setOffsets(PINPOINT_X_POT_OFFSET_LEFT_MM, PINPOINT_Y_POT_OFFSET_FORWARD_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        limelight.pipelineSwitch(0);
        limelight.start();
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
        // pre ramp up the shooter
        leftShooter.setVelocity(950);
        rightShooter.setVelocity(950);
    }

    @Override
    public void loop() {
        Gamepad gamepad = gamepad1;
        loop_update_state_variables();

        auto_runner.run_with_condition(gamepad.a, AUTO_BLUE_FLOWER0_PARK0);
        auto_runner.run_with_condition(gamepad.b, AUTO_BLUE_FLOWER1_PARK1);
        auto_runner.run_with_condition(gamepad.x, AUTO_BLUE_GARDEN_PARK0);
        auto_runner.run_with_condition(gamepad.y, COLLECT_GARDEN_BLUE);

        if (auto_runner.current_auto == null) {
            if (gamepad.left_bumper) {
                intake_shooter.intake_request_start();
            }

            if (gamepad.a) {
                shovel_down();
            } else {
                shovel_up();
            }

            shooter_run_with_condition(gamepad.right_bumper, 950);

            if (!auto_drive.is_running()) {
                joystick_drive(gamepad, false);
            }
        }

        turret_aim_at_target();
        intake_shooter.apply_motor_control();
        drivetrain.apply_motor_control();
    }

    void loop_update_state_variables() {
        state.update();
        if (state.robot_pose == null) {
            return;
        }

        telemetry.addData("t", time);
        telemetry.addData("left shooter TPS", state.left_shooter_tps);
        telemetry.addData("left velocity TPS", leftShooter.getVelocity());
        telemetry.addData("right shooter TPS", state.right_shooter_tps);
        telemetry.addData("right velocity TPS", rightShooter.getVelocity());
        telemetry.addData("d left current", state.d_left_current);
        telemetry.addData("robot pose", "%f, %f, %f", state.robot_pose.getX(DistanceUnit.MM), state.robot_pose.getY(DistanceUnit.MM), state.robot_pose.getHeading(AngleUnit.DEGREES));

        vision.turret_bearing_degrees = vision_update_turret_bearing_degrees();
    }

    public class AutoRunner {
        Task current_auto = null;

        void run_with_condition(boolean condition, Task auto) {
            if (condition) {
                boolean start = current_auto != auto;
                if (start) {
                    current_auto = auto;
                }
                auto.run(start);
            } else if (current_auto == auto) {
                current_auto = null;
                auto_drive.stop();
                shovel_up();
            }
        }
    }

    static class VisionResults {
        double turret_bearing_degrees = Double.NaN;
    }

    double vision_update_turret_bearing_degrees() {
        LLResult result = limelight.getLatestResult();
        if (result.isValid()) {
            double captureLatency = result.getCaptureLatency();
            double targetingLatency = result.getTargetingLatency();

            int[] opening_from_camera_counts = new int[TagCluster.ALL.length];

            VectorF[] opening_from_cameras = new VectorF[TagCluster.ALL.length];
            opening_from_cameras[TagCluster.RED_SCORING.ordinal()]   = new VectorF(0, 0, 0, 1);
            opening_from_cameras[TagCluster.RED_AUDIENCE.ordinal()]  = new VectorF(0, 0, 0, 1);
            opening_from_cameras[TagCluster.BLUE_SCORING.ordinal()]  = new VectorF(0, 0, 0, 1);
            opening_from_cameras[TagCluster.BLUE_AUDIENCE.ordinal()] = new VectorF(0, 0, 0, 1);

            telemetry.addData("LL Latency", captureLatency + targetingLatency);
            List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();
            for (LLResultTypes.FiducialResult fr : fiducialResults) {
                Pose3D target_pose = fr.getTargetPoseCameraSpace();

                VectorF offset = get_tag_offset_to_cell_opening(fr.getFiducialId());

                telemetry.addData("Fiducial", "ID: %d, Family: %s, tx: %.2f, ty: %.2f",
                        fr.getFiducialId(), fr.getFamily(), fr.getTargetXDegrees(), fr.getTargetYDegrees());
                if (offset == null) continue;


                OpenGLMatrix cameraFromTag = pose_to_matrix_mm(target_pose);
                // Team offsets define +Z into the tag/cell; Limelight target-space
                // +Z points outward from the tag face. Convert that axis sign here.
                OpenGLMatrix tagFromOpening = OpenGLMatrix.translation(offset.get(0), offset.get(1), -offset.get(2));
                OpenGLMatrix cameraFromOpening = cameraFromTag.multiplied(tagFromOpening);
                VectorF openingCamera = cameraFromOpening.multiplied(new VectorF(0, 0, 0, 1));

                TagCluster cluster = match_tag_cluster(fr.getFiducialId());
                opening_from_cameras[cluster.ordinal()].add(openingCamera);
                opening_from_camera_counts[cluster.ordinal()]++;

                telemetry.addData("Opening camera (mm)", "x %.1f, y %.1f, z %.1f",
                        openingCamera.get(0), openingCamera.get(1), openingCamera.get(2));
            }

            TagCluster matching_cluster;
            if (alliance == Alliance.RED) {
                matching_cluster = state.robot_pose.getX(DistanceUnit.MM) > 0 ? TagCluster.RED_SCORING : TagCluster.RED_AUDIENCE;
            } else {
                matching_cluster = state.robot_pose.getX(DistanceUnit.MM) > 0 ? TagCluster.BLUE_SCORING : TagCluster.BLUE_AUDIENCE;
            }

            for (TagCluster i: TagCluster.ALL) {
                int detection_count = opening_from_camera_counts[i.ordinal()];
                if (detection_count > 0) {
                    VectorF opening_from_camera = opening_from_cameras[i.ordinal()];
                    opening_from_camera.multiply(1.0f / detection_count);

                    VectorF openingTurret = TURRET_FROM_CAMERA.multiplied(opening_from_camera);
                    double horizontalDistanceMm = Math.hypot(openingTurret.get(0), openingTurret.get(1));
                    double bearingDegrees = Math.toDegrees(Math.atan2(openingTurret.get(1), openingTurret.get(0)));

                    if (i == matching_cluster) {
                        return bearingDegrees;
                    }

                    VectorF opening_field_position = get_cluster_cell_up_position(i);

                    telemetry.addData("Cell field", opening_field_position);
                    telemetry.addData("Opening turret (mm)", "x %.1f, y %.1f, z %.1f",
                            openingTurret.get(0), openingTurret.get(1), openingTurret.get(2));
                    telemetry.addData("Opening Z + turret Z", openingTurret.get(2) + TURRET_OFFSET_Z_MM);
                    telemetry.addData("Aim from turret", "distance %.1f mm, angle %.2f deg",
                            horizontalDistanceMm, bearingDegrees);
                }
            }
        }

        return Double.NaN;
    }

    static OpenGLMatrix turret_from_camera(float x_mm, float y_mm, float z_mm, float pitch_degrees) {
        OpenGLMatrix position = OpenGLMatrix.translation(x_mm, y_mm, z_mm);
        // CAMERA_PITCH_DEGREES is the physical upward tilt of the camera's
        // optical axis. OpenGLMatrix's positive Y rotation tips +X forward
        // toward -Z, so negate it to map camera forward toward turret +Z.
        OpenGLMatrix pitch = OpenGLMatrix.rotation(AngleUnit.DEGREES, -pitch_degrees, 0, 1, 0);
        return position.multiplied(pitch).multiplied(camera_axes_to_turret());
    }

    static OpenGLMatrix camera_axes_to_turret() {
        OpenGLMatrix m = OpenGLMatrix.identityMatrix();
        // Columns map camera X,Y,Z basis vectors into turret X,Y,Z.
        m.put(0, 0, 0);  m.put(0, 1, 0);  m.put(0, 2, 1);
        m.put(1, 0, -1); m.put(1, 1, 0);  m.put(1, 2, 0);
        m.put(2, 0, 0);  m.put(2, 1, -1); m.put(2, 2, 0);
        return m;
    }

    enum TagCluster {
        RED_SCORING,
        RED_AUDIENCE,
        BLUE_SCORING,
        BLUE_AUDIENCE;

        static final TagCluster[] ALL = values();
    }

    TagCluster match_tag_cluster(int id) {
        if (id >= 30 && id <= 33) {
            return TagCluster.RED_SCORING;
        }
        if (id >= 34 && id <= 37) {
            return TagCluster.RED_AUDIENCE;
        }
        if (id >= 38 && id <= 41) {
            return TagCluster.BLUE_AUDIENCE;
        }
        if (id >= 42 && id <= 45) {
            return TagCluster.BLUE_SCORING;
        }
        return null;
    }

    static final float TAG0_OFFSET_X_MM = (float) DistanceUnit.MM.fromInches(6.50);
    static final float TAG1_OFFSET_X_MM = (float) DistanceUnit.MM.fromInches(2.75);
    static final float TAG_OFFSET_Y_MM  = (float) DistanceUnit.MM.fromInches(7.1874);
    static final float TAG_OFFSET_Z_MM  = (float) DistanceUnit.MM.fromInches(5.622);

    VectorF get_cluster_cell_up_position(TagCluster cluster) {
        switch (cluster) {
            case RED_SCORING:   return CELL_RED0_UP_POSITION_MM;
            case RED_AUDIENCE:  return CELL_RED1_UP_POSITION_MM;
            case BLUE_SCORING:  return CELL_BLUE0_UP_POSITION_MM;
            case BLUE_AUDIENCE: return CELL_BLUE1_UP_POSITION_MM;
        }
        return null;
    }

    // These offsets are in tag space, x -> right, y -> down, z -> into the tag
    VectorF get_tag_offset_to_cell_opening(int id) {
        TagCluster cluster = match_tag_cluster(id);
        if (cluster == null) return null;
        int tag_index;
        switch (cluster) {
            case RED_SCORING:       tag_index = id - 30;    break;
            case RED_AUDIENCE:      tag_index = id - 34;    break;
            case BLUE_AUDIENCE:     tag_index = id - 38;    break;
            case BLUE_SCORING:      tag_index = id - 42;    break;
            default: return null;
        };

        switch (tag_index) {
            case 0:
                return new VectorF( TAG0_OFFSET_X_MM, -TAG_OFFSET_Y_MM, TAG_OFFSET_Z_MM);
            case 1:
                return new VectorF( TAG1_OFFSET_X_MM, -TAG_OFFSET_Y_MM, TAG_OFFSET_Z_MM);
            case 2:
                return new VectorF(-TAG1_OFFSET_X_MM, -TAG_OFFSET_Y_MM, TAG_OFFSET_Z_MM);
            case 3:
                return new VectorF(-TAG0_OFFSET_X_MM, -TAG_OFFSET_Y_MM, TAG_OFFSET_Z_MM);
            default:
                return null;
        }
    }

    /**
     * Converts Limelight targetPoseCameraSpace to FTC homogeneous coordinates.
     * Limelight reports translation in meters; this OpMode's offsets use mm.
     * Limelight camera/target axes are +X right, +Y down, +Z forward/out.

     * Limelight publishes the target pose as (x,y,z,pitch,yaw,roll), while the FTC
     * YawPitchRollAngles accessors name rotations by axis: roll about X, pitch
     * about Y, yaw about Z. FTC EXTRINSIC XYZ therefore takes (roll,pitch,yaw),
     * not the Limelight wire order. This is equivalent to yaw-pitch-roll about
     * the fixed camera axes. Translation remains the reported camera-space XYZ.
     */
    OpenGLMatrix pose_to_matrix_mm(Pose3D pose) {
        Position p = pose.getPosition().toUnit(DistanceUnit.MM);
        YawPitchRollAngles ypr = pose.getOrientation();
        OpenGLMatrix rotation = Orientation.getRotationMatrix(
                AxesReference.EXTRINSIC,
                AxesOrder.XYZ,
                AngleUnit.DEGREES,
                (float) ypr.getRoll(AngleUnit.DEGREES),
                (float) ypr.getPitch(AngleUnit.DEGREES),
                (float) ypr.getYaw(AngleUnit.DEGREES));
        OpenGLMatrix translation = OpenGLMatrix.translation(
                (float) p.x, (float) p.y, (float) p.z);
        return translation.multiplied(rotation);
    }

    VectorF position_to_vec4_mm(Position position) {
        position = position.toUnit(DistanceUnit.MM);
        return new VectorF((float)position.x, (float)position.y, (float)position.z, 1);
    }

    /*
    final ArrayList<AprilTagClusterMemberMetadata> CLUSTER_RED_SCORING_INCHES   = getBioBuzzCluster(30);
    final ArrayList<AprilTagClusterMemberMetadata> CLUSTER_RED_AUDIENCE_INCHES  = getBioBuzzCluster(34);
    final ArrayList<AprilTagClusterMemberMetadata> CLUSTER_BLUE_AUDIENCE_INCHES = getBioBuzzCluster(38);
    final ArrayList<AprilTagClusterMemberMetadata> CLUSTER_BLUE_SCORING_INCHES  = getBioBuzzCluster(42);

    // stores the tag offsets from cell opening in inches
    private static ArrayList<AprilTagClusterMemberMetadata> getBioBuzzCluster(int firstID) {
        final double tagSize = 3.25;
        final float  offsetY = 7.1874f;
        final float  offsetZ = -5.622f;

        final VectorF TagL1 = new VectorF(-6.50f, offsetY, offsetZ);
        final VectorF TagL2 = new VectorF(-2.75f, offsetY, offsetZ);
        final VectorF TagR1 = new VectorF( 2.75f, offsetY, offsetZ);
        final VectorF TagR2 = new VectorF( 6.50f, offsetY, offsetZ);

        ArrayList<AprilTagClusterMemberMetadata> cluster = new ArrayList<>();

        cluster.add(new AprilTagClusterMemberMetadata(firstID, TagL1, tagSize));
        cluster.add(new AprilTagClusterMemberMetadata(firstID + 1, TagL2, tagSize));
        cluster.add(new AprilTagClusterMemberMetadata(firstID + 2, TagR1, tagSize));
        cluster.add(new AprilTagClusterMemberMetadata(firstID + 3, TagR2, tagSize));

        return cluster;
    }
     */

    void shovel_set_position_degrees(double degrees) {
        if (degrees >= 0 && degrees <= INTAKE_SERVO_RANGE_DEGREES) {
            intakeServo.setPosition(degrees / INTAKE_SERVO_RANGE_DEGREES);
        }
    }

    void shovel_up() {
        shovel_is_down = false;
        shovel_set_position_degrees(0);
    }

    void shovel_down() {
        shovel_is_down = true;
        shovel_set_position_degrees(INTAKE_SERVO_SHOVEL_DOWN_DEGREES);
    }

    void joystick_drive(Gamepad gamepad, boolean do_aiming) {
        double x; // = -gamepad.left_stick_y;
        double y; // =  gamepad.left_stick_x;

        // alliance based control
        if (alliance == Alliance.RED) {
            x = -gamepad.left_stick_x;
            y = -gamepad.left_stick_y;
        } else {
            x = gamepad.left_stick_x;
            y = gamepad.left_stick_y;
        }
        if (do_aiming) {
            Pose2D target = get_score_aim_target();
            drive_field_relative_aiming_at_target(x, y, target.getX(DistanceUnit.MM), target.getY(DistanceUnit.MM), state.robot_pose);
        } else {
            double z =  gamepad.right_stick_x;
            driveFieldRelative(x, y, z*z*z, state.robot_pose.getHeading(AngleUnit.RADIANS));
        }
    }

    Task WaitSeconds(double seconds) {
        return new RunSeconds(seconds, () -> {});
    }

    Task RunIntakeSeconds(double seconds) {
        return new RunSeconds(seconds, () -> intake_shooter.intake_request_start());
    }

    Task DriveSeconds(double seconds, double forward, double right, double rotate) {
        return new RunSeconds(seconds, () -> drivetrain.drive_request(forward, right, rotate));
    }

    
    static class OnlyWhile implements Task {
        final Task task;
        final BooleanSupplier condition;

        OnlyWhile(Task task, BooleanSupplier condition) {
            this.task = task;
            this.condition = condition;
        }

        public boolean run(boolean start) {
            if (condition.getAsBoolean()) {
                return task.run(start);
            }
            return true;
        }
    }

    static class WithDeadline implements Task {
        final Task task;
        final double seconds;
        final ElapsedTime timer = new ElapsedTime();

        WithDeadline(Task task, double seconds) {
            this.task = task;
            this.seconds = seconds;
        }

        public boolean run(boolean start) {
            if (start) timer.reset();
            return timer.seconds() > seconds || task.run(start);
        }
    }

    static class RunOnce implements Task {
        Runnable run;

        RunOnce(Runnable run) {
            this.run = run;
        }

        public boolean run(boolean start) {
            run.run();
            return true;
        }
    }

    static class RunUntil implements Task {
        Runnable run;
        BooleanSupplier conditon;

        RunUntil(Runnable run, BooleanSupplier condition) {
            this.run = run;
            this.conditon = condition;
        }

        public boolean run(boolean start) {
            if (conditon.getAsBoolean()) return true;
            run.run();
            return false;
        }
    }

    class AutoDriveToTarget implements Task {
        final DriveTarget target;

        AutoDriveToTarget(DriveTarget target) {
            this.target = target;
        }

        public boolean run(boolean start) {
            if (start) auto_drive.set_target(target);
            if (at_target(target, state.robot_pose)) {
                auto_drive.stop();
                return true;
            }
            auto_drive.run();
            return false;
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
                if (can_shoot()) {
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

    class RunSeconds implements Task {
        final ElapsedTime timer = new ElapsedTime();
        final double seconds;
        final Runnable run;

        RunSeconds(double seconds, Runnable run) {
            this.seconds = seconds;
            this.run = run;
        }

        public boolean run(boolean start) {
            if (start) timer.reset();
            run.run();
            return timer.seconds() > seconds;
        }
    }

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

    double distance_mm(Pose2D p0, Pose2D p1) {
        double x0 = p0.getX(DistanceUnit.MM);
        double y0 = p0.getY(DistanceUnit.MM);
        double x1 = p1.getX(DistanceUnit.MM);
        double y1 = p1.getY(DistanceUnit.MM);
        return Math.hypot(x0-x1, y0-y1);
    }

    void shooter_run_with_condition(boolean condition, double velocity) {
        if (condition) {
            intake_shooter.shooter_set_velocity(velocity);
        } else if (velocity == intake_shooter.shooter_velocity_tps) {
            intake_shooter.shooter_set_velocity(0);
        }
    }

    Pose2D get_score_aim_target() {
        if (alliance == Alliance.RED) {
            return state.robot_pose.getX(DistanceUnit.MM) > 0 ? HIVE_RED0_POSE : HIVE_RED1_POSE;
        } else {
            return state.robot_pose.getX(DistanceUnit.MM) > 0 ? HIVE_BLUE0_POSE : HIVE_BLUE1_POSE;
        }
    }

    void turret_aim_at_target() {
        turret_set_angle_degrees(get_turret_bearing_degrees());
    }

    double get_turret_bearing_degrees() {
        if (!Double.isNaN(vision.turret_bearing_degrees)) {
            return vision.turret_bearing_degrees;
        }

        double robot_heading_degrees = state.robot_pose.getHeading(AngleUnit.DEGREES);
        Pose2D target_pose = get_score_aim_target();
        Pose2D turret_pose = turret_get_pose(AngleUnit.RADIANS.fromDegrees(robot_heading_degrees));
        double target_field_heading_degrees = AngleUnit.DEGREES.fromRadians(
                get_field_relative_heading_from_pose_radians(turret_pose, target_pose.getX(DistanceUnit.MM), target_pose.getY(DistanceUnit.MM)));
        double turret_position_from_drive_train = AngleUnit.normalizeDegrees(target_field_heading_degrees - robot_heading_degrees);
        telemetry.addData("turret pose(drivetrain)", turret_position_from_drive_train);
        telemetry.addData("turret pose(vision)", vision.turret_bearing_degrees);
        return turret_position_from_drive_train;
    }

    boolean can_shoot() {
        boolean at_velocity = intake_shooter.shooter_at_target_velocity();
        boolean aimed_at = Math.abs(get_turret_bearing_degrees() - turret_get_heading_degrees()) < TARGET_AIM_HEADING_TOLERANCE_DEGREES;
        telemetry.addData("at velocity", at_velocity);
        telemetry.addData("aimed at", aimed_at);
        return at_velocity && aimed_at;
    }

    void turret_set_angle_degrees(double degrees) {
        degrees += TURRET_SERVO_BIAS_DEGREES;
        if (degrees >= TURRET_MIN_HEADING_DEGREES && degrees <= TURRET_MAX_HEADING_DEGREES) {
            double output = (degrees - TURRET_MIN_HEADING_DEGREES) / (TURRET_MAX_HEADING_DEGREES - TURRET_MIN_HEADING_DEGREES);
            turretServo.setPosition(output);
        }
    }

    double get_shooter_velocity_from_target_distance(double distance_mm) {
        // TODO: not implemented
        return 0;
    }

    double turret_get_heading_radians() {
        return AngleUnit.RADIANS.fromDegrees(turret_get_heading_degrees());
    }

    double turret_get_heading_degrees() {
        double pos = turretServo.getPosition();
        double position_degrees = TURRET_MIN_HEADING_DEGREES + pos * (TURRET_MAX_HEADING_DEGREES - TURRET_MIN_HEADING_DEGREES);
        position_degrees -= TURRET_SERVO_BIAS_DEGREES;
        return position_degrees;
    }

    Pose2D turret_get_pose(double robot_heading_radians) {
        double cos = Math.cos(robot_heading_radians);
        double sin = Math.sin(robot_heading_radians);
        double x = state.robot_pose.getX(DistanceUnit.MM) + TURRET_OFFSET_X_MM * cos - TURRET_OFFSET_Y_MM * sin;
        double y = state.robot_pose.getY(DistanceUnit.MM) + TURRET_OFFSET_X_MM * sin + TURRET_OFFSET_Y_MM * cos;
        return new Pose2D(DistanceUnit.MM, x, y, AngleUnit.RADIANS, robot_heading_radians + turret_get_heading_radians());
    }

    void drive_field_relative_aiming_at_target(double forward, double right, double target_x_mm, double target_y_mm, Pose2D robot_pose) {
        double target_heading = get_field_relative_heading_from_pose_radians(robot_pose, target_x_mm, target_y_mm);
        double robot_heading_radians = robot_pose.getHeading(AngleUnit.RADIANS);
        double dz = AngleUnit.normalizeRadians(target_heading - robot_heading_radians);
        driveFieldRelative(forward, right, -dz * DRIVE_TO_POSE_TURN_KP, robot_heading_radians);
    }

    class AutoDrive {
        DriveTarget current_target = null;
        List<DriveTarget> current_path = null;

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
                stop();
            }
        }

        boolean is_running() {
            return current_target != null;
        }

        void stop() {
            current_target = null;
        }

        void run() {
            if (!is_running()) return;
            drive_to_pose(get_next_target());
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
//                waypoints.add(new DriveTarget(get_zone_pose(target_zone.x, target_zone.y, target_heading_degrees), AUTO_DRIVE_PATH_INTERMEDIATE_POSITION_THRESHOLD_MM));
            }

            waypoints.add(target); // add the final target

            return waypoints;
        }
    }

    class IntakeShooter {
        boolean intake_requested = false;
        double shooter_velocity_tps = -1;
        boolean shooter_needs_ramping = false;
        boolean is_shooting = false;
        final ElapsedTime shooter_start_timer = new ElapsedTime();
        final ElapsedTime at_speed_timer = new ElapsedTime();

        void intake_request_start() {
            intake_requested = true;
        }

        boolean shooter_is_running() {
            return shooter_velocity_tps > 0;
        }

        void shooter_set_velocity(double velocity_tps) {
            if (!shooter_is_running()) {
                shooter_start_timer.reset();
                shooter_needs_ramping = false;
            }
            shooter_velocity_tps = velocity_tps;
        }

        boolean shooter_at_target_velocity() {
            double left_tps = leftShooter.getVelocity();
            double right_tps = rightShooter.getVelocity();
            if (is_shooting) {
                double exit_tps = shooter_velocity_tps - SHOOTER_EXIT_SHOOT_DROP_TPS;
                if (left_tps < exit_tps || right_tps < exit_tps) {
                    is_shooting = false;
                }
            } else {
                double enter_tps = shooter_velocity_tps - SHOOTER_ENTER_SHOOT_TOLERANCE_TPS;
                if (left_tps >= enter_tps && right_tps >= enter_tps) {
                    if (at_speed_timer.seconds() > SHOOTER_AT_SPEED_TIMER_SECONDS) {
                        is_shooting = true;
                    }
                } else {
                    at_speed_timer.reset();
                }
            }
            return is_shooting;
        }

        void apply_motor_control() {
            if (shooter_is_running()) {
                double run_time = shooter_start_timer.seconds();

                if (run_time < 0.1) {
                    // intake.setPower(-1);    // 理球
                    intake.setPower(0);    // 使用indexer时不用理球
                } else if (!can_shoot() ) {
                    intake.setPower(0);     // 停
                } else {
                    intake.setPower(1);     // 供球
                }

                if (USE_INDEXER) {
                    if (run_time < 0.1) {
                        indexer.setVelocity(-2800);
                    } else if (!can_shoot()) {
                        indexer.setVelocity(0);
                    } else {
                        indexer.setVelocity(2800);
                    }
                }

                leftShooter.setVelocity(shooter_velocity_tps);
                rightShooter.setVelocity(shooter_velocity_tps);
            } else if (intake_requested || shovel_is_down) {
                intake.setPower(1);
                if (USE_INDEXER) {
//                    leftShooter.setVelocity(0);
//                    rightShooter.setVelocity(0);
                    indexer.setVelocity(0);
//                    indexer.setVelocity(-1400);   // max 2800 at ~3000rpm
                } else {
                    leftShooter.setVelocity(-500);
                    rightShooter.setVelocity(-500);
                }
            } else {
                intake.setPower(0);
//                leftShooter.setPower(0);
//                rightShooter.setPower(0);
                indexer.setVelocity(0);
            }
            intake_requested = false;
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

    void drive_to_pose(DriveTarget target) {
        if (target.aim_at != null) {
            drive_to_pose_while_aiming_at_target(target.pose, target.aim_at);
        } else {
            drive_to_pose(target.pose);
        }
    }

    void drive_to_pose(Pose2D target_pose) {
        double current_heading = state.robot_pose.getHeading(AngleUnit.RADIANS);

        double dx = target_pose.getX(DistanceUnit.MM) - state.robot_pose.getX(DistanceUnit.MM);
        double dy = target_pose.getY(DistanceUnit.MM) - state.robot_pose.getY(DistanceUnit.MM);
        double dz = AngleUnit.normalizeRadians(target_pose.getHeading(AngleUnit.RADIANS) - current_heading);
        double forward =  (dx * DRIVE_TO_POSE_DRIVE_KP - state.vel_x * DRIVE_TO_POSE_DRIVE_KD + Math.copySign(DRIVE_TO_POSE_DRIVE_KF, dx));
        double right   = -(dy * DRIVE_TO_POSE_DRIVE_KP - state.vel_y * DRIVE_TO_POSE_DRIVE_KD + Math.copySign(DRIVE_TO_POSE_DRIVE_KF, dy));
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

    class Drivetrain {
        double forward = 0;
        double right = 0;
        double rotate = 0;

        double last_forward = 0;
        double last_right = 0;
        double last_rotate = 0;

        void drive_request(double forward, double right, double rotate) {
            this.forward = forward;
            this.right = right;
            this.rotate = rotate;
        }

        void apply_motor_control() {
            drive(forward, right, rotate);
            last_forward = forward;
            last_right = right;
            last_rotate = rotate;

            forward = 0;
            right = 0;
            rotate = 0;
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
        drivetrain.drive_request(newForward, newRight, rotate);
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