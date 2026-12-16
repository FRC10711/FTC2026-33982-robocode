package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class AutoBase extends OpMode {
    final RobotContainer robot;
    final Pose2D game_start_pose;
    RobotContainer.Task auto;

    AutoBase(RobotContainer.Alliance alliance, Pose2D game_start_pose) {
        robot = new RobotContainer(alliance, this);
        this.game_start_pose = game_start_pose;
    }

    void set_auto(RobotContainer.Task auto) {
        this.auto = auto;
    }

    @Override
    public void init() {
        robot.init_hardware();
        robot.reset_imu();
    }

    @Override
    public void init_loop() {
        robot.loop_update_state_variables();
        robot.imu_wait_and_set_start_position(game_start_pose);
    }

    @Override
    public void start() {
        robot.start_shooter();
        auto.run(true);
    }

    @Override
    public void loop() {
        robot.loop_update_state_variables();
        auto.run(false);
        robot.update_controls();
    }
}

@Autonomous(name="红 - 右侧花 - 停右侧", group="Robot") class AutoRedFlower1Park1 extends AutoBase { AutoRedFlower1Park1() { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED1); set_auto(robot.AUTO_RED_FLOWER0_PARK1); } }
@Autonomous(name="红 - 右侧花 - 停左侧", group="Robot") class AutoRedFlower1Park0 extends AutoBase { AutoRedFlower1Park0() { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED1); set_auto(robot.AUTO_RED_FLOWER0_PARK0); } }
@Autonomous(name="红 - 左侧花 - 停右侧", group="Robot") class AutoRedFlower0Park1 extends AutoBase { AutoRedFlower0Park1() { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED1); set_auto(robot.AUTO_RED_FLOWER1_PARK1); } }
@Autonomous(name="红 - 左侧花 - 停左侧", group="Robot") class AutoRedFlower0Park0 extends AutoBase { AutoRedFlower0Park0() { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED1); set_auto(robot.AUTO_RED_FLOWER1_PARK0); } }
@Autonomous(name="红 - 花园 - 停右侧", group="Robot") class AutoRedGardenPark1 extends AutoBase { AutoRedGardenPark1() { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED1); set_auto(robot.AUTO_RED_GARDEN_PARK1); } }
@Autonomous(name="红 - 花园 - 停左侧", group="Robot") class AutoRedGardenPark0 extends AutoBase { AutoRedGardenPark0() { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED1); set_auto(robot.AUTO_RED_GARDEN_PARK0); } }
@Autonomous(name="红 - 等待 - 停右侧", group="Robot") class AutoRedWaitPark1   extends AutoBase { AutoRedWaitPark1()   { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED0); set_auto(robot.AUTO_RED_WAIT_PARK1); } }
@Autonomous(name="红 - 等待 - 停左侧", group="Robot") class AutoRedWaitPark0   extends AutoBase { AutoRedWaitPark0()   { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED0); set_auto(robot.AUTO_RED_WAIT_PARK0); } }
@Autonomous(name="红 - 直接停左侧", group="Robot")    class AutoRedDirectPark0 extends AutoBase { AutoRedDirectPark0() { super(RobotContainer.Alliance.RED, RobotContainer.START_POSE_RED0); set_auto(robot.AUTO_RED_DIRECT_PARK); } }

@Autonomous(name="蓝 - 右侧花 - 停右侧", group="Robot") class AutoBlueFlower0Park0 extends AutoBase { AutoBlueFlower0Park0() { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE0); set_auto(robot.AUTO_BLUE_FLOWER0_PARK0); } }
@Autonomous(name="蓝 - 右侧花 - 停左侧", group="Robot") class AutoBlueFlower0Park1 extends AutoBase { AutoBlueFlower0Park1() { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE0); set_auto(robot.AUTO_BLUE_FLOWER0_PARK1); } }
@Autonomous(name="蓝 - 左侧花 - 停右侧", group="Robot") class AutoBlueFlower1Park0 extends AutoBase { AutoBlueFlower1Park0() { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE0); set_auto(robot.AUTO_BLUE_FLOWER1_PARK0); } }
@Autonomous(name="蓝 - 左侧花 - 停左侧", group="Robot") class AutoBlueFlower1Park1 extends AutoBase { AutoBlueFlower1Park1() { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE0); set_auto(robot.AUTO_BLUE_FLOWER1_PARK1); } }
@Autonomous(name="蓝 - 花园 - 停右侧", group="Robot") class AutoBlueGardenPark0 extends AutoBase { AutoBlueGardenPark0() { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE0); set_auto(robot.AUTO_BLUE_GARDEN_PARK0); } }
@Autonomous(name="蓝 - 花园 - 停左侧", group="Robot") class AutoBlueGardenPark1 extends AutoBase { AutoBlueGardenPark1() { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE0); set_auto(robot.AUTO_BLUE_GARDEN_PARK1); } }
@Autonomous(name="蓝 - 等待 - 停右侧", group="Robot") class AutoBlueWaitPark0   extends AutoBase { AutoBlueWaitPark0()   { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE1); set_auto(robot.AUTO_BLUE_WAIT_PARK0); } }
@Autonomous(name="蓝 - 等待 - 停左侧", group="Robot") class AutoBlueWaitPark1   extends AutoBase { AutoBlueWaitPark1()   { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE1); set_auto(robot.AUTO_BLUE_WAIT_PARK1); } }
@Autonomous(name="蓝 - 直接停左侧", group="Robot")    class AutoBlueDirectPark1 extends AutoBase { AutoBlueDirectPark1() { super(RobotContainer.Alliance.BLUE, RobotContainer.START_POSE_BLUE1); set_auto(robot.AUTO_BLUE_DIRECT_PARK); } }
