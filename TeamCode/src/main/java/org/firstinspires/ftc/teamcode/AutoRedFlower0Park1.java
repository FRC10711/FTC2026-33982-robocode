package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous(name="红 - 左侧花 - 停右侧", group="Robot")
public class AutoRedFlower0Park1 extends OpMode {
    final RobotContainer robot = new RobotContainer(RobotContainer.Alliance.RED, this);
    final Pose2D GAME_START_POSE = RobotContainer.START_POSE_RED1;
    final RobotContainer.Task SELECTED_AUTO = robot.AUTO_RED_FLOWER0_PARK1;

    @Override
    public void init() {
        robot.init_hardware();
        robot.reset_imu();
    }

    @Override
    public void init_loop() {
        robot.loop_update_state_variables();
        robot.imu_wait_and_set_start_position(GAME_START_POSE);
    }

    @Override
    public void start() {
        robot.start_shooter();
        SELECTED_AUTO.run(true);
    }

    @Override
    public void loop() {
        robot.loop_update_state_variables();
        SELECTED_AUTO.run(false);
        robot.update_controls();
    }
}
