package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous(name="蓝 - 左侧花 - 停左侧", group="Robot")
public class AutoBlueFlower1Park1 extends OpMode {
    final RobotContainer robot = new RobotContainer(RobotContainer.Alliance.BLUE, this);
    final Pose2D GAME_START_POSE = RobotContainer.START_POSE_BLUE0;
    final RobotContainer.Task SELECTED_AUTO = robot.AUTO_BLUE_FLOWER1_PARK1;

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
