package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "手动 蓝方", group = "Robot")
public class TeleopBlue extends OpMode {
    final RobotContainer robot = new RobotContainer(RobotContainer.Alliance.BLUE, this);

    @Override
    public void init() {
        robot.init_hardware();
    }

    @Override
    public void init_loop() {
        robot.loop_update_state_variables();
    }

    @Override
    public void start() {
        robot.start_shooter();
    }

    @Override
    public void loop() {
        robot.loop_update_state_variables();
        robot.teleop_loop();
        robot.update_controls();
    }
}
