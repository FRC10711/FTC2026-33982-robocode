package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "手动 红方", group = "Robot")
public class TeleopRed extends OpMode {
    final RobotContainer robot = new RobotContainer(RobotContainer.Alliance.RED, this);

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
