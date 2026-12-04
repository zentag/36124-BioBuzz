package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

// shows what the tag cam sees, for the setup steps in the AprilTag Camera Setup Guide
@TeleOp(name = "Tag Cam Test", group = "Test")
public class TagCamTest extends OpMode {
    private Robot robot;

    @Override
    public void init() {
        robot = new Robot(telemetry, hardwareMap, Robot.RobotSide.BLUE);
    }

    @Override
    public void loop() {
        if (!robot.vision.getHiveDirection().isPresent()) {
            telemetry.addData("hive tag", "none of our HIVE's tags in view");
        }
    }
}
