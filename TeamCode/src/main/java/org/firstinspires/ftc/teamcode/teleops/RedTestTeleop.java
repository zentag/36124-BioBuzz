package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name="TESTING Teleop - RED",group="Test")
public class RedTestTeleop extends TestTeleop {
    public RedTestTeleop() {
        robotSide = Robot.RobotSide.RED;
    }
}
