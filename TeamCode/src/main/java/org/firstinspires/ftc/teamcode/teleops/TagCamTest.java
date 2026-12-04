package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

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
        // everything the camera sees, before the code picks out our HIVE's tags.
        // learned ID 0 means the camera sees a tag but was never taught it
        HuskyLens.Block[] blocks = robot.vision.getTagBlocks();
        telemetry.addData("tags seen", blocks.length);
        for (HuskyLens.Block block : blocks) {
            String tag = block.id == 0 ? "not learned" : "tag " + Vision.learnedIdToTagId(block.id);
            telemetry.addData("learned ID " + block.id, "%s  x %d  y %d  width %d", tag, block.x, block.y, block.width);
        }

        telemetry.addData("side", "%s (counts tags 38-45 for blue, 30-37 for red)", robot.getSide());
        if (!robot.vision.getHiveDirection().isPresent()) {
            telemetry.addData("hive tag", "none of our HIVE's tags in view");
        }
    }
}
