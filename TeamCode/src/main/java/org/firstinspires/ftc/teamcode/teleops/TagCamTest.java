package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.TagCamera;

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
        showTagCam(robot, telemetry);
    }

    // the tag cam readout, shared with the testing teleops
    public static void showTagCam(Robot robot, Telemetry telemetry) {
        // everything the camera sees, before the code picks out our HIVE's tags.
        // "unknown tag" means the camera sees a tag but can't tell which (an unlearned HuskyLens tag)
        List<TagCamera.Sighting> sightings = robot.vision.getTagSightings();
        telemetry.addData("tag cam", robot.vision.tagCamName());
        telemetry.addData("tags seen", sightings.size());
        for (TagCamera.Sighting sighting : sightings) {
            String tag = sighting.tagId == TagCamera.UNKNOWN_TAG ? "unknown tag" : "tag " + sighting.tagId;
            telemetry.addData(tag, sighting);
        }

        telemetry.addData("side", "%s (counts tags 38-45 for blue, 30-37 for red)", robot.getSide());
        if (!robot.vision.getHiveDirection().isPresent()) {
            telemetry.addData("hive tag", "none of our HIVE's tags in view");
        }
    }
}
