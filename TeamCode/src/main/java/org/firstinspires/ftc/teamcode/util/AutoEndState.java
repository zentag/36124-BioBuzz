package org.firstinspires.ftc.teamcode.util;

import com.google.gson.Gson;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;

import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;

// what auto leaves behind for teleop. saved to a file instead of a static variable so it
// survives the robot controller app restarting between auto and teleop
public final class AutoEndState {
    private static final String FILE_NAME = "autoEndState.json";
    // a save older than this is from an earlier match or a practice run, so teleop ignores it
    public static final long MAX_AGE_MS = 5 * 60 * 1000;

    // odometry pose in Pedro coordinates: inches, heading in radians
    private final double x;
    private final double y;
    private final double heading;

    private final int pollenInRobot;
    private final Robot.RobotSide robotSide;
    // where the flower arm was last sent, or null if auto never moved it
    private final Double armPosition;
    private final Robot.HiveTippedUp placeToShoot;

    public AutoEndState(Robot robot) {
        Pose pose = robot.drivetrain.getPose();
        this.x = pose.x();
        this.y = pose.y();
        this.heading = pose.heading();
        this.pollenInRobot = robot.intake.pollenInRobot;
        this.robotSide = robot.getSide();
        this.armPosition = robot.flowerArm.getKnownPosition();
        this.placeToShoot = robot.placeToShoot;
    }

    public Pose getPose() {
        return new Pose(x, y, heading);
    }

    public int getPollenInRobot() {
        return pollenInRobot;
    }

    // null if the save came from before the side was stored
    public Robot.RobotSide getRobotSide() {
        return robotSide;
    }

    public Double getArmPosition() {
        return armPosition;
    }

    public Robot.HiveTippedUp getPlaceToShoot() {
        return placeToShoot;
    }

    private static File getFile() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    // call from auto's stop()
    public void save() {
        try (FileWriter writer = new FileWriter(getFile())) {
            new Gson().toJson(this, writer);
        } catch (Exception e) {
            e.printStackTrace();
        }
    }

    // the last saved state, or null if there isn't one or it's too old to trust
    public static AutoEndState load() {
        File file = getFile();
        if (!file.exists()) return null;
        if (System.currentTimeMillis() - file.lastModified() > MAX_AGE_MS) return null;

        try (FileReader reader = new FileReader(file)) {
            return new Gson().fromJson(reader, AutoEndState.class);
        } catch (Exception e) {
            e.printStackTrace();
            return null;
        }
    }
}
