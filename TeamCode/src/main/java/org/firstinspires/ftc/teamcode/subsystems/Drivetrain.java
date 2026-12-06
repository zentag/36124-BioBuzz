package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.function.DoubleSupplier;

public class Drivetrain {
    private final Follower follower;
    private final Telemetry telemetry;
    private final Field field;

    // the field heading blue's drivers are looking along from their station, in Pedro degrees.
    // pushing the stick forward drives this way. red's drivers stand on the opposite side, so
    // theirs is turned 180. was 90, a guess: after red near flower auto, stick left drove the robot
    // away from the red drivers, which means it was 90 degrees off. 180 puts red at 0.
    // to check: after an auto, stick forward should drive away from you. if it now drives toward
    // you, change this by 180; if it goes sideways, change it by 90
    public static final double BLUE_DRIVER_FORWARD_DEGREES = 180;
    private final double driverForwardHeading;

    public Drivetrain(HardwareMap hardwareMap, Telemetry telemetry, Field field, Robot.RobotSide robotSide) {
        this.telemetry = telemetry;
        this.field = field;
        double driverForwardDegrees = robotSide == Robot.RobotSide.RED
                ? BLUE_DRIVER_FORWARD_DEGREES + 180
                : BLUE_DRIVER_FORWARD_DEGREES;
        driverForwardHeading = Angle.normalize(Math.toRadians(driverForwardDegrees));
        follower = Constants.create(hardwareMap);
    }

    public void update() {
        follower.update();
    }

    public Follower getFollower() {
        return follower;
    }

    // tells the robot it's facing straight away from the drivers, so stick forward drives the way
    // it's pointing. the x and y position are kept
    public void resetHeading() {
        follower.setPose(follower.pose().withHeading(driverForwardHeading));
        follower.manual(0, 0, 0);
    }

    public boolean holdPose = true;

    public void driveFieldCentric(double forward, double strafe, double omega) {
        // Pedro Pathing driving. the heading is measured from the drivers' forward direction
        // instead of the field's 0, so the stick matches what the drivers see from their station
        DrivePowers powers = ManualDrive.fieldCentric(
                forward, strafe, omega,
                follower.pose().heading() - driverForwardHeading
        );

        if (holdPose) {
            ManualDrive.driveOrHold(follower, powers);
        } else {
            follower.manual(powers);
        }
        Pose robotPose = follower.pose(); // returns a Pose object
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));

    }

    public Command driveToPoint(Pose target) {
        return sequential(
                repeat(lazy(() -> driveToBestSafePoint(target)), field.safePoints.length)
                        .until(() -> field.isPathClear(straightPath(follower.pose(), target))),
                lazy(() -> {
                    Path finalPath = straightPath(follower.pose(), target);
                    if (!field.isPathClear(finalPath)) return instant(() -> {
                    });
                    return follow(follower, finalPath);
                })
        );
    }

    public Path straightPath(Pose from, Pose to) {
        return line(from, to).linear(from, to);
    }

    public Command driveToBestSafePoint(Pose target) {
        Pose here = follower.pose();

        Path bestPath = null;
        double bestDistance = Double.MAX_VALUE;

        Pose nearestPoint = null;
        double nearestDistance = Double.MAX_VALUE;

        for (Pose point : field.safePoints) {
            // drive to the safe point at its own heading: 0 as written in Field, which is 180 on
            // red since the whole field is turned around for red
            double fromRobot = Math.hypot(point.x() - here.x(), point.y() - here.y());
            if (fromRobot < 3) continue;

            if (fromRobot < nearestDistance) {
                nearestPoint = point;
                nearestDistance = fromRobot;
            }

            Path proposedPath = straightPath(here, point);
            if (!field.isPathClear(proposedPath)) continue;
            double toTarget = Math.hypot(point.x() - target.x(), point.y() - target.y());
            if (toTarget < bestDistance) {
                bestPath = proposedPath;
                bestDistance = toTarget;
            }
        }

        if (bestPath == null && nearestPoint != null) bestPath = straightPath(here, nearestPoint);
        if (bestPath == null) return instant(() -> {
        });
        return follow(follower, bestPath);
    }

    public Pose getPose() {
        return follower.pose();
    }

    public void driveInDirection(double direction) {
        DrivePowers powers = ManualDrive.headingLock(follower, Constants.foresightConfig.headingFeedback.get(), new DrivePowers(1, 0, 0), direction);
        follower.manual(
                powers
        );
    }

    public Command driveFieldCentricCommand(DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier omega) {
        return Command.build().setExecute(() -> driveFieldCentric(
                        forward.getAsDouble(),
                        strafe.getAsDouble(),
                        omega.getAsDouble()
                ))
                .requiring(follower)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setPriority(5);
    }

    // the direction is read every loop, so it can be set by an earlier step of the same sequence
    public Command driveInDirectionCommand(DoubleSupplier direction) {
        return Command.build().setExecute(() -> {
                    driveInDirection(direction.getAsDouble());
                }).setEnd((c) -> follower.manual(0, 0, 0))
                .requiring(follower)
                .setPriority(10);
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public Command followPath(Path path) {
        return follow(follower, path);
    }
}
