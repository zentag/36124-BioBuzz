/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */


package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.FlowerArm;
import org.firstinspires.ftc.teamcode.util.AutoEndState;


/*
 * This file includes a teleop (driver-controlled) file for the goBILDA® StarterBot for the
 * 2026-2027 FIRST® Tech Challenge. It leverages a differential/Skid-Steer system for robot mobility,
 * one motor driving an intake roller, two servos which pull elements out of corners, and a high-speed
 * launcher motor.
 *
 * Likely the most niche concept we'll use in this example is closed-loop motor velocity control.
 * This control method reads the current speed as reported by the motor's encoder and applies a varying
 * amount of power to reach, and then hold a target velocity. The FTC SDK calls this control method
 * "RUN_USING_ENCODER". This contrasts to the default "RUN_WITHOUT_ENCODER" where you control the power
 * applied to the motor directly.
 * Since the dynamics of a launcher wheel system varies greatly from those of most other FTC mechanisms,
 * we will also need to adjust the "PIDF" coefficients with some that are a better fit for our application.
 */

public class MainTeleop extends OpMode {

    public Robot robot;
    public Robot.RobotSide robotSide = Robot.RobotSide.BLUE;
    private PoseFactory p = PoseFactory.degrees();


    private Pose shootingNearFlower;
    private Pose shootingOppositeFlower;

    // Create a variable to set to the intake.
    double intakePower = 0;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {
        // pick up where auto left off. nothing saved recently means no auto ran first (practice),
        // so assume the robot was set down facing away from the drivers
        AutoEndState autoEndState = AutoEndState.load();

        // the auto that just ran knows which alliance we're on, so it wins over which teleop was picked
        Robot.RobotSide side = robotSide;
        if (autoEndState != null && autoEndState.getRobotSide() != null) {
            side = autoEndState.getRobotSide();
            if (side != robotSide) {
                telemetry.addData("WARNING", "picked %s teleop but auto ran as %s. using %s", robotSide, side, side);
            }
        }

        robot = new Robot(telemetry, hardwareMap, side);

        if (autoEndState != null) {
            robot.drivetrain.setPose(autoEndState.getPose());
            robot.intake.pollenInRobot = autoEndState.getPollenInRobot();
            if (autoEndState.getArmPosition() != null) {
                robot.flowerArm.setKnownPosition(autoEndState.getArmPosition());
            }
            if (autoEndState.getPlaceToShoot() != null) {
                robot.placeToShoot = autoEndState.getPlaceToShoot();
            }
            telemetry.addData("start pose", "from auto: %s", autoEndState.getPose());
            telemetry.addData("pollen from auto", autoEndState.getPollenInRobot());
        } else {
            robot.drivetrain.resetHeading();
            telemetry.addData("start pose", "no recent auto, facing away from drivers");
        }

        if (robotSide == Robot.RobotSide.RED) p = p.mirrorAroundPoint(70.75, 70.75);
        shootingNearFlower = p.of(82, 8, 270);
        shootingOppositeFlower = p.of(84, 133.5, 90);

    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
        robot.start();
        // these low priority commands will be run whenever nothing of higher priority is running
        schedule(robot.drivetrain.driveFieldCentricCommand(() -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x));
        schedule(robot.intake.intakeCommand(() -> intakePower));
        schedule(robot.flowerArm.setState(FlowerArm.State.STOWED));
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        Scheduler.execute();
        robot.loop();
        if (gamepad1.options) robot.drivetrain.resetHeading();

        /*
         * Set the intake power variable to equal the right trigger, minus the left trigger.
         * Each trigger outputs a signal from 0-1, with 0 as fully released, and 1 fully depressed.
         * This gives us proportional control of the intake speed. The speed increases as we pull
         * the right trigger further. It's occasionally helpful to be able to reverse the intake,
         * so we also factor in the left trigger. If the left trigger is fully depressed,
         * the intakePower variable will be -1. If the right trigger is fully depressed, the variable
         * will be 1. If the driver pulls both triggers, the intake will remain off.
         * We use this technique (creating a variable, and setting it to our control inputs) to
         * allow us to avoid setting the same motors/servos power more than once per loop. That can
         * create erratic behavior.
         */
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        /*
         * The launch() function handles setting motor velocity, and running the windmill servo
         * to feed the elements into the launcher wheel.
         */
        if (gamepad1.rightBumperWasPressed())
            // !right_bumper (is it held right now), not rightBumperWasReleased(): "was released" stays
            // true until someone checks it. if the last launch ended on its own (hopper empty), that
            // release was never checked, so the next launch saw it right away and stopped
            schedule(robot.launcher.launchCommand().until(() -> !gamepad1.right_bumper));

        if (gamepad1.crossWasPressed()) {
            robot.intake.pollenInRobot -= 1;
        }

        if(gamepad1.triangleWasPressed()){
            Pose current = robot.drivetrain.getPose();
            Pose target;
            if(current.distance(shootingNearFlower) < current.distance(shootingOppositeFlower)){
                target = shootingNearFlower;
            } else {
                target = shootingOppositeFlower;
            }
            schedule(sequential(
                    robot.drivetrain.driveToPoint(target),
                    robot.launcher.launchCommand()
            ).until(() -> gamepad1.left_stick_x > 0.3 || gamepad1.left_stick_y > 0.3));
        }

        if (gamepad1.dpadDownWasPressed()) {
            schedule(robot.flowerArm.setState(FlowerArm.State.DEPLOYED));
        }

        if (gamepad1.dpadUpWasPressed()) {
            schedule(robot.flowerArm.setState(FlowerArm.State.STOWED));
        }

    }


    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        robot.end();
    }


}