package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Flywheel PIDF tuner (Brogan Pratt style).
 *
 * Controls (gamepad1):
 *   Y           - toggle target between HIGH (1200) and LOW (600) ticks/sec
 *   B           - cycle step size (10, 1, 0.1, 0.01, 0.001)
 *   D-pad Right - F + step
 *   D-pad Left  - F - step
 *   D-pad Up    - P + step
 *   D-pad Down  - P - step
 *
 * Tuning process:
 *   1. Leave P at 0. Raise F until the flywheel gets close to the target
 *      at both speeds (F does most of the work).
 *   2. Raise P until it snaps to the target quickly when you toggle
 *      with Y, backing off if it oscillates or overshoots.
 *   3. Copy the final P and F from telemetry into your real code.
 */
@TeleOp(name = "Flywheel Tuner", group = "Tuning")
public class FlywheelTuner extends OpMode {

    private DcMotorEx flywheelMotor;

    // Target speeds in encoder ticks per second
    private final double highVelocity = 1200;
    private final double lowVelocity = 600;
    private double curTargetVelocity = highVelocity;

    // PIDF gains being tuned (start at 0)
    private double F = 0;
    private double P = 0;

    private final double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001};
    private int stepIndex = 1;

    @Override
    public void init() {
        // Change "flywheelMotor" to match your robot configuration name
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheelMotor");
        flywheelMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Flip to FORWARD if the flywheel spins the wrong way
        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        applyPIDF();
        telemetry.addLine("Init complete. Press START to spin up.");
    }

    @Override
    public void loop() {
        // Toggle high / low target
        if (gamepad1.yWasPressed()) {
            curTargetVelocity = (curTargetVelocity == highVelocity) ? lowVelocity : highVelocity;
        }

        // Cycle step size
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        double step = stepSizes[stepIndex];

        // Adjust F
        if (gamepad1.dpadRightWasPressed()) F += step;
        if (gamepad1.dpadLeftWasPressed())  F = Math.max(0, F - step);

        // Adjust P
        if (gamepad1.dpadUpWasPressed())   P += step;
        if (gamepad1.dpadDownWasPressed()) P = Math.max(0, P - step);

        applyPIDF();
        flywheelMotor.setVelocity(curTargetVelocity);

        double curVelocity = flywheelMotor.getVelocity();
        double error = curTargetVelocity - curVelocity;

        telemetry.addData("Target Velocity", "%.0f", curTargetVelocity);
        telemetry.addData("Current Velocity", "%.1f", curVelocity);
        telemetry.addData("Error", "%.1f", error);
        telemetry.addLine("---------------------------");
        telemetry.addData("Tuning P", "%.4f  (D-pad Up/Down)", P);
        telemetry.addData("Tuning F", "%.4f  (D-pad Left/Right)", F);
        telemetry.addData("Step Size", "%.4f  (B Button)", step);
        telemetry.addLine("Y = toggle High/Low");
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheelMotor.setVelocity(0);
    }

    private void applyPIDF() {
        PIDFCoefficients pidf = new PIDFCoefficients(P, 0, 0, F);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }
}
