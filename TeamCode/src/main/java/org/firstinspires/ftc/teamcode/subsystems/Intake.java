package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.function.DoubleSupplier;

public class Intake {
    private final Telemetry telemetry;

    private final DcMotor motor;
    private final DistanceSensor intakeSensorLeft;
    private final DistanceSensor intakeSensorRight;

    public boolean shouldCountPollen = true;
    public int pollenInRobot = 0;

    public boolean intakeBlocked = false;
    private int peakPollen = 0;
    private final ElapsedTime clearTimer = new ElapsedTime();

    public Intake(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        motor = hardwareMap.get(DcMotor.class, "intake");
        intakeSensorLeft = hardwareMap.get(DistanceSensor.class, "intake_sensor_left");
        intakeSensorRight = hardwareMap.get(DistanceSensor.class, "intake_sensor_right");

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        motor.setZeroPowerBehavior(BRAKE);
    }

    public void setPower(double power) {
        motor.setPower(power);
    }

    public void checkForPollen() {
        if (motor.getPowerFloat()) return;

        double NEAR_CM = 7;
        double EMPTY_CM = 12;

        double left = intakeSensorLeft.getDistance(DistanceUnit.CM);
        double right = intakeSensorRight.getDistance(DistanceUnit.CM);

        telemetry.addData("left", left);
        telemetry.addData("right", right);

        int rawPollen;
        if (left < NEAR_CM && right < NEAR_CM) {
            rawPollen = 2;          // each sensor has a pollen right in front of it
        } else if (left < EMPTY_CM - 2 || right < EMPTY_CM - 2) {
            rawPollen = 1;          // something is in there
        } else {
            rawPollen = 0;
        }

        if (rawPollen > 0) {
            intakeBlocked = true;
            peakPollen = Math.max(peakPollen, rawPollen);
            clearTimer.reset();
        } else if (intakeBlocked && clearTimer.milliseconds() > 100) {
            // pass is over: count it once, using the most we saw during it
            pollenInRobot += peakPollen;
            intakeBlocked = false;
            peakPollen = 0;
            if (pollenInRobot > 3) schedule(preventIntaking());
        }
    }


    public Command preventIntaking() {
        return Command.build().setStart(() -> {
                    motor.setPower(0);
                }).setDone(() -> pollenInRobot < 4)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setPriority(7)
                .requiring(this);
    }

    public Command intakeCommand() {
        return Command.build().setExecute(() -> {
                    motor.setPower(1);
                }).setEnd((c) -> {
                    motor.setPower(0);
                }).requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setPriority(5);
    }
    public Command outtakeCommand() {
        return Command.build().setExecute(() -> {
                    motor.setPower(-1);
                }).setEnd((c) -> {
                    motor.setPower(0);
                }).requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND)
                .setPriority(6);
    }
}
