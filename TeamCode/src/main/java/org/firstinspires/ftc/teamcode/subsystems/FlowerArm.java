package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class FlowerArm {
    private final Servo leftArmServo;
    private final Servo rightArmServo;

    // servos don't report where they actually are (getPosition only returns the last command),
    // so the arm counts as in position once it's had enough time to get there.
    // how long the servo takes to travel its whole range, 0 to 1. tune by timing the arm
    public static final double MS_PER_FULL_RANGE = 1000;
    // extra time for the arm to stop wobbling once it arrives
    public static final double SETTLE_MS = 100;

    // where the arm was last sent. NaN until the first command, since we don't know where it starts
    private double lastPosition = Double.NaN;
    private final ElapsedTime moveTimer = new ElapsedTime();
    private double moveTimeMs = 0;

    public enum State {
        STOWED,
        DEPLOYED
    }

    public FlowerArm(HardwareMap hardwareMap) {
        leftArmServo = hardwareMap.get(Servo.class, "left_arm_servo");
        rightArmServo = hardwareMap.get(Servo.class, "right_arm_servo");

        /*
         * The arm servos face each other, so reverse the left one so the same position
         * moves both sides of the arm the same way.
         */
        leftArmServo.setDirection(Servo.Direction.REVERSE);
    }

    public double deployedPos = 0.46;

    // where the arm was last sent, or null if it hasn't been sent anywhere yet
    public Double getKnownPosition() {
        return Double.isNaN(lastPosition) ? null : lastPosition;
    }

    // for teleop: auto already moved the arm here, so the first move can be timed from it
    public void setKnownPosition(double position) {
        lastPosition = position;
    }

    public Command setState(State state) {
        return Command.build().setStart(() -> {
            double position = 0;
            if (state == State.DEPLOYED) position = deployedPos;

            // unknown start: allow time for the longest possible move
            double distance = Double.isNaN(lastPosition) ? 1 : Math.abs(position - lastPosition);
            moveTimeMs = distance * MS_PER_FULL_RANGE + SETTLE_MS;
            if(state == State.STOWED) moveTimeMs = 0;
            moveTimer.reset();
            lastPosition = position;

            leftArmServo.setPosition(position);
            rightArmServo.setPosition(position);

        }).setDone(() -> moveTimer.milliseconds() >= moveTimeMs).requiring(this);
    }
}
