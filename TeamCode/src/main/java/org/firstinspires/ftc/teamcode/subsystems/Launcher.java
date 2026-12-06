package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.groups.Groups.loop;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Launcher {
    private final Telemetry telemetry;
    private final Intake intake;
    private final Vision vision;

    private final DcMotorEx launcher;
    private final CRServo windmillServo;

    /*
     * These two variables are used to control the velocity of the launcher motor.
     * They are both in encoder ticks per second. The motors we use in the FIRST Tech Challenge
     * have encoders with a resolution of 28 ticks per revolution. We can convert this to RPM
     * by dividing the value by 28, to get to revolutions per second, before multiplying by 60
     * to get revolutions per minute.
     * We pass the target velocity variable to our motor to set the goal. We use the min velocity
     * in the launch() function to only run the windmill servo when the motor is spinning fast
     * enough to make a successful throw.
     */
    public final int LAUNCHER_TARGET_VELOCITY = 1210;
    public final int LAUNCHER_MIN_VELOCITY = 1160;

    public Launcher(HardwareMap hardwareMap, Telemetry telemetry, Intake intake, Vision vision) {
        this.telemetry = telemetry;
        this.intake = intake;
        this.vision = vision;

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmill");

        /*
         * Here we set our launcher to the RUN_USING_ENCODER runmode.
         * If you notice that you have no control over the velocity of the motor, it just jumps
         * right to a number much higher than your set point, make sure that your encoders are plugged
         * into the port right beside the motor itself. And that the motors polarity is consistent
         * through any wiring.
         */
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        launcher.setZeroPowerBehavior(BRAKE);
        /*
         * set Feeders to an initial value to initialize the servo controller
         */
        windmillServo.setPower(0);

        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public boolean isShooting() {
        return launcher.getPower() != 0;
    }

    // a pollen going through the launcher slows the wheel for a moment. a drop this far below
    // the target speed counts as a shot. tune from the "launcher velo" telemetry during real shots
    public static double SHOT_DROP_TICKS = 100;
    // feeding this long without a shot counts as a jam
    public static double JAM_TIMEOUT_MS = 1000;
    // how long to run backwards to clear a jam, and how fast the launcher wheel goes
    public static double UNJAM_MS = 400;
    public static double UNJAM_VELOCITY = 600;

    // ready to count the next shot once the wheel is back up to speed
    private boolean shotDetectorArmed = false;
    // the wheel has reached speed at least once since this shooting step started, so the jam
    // timer is running. spin-up time doesn't count toward a jam
    private boolean feeding = false;
    private boolean jammed = false;
    private final ElapsedTime sinceLastShot = new ElapsedTime();
    private final ElapsedTime unjamTimer = new ElapsedTime();
    public int shotsDetected = 0;

    // true on the loop a shot is detected
    private boolean detectShot(double velocity) {
        if (!shotDetectorArmed) {
            if (velocity >= LAUNCHER_MIN_VELOCITY) shotDetectorArmed = true;
            return false;
        }
        if (velocity < LAUNCHER_TARGET_VELOCITY - SHOT_DROP_TICKS) {
            // count it once, then wait for the wheel to recover before counting another
            shotDetectorArmed = false;
            shotsDetected++;
            return true;
        }
        return false;
    }

    void launch() {
        /*
         * Calling gamepad1.right_bumper returns a boolean which will be true if the bumper is
         * held down, and false if it is not. Notably, this will continue to be true for every
         * cycle of our code that the driver holds down that bumper.
         * The first step of our launch() function is checking to see if the user is currently
         * holding down the right gamepad. If they are, then we want to start spinning up the launcher.
         * Otherwise, we start spinning the launcher down.
         */
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        /*
         * Here we ask if the driver is currently pressing the right bumper, AND the launcher is
         * spinning fast enough to make a successful shot. If it is, then we will turn on the
         * windmill servo to start feeding the elements into the launcher motor. We also
         * add some power to the intake power. This can sometimes help dislodge stuck elements from
         * inside the hopper.
         */
        telemetry.addData("launcher velo", launcher.getVelocity());
        if (launcher.getVelocity() > LAUNCHER_MIN_VELOCITY) {
            windmillServo.setPower(1);
            intake.setPower(.5);
        } else {
            windmillServo.setPower(0);
        }
        telemetry.addData("servo power", windmillServo.getPower());
    }

    // shoots normally. ends when it decides the launcher is jammed
    private Command shootCommand() {
        return Command.build().setStart(() -> {
                    shotDetectorArmed = false;
                    feeding = false;
                    jammed = false;
                }).setExecute(() -> {
                    launch();
                    double velocity = launcher.getVelocity();
                    if (detectShot(velocity)) sinceLastShot.reset();
                    // start the jam timer the first time the wheel is up to speed
                    if (!feeding && velocity >= LAUNCHER_MIN_VELOCITY) {
                        feeding = true;
                        sinceLastShot.reset();
                    }
                    if (feeding && sinceLastShot.milliseconds() > JAM_TIMEOUT_MS) jammed = true;
                    telemetry.addData("shots detected", shotsDetected);
                }).setDone(() -> jammed)
                .setEnd((c) -> {
                    windmillServo.setPower(0);
                    intake.setPower(0);
                    launcher.setVelocity(0);
                    // shooting empties the robot, but nothing else lowers the count. checked once
                    // here at the end rather than every loop, since each hopper cam check is slow
                    if (vision.isHopperEmpty()) intake.pollenInRobot = 0;
                })
                .requiring(this, intake);
    }

    // runs the launcher and windmill backwards for UNJAM_MS to push the stuck pollen back out
    private Command unjamCommand() {
        return Command.build().setStart(() -> {
                    unjamTimer.reset();
                    // launcher.setVelocity(-UNJAM_VELOCITY);
                    windmillServo.setPower(-1);
                    telemetry.addData("launcher", "unjamming");
                }).setDone(() -> unjamTimer.milliseconds() >= UNJAM_MS)
                .setEnd((c) -> {
                    jammed = false;
                    windmillServo.setPower(0);
                    // launcher.setVelocity(0);
                })
                .requiring(this, intake);
    }

    // shoots until a jam is detected, unjams, then goes back to shooting, over and over. it never
    // ends on its own: it stops when the hopper is empty, or when whatever started it stops it
    // (the bumper being released in teleop, the time limit in auto)
    public Command launchCommand() {
        return loop(conditional(() -> jammed, unjamCommand(), shootCommand()))
                .until(vision::isHopperEmpty)
                .setPriority(10);
    }
}
