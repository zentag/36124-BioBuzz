package org.firstinspires.ftc.teamcode.teleops;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="TESTING Teleop - BLUE",group="Test")
public class TestTeleop extends MainTeleop {
    @Override
    public void init(){
        super.init();
        robot.intake.shouldCountPollen = false;
        robot.drivetrain.holdPose = false;


    }
    @Override
    public void loop(){
        super.loop();
        TagCamTest.showTagCam(robot, telemetry);
        telemetry.addData("position",robot.flowerArm.deployedPos);
        if(gamepad1.dpadRightWasPressed()){
            robot.flowerArm.deployedPos += .05;
        }
        if(gamepad1.dpadLeftWasPressed()){
            robot.flowerArm.deployedPos -= .01;
        }
        if (gamepad1.circleWasPressed()) {
            schedule(robot.intakeOnePollen());
        }


    }
}
