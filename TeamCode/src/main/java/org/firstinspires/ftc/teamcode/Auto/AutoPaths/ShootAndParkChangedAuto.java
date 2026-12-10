package org.firstinspires.ftc.teamcode.Auto.AutoPaths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class ShootAndParkChangedAuto extends OpMode {

    private Follower follower;
    DcMotor frontLeftMotor = hardwareMap.dcMotor.get("FrontLeftMotor");
    DcMotor backLeftMotor = hardwareMap.dcMotor.get("BackLeftMotor");
    DcMotor frontRightMotor = hardwareMap.dcMotor.get("FrontRightMotor");
    DcMotor backRightMotor = hardwareMap.dcMotor.get("BackRightMotor");
    public static double transferp;
    private DcMotorEx outtakeMotor;
    private DcMotorEx outtakeMotor2;
    private DcMotorEx transfer;
    // Other motors

    double TARGET_VELOCITY = 1060;

    double cur_target_velocity = 0;

    double pShooting = 0;
    double iShooting = 0;
    double dShooting = 0;
    double fShooting = 0;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses
    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(56, 36, 90);
    private final Pose point2Start = poseFactory.of(56, 36, 90);
    private final Pose point2 = poseFactory.of(12.4677, 88.0929, 90);
    private final Pose point2Control1 = poseFactory.of(29.4429, 14.9487, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(1500),
                activateShooter,
                waitMs(1000),
                follow(follower, path1()),

                //instant(outtakeMotor.setVelocity(1250)),
                //instant(outtakeMotor2.setVelocity(1250))),
                waitMs(2000),
                deactivateShooter,

                //                outtakeMotor.setVelocity(1250);
                //                outtakeMotor2.setVelocity(1250);
                follow(follower, path2())
        );
    }

    Command activateShooter = instant(() -> setCurTargetVelocity("on"));
    Command deactivateShooter = instant(() -> setCurTargetVelocity("off"));

    public void PIDFShootingLoop() {
        outtakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pShooting,iShooting,dShooting,fShooting));
        outtakeMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pShooting,iShooting,dShooting,fShooting));
        outtakeMotor.setVelocity(cur_target_velocity);
        outtakeMotor2.setVelocity(cur_target_velocity);
    }

    public void setCurTargetVelocity(String mode) {
        if (mode.equals("on")) {
            cur_target_velocity = TARGET_VELOCITY;
        } else {
            cur_target_velocity = 0;
        }
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        outtakeMotor2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        cur_target_velocity = 0;
        outtakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pShooting,iShooting,dShooting,fShooting));
        outtakeMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pShooting,iShooting,dShooting,fShooting));
        outtakeMotor.setVelocity(cur_target_velocity);
        outtakeMotor2.setVelocity(cur_target_velocity);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        // add your other methods needed in the loop here
        PIDFShootingLoop();
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }
}
