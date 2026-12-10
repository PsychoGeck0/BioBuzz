package org.firstinspires.ftc.teamcode.RunPaths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Auto.AutoPaths.LeftAuto;
import org.firstinspires.ftc.teamcode.Mechanisms.DriveTrain2;

import  org.firstinspires.ftc.teamcode.Auto.AutoPaths.LeftAuto;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;


// =========================
// Motor Power Variables
// =========================

// =========================
// Initialization
// =========================


@Autonomous(name = "RunLeft", group = "Autonomous1")

public class RunLeft extends OpMode {
    public final int LAUNCHER_TARGET_VELOCITY = 1250;
    public final int LAUNCHER_MIN_VELOCITY = 1200;
    private Follower follower;
    private final LeftAuto paths = new LeftAuto();
    private final DriveTrain2 driveTrain = new DriveTrain2();

    private DcMotorEx outtake = null;
    private DcMotorEx outtake2 = null;
    private DcMotorEx intake = null;
    private DcMotor transfer = null;
    private Servo gate;
    private Servo flower;
    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;
    private double intakePower;
    private CRServo angler;

    // ---- Actions ----
    // For now this just waits. Put real mechanism code inside the instant(...) lines later.
    private Command Wait(int x) {
        return sequential(
                // instant(() -> shooter.spinUp()),
                // instant(() -> shooter.fire()),
                waitMs(x)
        );
    }


    // ---- Routine ----
    // Same wait pattern as Redbb. Add, remove or change Wait(...) lines as needed.
    private Command autoRoutine() {
        return sequential(
                instant(()-> outtake.setVelocity(1705)),
                instant(()-> outtake2.setVelocity(1705)),
                instant(()-> transfer.setPower(1)),
                Wait(1300),
                instant(()-> gate.setPosition(0)),
                Wait(2000),
                instant(()-> outtake.setVelocity(0)),
                instant(()-> outtake2.setVelocity(0)),
                instant(()-> transfer.setPower(0)),
                instant(()-> gate.setPosition(0.1)),
                follow(follower, paths.path1()),
                instant(()-> transfer.setPower(1)),

                follow(follower, paths.path2()),
                Wait(400),


                follow(follower, paths.path3()),
                Wait(400),
                follow(follower, paths.path4()),
                Wait(400),
                follow(follower, paths.path5()),
                instant(()-> outtake.setVelocity(1705)),
                instant(()-> outtake2.setVelocity(1705)),
                instant(()-> transfer.setPower(1)),
                Wait(1300),
                instant(()-> gate.setPosition(0)),
                Wait(2000),
                instant(()-> outtake.setVelocity(0)),
                instant(()-> outtake2.setVelocity(0)),
                instant(()-> gate.setPosition(0.1)),

                follow(follower, paths.path6()),
                instant(()->flower.setPosition(0.1)),

                Wait(400),

                follow(follower, paths.path7()),
                Wait(400),
                follow(follower, paths.path8()),
                Wait(800),
                follow(follower, paths.path9()),
                Wait(400),

                follow(follower, paths.path10()),
                instant(()->flower.setPosition(1)),
                follow(follower, paths.path11()),
                instant(()-> outtake.setVelocity(1705)),
                instant(()-> outtake2.setVelocity(1705)),
                instant(()-> transfer.setPower(1)),
                Wait(1300),
                instant(()-> gate.setPosition(0)),
                Wait(2000),
                instant(()-> outtake.setVelocity(0)),
                instant(()-> outtake2.setVelocity(0)),
                instant(()-> transfer.setPower(0)),
                instant(()-> gate.setPosition(0.1)),
                follow(follower, paths.path11())
               
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(paths.start);
        follower.update();
        telemetry.addLine("Blue ready");
        telemetry.update();
        initDrivetrain(hardwareMap);
        gate.setPosition(0.1);
        flower.setPosition(0.99);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    public void initDrivetrain(HardwareMap hwMap){

        // Drive motors


        // Other motors
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        angler = hardwareMap.get(CRServo.class, "Angle");
        flower = hardwareMap.get(Servo.class, "flower");
        gate = hardwareMap.get(Servo.class, "gate");


        // Drive directions

        transfer.setDirection(DcMotor.Direction.REVERSE);


        // Brake behavior

        intake.setZeroPowerBehavior(BRAKE);
        transfer.setZeroPowerBehavior(BRAKE);


        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23.3,0,0,0.01));
        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23.3,0,0,0.01));





    }
}

