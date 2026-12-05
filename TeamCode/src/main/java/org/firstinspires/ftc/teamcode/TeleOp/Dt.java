package org.firstinspires.ftc.teamcode.TeleOp;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class Dt extends OpMode {
    private DcMotor FrontLeftMotor = null;
    private DcMotor BackLeftMotor = null;
    private DcMotor FrontRightMotor = null;
    private DcMotor BackRightMotor = null;
    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;
    private double intakePower;
    private DcMotorEx outtake;
    private DcMotorEx outtake2;
    private DcMotorEx transfer;

    Servo gate;
    Servo flower;
    @Override
    public void init() {
        FrontLeftMotor = hardwareMap.get(DcMotor.class, "FrontLeftMotor");
        FrontRightMotor = hardwareMap.get(DcMotor.class, "FrontRightMotor");
        BackLeftMotor = hardwareMap.get(DcMotor.class, "BackLeftMotor");
        BackRightMotor = hardwareMap.get(DcMotor.class, "BackRightMotor");
        DcMotorEx outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotorEx outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
       DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FrontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        FrontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        BackLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        BackRightMotor.setDirection(DcMotor.Direction.FORWARD);
        FrontLeftMotor.setZeroPowerBehavior(BRAKE);
        FrontRightMotor.setZeroPowerBehavior(BRAKE);
        BackLeftMotor.setZeroPowerBehavior(BRAKE);
        BackRightMotor.setZeroPowerBehavior(BRAKE);
        transfer.setZeroPowerBehavior(BRAKE);
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(0.99);
        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(0.99);
    }

    @Override
    public void loop() {
        // Mecanum drive
        mecanumDrive(
                -gamepad1.left_stick_y,
                gamepad1.right_stick_x,
                gamepad1.left_stick_x
        );
    if (gamepad2.x){
        transfer.setVelocity(6000);
    }
    else {
        transfer.setVelocity(0);
    }
//flower=0.01 and 0.9
        if (gamepad2.a) {
            gate.setPosition(0.2);
        } else {
            gate.setPosition(0.99);
        }
        if (gamepad2.a){
            outtake.setVelocity(1720);
            outtake2.setVelocity(1720);
        }
        else {
            outtake2.setVelocity(0);
            outtake.setVelocity(0);
        }
        if (gamepad2.dpad_up){
            flower.setPosition(0.01);
        }
        else {
            flower.setPosition(0.9);
        }

        // Intake controls
        intakePower = gamepad2.right_trigger - gamepad2.left_trigger;







        // Telemetry
        telemetry.addData(
                "Motors",
                "left (%.2f), right (%.2f)",
                leftFrontPower,
                rightFrontPower
        );

        telemetry.addData(
                "Triggers",
                "left (%.2f), right (%.2f)",
                gamepad1.left_trigger,
                gamepad1.right_trigger
        );
    }

    @Override
    public void stop() {
        // Nothing needed here
    }

    // =========================
    // Mecanum Drive
    // =========================

    void mecanumDrive(double forward, double strafe, double rotate) {

        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        // Normalize motor powers so none exceed 1.0
        double max = Math.max(
                Math.abs(leftFrontPower),
                Math.abs(rightFrontPower)
        );

        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        // Send power to the drive motors
        FrontLeftMotor.setPower(leftFrontPower);
        FrontRightMotor.setPower(rightFrontPower);
        BackLeftMotor.setPower(leftBackPower);
        BackRightMotor.setPower(rightBackPower);
        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23,0,0,0));
        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23,0,0,0));

    }
    }


