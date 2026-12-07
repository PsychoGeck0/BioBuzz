package org.firstinspires.ftc.teamcode.TeleOp;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
@Configurable
public class Dt extends OpMode {
    public static double TURN_MULTIPLIER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double DEADZONE = 0.05;

    private static final double TRIGGER_THRESHOLD = 0.05;
    private static final double OUTTAKE_VELOCITY = 1720;
    private static final double GATE_CLOSED = 0.46;
    private static final double GATE_OPEN = 0.73;
    private static final double FLOWER_INITIAL = 0.99;
    private static final double FLOWER_DOWN = 0.01;
    private static final double FLOWER_UP = 0.90;

    private DcMotor frontLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backLeftMotor;
    private DcMotor backRightMotor;

    private DcMotorEx outtake;
    private DcMotorEx outtake2;
    private DcMotorEx transfer;

    private Servo gate;
    private Servo flower;
    private IMU imu;

    @Override
    public void init() {
        frontLeftMotor = hardwareMap.get(DcMotor.class, "FrontLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "FrontRightMotor");
        backLeftMotor = hardwareMap.get(DcMotor.class, "BackLeftMotor");
        backRightMotor = hardwareMap.get(DcMotor.class, "BackRightMotor");

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeftMotor.setZeroPowerBehavior(BRAKE);
        frontRightMotor.setZeroPowerBehavior(BRAKE);
        backLeftMotor.setZeroPowerBehavior(BRAKE);
        backRightMotor.setZeroPowerBehavior(BRAKE);

        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        outtake2.setDirection(DcMotorSimple.Direction.REVERSE);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0, 0)
        );
        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0, 0)
        );

        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(BRAKE);

        gate = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");
        gate.setPosition(GATE_CLOSED);
        flower.setPosition(FLOWER_INITIAL);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
                )
        ));
    }

    @Override
    public void loop() {
        if (gamepad1.options) {
            imu.resetYaw();
        }

        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double forward = applyDeadzone(-gamepad1.left_stick_y);
        double strafe = applyDeadzone(gamepad1.left_stick_x);
        double turn = applyDeadzone(gamepad1.right_stick_x) * TURN_MULTIPLIER;

        double cosHeading = Math.cos(-heading);
        double sinHeading = Math.sin(-heading);
        double robotStrafe = (strafe * cosHeading - forward * sinHeading)
                * STRAFE_MULTIPLIER;
        double robotForward = strafe * sinHeading + forward * cosHeading;

        mecanumDrive(robotForward, robotStrafe, turn);

        double outtakeTarget = gamepad2.right_trigger > TRIGGER_THRESHOLD
                ? OUTTAKE_VELOCITY : 0.0;
        outtake.setVelocity(outtakeTarget);
        outtake2.setVelocity(outtakeTarget);

        transfer.setPower(gamepad2.left_trigger > TRIGGER_THRESHOLD ? 1.0 : 0.0);
        gate.setPosition(gamepad2.b ? GATE_OPEN : GATE_CLOSED);

        if (gamepad2.dpad_up) {
            flower.setPosition(FLOWER_UP);
        } else if (gamepad2.dpad_down) {
            flower.setPosition(FLOWER_DOWN);
        }

        telemetry.addData("Heading (rad)", heading);
        telemetry.addData("Turn input", turn);
        telemetry.update();
    }

    private double applyDeadzone(double input) {
        return Math.abs(input) < DEADZONE ? 0.0 : input;
    }

    private void mecanumDrive(double forward, double strafe, double turn) {
        double frontLeftPower = forward + strafe + turn;
        double frontRightPower = forward - strafe - turn;
        double backLeftPower = forward - strafe + turn;
        double backRightPower = forward + strafe - turn;

        double frontMax = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        double backMax = Math.max(Math.abs(backLeftPower), Math.abs(backRightPower));
        double scale = Math.max(1.0, Math.max(frontMax, backMax));

        frontLeftMotor.setPower(frontLeftPower / scale);
        frontRightMotor.setPower(frontRightPower / scale);
        backLeftMotor.setPower(backLeftPower / scale);
        backRightMotor.setPower(backRightPower / scale);

        telemetry.addData("FL", frontLeftPower / scale);
        telemetry.addData("FR", frontRightPower / scale);
        telemetry.addData("BL", backLeftPower / scale);
        telemetry.addData("BR", backRightPower / scale);
    }
}