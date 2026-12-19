package org.firstinspires.ftc.teamcode.TeleOp;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.bylazar.configurables.annotations.Configurable;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Configurable
@TeleOp(name = "angle calab")
public class Calibration extends LinearOpMode {

    public static volatile double SHOOTER_VELOCITY = 750;

    public static double START_HEADING = 0;

    public static double TURN_MULTIPLIER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double DEADZONE = 0.05;

    public static double LOWER_TOLERANCE = 2;
    public static double UPPER_TOLERANCE = 4;

    public static double GATE_OPEN = 0;
    public static double GATE_CLOSED = 0.1;

    public static double FLOWER_DOWN = 0.15;
    public static double FLOWER_UP = 0.99;

    private DcMotorEx outtakeMotor;
    private DcMotorEx outtakeMotor2;
    private DcMotor transfer;

    private Servo gate;
    private Servo flower;

    private double normalizeHeading(double heading) {
        return (heading % 360 + 360) % 360;
    }

    @Override
    public void runOpMode() throws InterruptedException {

        DcMotor frontLeftMotor =
                hardwareMap.dcMotor.get("FrontLeftMotor");

        DcMotor backLeftMotor =
                hardwareMap.dcMotor.get("BackLeftMotor");

        DcMotor frontRightMotor =
                hardwareMap.dcMotor.get("FrontRightMotor");

        DcMotor backRightMotor =
                hardwareMap.dcMotor.get("BackRightMotor");

        outtakeMotor = hardwareMap.get(
                DcMotorEx.class, "outtake");

        outtakeMotor2 = hardwareMap.get(
                DcMotorEx.class, "outtake2");

        transfer = hardwareMap.get(
                DcMotor.class, "transfer");

        gate = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");

        outtakeMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        outtakeMotor2.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        transfer.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        gate.setPosition(GATE_CLOSED);

        frontLeftMotor.setDirection(
                DcMotor.Direction.REVERSE);

        frontRightMotor.setDirection(
                DcMotor.Direction.REVERSE);

        backLeftMotor.setDirection(
                DcMotor.Direction.REVERSE);

        backRightMotor.setDirection(
                DcMotor.Direction.FORWARD);

        transfer.setDirection(
                DcMotor.Direction.FORWARD);

        transfer.setZeroPowerBehavior(BRAKE);
        frontLeftMotor.setZeroPowerBehavior(BRAKE);
        frontRightMotor.setZeroPowerBehavior(BRAKE);
        backLeftMotor.setZeroPowerBehavior(BRAKE);
        backRightMotor.setZeroPowerBehavior(BRAKE);

        outtakeMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(60, 0, 0, 27.2998));

        outtakeMotor2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(60, 0, 0, 27.2998));

        IMU imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot
                                .LogoFacingDirection.BACKWARD,
                        RevHubOrientationOnRobot
                                .UsbFacingDirection.RIGHT
                )
        ));

        telemetry.addLine("Shooting Calibration Test");
        telemetry.addLine("Start on left side facing hive");
        telemetry.addData("Starting Heading", START_HEADING);
        telemetry.addData("Target Velocity", SHOOTER_VELOCITY);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        imu.resetYaw();

        double driveHeadingOffset = 0;
        double fieldHeadingOffset = START_HEADING;

        while (opModeIsActive()) {

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            if (Math.abs(y) < DEADZONE) y = 0;
            if (Math.abs(x) < DEADZONE) x = 0;
            if (Math.abs(rx) < DEADZONE) rx = 0;

            rx *= TURN_MULTIPLIER;

            double targetVelocity = SHOOTER_VELOCITY;

            boolean shooterActive = gamepad2.left_bumper;

            if (shooterActive) {

                outtakeMotor.setVelocity(targetVelocity);
                outtakeMotor2.setVelocity(targetVelocity);

            } else {

                outtakeMotor.setVelocity(0);
                outtakeMotor2.setVelocity(0);
            }

            double outtake = outtakeMotor.getVelocity();
            double outtake2 = outtakeMotor2.getVelocity();

            double Min = targetVelocity - LOWER_TOLERANCE;
            double Max = targetVelocity + UPPER_TOLERANCE;

            boolean shooterReady =
                    shooterActive &&
                            outtake > Min &&
                            outtake < Max &&
                            outtake2 > Min &&
                            outtake2 < Max;

            if (shooterReady) {
                gate.setPosition(GATE_OPEN);
            } else {
                gate.setPosition(GATE_CLOSED);
            }

            if (gamepad2.right_bumper) {

                transfer.setPower(1);

            } else if (gamepad2.x) {

                transfer.setPower(-1);

            } else {

                transfer.setPower(0);
            }

            if (gamepad2.dpad_down) {
                flower.setPosition(FLOWER_DOWN);
            }

            if (gamepad2.dpad_up) {
                flower.setPosition(FLOWER_UP);
            }

            double rawHeading =
                    imu.getRobotYawPitchRollAngles()
                            .getYaw(AngleUnit.DEGREES);

            double fieldHeading = normalizeHeading(
                    rawHeading + fieldHeadingOffset);

            if (gamepad1.options) {
                driveHeadingOffset = rawHeading;
            }

            double botHeading = Math.toRadians(
                    rawHeading - driveHeadingOffset);

            double rotX =
                    x * Math.cos(-botHeading)
                            - y * Math.sin(-botHeading);

            double rotY =
                    x * Math.sin(-botHeading)
                            + y * Math.cos(-botHeading);

            rotX *= STRAFE_MULTIPLIER;

            double leftSlantPower = rotY + rotX;
            double rightSlantPower = rotY - rotX;

            double frontLeftPower = leftSlantPower + rx;
            double backLeftPower = rightSlantPower + rx;
            double frontRightPower = rightSlantPower - rx;
            double backRightPower = leftSlantPower - rx;

            double denominator = Math.max(
                    1,
                    Math.max(
                            Math.abs(frontLeftPower),
                            Math.max(
                                    Math.abs(backLeftPower),
                                    Math.max(
                                            Math.abs(frontRightPower),
                                            Math.abs(backRightPower)
                                    )
                            )
                    )
            );

            frontLeftMotor.setPower(
                    frontLeftPower / denominator);

            backLeftMotor.setPower(
                    backLeftPower / denominator);

            frontRightMotor.setPower(
                    frontRightPower / denominator);

            backRightMotor.setPower(
                    backRightPower / denominator);

            telemetry.addLine("=== HEADING ===");

            telemetry.addData("Current Heading",
                    "%.2f degrees", fieldHeading);

            telemetry.addData("Raw IMU Heading",
                    "%.2f degrees", rawHeading);

            telemetry.addLine("=== SHOOTER ===");

            telemetry.addData("Target Velocity",
                    "%.2f", targetVelocity);

            telemetry.addData("Outtake 1",
                    "%.2f", outtake);

            telemetry.addData("Outtake 2",
                    "%.2f", outtake2);

            telemetry.addData("Minimum Velocity",
                    "%.2f", Min);

            telemetry.addData("Maximum Velocity",
                    "%.2f", Max);

            telemetry.addData("Shooter Ready", shooterReady);
            telemetry.addData("Gate", gate.getPosition());
            telemetry.addData("Transfer", transfer.getPower());

            telemetry.update();
        }
    }
}