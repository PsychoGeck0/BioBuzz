package org.firstinspires.ftc.teamcode.TeleOp;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "FieldCentricDrive")
public class FieldCentricDrive extends LinearOpMode {

    public static double outtake;
    public static double outtake2;

    public static double TURN_MULTIPLIER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double DEADZONE = 0.05;

    public static double Min = 748;
    public static double Max = 754;
    public static double SHOOTER_VELOCITY = 750;

    private DcMotorEx outtakeMotor;
    private DcMotorEx outtakeMotor2;
    private DcMotor transfer;

    private Servo rgbLight;
    private Servo gate;
    private Servo flower;

    public static final double LIGHT_RED = 0.28;
    public static final double LIGHT_ORANGE = 0.35;
    public static final double LIGHT_YELLOW = 0.42;
    public static final double LIGHT_GREEN = 0.50;
    public static final double LIGHT_BLUE = 0.61;
    public static final double LIGHT_VIOLET = 0.70;
    public static final double LIGHT_WHITE = 1.00;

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
        rgbLight = hardwareMap.get(Servo.class, "rgbLight");

        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        gate.setPosition(0.1);
        rgbLight.setPosition(LIGHT_YELLOW);

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        transfer.setDirection(DcMotor.Direction.FORWARD);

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

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
                )
        );

        imu.initialize(parameters);

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            if (Math.abs(y) < DEADZONE) y = 0;
            if (Math.abs(x) < DEADZONE) x = 0;
            if (Math.abs(rx) < DEADZONE) rx = 0;

            rx *= TURN_MULTIPLIER;

            if (gamepad2.left_bumper) {
                outtakeMotor.setVelocity(SHOOTER_VELOCITY);
                outtakeMotor2.setVelocity(SHOOTER_VELOCITY);
            } else {
                outtakeMotor.setVelocity(0);
                outtakeMotor2.setVelocity(0);
            }

            outtake = outtakeMotor.getVelocity();
            outtake2 = outtakeMotor2.getVelocity();

            boolean shooterReady =
                    gamepad2.left_bumper &&
                            outtake > Min && outtake < Max &&
                            outtake2 > Min && outtake2 < Max;

            if (gamepad2.right_bumper) {
                transfer.setPower(1);
            } else if (gamepad2.x) {
                transfer.setPower(-1);
            } else {
                transfer.setPower(0);
            }

            if (shooterReady) {
                gate.setPosition(0);
            } else {
                gate.setPosition(0.1);
            }

            if (transfer.getPower() > 0) {
                rgbLight.setPosition(LIGHT_GREEN);
            } else if (shooterReady) {
                rgbLight.setPosition(LIGHT_VIOLET);
            } else {
                rgbLight.setPosition(LIGHT_YELLOW);
            }

            if (gamepad2.dpad_down) {
                flower.setPosition(0.15);
            }

            if (gamepad2.dpad_up) {
                flower.setPosition(0.99);
            }

            if (gamepad1.options) {
                imu.resetYaw();
            }

            double botHeading = imu.getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.RADIANS);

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

            frontLeftMotor.setPower(frontLeftPower / denominator);
            backLeftMotor.setPower(backLeftPower / denominator);
            frontRightMotor.setPower(frontRightPower / denominator);
            backRightMotor.setPower(backRightPower / denominator);

            telemetry.addData("Heading", Math.toDegrees(botHeading));
            telemetry.addData("Turn Input", rx);
            telemetry.addData("Outtake 1", outtake);
            telemetry.addData("Outtake 2", outtake2);
            telemetry.addData("Shooter Ready", shooterReady);
            telemetry.addData("Transfer", transfer.getPower());
            telemetry.addData("Gate", gate.getPosition());
            telemetry.addData("RGB", rgbLight.getPosition());

            telemetry.addData("FL", frontLeftPower / denominator);
            telemetry.addData("FR", frontRightPower / denominator);
            telemetry.addData("BL", backLeftPower / denominator);
            telemetry.addData("BR", backRightPower / denominator);

            telemetry.update();
        }
    }
}