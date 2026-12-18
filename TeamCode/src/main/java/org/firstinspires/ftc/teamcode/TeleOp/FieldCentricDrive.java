
package org.firstinspires.ftc.teamcode.TeleOp;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp (name = "FieldCentricDrive")

public class FieldCentricDrive extends LinearOpMode {

    public static double outtake;
    public static double outtake2;
    public static volatile double P = 150;
    public static volatile double F = 0;
    private double appliedP;
    private double appliedF;
    // Drive tuning
    public static double TURN_MULTIPLIER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double DEADZONE = 0.05;

    private DcMotorEx outtakeMotor;
    private DcMotorEx outtakeMotor2;
    private DcMotorEx transfer;

    private Servo gate;
    private Servo flower;

    public void runOpMode() throws InterruptedException {

        // Drive motors
        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("FrontLeftMotor");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("BackLeftMotor");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("FrontRightMotor");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("BackRightMotor");

        // Other motors
        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        outtakeMotor2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        // Servos
        gate = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");

        // Motor modes
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Initial servo positions
        gate.setPosition(0.1);


        // Drive motor directions
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        transfer.setDirection(DcMotor.Direction.FORWARD);

        // Braking
        transfer.setZeroPowerBehavior(BRAKE);
        frontLeftMotor.setZeroPowerBehavior(BRAKE);
        frontRightMotor.setZeroPowerBehavior(BRAKE);
        backLeftMotor.setZeroPowerBehavior(BRAKE);
        backRightMotor.setZeroPowerBehavior(BRAKE);

        // Outtake PIDF (configure once)
        outtakeMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(60, 0, 0, 27.2998));

        outtakeMotor2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(60, 0, 0, 27.2998));


        // IMU
        IMU imu = hardwareMap.get(IMU.class, "imu");

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.RIGHT));

        imu.initialize(parameters);

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            // Joystick inputs
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            // Deadzone
            if (Math.abs(y) < DEADZONE) y = 0;
            if (Math.abs(x) < DEADZONE) x = 0;
            if (Math.abs(rx) < DEADZONE) rx = 0;

            // Turn multiplier
            rx *= TURN_MULTIPLIER;

            // Outtake controls
            if (gamepad2.left_bumper) {
                outtakeMotor.setVelocity(750);
                outtakeMotor2.setVelocity(750);
            } else {
                outtakeMotor.setVelocity(0);
                outtakeMotor2.setVelocity(0);
            }

            // Transfer controls
            if (gamepad2.right_bumper) {
                transfer.setPower(1);
            }
            else if (gamepad2.x) {
                transfer.setPower(-1);
            } else {
                transfer.setPower(0);
            }

            // Gate servo
            if (gamepad2.b) {
                gate.setPosition(0);
            } else
            {
                gate.setPosition(0.1);
            }

            // Flower servo
            if (gamepad2.dpad_down) {
                flower.setPosition(0.15);
            }

            if (gamepad2.dpad_up) {
                flower.setPosition(0.99);
            }

            // Reset heading
            if (gamepad1.options) {
                imu.resetYaw();
            }

            // Get robot heading
            double botHeading =
                    imu.getRobotYawPitchRollAngles()
                            .getYaw(AngleUnit.RADIANS);

            // Field-centric rotation
            double rotX =
                    x * Math.cos(-botHeading)
                            - y * Math.sin(-botHeading);

            double rotY =
                    x * Math.sin(-botHeading)
                            + y * Math.cos(-botHeading);

            rotX *= STRAFE_MULTIPLIER;

            // BILDA 3606 Mecanum drive calculations

            // Left and right slant wheel groups
            double leftSlantPower = rotY + rotX;
            double rightSlantPower = rotY - rotX;

            // Apply turning
            double frontLeftPower = leftSlantPower + rx;
            double backLeftPower = rightSlantPower + rx;
            double frontRightPower = rightSlantPower - rx;
            double backRightPower = leftSlantPower - rx;

            // Normalize powers
            double denominator = Math.max(
                    Math.abs(frontLeftPower),
                    Math.max(
                            Math.abs(backLeftPower),
                            Math.max(
                                    Math.abs(frontRightPower),
                                    Math.abs(backRightPower)
                            )
                    )
            );

            if (denominator < 1) {
                denominator = 1;
            }

            frontLeftMotor.setPower(frontLeftPower / denominator);
            backLeftMotor.setPower(backLeftPower / denominator);
            frontRightMotor.setPower(frontRightPower / denominator);
            backRightMotor.setPower(backRightPower / denominator);

            telemetry.addData("Heading", botHeading);
            telemetry.addData("Turn Input", rx);
            telemetry.addData("FL", frontLeftPower / denominator);
            telemetry.addData("FR", frontRightPower / denominator);
            telemetry.addData("BL", backLeftPower / denominator);
            telemetry.addData("BR", backRightPower / denominator);
            telemetry.update();
        }
    }
}
