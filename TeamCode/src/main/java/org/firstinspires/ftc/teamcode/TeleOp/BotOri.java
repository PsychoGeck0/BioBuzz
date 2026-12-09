
package org.firstinspires.ftc.teamcode.TeleOp;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Robot Centric Drive")
@Configurable

public class BotOri extends LinearOpMode {

    // Drive tuning
    public static double TURN_MULTIPLIER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double DEADZONE = 0.05;

    private DcMotorEx outtakeMotor;
    private DcMotorEx outtakeMotor2;
    private DcMotorEx transfer;

    private Servo gate;
    private Servo flower;

    @Override
    public void runOpMode() throws InterruptedException {

        // Drive motors
        DcMotor frontLeftMotor =
                hardwareMap.dcMotor.get("FrontLeftMotor");

        DcMotor backLeftMotor =
                hardwareMap.dcMotor.get("BackLeftMotor");

        DcMotor frontRightMotor =
                hardwareMap.dcMotor.get("FrontRightMotor");

        DcMotor backRightMotor =
                hardwareMap.dcMotor.get("BackRightMotor");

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
        flower.setPosition(0.99);

        // Drive motor directions
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        // Mechanism motor directions
        outtakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        outtakeMotor2.setDirection(DcMotorSimple.Direction.REVERSE);

        // Braking
        frontLeftMotor.setZeroPowerBehavior(BRAKE);
        frontRightMotor.setZeroPowerBehavior(BRAKE);
        backLeftMotor.setZeroPowerBehavior(BRAKE);
        backRightMotor.setZeroPowerBehavior(BRAKE);
        transfer.setZeroPowerBehavior(BRAKE);

        // Outtake PIDF
        outtakeMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0, 0));

        outtakeMotor2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0, 0));

        telemetry.addLine("Robot Centric Drive Initialized");
        telemetry.update();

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

            // Drive tuning
            rx *= TURN_MULTIPLIER;
            x *= STRAFE_MULTIPLIER;

            // Outtake controls
            if (gamepad2.a) {
                outtakeMotor.setVelocity(1720);
                outtakeMotor2.setVelocity(1720);
            } else {
                outtakeMotor.setVelocity(0);
                outtakeMotor2.setVelocity(0);
            }

            // Transfer controls
            if (gamepad2.x) {
                transfer.setPower(1.0);
            } else {
                transfer.setPower(0);
            }

            // Gate servo
            if (gamepad2.b) {
                gate.setPosition(0.3);
            } else {
                gate.setPosition(0.1);
            }

            // Flower servo
            if (gamepad2.dpad_down) {
                flower.setPosition(0.1);
            }

            if (gamepad2.dpad_up) {
                flower.setPosition(0.9);
            }

            // Robot-centric mecanum calculations
            double leftSlantPower = y + x;
            double rightSlantPower = y - x;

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

            denominator = Math.max(1.0, denominator);

            // Set motor powers
            frontLeftMotor.setPower(frontLeftPower / denominator);
            backLeftMotor.setPower(backLeftPower / denominator);
            frontRightMotor.setPower(frontRightPower / denominator);
            backRightMotor.setPower(backRightPower / denominator);

            // Telemetry
            telemetry.addData("Drive Mode", "Robot Centric");
            telemetry.addData("Forward", y);
            telemetry.addData("Strafe", x);
            telemetry.addData("Turn", rx);

            telemetry.addData("FL", frontLeftPower / denominator);
            telemetry.addData("FR", frontRightPower / denominator);
            telemetry.addData("BL", backLeftPower / denominator);
            telemetry.addData("BR", backRightPower / denominator);

            telemetry.update();
        }
    }
}
