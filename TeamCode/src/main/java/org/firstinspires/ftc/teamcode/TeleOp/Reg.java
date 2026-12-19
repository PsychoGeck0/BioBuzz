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
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "RegTestOp")
public class Reg extends LinearOpMode {

    public static double outtake;
    public static double outtake2;

    public static double TURN_MULTIPLIER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double DEADZONE = 0.05;

    public static double Min = 748;
    public static double Max = 754;
    public static double SHOOTER_VELOCITY = 750;

    public static double CENTER_X = 58.59;
    public static double BOTTOM_CENTER_Y = 8.61;
    public static double TOP_CENTER_Y = 132.96;

    public static double BOTTOM_HEADING = 90;
    public static double TOP_HEADING = 270;

    public static double FIELD_MIDDLE_Y = 70.785;

    public static double BOTTOM_GOAL_X = 58.59;
    public static double BOTTOM_GOAL_Y = 51.26;

    public static double TOP_GOAL_X = 58.59;
    public static double TOP_GOAL_Y = 90.31;

    public static double AIM_KP = 0.015;
    public static double MAX_TURN = 0.35;
    public static double AIM_TOLERANCE = 2.0;

    public static double BOTTOM_REGRESSION_A = 0;
    public static double BOTTOM_REGRESSION_B = 0;
    public static double BOTTOM_REGRESSION_C = 0;

    public static double TOP_REGRESSION_A = 0;
    public static double TOP_REGRESSION_B = 0;
    public static double TOP_REGRESSION_C = 0;

    public static double[][] BOTTOM_POSITIONS = {
            {24.23, 29.49, 35},
            {32.42, 13.75, 57},
            {58.59, 8.61, 90},
            {84.76, 13.75, 123},
            {92.95, 29.49, 145}
            //if im not here and if these no work  measure using positiontester and ONLY CHNAGE THE LAST NUMBER
    };

    public static double[][] TOP_POSITIONS = {
            {24.23, 112.08, 325},
            {32.42, 127.82, 303},
            {58.59, 132.96, 270},
            {84.76, 127.82, 237},
            {92.95, 112.08, 215}
    };

    private DcMotorEx outtakeMotor;
    private DcMotorEx outtakeMotor2;
    private DcMotor transfer;

    private Servo rgbLight;
    private Servo gate;
    private Servo flower;

    private GoBildaPinpointDriver pinpoint;

    private boolean calibrated = false;
    private boolean autoAimEnabled = false;

    private boolean lastA = false;
    private boolean lastY = false;
    private boolean lastB = false;

    public static final double LIGHT_RED = 0.28;
    public static final double LIGHT_ORANGE = 0.35;
    public static final double LIGHT_YELLOW = 0.42;
    public static final double LIGHT_GREEN = 0.50;
    public static final double LIGHT_BLUE = 0.61;
    public static final double LIGHT_VIOLET = 0.70;
    public static final double LIGHT_WHITE = 1.00;

    private double normalizeAngle(double angle) {
        return ((angle + 180) % 360 + 360) % 360 - 180;
    }

    private double heading360(double angle) {
        return (angle % 360 + 360) % 360;
    }

    private double regressionCorrection(
            double distance, boolean topSide) {

        double a = topSide
                ? TOP_REGRESSION_A
                : BOTTOM_REGRESSION_A;

        double b = topSide
                ? TOP_REGRESSION_B
                : BOTTOM_REGRESSION_B;

        double c = topSide
                ? TOP_REGRESSION_C
                : BOTTOM_REGRESSION_C;

        return a * distance * distance
                + b * distance
                + c;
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
        rgbLight = hardwareMap.get(Servo.class, "rgbLight");

        outtakeMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        outtakeMotor2.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        transfer.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        gate.setPosition(0.1);
        rgbLight.setPosition(LIGHT_YELLOW);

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

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(
                4.9286960992287465,
                2.9773558969572775,
                DistanceUnit.INCH);

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods
                        .goBILDA_SWINGARM_POD);

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);

        pinpoint.resetPosAndIMU();

        telemetry.addLine("Keep robot stationary");
        telemetry.addLine("A: Bottom calibration");
        telemetry.addLine("Y: Top calibration");
        telemetry.addLine("B: Toggle automatic aiming");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            pinpoint.update();

            boolean pinpointReady =
                    pinpoint.getDeviceStatus() ==
                            GoBildaPinpointDriver.DeviceStatus.READY;

            if (gamepad1.a && !lastA && pinpointReady) {

                pinpoint.setPosition(new Pose2D(
                        DistanceUnit.INCH,
                        CENTER_X,
                        BOTTOM_CENTER_Y,
                        AngleUnit.DEGREES,
                        BOTTOM_HEADING
                ));

                calibrated = true;
                pinpoint.update();
            }

            if (gamepad1.y && !lastY && pinpointReady) {

                pinpoint.setPosition(new Pose2D(
                        DistanceUnit.INCH,
                        CENTER_X,
                        TOP_CENTER_Y,
                        AngleUnit.DEGREES,
                        TOP_HEADING
                ));

                calibrated = true;
                pinpoint.update();
            }

            if (gamepad1.b && !lastB) {
                autoAimEnabled = !autoAimEnabled;
            }

            lastA = gamepad1.a;
            lastY = gamepad1.y;
            lastB = gamepad1.b;

            pinpointReady =
                    pinpoint.getDeviceStatus() ==
                            GoBildaPinpointDriver.DeviceStatus.READY;

            Pose2D pose = pinpoint.getPosition();

            double robotX =
                    pose.getX(DistanceUnit.INCH);

            double robotY =
                    pose.getY(DistanceUnit.INCH);

            double robotHeading =
                    heading360(
                            pose.getHeading(AngleUnit.DEGREES));

            boolean validPose =
                    Double.isFinite(robotX) &&
                            Double.isFinite(robotY) &&
                            Double.isFinite(robotHeading);

            boolean topSide = robotY > FIELD_MIDDLE_Y;

            double goalX = topSide
                    ? TOP_GOAL_X
                    : BOTTOM_GOAL_X;

            double goalY = topSide
                    ? TOP_GOAL_Y
                    : BOTTOM_GOAL_Y;

            double deltaX = goalX - robotX;
            double deltaY = goalY - robotY;

            double distance = Math.hypot(deltaX, deltaY);

            double geometricHeading = heading360(
                    Math.toDegrees(
                            Math.atan2(deltaY, deltaX)));

            double correction =
                    regressionCorrection(distance, topSide);

            double targetHeading = heading360(
                    geometricHeading + correction);

            double headingError = normalizeAngle(
                    targetHeading - robotHeading);

            boolean aimAvailable =
                    calibrated &&
                            pinpointReady &&
                            validPose &&
                            distance > 5 &&
                            Double.isFinite(headingError);

            boolean aligned =
                    aimAvailable &&
                            Math.abs(headingError) < AIM_TOLERANCE;

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            if (Math.abs(y) < DEADZONE) y = 0;
            if (Math.abs(x) < DEADZONE) x = 0;
            if (Math.abs(rx) < DEADZONE) rx = 0;

            rx *= TURN_MULTIPLIER;

            boolean shooterActive = gamepad2.left_bumper;

            boolean aiming =
                    shooterActive &&
                            autoAimEnabled &&
                            aimAvailable;

            if (aiming) {

                if (aligned) {
                    rx = 0;
                } else {
                    rx = Range.clip(
                            -headingError * AIM_KP,
                            -MAX_TURN,
                            MAX_TURN
                    );
                }
            }

            if (shooterActive) {
                outtakeMotor.setVelocity(SHOOTER_VELOCITY);
                outtakeMotor2.setVelocity(SHOOTER_VELOCITY);
            } else {
                outtakeMotor.setVelocity(0);
                outtakeMotor2.setVelocity(0);
            }

            outtake = outtakeMotor.getVelocity();
            outtake2 = outtakeMotor2.getVelocity();

            boolean shooterReady =
                    shooterActive &&
                            outtake > Min &&
                            outtake < Max &&
                            outtake2 > Min &&
                            outtake2 < Max;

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

            double botHeading =
                    imu.getRobotYawPitchRollAngles()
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

            frontLeftMotor.setPower(
                    frontLeftPower / denominator);

            backLeftMotor.setPower(
                    backLeftPower / denominator);

            frontRightMotor.setPower(
                    frontRightPower / denominator);

            backRightMotor.setPower(
                    backRightPower / denominator);

            telemetry.addLine("=== LOCALIZATION ===");

            telemetry.addData("Pinpoint",
                    pinpoint.getDeviceStatus());

            telemetry.addData("Calibrated", calibrated);

            telemetry.addData("Field Side",
                    calibrated
                            ? (topSide ? "TOP" : "BOTTOM")
                            : "UNKNOWN");

            telemetry.addData("Robot X", "%.2f", robotX);
            telemetry.addData("Robot Y", "%.2f", robotY);

            telemetry.addData("Robot Heading",
                    "%.2f", robotHeading);

            telemetry.addData("IMU Heading",
                    "%.2f", Math.toDegrees(botHeading));

            telemetry.addLine("=== AIMING ===");



            telemetry.addData("Currently Aiming", aiming);
            telemetry.addData("Aim Available", aimAvailable);

            telemetry.addData("Goal X", "%.2f", goalX);
            telemetry.addData("Goal Y", "%.2f", goalY);

            telemetry.addData("Distance",
                    "%.2f", distance);

            telemetry.addData("Geometric Heading",
                    "%.2f", geometricHeading);

            telemetry.addData("Regression Correction",
                    "%.2f", correction);

            telemetry.addData("Target Heading",
                    "%.2f", targetHeading);



            telemetry.addData("Aligned", aligned);
            telemetry.addData("Turn Power", "%.3f", rx);

            telemetry.addLine("=== SHOOTER ===");

            telemetry.addData("Outtake 1", outtake);
            telemetry.addData("Outtake 2", outtake2);
            telemetry.addData("Shooter Ready", shooterReady);
            telemetry.addData("Transfer", transfer.getPower());
            telemetry.addData("Gate", gate.getPosition());
            telemetry.addData("RGB", rgbLight.getPosition());

            telemetry.update();
        }
    }
}