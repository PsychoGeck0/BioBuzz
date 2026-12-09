package org.firstinspires.ftc.teamcode.TeleOp;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
public abstract class NoRed extends LinearOpMode {
    public static double TURN_MULTIPLIER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double DEADZONE = 0.05;

    private static final double OUTTAKE_VELOCITY = 1720.0;
    private static final double SHOOTER_OFFSET_RAD = Math.toRadians(0.0);
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(1.5);
    private static final double AIM_TURN_GAIN = 0.8;
    private static final double MAX_AIM_TURN = 0.35;

    // This assumes positive right-stick input turns the chassis clockwise.
    private static final double AIM_TURN_SIGN = -1.0;

    private enum Cell { TOP, BOTTOM }

    private enum Alliance {
        // Start X, start Y, start heading, top cell X/Y, bottom cell X/Y.
        // Field positions are in inches. Cell centers are screenshot estimates.
        RED(82.7, 133.0, -90.0, 59.0, 82.0, 59.0, 62.0),
        BLUE(56.0, 8.0, 90.0, 85.0, 82.0, 85.0, 62.0);

        final Pose startPose;
        final double topX;
        final double topY;
        final double bottomX;
        final double bottomY;

        Alliance(double startX, double startY, double startHeadingDegrees,
                 double topX, double topY, double bottomX, double bottomY) {
            this.startPose = new Pose(startX, startY, Math.toRadians(startHeadingDegrees));
            this.topX = topX;
            this.topY = topY;
            this.bottomX = bottomX;
            this.bottomY = bottomY;
        }
    }

    private final Alliance alliance;

    private NoRed(Alliance alliance) {
        this.alliance = alliance;
    }

    @OpModeRegistrar
    public static void registerHiveTeleOps(AnnotatedOpModeManager manager) {
        manager.register("Red Hive Lock", Red.class);
        manager.register("Blue Hive Lock", Blue.class);
    }

    public static final class Red extends NoRed {
        public Red() {
            super(Alliance.RED);
        }
    }

    public static final class Blue extends NoRed {
        public Blue() {
            super(Alliance.BLUE);
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);

        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("FrontLeftMotor");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("BackLeftMotor");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("FrontRightMotor");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("BackRightMotor");

        DcMotorEx outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        DcMotorEx outtakeMotor2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        Servo gate = hardwareMap.get(Servo.class, "gate");
        Servo flower = hardwareMap.get(Servo.class, "flower");

        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        gate.setPosition(0.2);
        flower.setPosition(0.99);

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        outtakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        outtakeMotor2.setDirection(DcMotorSimple.Direction.REVERSE);

        transfer.setZeroPowerBehavior(BRAKE);
        frontLeftMotor.setZeroPowerBehavior(BRAKE);
        frontRightMotor.setZeroPowerBehavior(BRAKE);
        backLeftMotor.setZeroPowerBehavior(BRAKE);
        backRightMotor.setZeroPowerBehavior(BRAKE);

        outtakeMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0, 0));

        outtakeMotor2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0, 0));

        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT)));

        follower.setPose(alliance.startPose);
        Cell selectedCell = Cell.TOP;

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Starting pose", "X %.1f, Y %.1f, heading %.1f deg",
                alliance.startPose.x(), alliance.startPose.y(),
                Math.toDegrees(alliance.startPose.heading()));
        telemetry.addLine("Gamepad 1: left bumper = top, right bumper = bottom.");
        telemetry.addLine("Gamepad 2: hold A to spin up and aim. D-pad controls flower.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        try {
            while (opModeIsActive()) {
                // Update odometry only. The mecanum mixer below controls the wheels.
                follower.localizer.update();
                Pose pose = follower.pose();

                if (gamepad1.left_bumper) {
                    selectedCell = Cell.TOP;
                } else if (gamepad1.right_bumper) {
                    selectedCell = Cell.BOTTOM;
                }

                double y = -gamepad1.left_stick_y;
                double x = gamepad1.left_stick_x;
                double rx = gamepad1.right_stick_x;

                if (Math.abs(y) < DEADZONE) y = 0.0;
                if (Math.abs(x) < DEADZONE) x = 0.0;
                if (Math.abs(rx) < DEADZONE) rx = 0.0;

                rx *= TURN_MULTIPLIER;

                boolean outtakeOn = gamepad2.a;
                double outtakeVelocity = outtakeOn ? OUTTAKE_VELOCITY : 0.0;
                outtakeMotor.setVelocity(outtakeVelocity);
                outtakeMotor2.setVelocity(outtakeVelocity);

                if (outtakeOn) {
                    double error = aimError(pose, selectedCell);
                    rx = aimTurnPower(error);
                    telemetry.addData("Aim error (deg)", "%.1f", Math.toDegrees(error));
                }

                transfer.setPower(gamepad2.x ? 1.0 : 0.0);
                gate.setPosition(gamepad2.b ? 0.34 : 0.2);

                if (gamepad2.dpad_down) flower.setPosition(0.01);
                if (gamepad2.dpad_up) flower.setPosition(0.9);

                if (gamepad1.options) {
                    imu.resetYaw();
                }

                double botHeading = imu.getRobotYawPitchRollAngles()
                        .getYaw(AngleUnit.RADIANS);

                double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
                double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
                rotX *= STRAFE_MULTIPLIER;

                double leftSlantPower = rotY + rotX;
                double rightSlantPower = rotY - rotX;

                double frontLeftPower = leftSlantPower + rx;
                double backLeftPower = rightSlantPower + rx;
                double frontRightPower = rightSlantPower - rx;
                double backRightPower = leftSlantPower - rx;

                double denominator = Math.max(1.0, Math.max(
                        Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                        Math.max(Math.abs(frontRightPower), Math.abs(backRightPower))));

                frontLeftMotor.setPower(frontLeftPower / denominator);
                backLeftMotor.setPower(backLeftPower / denominator);
                frontRightMotor.setPower(frontRightPower / denominator);
                backRightMotor.setPower(backRightPower / denominator);

                telemetry.addData("Alliance", alliance);
                telemetry.addData("Selected Cell", selectedCell);
                telemetry.addData("Turn Mode", outtakeOn ? "AUTO AIM" : "MANUAL");
                telemetry.addData("Pedro pose", "X %.1f, Y %.1f, heading %.1f deg",
                        pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                telemetry.addData("Heading", botHeading);
                telemetry.addData("Turn Input", rx);
                telemetry.addData("FL", frontLeftPower / denominator);
                telemetry.addData("FR", frontRightPower / denominator);
                telemetry.addData("BL", backLeftPower / denominator);
                telemetry.addData("BR", backRightPower / denominator);
                telemetry.update();
            }
        } finally {
            frontLeftMotor.setPower(0);
            backLeftMotor.setPower(0);
            frontRightMotor.setPower(0);
            backRightMotor.setPower(0);
            outtakeMotor.setVelocity(0);
            outtakeMotor2.setVelocity(0);
            transfer.setPower(0);
            gate.setPosition(0.2);
        }
    }

    private double aimError(Pose pose, Cell cell) {
        double targetX = cell == Cell.TOP ? alliance.topX : alliance.bottomX;
        double targetY = cell == Cell.TOP ? alliance.topY : alliance.bottomY;
        double dx = targetX - pose.x();
        double dy = targetY - pose.y();

        if (Math.hypot(dx, dy) < 0.01) return 0.0;

        double angle = Math.atan2(dy, dx) - SHOOTER_OFFSET_RAD - pose.heading();
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static double aimTurnPower(double error) {
        if (Math.abs(error) <= AIM_TOLERANCE_RAD) return 0.0;

        double power = AIM_TURN_SIGN * AIM_TURN_GAIN * error;
        return Math.max(-MAX_AIM_TURN, Math.min(MAX_AIM_TURN, power));
    }
}