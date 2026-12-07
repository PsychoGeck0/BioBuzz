package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Mechanisms.DriveTrain2;

@TeleOp
public class LLBlue extends OpMode {

    private static final int PIPELINE = 0;
    private static final double TURN_GAIN = 0.015;
    private static final double TURN_LIMIT = 0.25;
    private static final double TURN_TOLERANCE_DEG = 1.0;

    private final DriveTrain2 drive = new DriveTrain2();
    private boolean driveReady;

    private DcMotorEx outtake;
    private DcMotorEx outtake2;
    private DcMotorEx transfer;

    private Servo gate;
    private Servo flower;
    private Servo angler;
    private Limelight3A camera;

    private int lockedId = -1;
    private boolean lastOptions;
    private boolean lastRight;
    private boolean lastLeft;

    @Override
    public void init() {
        // DriveTrain2 initializes the wheels, the IMU, and the "Angle" servo.
        drive.initFieldCentricDrive(hardwareMap);
        driveReady = true;
        angler = drive.anglerServo;

        // Each name maps to its own physical outtake motor.
        outtake = outtakeMotor("outtake");
        outtake2 = outtakeMotor("outtake2");

        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        gate = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");
        gate.setPosition(0.46);
        flower.setPosition(0.99);

        camera = hardwareMap.get(Limelight3A.class, "limelight");
        camera.setPollRateHz(100);
        camera.pipelineSwitch(PIPELINE);
        camera.start();
    }

    private DcMotorEx outtakeMotor(String name) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0, 0)
        );
        return motor;
    }

    @Override
    public void init_loop() {
        // Read the tag while the robot is stationary, before pressing Play.
        FiducialResult tag = target(camera.getLatestResult());

        if (tag == null) {
            telemetry.addLine("No fresh allowed tag on pipeline 0");
        } else {
            telemetry.addData(
                    "Tag / tx / ty", "%d / %.2f / %.2f",
                    tag.getFiducialId(),
                    tag.getTargetXDegrees(),
                    tag.getTargetYDegrees()
            );
        }

        reportAngler();
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.options && !lastOptions) {
            drive.resetHeading();
        }
        lastOptions = gamepad1.options;

        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe = deadzone(gamepad1.left_stick_x);
        double turn = deadzone(gamepad1.right_stick_x);

        // Hold gamepad 1's left trigger for horizontal AprilTag alignment.
        if (gamepad1.left_trigger > 0.3) {
            FiducialResult tag = target(camera.getLatestResult());
            turn = 0.0;

            if (tag != null) {
                lockedId = tag.getFiducialId();
                double tx = tag.getTargetXDegrees();

                if (Math.abs(tx) > TURN_TOLERANCE_DEG) {
                    turn = Range.clip(TURN_GAIN * tx, -TURN_LIMIT, TURN_LIMIT);
                }

                telemetry.addData(
                        "Tag / tx / ty", "%d / %.1f / %.1f",
                        lockedId, tx, tag.getTargetYDegrees()
                );
            } else {
                telemetry.addData(
                        "Waiting for tag",
                        lockedId < 0 ? "any allowed" : Integer.toString(lockedId)
                );
            }
        } else {
            lockedId = -1;
        }

        drive.driveFieldRelative(forward, strafe, turn);

        // Gamepad 2's right trigger commands BOTH outtake motors.
        double velocity = gamepad2.right_trigger > 0.05
                ? drive.LAUNCHER_TARGET_VELOCITY : 0.0;

        outtake.setVelocity(velocity);
        outtake2.setVelocity(velocity);

        transfer.setPower(gamepad2.left_trigger > 0.05 ? 1.0 : 0.0);
        gate.setPosition(gamepad2.b ? 0.73 : 0.46);

        if (gamepad2.dpad_up) {
            flower.setPosition(0.90);
        } else if (gamepad2.dpad_down) {
            flower.setPosition(0.01);
        }

        // Gamepad 1 bumpers adjust the hood one step per press.
        int step = (gamepad1.right_bumper && !lastRight ? 1 : 0)
                - (gamepad1.left_bumper && !lastLeft ? 1 : 0);

        if (angler != null && step != 0) {
            double position = angler.getPosition();
            if (Double.isFinite(position)) {
                angler.setPosition(Range.clip(position + step * 0.01, 0.0, 1.0));
            }
        }

        lastRight = gamepad1.right_bumper;
        lastLeft = gamepad1.left_bumper;

        reportAngler();
        telemetry.addData("Turn", turn);
        telemetry.update();
    }

    private FiducialResult target(LLResult frame) {
        if (frame == null || !frame.isValid()
                || frame.getPipelineIndex() != PIPELINE
                || frame.getStaleness() > 100) {
            return null;
        }

        FiducialResult nearest = null;

        for (FiducialResult tag : frame.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id != 39 && id != 40 && id != 43 && id != 44) {
                continue;
            }

            double tx = tag.getTargetXDegrees();
            double ty = tag.getTargetYDegrees();

            if (!Double.isFinite(tx) || !Double.isFinite(ty)) {
                continue;
            }

            if (id == lockedId) {
                return tag;
            }

            if (lockedId < 0 && (nearest == null
                    || Math.abs(tx) < Math.abs(nearest.getTargetXDegrees()))) {
                nearest = tag;
            }
        }

        return nearest;
    }

    private double deadzone(double input) {
        return Math.abs(input) < 0.05 ? 0.0 : input;
    }

    private void reportAngler() {
        if (angler == null) {
            telemetry.addLine("DriveTrain2 did not initialize anglerServo");
        } else {
            telemetry.addData("Angler command", angler.getPosition());
        }
    }

    @Override
    public void stop() {
        if (camera != null) camera.stop();
        if (driveReady) drive.stopDrive();
        if (transfer != null) transfer.setPower(0);
        if (outtake != null) outtake.setPower(0);
        if (outtake2 != null) outtake2.setPower(0);
    }
} // End of Brogan