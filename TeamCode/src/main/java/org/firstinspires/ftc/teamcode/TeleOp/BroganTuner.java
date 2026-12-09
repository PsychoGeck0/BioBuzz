
package org.firstinspires.ftc.teamcode.TeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
@Configurable
public class BroganTuner extends OpMode {

    TelemetryManager panelsTelemetry;

    public DcMotorEx outtake;
    public DcMotorEx outtake2;
    public DcMotorEx transfer;



    public Servo gate;
    public Servo flower;

    // PIDF tuning
    public static double P = 150;
    public static double F = 0;

    // Flywheel velocity (encoder ticks per second)
    public static double targetVelocity = 2000;

    public static double highVelocity = 2000;
    public static double lowVelocity = 1950;

    // Transfer velocity
    public static double transferVelocity = 6000;

    // Servo positions adjustable through Panels
    public static double gatePosition = 0;
    public static double flowerPosition = 0.5;

    // Velocity adjustment steps
    public static double rpmStep = 50;

    // PIDF adjustment steps
    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 1;

    @Override
    public void init() {

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");



        flower = hardwareMap.get(Servo.class, "flower");
        gate = hardwareMap.get(Servo.class, "gate");

        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        outtake2.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients pidf =
                new PIDFCoefficients(P, 0, 0, F);

        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addLine("FlyWheel Tuner Initialized");
    }

    @Override
    public void loop() {

        // =========================
        // PIDF STEP SIZE
        // =========================

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        // =========================
        // P VALUE
        // =========================

        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        // =========================
        // F VALUE
        // =========================

        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }

        // =========================
        // MANUAL FLYWHEEL VELOCITY
        // =========================

        if (gamepad1.aWasPressed()) {
            targetVelocity += rpmStep;
        }

        if (gamepad1.xWasPressed()) {
            targetVelocity -= rpmStep;
        }

        // =========================
        // HIGH / LOW VELOCITY
        // =========================

        if (gamepad1.yWasPressed()) {

            if (targetVelocity == highVelocity) {
                targetVelocity = lowVelocity;
            } else {
                targetVelocity = highVelocity;
            }
        }

        // =========================
        // RESET VELOCITY
        // =========================

        if (gamepad1.left_bumper) {
            targetVelocity = highVelocity;
        }

        // =========================
        // TRANSFER CONTROL
        // =========================

        if (gamepad2.a) {
            transfer.setVelocity(transferVelocity);
        } else {
            transfer.setPower(0);
        }

        if(gamepad2.b)
        {
            gate.setPosition(1);
        }

        // =========================
        // ANGLER CONTROL
        // =========================



        // =========================
        // APPLY PIDF
        // =========================

        PIDFCoefficients pidf =
                new PIDFCoefficients(P, 0, 0, F);

        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        // =========================
        // FLYWHEEL VELOCITY
        // =========================

        outtake.setVelocity(targetVelocity);
        outtake2.setVelocity(targetVelocity);

        // =========================
        // SERVOS
        // =========================

        flower.setPosition(flowerPosition);
        gate.setPosition(gatePosition);

        // =========================
        // VELOCITY READINGS
        // =========================

        double velocity1 = outtake.getVelocity();
        double velocity2 = outtake2.getVelocity();

        double averageVelocity = (velocity1 + velocity2) / 2.0;

        double error = targetVelocity - averageVelocity;

        // =========================
        // DRIVER STATION TELEMETRY
        // =========================

        telemetry.addLine("===== FLYWHEEL TUNER =====");

        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Outtake 1 Velocity", velocity1);
        telemetry.addData("Outtake 2 Velocity", velocity2);
        telemetry.addData("Average Velocity", averageVelocity);
        telemetry.addData("Velocity Error", error);

        telemetry.addLine("-----------------------------");

        telemetry.addData("P Value", P);
        telemetry.addData("F Value", F);
        telemetry.addData("PID Step Size", stepSizes[stepIndex]);

        telemetry.addLine("-----------------------------");

        telemetry.addData("RPM Adjustment Step", rpmStep);
        telemetry.addData("Transfer Velocity", transferVelocity);
        telemetry.addData("Transfer", gamepad1.right_bumper ? "ON" : "OFF");

        telemetry.addData("Flower Position", flowerPosition);
        telemetry.addData("Gate Position", gatePosition);

        // =========================
        // PANELS TELEMETRY
        // =========================

        panelsTelemetry.addData("Target Velocity", targetVelocity);
        panelsTelemetry.addData("Outtake 1", velocity1);
        panelsTelemetry.addData("Outtake 2", velocity2);
        panelsTelemetry.addData("Average Velocity", averageVelocity);
        panelsTelemetry.addData("Velocity Error", error);

        panelsTelemetry.addData("P", P);
        panelsTelemetry.addData("F", F);

        panelsTelemetry.addData("Transfer Velocity", transferVelocity);

        panelsTelemetry.addData("Flower Position", flowerPosition);
        panelsTelemetry.addData("Gate Position", gatePosition);

        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {

        outtake.setVelocity(0);
        outtake2.setVelocity(0);

        transfer.setPower(0);
    }
}
