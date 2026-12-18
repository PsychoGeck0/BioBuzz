package org.firstinspires.ftc.teamcode.TeleOp;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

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
public class FlyWheelTuner extends OpMode {

    TelemetryManager panelsTelemetry;

    public DcMotorEx outtake;
    public DcMotorEx outtake2;
    public DcMotorEx transfer;

    public Servo gate;
    public Servo flower;

    public static double F = 0;
    public static double P = 0;
    public static double myvelocity = 0;



    // Servo positions adjustable through Panels
    public static double gatePosition;
    public static double flowerPosition;



    double highVelocity = 800;
    double lowVelocity = 600;

    double targetVelocity = highVelocity;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 1;

    @Override
    public void init() {

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        flower = hardwareMap.get(Servo.class, "flower");
        gate = hardwareMap.get(Servo.class, "gate");

        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(P, 0, 0, F);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        telemetry.addLine("Init Complete");

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void loop() {

        if (gamepad1.yWasPressed()) {
            if (targetVelocity == highVelocity) {
                targetVelocity = lowVelocity;
            } else {
                targetVelocity = highVelocity;
            }
        }

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }

        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        if (gamepad1.right_bumper) {
            transfer.setPower(1);
        } else {
            transfer.setPower(0);
        }
        if (gamepad1.b){
            gate.setPosition(0);
        }
        else {
            gate.setPosition(0.1);
        }

        // Apply servo positions from Panels
        flower.setPosition(flowerPosition);

        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(P, 0, 0, F);

        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        outtake.setVelocity(myvelocity);
        outtake2.setVelocity(myvelocity);

        double velocity =
                outtake.getVelocity() + outtake2.getVelocity();

        double error = targetVelocity - velocity;

        panelsTelemetry.addData("Target Velocity", targetVelocity);
        panelsTelemetry.addData("Current Velocity", velocity);
        panelsTelemetry.addData("Flower Position", flowerPosition);


        telemetry.addData("Error", "%.2f", error);
        telemetry.addLine("-----------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", F);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);

        panelsTelemetry.update(telemetry);
    }
}