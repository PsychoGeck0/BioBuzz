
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
public class RPM_tuner extends OpMode {

    TelemetryManager panelsTelemetry;

    public DcMotorEx outtake;
    public DcMotorEx outtake2;
    public DcMotorEx transfer;

    public Servo gate;
    public Servo flower;


    public static double myvelocity = 2000;



    // Servo positions adjustable through Panels
    public static double gatePosition;
    public static double flowerPosition;



    double highVelocity = 2000;
    double lowVelocity = 1950;

    double targetVelocity = highVelocity;


    @Override
    public void init() {

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        flower = hardwareMap.get(Servo.class, "flower");
        gate = hardwareMap.get(Servo.class, "gate");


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



        if (gamepad1.right_bumper) {
            transfer.setVelocity(3000);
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


        panelsTelemetry.update(telemetry);
    }
}