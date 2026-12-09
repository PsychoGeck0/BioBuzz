package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
@Disabled
@TeleOp

public class transferouttaketes extends OpMode {
    private DcMotorEx transfer = null;
    private DcMotorEx outtake = null;
    private DcMotorEx outtake2 = null;
    private Servo gate = null;
    @Override
    public void init() {
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer = hardwareMap.get(DcMotorEx.class,"transfer");
        gate = hardwareMap.get(Servo.class, "Gate");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop() {
        if (gamepad1.a){
            transfer.setVelocity(3000);
        }
        else{
            transfer.setVelocity(0);
        }
        if (gamepad1.b){
            outtake.setVelocity(6000);
            outtake.setVelocity(6000);
        }
        else
        {
            outtake.setVelocity(0);
            outtake2.setVelocity(0);
        }
        if (gamepad1.dpad_up){
            gate.setPosition(0.3);
        }
        if (gamepad1.dpad_up){
            gate.setPosition(0);
        }
    }
}
