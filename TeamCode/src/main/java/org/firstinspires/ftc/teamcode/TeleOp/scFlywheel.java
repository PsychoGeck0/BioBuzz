package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.Velocity;

@Configurable
@TeleOp
public class scFlywheel extends OpMode {

    DcMotorEx outtake, outtake2;
    public DcMotorEx transfer;
    public static double f = 0;
    public static double p = 0;
    public static double i = 0;
    public static double d = 0;
    private Servo gate;
public static double velocity = 1700;
    DcMotorEx rightIntakeMotor, leftIntakeMotor;



    // TODO: FIND THIS VALUE
    public static double CUSTOM_TARGET_VELOCITY = 0;
    public static double curTargetVelocity = 0;
    public static double SHOOTER_TOLERANCE = 50;

    private void applyShooterPIDF() {
        PIDFCoefficients pidf = new PIDFCoefficients(p, i, d, f);
        outtake.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        outtake2.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
    }

    @Override
    public void init() {
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class,"transfer");
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        gate = hardwareMap.get(Servo.class, "gate");
        applyShooterPIDF();


        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, 0, 0, f)
        );

        curTargetVelocity = 0;
        outtake.setVelocity(0);

        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, 0, 0, f)
        );

        curTargetVelocity = 0;
        outtake2.setVelocity(0);
    }

    @Override
    public void loop() {
        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, i, d, f)
        );
        if (gamepad1.right_bumper)
        {
            transfer.setVelocity(6000);
        }
        else {
            transfer.setVelocity(0);
        }

        outtake2.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, i, d, f)
        );

        outtake.setVelocity(curTargetVelocity);
        outtake2.setVelocity(curTargetVelocity);

        outtake.setVelocity(velocity);
        outtake2.setVelocity(velocity);

        telemetry.addData("p value: ", p);
        telemetry.addData("i value: ", i);
        telemetry.addData("d value: ", d);
        telemetry.addData("f value: ", f);
        telemetry.addData("target velocity: ", curTargetVelocity);
        telemetry.addData("error (left): ", curTargetVelocity - outtake.getVelocity());
        telemetry.addData("error (right): ", curTargetVelocity - outtake2.getVelocity());

    }
}
