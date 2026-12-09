package org.firstinspires.ftc.teamcode.TeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
@Configurable
public class FlyWheelTuner extends OpMode {
    public static volatile double P = 23;
    public static volatile double F = 0;
    public static volatile double myvelocity = 1720;
    public static volatile double flowerPosition;

    private static final double HIGH_VELOCITY = 2000;
    private static final double LOW_VELOCITY = 1720;
    private static final double TRANSFER_VELOCITY = 6000;
    private static final double[] STEP_SIZES = {10.0, 1.0, 0.1, 0.001, 0.0001};

    private TelemetryManager panelsTelemetry;
    private DcMotorEx outtake;
    private DcMotorEx outtake2;
    private DcMotorEx transfer;
    private Servo gate;
    private Servo flower;
    private int stepIndex = 1;
    private boolean highPresetSelected = true;
    private boolean previousY;
    private boolean previousB;
    private boolean previousLeft;
    private boolean previousRight;
    private boolean previousUp;
    private boolean previousDown;
    private double appliedP;
    private double appliedF;

    @Override
    public void init() {
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake2 = hardwareMap.get(DcMotorEx.class, "outtake2");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        flower = hardwareMap.get(Servo.class, "flower");
        gate = hardwareMap.get(Servo.class, "gate");

        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyFlywheelGains(P, F);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry.addLine("Init Complete");
        telemetry.addData("outtake", outtake.getConnectionInfo());
        telemetry.addData("outtake2", outtake2.getConnectionInfo());

        telemetry.update();
    }

    @Override
    public void loop() {
        boolean y = gamepad1.y;
        boolean b = gamepad1.b;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        if (y && !previousY) {
            highPresetSelected = !highPresetSelected;
            myvelocity = highPresetSelected ? HIGH_VELOCITY : LOW_VELOCITY;
        }

        if (b && !previousB) {
            stepIndex = (stepIndex + 1) % STEP_SIZES.length;
        }

        double step = STEP_SIZES[stepIndex];
        if (left && !previousLeft) {
            F -= step;
        }
        if (right && !previousRight) {
            F += step;
        }
        if (up && !previousUp) {
            P += step;
        }
        if (down && !previousDown) {
            P -= step;
        }
        previousY = y;
        previousB = b;
        previousLeft = left;
        previousRight = right;
        previousUp = up;
        previousDown = down;

        double p = P;
        double f = F;
        if (p != appliedP || f != appliedF) {
            applyFlywheelGains(p, f);
        }

        double target = myvelocity;
        outtake.setVelocity(target);
        outtake2.setVelocity(target);

        boolean feed = gamepad1.right_bumper;
        if (gamepad1.b) {
            transfer.setVelocity(TRANSFER_VELOCITY);
        } else {
            transfer.setPower(0);
        }

        if (gamepad1.x)
        {
            gate.setPosition(0);
    }
        else
        {
            gate.setPosition(0.1);
        }

        flower.setPosition(flowerPosition);


        double velocity1 = outtake.getVelocity();
        double velocity2 = outtake2.getVelocity();
        panelsTelemetry.addData("Flywheel target (ticks/s)", target);
        panelsTelemetry.addData("Outtake (ticks/s)", velocity1);
        panelsTelemetry.addData("Outtake 2 (ticks/s)", velocity2);
        panelsTelemetry.addData("Outtake error (ticks/s)", target - velocity1);
        panelsTelemetry.addData("Outtake 2 error (ticks/s)", target - velocity2);

        panelsTelemetry.addData("Outtake P", appliedP);
        panelsTelemetry.addData("Outtake F", appliedF);
        panelsTelemetry.addData("Flower Position", flowerPosition);


        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", p);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", f);
        telemetry.addData("Step Size", "%.4f (B Button)", step);
        panelsTelemetry.update(telemetry);
    }

    private void applyFlywheelGains(double p, double f) {
        outtake.setVelocityPIDFCoefficients(p, 0, 0, f);
        outtake2.setVelocityPIDFCoefficients(p, 0, 0, f);
        appliedP = p;
        appliedF = f;
    }

}
 