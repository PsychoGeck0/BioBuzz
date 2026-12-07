package org.firstinspires.ftc.teamcode.Mechanisms;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class DriveTrain2 {
    private DcMotor frontLeftMotor, frontRightMotor, backLeftMotor, backRightMotor;
    private IMU imu;
    public Servo anglerServo;
    public final int LAUNCHER_TARGET_VELOCITY = 1720;
    public final int LAUNCHER_MIN_VELOCITY = 1720;

    // Original configuration for OpModes that use the legacy intake and launcher.
    public void initDrivetrain(HardwareMap hwMap) {
        initWheelsAndAngler(hwMap);
        DcMotor intake = hwMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(BRAKE);
        DcMotorEx launcher = hwMap.get(DcMotorEx.class, "outtake");
        DcMotorEx launcher2 = hwMap.get(DcMotorEx.class, "outtake2");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0,0));
        launcher2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(23, 0, 0,0));
    }

    public void initFieldCentricDrive(HardwareMap hwMap) {
        initWheelsAndAngler(hwMap);
        imu = hwMap.get(IMU.class, "imu");
        boolean ready = imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT)));
        if (!ready) throw new IllegalStateException("IMU initialization failed");
    }

    private void initWheelsAndAngler(HardwareMap hwMap) {
        imu = null;
        frontLeftMotor = wheel(hwMap, "FrontLeftMotor", DcMotor.Direction.REVERSE);
        backLeftMotor = wheel(hwMap, "BackLeftMotor", DcMotor.Direction.REVERSE);
        frontRightMotor = wheel(hwMap, "FrontRightMotor", DcMotor.Direction.FORWARD);
        backRightMotor = wheel(hwMap, "BackRightMotor", DcMotor.Direction.FORWARD);
        anglerServo = hwMap.get(Servo.class, "Angle");
    }

    private DcMotor wheel(HardwareMap map, String name, DcMotor.Direction direction) {
        DcMotor motor = map.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(BRAKE);
        return motor;
    }

    public void resetHeading() {
        if (imu != null) imu.resetYaw();
    }

    public void driveFieldRelative(double forward, double strafe, double turn) {
        if (imu == null) {
            // Preserve the original translation scale for legacy OpModes.
            forward /= Math.sqrt(2);
            strafe /= Math.sqrt(2);
        } else {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double robotForward = forward * Math.cos(yaw) - strafe * Math.sin(yaw);
            strafe = (strafe * Math.cos(yaw) + forward * Math.sin(yaw)) * 1.1;
            forward = robotForward;
        }
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;
        double scale = Math.max(1, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        frontLeftMotor.setPower(fl / scale);
        frontRightMotor.setPower(fr / scale);
        backLeftMotor.setPower(bl / scale);
        backRightMotor.setPower(br / scale);
    }

    public void stopDrive() {
        frontLeftMotor.setPower(0);
        frontRightMotor.setPower(0);
        backLeftMotor.setPower(0);
        backRightMotor.setPower(0);
    }
}
