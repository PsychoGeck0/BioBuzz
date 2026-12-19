package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Heading Test")
public class HeadingTest extends LinearOpMode {

    private IMU imu;

    private boolean isRed = true;
    private double headingOffset = 0;

    @Override
    public void runOpMode() {

        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));

        waitForStart();

        imu.resetYaw();

        while (opModeIsActive()) {

            // Select Red
            if (gamepad1.dpad_left) {
                isRed = true;
                headingOffset = 0;
                imu.resetYaw();
            }

            // Select Blue
            if (gamepad1.dpad_right) {
                isRed = false;
                headingOffset = 180;
                imu.resetYaw();
            }

            // Reset heading
            if (gamepad1.a) {
                imu.resetYaw();
            }

            double rawHeading = imu.getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.DEGREES);

            double heading = rawHeading + headingOffset;


            heading = ((heading + 180) % 360 + 360) % 360 - 180;


            double heading360 = (heading + 360) % 360;

            telemetry.addData("Alliance", isRed ? "RED" : "BLUE");

            telemetry.addData("Field Heading", heading);
            telemetry.addData("Field Heading 360", heading360);

            telemetry.update();
        }
    }
}