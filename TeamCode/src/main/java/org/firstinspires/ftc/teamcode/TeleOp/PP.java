package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Pinpoint Pod Distance Test", group = "Diagnostics")
public class PP extends LinearOpMode {
    // goBILDA Swingarm pod nominal resolution from the Pinpoint user guide.
    private static final double TICKS_PER_INCH = 13.26291192 * 25.4;

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Match the two encoder directions in the supplied Pedro Constants.
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);

        telemetry.addLine("Place both pods on the tile. Press START at your tape mark.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        pinpoint.update();
        int startX = pinpoint.getEncoderX();
        int startY = pinpoint.getEncoderY();
        boolean previousA = gamepad1.a;

        while (opModeIsActive()) {
            pinpoint.update();
            int currentX = pinpoint.getEncoderX();
            int currentY = pinpoint.getEncoderY();
            boolean a = gamepad1.a;
            if (a && !previousA) {
                startX = currentX;
                startY = currentY;
            }
            previousA = a;

            int deltaX = currentX - startX;
            int deltaY = currentY - startY;
            telemetry.addData("X | forward pod", "%+.2f in  (%+d ticks)",
                    deltaX / TICKS_PER_INCH, deltaX);
            telemetry.addData("Y | strafe pod", "%+.2f in  (%+d ticks)",
                    deltaY / TICKS_PER_INCH, deltaY);
            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addLine("Push by hand. Tap gamepad 1 A to zero both readings.");
            telemetry.update();
            sleep(40);
        }
    }
}