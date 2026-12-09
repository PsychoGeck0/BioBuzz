package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Mechanisms.DriveTrain2;
@Disabled
@TeleOp
public class Temp extends OpMode {

    // Hardware
    private Limelight3A limelight;
    private final DriveTrain2 drive = new DriveTrain2();
private Servo gate;
    // Flower ramp servos
    private Servo rampLeft;
    private Servo rampRight;
    private DcMotorEx outtake = null;
    private DcMotorEx outtake2 = null;
    private Servo flower;
private DcMotorEx transfer = null;
    // Flower ramp positions
    private static final double RAMP_START = 0;
    private static final double RAMP_DOWN = 80;

    // Servo calibration
    private static final double MIN_POSITION = 0.0;
    private static final double MAX_POSITION = 0.4444;

    private double currentRampAngle = 0;

    // ---------------------------------------------------------------
    // Auto-align (PD) gains. ALL START AT ZERO: tune them live.
    // ---------------------------------------------------------------
    // kP: power per degree of error.
    //   HOW TO FIND IT: Put the robot ~5 ft from the target, offset so tx is about 10-15 deg.
    //   Hold left trigger and raise kP with D-Pad Right (use the big step first, then the
    //   smaller ones). Stop when the robot turns toward the target briskly but starts to
    //   wobble/oscillate around center, then back off ~20-30%. If it turns AWAY from the
    //   target, the sign is wrong: change error = tx - goalX to goalX - tx.
    double kP = 0;
    // kD: power per (degree/second) of error change. Damps overshoot.
    //   HOW TO FIND IT: Tune kP first. If the robot still overshoots or oscillates, raise kD
    //   with D-Pad Up a little at a time until it settles smoothly without twitching.
    //   If it gets jittery or noisy, kD is too high. Leave it at 0 if kP alone works.
    double kD = 0;
    // kS: minimum power needed to make the robot move at all (static friction).
    //   HOW TO FIND IT: With kP set, notice if the robot stalls and hums just short of center.
    //   Raise kS with Y until it creeps the last degree or two into tolerance, but not so
    //   high that it jitters back and forth across center. Typical result is small.
    double kS = 0;
    double goalX = 0;            // target horizontal offset (0 = centered)
    double angleTolerance = 0.4; // degrees; stop turning inside this
    double maxRotate = 0.4;      // rotation power cap

    double error = 0;
    double lastError = 0;
    double prevTime = 0;

    // ---------------------------------------------------------------
    // Auto-angler. Servo pos = anglerOffset + anglerGain * ty.
    // Gain of 0 means the servo is NOT commanded until you calibrate.
    // ---------------------------------------------------------------
    // HOW TO FIND BOTH (needs 2+ calibration shots):
    //   1. Park at a close shot distance. Use the bumpers to set the servo to the position
    //      that scores reliably. Hold left trigger (aimed at the target) and read ty from
    //      telemetry. Write down: ty1, servoPos1.
    //   2. Move to a far shot distance and repeat. Write down: ty2, servoPos2.
    //   3. anglerGain   = (servoPos2 - servoPos1) / (ty2 - ty1)
    //      anglerOffset = servoPos1 - anglerGain * ty1
    //   Check a third distance in between; if it misses, the relationship isn't linear and
    //   you should use a lookup table that interpolates between measured points instead.
    // anglerOffset: servo position when ty = 0.
    double anglerOffset = 0;
    // anglerGain: change in servo position per degree of ty (can be negative).
    double anglerGain = 0;

    int[] TARGET_TAG_IDS = {39,40,43,44};

    // Max age (ms) of a Limelight result before we ignore it
    static final long MAX_STALENESS_MS = 100;

    double forward, strafe, rotate;
    ElapsedTime timer = new ElapsedTime();

    // Live tuning: B cycles step size, D-pad changes kP/kD, X/Y change kS
    double[] stepSizes = {0.01, 0.001, 0.0001, 0.00001};
    int stepIndex = 1;

    boolean lastBState = false;
    boolean lastXState = false;
    boolean lastYState = false;
    boolean lastDpadLeft = false;
    boolean lastDpadRight = false;
    boolean lastDpadUp = false;
    boolean lastDpadDown = false;

    @Override
    public void init() {
       // limelight = hardwareMap.get(Limelight3A.class, "limelight");
      //  limelight.setPollRateHz(100);
      //  limelight.pipelineSwitch(0);   // make sure pipeline 0 is set up in the Limelight web UI
      //  limelight.start();
         outtake = (DcMotorEx) hardwareMap.dcMotor.get( "outtake");
         outtake2 = (DcMotorEx) hardwareMap.dcMotor.get( "outtake2");
         transfer = (DcMotorEx) hardwareMap.dcMotor.get("transfer");
         gate = hardwareMap.get(Servo.class, "Gate");
         flower = hardwareMap.get(Servo.class, "Flower");
        drive.initDrivetrain(hardwareMap);

        // Initialize flower ramp servos
        rampLeft = hardwareMap.get(Servo.class, "RampLeft");
        rampRight = hardwareMap.get(Servo.class, "RampRight");

        // Starting flower ramp position

    }

    @Override
    public void start() {
        timer.reset();
        prevTime = timer.seconds();
    }

    @Override
    public void loop() {
        double now = timer.seconds();
        double dT = now - prevTime;
if (gamepad2.b){
    outtake.setVelocity(2000);
    outtake2.setVelocity(2000);
}
else{
    outtake.setVelocity(0);
    outtake2.setVelocity(0);
        }
if (gamepad2.a){
    transfer.setVelocity(6000);
}
else {
    transfer.setVelocity(0);
}
if (gamepad2.x){
    gate.setPosition(90);
}
else {
    gate.setPosition(0);
}
if (gamepad1.b){
    flower.setPosition(100);
}
else {
    flower.setPosition(0);
}
        // Manual driving inputs
        forward = -gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;

        // 1. Auto-align + auto-angle while holding left trigger
      /*  if (gamepad1.left_trigger > 0.3) {
            double[] target = getTarget();   // {tx, ty} or null

            if (target != null) {
                double tx = target[0];
                double ty = target[1];

                // --- TURNING ---
                // tx > 0 means target is to the right; positive rotate = clockwise.
                // If the robot turns AWAY from the target, change this to goalX - tx.
                error = tx - goalX;

                if (Math.abs(error) < angleTolerance) {
                    rotate = 0;
                } else {
                    double derivative = (dT > 0 && dT < 0.1) ? (error - lastError) / dT : 0;
                    double out = kP * error + kD * derivative;
                    out += Math.signum(out) * kS;
                    rotate = Range.clip(out, -maxRotate, maxRotate);
                }

                lastError = error;
                prevTime = now;

                // --- ANGLING (only once calibrated) ---
                if (anglerGain != 0) {
                    double pos = Range.clip(anglerOffset + anglerGain * ty, 0.0, 1.0);
                    drive.anglerServo.setPosition(pos);
                    telemetry.addData("Angler Servo Pos", pos);
                } else {
                    telemetry.addLine("Angler not calibrated (anglerGain = 0)");
                }

                telemetry.addLine("AUTO ALIGN ACTIVE");
                telemetry.addData("tx", tx);
                telemetry.addData("ty", ty);
                telemetry.addData("Rotate cmd", rotate);
            } else {
                // Lost target: reset derivative state so it doesn't spike on re-acquire
                lastError = 0;
                prevTime = now;
                telemetry.addLine("AUTO ALIGN: No valid target");
            }
        } else {
            telemetry.addLine("MANUAL MODE");
            lastError = 0;
            prevTime = now;

            // Manual angler with bumpers
            if (gamepad1.right_bumper) {
                double newPos = Range.clip(drive.anglerServo.getPosition() + 0.01, 0.0, 1.0);
                drive.anglerServo.setPosition(newPos);
            } else if (gamepad1.left_bumper) {
                double newPos = Range.clip(drive.anglerServo.getPosition() - 0.01, 0.0, 1.0);
                drive.anglerServo.setPosition(newPos);
            }
        }

       */

        // Flower ramp controls (Gamepad 2)
     //   if (gamepad2.dpad_down) {
       //     setRampAngle(RAMP_START);
        //} else if (gamepad2.dpad_up) {
          //  setRampAngle(RAMP_DOWN);
        //}

        // 2. Live tuning
        boolean currentB = gamepad1.b;
        if (currentB && !lastBState) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        lastBState = currentB;

        if (gamepad1.dpad_left && !lastDpadLeft)   { kP = Math.max(0, kP - stepSizes[stepIndex]); }
        lastDpadLeft = gamepad1.dpad_left;

        if (gamepad1.dpad_right && !lastDpadRight) { kP += stepSizes[stepIndex]; }
        lastDpadRight = gamepad1.dpad_right;

        if (gamepad1.dpad_up && !lastDpadUp)       { kD += stepSizes[stepIndex]; }
        lastDpadUp = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !lastDpadDown)   { kD = Math.max(0, kD - stepSizes[stepIndex]); }
        lastDpadDown = gamepad1.dpad_down;

        if (gamepad1.y && !lastYState)             { kS += stepSizes[stepIndex]; }
        lastYState = gamepad1.y;

        if (gamepad1.x && !lastXState)             { kS = Math.max(0, kS - stepSizes[stepIndex]); }
        lastXState = gamepad1.x;

        // Drive
        drive.driveFieldRelative(forward, strafe, rotate);

        // 3. Telemetry
        telemetry.addLine("--------------------------------");
        telemetry.addData("kP (D-Pad L/R)", "%.5f", kP);
        telemetry.addData("kD (D-Pad U/D)", "%.5f", kD);
        telemetry.addData("kS (X down / Y up)", "%.5f", kS);
        telemetry.addData("Step size (B)", "%.5f", stepSizes[stepIndex]);

        // Flower ramp telemetry
   //     telemetry.addData("Ramp Angle", currentRampAngle);
   //     telemetry.addData("Ramp Servo Position",
   //             MIN_POSITION + (currentRampAngle / 80.0)
   //                     * (MAX_POSITION - MIN_POSITION));

        telemetry.update();
    }

    // Flower ramp angle controller
 //   private void setRampAngle(double angle) {

    //    angle = Range.clip(angle, 0, 80);

       // currentRampAngle = angle;

      //  double position = MIN_POSITION +
        //        (angle / 80.0) * (MAX_POSITION - MIN_POSITION);

        //rampLeft.setPosition(position);
        // rampRight.setPosition(position);
    }

    /**
     * Returns {tx, ty} for the target, or null if there is no fresh, valid one.
     * If TARGET_TAG_IDS is not empty, only those AprilTags are considered. The two closest
     * to the crosshair are used and the result is the midpoint of their tx/ty. If only one
     * allowed tag is visible, that tag alone is used.
     */
  /*  private double[] getTarget() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
            return null;
        }

        if (TARGET_TAG_IDS.length == 0) {
            return new double[]{result.getTx(), result.getTy()};
        }
/*
        // Keep the two allowed tags closest to the crosshair
        double[] first = null;    // closest
        double[] second = null;   // second closest
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (!isAllowedTag(tag.getFiducialId())) continue;

            double[] cand = {tag.getTargetXDegrees(), tag.getTargetYDegrees()};
            if (first == null || Math.abs(cand[0] - goalX) < Math.abs(first[0] - goalX)) {
                second = first;
                first = cand;
            } else if (second == null || Math.abs(cand[0] - goalX) < Math.abs(second[0] - goalX)) {
                second = cand;
            }
        }

        if (first == null) return null;
        if (second == null) return first;   // only one tag visible: aim at it

        // Two tags visible: aim at the midpoint between them
        return new double[]{(first[0] + second[0]) / 2.0, (first[1] + second[1]) / 2.0};
    }

    private boolean isAllowedTag(int id) {
        for (int allowed : TARGET_TAG_IDS) {
            if (allowed == id) return true;
        }
        return false;
    }

 */
