package org.firstinspires.ftc.teamcode.Auto.AutoPaths;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class BlueV2 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(57.766, 8.3532, 90);
    private final Pose path1 = poseFactory.of(30.7463, 13.7485, 90);
    private final Pose point2Start = poseFactory.of(30.7463, 13.7485, 90);
    private final Pose point2 = poseFactory.of(29.9297, 46.8194, 90);
    private final Pose point3Start = poseFactory.of(29.9297, 46.8194, 180);
    private final Pose point3 = poseFactory.of(13.1519, 62.7328, 180);
    private final Pose point4 = poseFactory.of(19.3353, 62.6715, 179.4324);
    private final Pose point5Start = poseFactory.of(19.3353, 62.6715, 180);
    private final Pose point5 = poseFactory.of(13.2185, 63.032, 180);
    private final Pose point6 = poseFactory.of(19.735, 62.955, 179.3229);
    private final Pose point7Start = poseFactory.of(19.735, 62.955, 180);
    private final Pose point7 = poseFactory.of(62.3262, 134.1451, 270);
    private final Pose point7Control1 = poseFactory.of(0, 136.3692, 0);
    private final Pose point7Control2 = poseFactory.of(81.8015, 100.7212, 0);
    private final Pose point8Start = poseFactory.of(62.3262, 134.1451, 270);
    private final Pose point8 = poseFactory.of(55.082, 122.1704, 270);
    private final Pose point9Start = poseFactory.of(55.082, 122.1704, 270);
    private final Pose point9 = poseFactory.of(46.5769, 131.3676, 90);
    private final Pose point9Control1 = poseFactory.of(58.342, 104.9944, 0);
    private final Pose point10 = poseFactory.of(46.0865, 123.7126, 90);
    private final Pose point11 = poseFactory.of(46.0952, 131.8294, 90);
    private final Pose point12Start = poseFactory.of(46.0952, 131.8294, 90);
    private final Pose point12 = poseFactory.of(62.0348, 133.6801, 270);
    private final Pose point12Control1 = poseFactory.of(63.7613, 75.0661, 0);
    private final Pose point13 = poseFactory.of(10.0602, 117.1081, 270);
    private final Pose point13Control1 = poseFactory.of(73.1567, 109.1454, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8()),
                follow(follower, path9()),
                follow(follower, path10()),
                follow(follower, path11()),
                follow(follower, path12()),
                follow(follower, path13())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7Control2, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.curve(point9Start, point9Control1, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point9, point10).constant(point10);
    }

    public Path path11() {
        return Paths.line(point10, point11).constant(point11);
    }

    public Path path12() {
        return Paths.curve(point12Start, point12Control1, point12).linear(point12Start, point12);
    }

    public Path path13() {
        return Paths.curve(point12, point13Control1, point13).constant(point13);
    }
}
