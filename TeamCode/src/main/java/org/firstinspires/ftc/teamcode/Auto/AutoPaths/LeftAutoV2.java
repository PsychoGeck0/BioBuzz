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
import static com.pedropathing.ivy.pedro.PedroCommands.hold;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "LeftAutoV2", group = "Autonomous")
public class LeftAutoV2 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75);

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(10.7906, 46.7725, 180);
    private final Pose point2 = poseFactory.of(16.3107, 46.426, 180);
    private final Pose point3 = poseFactory.of(10.7655, 46.7978, 180);
    private final Pose point4 = poseFactory.of(21.2812, 46.5321, 178.5524);
    private final Pose point5 = poseFactory.of(59.8033, 132.8654, -90);
    private final Pose point5Control1 = poseFactory.of(17.4833, 133.4995, 0);
    private final Pose point5Control2 = poseFactory.of(46.6869, 99.6824, 0);
    private final Pose point6 = poseFactory.of(47.0141, 123.8697, -90);
    private final Pose point6Control1 = poseFactory.of(90.2613, 131.4962, 0);
    private final Pose point7 = poseFactory.of(46.6881, 130.7134, 90);
    private final Pose point8 = poseFactory.of(46.887, 123.768, 90);
    private final Pose point9 = poseFactory.of(47.3274, 129.7473, 90);
    private final Pose point10Start = poseFactory.of(47.3274, 129.7473, 90);
    private final Pose point10 = poseFactory.of(59.6101, 132.6435, -90);
    private final Pose point10Control1 = poseFactory.of(58.1265, 97.5582, 0);
    private final Pose point11Start = poseFactory.of(59.6101, 132.6435, -90);
    private final Pose point11 = poseFactory.of(7.8109, 122.9642, 0);
    private final Pose point11Control1 = poseFactory.of(69.4774, 111.8996, 0);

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
                hold(follower, point11)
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
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5Control2, point5).constant(point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).constant(point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8);
    }

    public Path path9() {
        return Paths.line(point8, point9).constant(point9);
    }

    public Path path10() {
        return Paths.curve(point10Start, point10Control1, point10).linear(point10Start, point10);
    }

    public Path path11() {
        return Paths.curve(point11Start, point11Control1, point11).linear(point11Start, point11);
    }
}
