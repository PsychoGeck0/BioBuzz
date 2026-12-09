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

@Autonomous(name = "RedV3", group = "Autonomous")
public class RedV3 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(22.976, 46.5959, 180);
    private final Pose point2 = poseFactory.of(9.9497, 46.8672, 180);
    private final Pose point3 = poseFactory.of(22.394, 46.9067, 180);
    private final Pose point4 = poseFactory.of(9.7283, 46.8398, 180);
    private final Pose point5 = poseFactory.of(22.6744, 46.4498, 180);
    private final Pose point6 = poseFactory.of(25.0771, 118.8617, -91.9005);
    private final Pose point7 = poseFactory.of(61.863, 118.1048, -90);
    private final Pose point8 = poseFactory.of(60.4146, 132.8081, -90);
    private final Pose point9Start = poseFactory.of(60.4146, 132.8081, -90);
    private final Pose point9 = poseFactory.of(45.8641, 117.9978, 90);
    private final Pose point9Control1 = poseFactory.of(81.1684, 117.4303, 0);
    private final Pose point10 = poseFactory.of(46.7686, 131.0625, 90);
    private final Pose point11 = poseFactory.of(46.4073, 116.9684, 90);
    private final Pose point12 = poseFactory.of(46.6687, 130.5166, 90);
    private final Pose point13 = poseFactory.of(58.9796, 108.8568, 90);
    private final Pose point14 = poseFactory.of(59.2248, 132.8963, -90.5843);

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
                follow(follower, path13()),
                follow(follower, path14())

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
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.line(point6, point7).constant(point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8);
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
        return Paths.line(point11, point12).constant(point12);
    }

    public Path path13() {
        return Paths.line(point12, point13).constant(point13);
    }

    public Path path14() {
        return Paths.line(point13, point14).reverseTangent();
    }
}
