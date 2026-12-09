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

@Autonomous(name = "almost almost", group = "Autonomous")
public class almost extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75);

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(10.7906, 23.6381, -90);
    private final Pose path1Control1 = poseFactory.of(63.3402, 43.4063, 0);
    private final Pose point2 = poseFactory.of(9.9436, 9.7275, -90);
    private final Pose point3 = poseFactory.of(11.8287, 23.7805, -90);
    private final Pose point4 = poseFactory.of(9.7259, 10.2767, -90);
    private final Pose point5 = poseFactory.of(59.5184, 133.1564, -90);
    private final Pose point5Control1 = poseFactory.of(22.669, 63.5999, 0);
    private final Pose point5Control2 = poseFactory.of(16.342, 124.8129, 0);
    private final Pose point5Control3 = poseFactory.of(53.3795, 100.1417, 0);
    private final Pose point6Start = poseFactory.of(59.5184, 133.1564, -90);
    private final Pose point6 = poseFactory.of(46.2901, 110.3808, 90);
    private final Pose point7 = poseFactory.of(46.3175, 131.0794, 90);
    private final Pose point8 = poseFactory.of(45.8449, 109.9982, 90);
    private final Pose point9 = poseFactory.of(46.2179, 131.1656, 90);
    private final Pose point10 = poseFactory.of(59.7062, 117.6936, 90);
    private final Pose point11 = poseFactory.of(59.6055, 132.5861, -89.6127);
    private final Pose point12Start = poseFactory.of(59.6055, 132.5861, -90);
    private final Pose point12 = poseFactory.of(9.7338, 118.6007, 0);
    private final Pose point12Control1 = poseFactory.of(66.1575, 102.9069, 0);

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
                hold(follower, point12)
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
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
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
        return Paths.curve(point4, point5Control1, point5Control2, point5Control3, point5).constant(point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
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
        return Paths.line(point9, point10).constant(point10);
    }

    public Path path11() {
        return Paths.line(point10, point11).reverseTangent();
    }

    public Path path12() {
        return Paths.curve(point12Start, point12Control1, point12).linear(point12Start, point12);
    }
}
