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

@Autonomous(name = "NewLeftPath", group = "Autonomous")

public class NewLeftPath
    {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(21.9164, 46.5959, 180);
    private final Pose point2 = poseFactory.of(10.3031, 46.9974, 180);
    private final Pose point3 = poseFactory.of(22.0565, 46.8803, 180);
    private final Pose point4 = poseFactory.of(9.8913, 47.0211, 180);
    private final Pose point5Start = poseFactory.of(9.8913, 47.0211, 180);
    private final Pose point5 = poseFactory.of(57.0959, 8.0318, 90);
    private final Pose point5Control1 = poseFactory.of(38.6433, 13.7747, 0);
    private final Pose point6 = poseFactory.of(17.7472, 100.6905, 90);
    private final Pose point6Control1 = poseFactory.of(10.6846, 43.2381, 0);
    private final Pose point7 = poseFactory.of(46.4337, 130.8422, 90);
    private final Pose point8 = poseFactory.of(46.5044, 117.9091, 90);
    private final Pose point9 = poseFactory.of(46.8445, 131.2395, 90);
    private final Pose point10Start = poseFactory.of(46.8445, 131.2395, 90);
    private final Pose point10 = poseFactory.of(59.6428, 132.3134, 270);
    private final Pose point10Control1 = poseFactory.of(60.4176, 91.9565, 0);
    private final Pose point11 = poseFactory.of(10.9481, 95.3873, 0.1117);
    private final Pose point11Control1 = poseFactory.of(19.1711, 95.4033, 0);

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
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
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
        return Paths.curve(point10, point11Control1, point11).reverseTangent();
    }
}

