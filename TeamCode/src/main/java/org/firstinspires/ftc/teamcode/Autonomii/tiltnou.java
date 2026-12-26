package org.firstinspires.ftc.teamcode.Autonomii;

import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeSystem;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Auto;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Flower;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;

@Autonomous
public class tiltnou extends CommandOpMode {
    Auto auto = null;
    Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    // Poses
    private final Pose startPose = poseFactory.of(58.4, 4.3, 180);
    private final Pose path1 = poseFactory.of(10, 20, 270);
    private final Pose pathp = poseFactory.of(10, 5, 270);
    private final Pose jiggle = poseFactory.of(12, 8, 275);
    private final Pose point2 = poseFactory.of(47, 115, 70);
    private final Pose point2Control1 = poseFactory.of(25, 87.75, 0);
    private final Pose point3 = poseFactory.of(50, 126, 90);
    private final Pose iesitfloare = poseFactory.of(50.1693, 115.9553, 91.3769);
    private final Pose plecatadoua = poseFactory.of(27.167, 50, -113.6802);
    private final Pose iafloare = poseFactory.of(16, 44.1028, 180);

    private final Pose aruncafloarefirst = poseFactory.of(48, 10, 180);

    private final Pose preloadaliat = poseFactory.of(12, 66, 180);
    private final Pose preloadaliat1 = poseFactory.of(6.1022, 19.0033, 0);
    private final Pose preloadaliat2 = poseFactory.of(51.014, 71.0993, 0);
    private final Pose preloadaliat3 = poseFactory.of(38.5257, 68, 0);
    private final Pose parck = poseFactory.of(18, 91.415, 47.1102);


    public Path path1() {
        return Paths.line(startPose, path1).linear(startPose, path1).with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }


    public Path path1p() {
        return Paths.line(path1, pathp).linear(path1, pathp).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }
    public Path path1jiggle() {
        return Paths.line(pathp, jiggle).linear(pathp, jiggle).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }


    public Path path2() {
        return Paths.curve(pathp, point2Control1, point2).linear(pathp, point2, 0.3);
    }


    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path iesfloare() {
        return Paths.line(point3, iesitfloare).reverseTangent();
    }

    public Path floareb() {
        return Paths.line(iesitfloare, plecatadoua).tangent();
    }

    public Path colectfloare() {
        return Paths.line(plecatadoua, iafloare).linear(plecatadoua, iafloare, 0.5);
    }

    public Path iesifloare2() {
        return Paths.line(iafloare, plecatadoua).reverseTangent();
    }


    public Path salutaruncam() {
        return Paths.line(plecatadoua, aruncafloarefirst).reverseTangent();
    }
    public Path preloadaliat() {
        return Paths.curve(aruncafloarefirst, preloadaliat1, preloadaliat2, preloadaliat3, preloadaliat).constant(preloadaliat);
    }

    public Path parcarea() {
        return Paths.line(point3, parck).reverseTangent();
    }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.localizer.reset();
        follower.update();
        follower.setPose(startPose);
        auto = new Auto(Alliance.RED, hardwareMap);
        auto.update(follower.pose());

    }

    @Override
    public void init_loop() {
        if (gamepad1.y) auto.r.t.resetEncoder();
        auto.update(follower.pose());
        Scheduler.execute();
        follower.update();
    }

    @Override
    public void start() {
        auto.enable();
        Scheduler.schedule(autoroutine());
    }

    @Override
    public void loop() {
        auto.update(follower.pose());
        Scheduler.execute();
        follower.update();
        auto.telemetry(telemetry);
        telemetry.addData("T", follower.parametricCompletion());
        telemetry.update();


    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
    }

    private Command autoroutine() {
        return sequential(
                // Every launch uses the ShotTable + goal tracking, same as TeleOp.
                waitMs(2000),
                auto.launch(),
                auto.intake(IntakeSystem.State.COLLECT),
                follow(follower, path1()).raceWith(waitMs(1000)),
                instant(() -> auto.changegoal()),

                follow(follower, path1p()).raceWith(waitMs(500)),
                waitMs(500),
                auto.intake(IntakeSystem.State.COLT),
                waitMs(400),
                auto.intake(IntakeSystem.State.COLLECT),
//                follow(follower,path1jiggle())
                waitMs(400),
                follow(follower, path2()),
                auto.intake(IntakeSystem.State.OFF),
                waitMs(600),
                auto.launch(),
                auto.r.f.setModeC(Flower.Mode.DOWN),
                auto.intake(IntakeSystem.State.COLLECT_FLOWER),
                waitMs(100),
                follow(follower, path3()).raceWith(waitMs(500)),
                waitMs(1200),
                auto.intake(IntakeSystem.State.OFF),
                waitMs(100),
                auto.launch(),
                follow(follower, iesfloare()),
                instant(() -> auto.changegoal()),
                follow(follower, floareb()).with(waitUntil(() -> follower.pose().y() < 100).then(auto.r.f.setModeC(Flower.Mode.UP))),
                auto.r.f.setModeC(Flower.Mode.DOWN),
                auto.intake(IntakeSystem.State.COLLECT_FLOWER),
                follow(follower, colectfloare()).raceWith(waitMs(500)),
                waitMs(1500),
                follow(follower, iesifloare2()),
                auto.r.f.setModeC(Flower.Mode.UP),
                follow(follower, salutaruncam()),
                auto.intake(IntakeSystem.State.OFF),

                waitMs(500),
                auto.launch(),
                follow(follower,preloadaliat()).with(waitUntil(() -> follower.pose().y() > 50).then(auto.intake(IntakeSystem.State.COLLECT))),
                follow(follower, salutaruncam()),
                auto.launch(),
                instant(() -> auto.changegoal()),
                follow(follower, parcarea())
                //               follow(follower,iesfloare()),
        );
    }


}
