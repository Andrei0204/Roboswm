package org.firstinspires.ftc.teamcode.subsystems;



import static com.pedropathing.ivy.commands.Commands.*;

import static com.pedropathing.ivy.groups.Groups.sequential;

import static org.firstinspires.ftc.teamcode.subsystems.Intake.Tavalug.Mode.COLLECT_FLOARE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;


import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeSystem;
import org.firstinspires.ftc.teamcode.subsystems.Launch.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Launch.Launcher;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.CommandOpMode;
import org.firstinspires.ftc.teamcode.util.ShootingCalc;
import org.firstinspires.ftc.teamcode.util.ShotTable;

@Config
public class Tele extends CommandOpMode {

    public static double flywheelspeed = 0, anglepivot = 0.32, anglenorm = 0, anglenou = 1;
    Alliance alliance;
    Pose Goal;

    Pose robopose = null;
    Pose turpose = null;
    public static boolean useShotTable = true;
    /** Turret tracking is disabled when the turret is closer than this (in) to the goal. Tunable on the dashboard. */
    public static double TURRET_MIN_DIST = 16;
    // Turret pivot offset from the robot center, robot frame (x forward, y left), inches. Tune from your CAD.
    public static double TURRET_OFFSET_X = -2.6, TURRET_OFFSET_Y = 0;

    /**
     * Predictive feedforward for the turret: aims for the robot heading LEAD_S seconds from now
     * (heading + omega * LEAD_S), so the turret doesn't lag behind while the robot turns.
     * LEAD_S = loop delay + servo response. Tune: spin the robot in place and raise LEAD_S until
     * the turret stops trailing the goal. 0 = off.
     */
    public static double TURRET_LEAD_S = 0.08;
    /** Switch for the turret feedforward above: false = aim with the current heading only. Tunable on the dashboard. */
    public static boolean USE_TURRET_FF = true;
    /** Last robot turn rate used for the prediction, rad/s (telemetry). */
    public static double TURRET_VEL_LEAD_S = 0.4;
    /** Switch for the driving speed compensation above: false = aim from the current position. Tunable on the dashboard. */
    public static boolean USE_TURRET_VEL_FF = true;
    /**
     * Same driving speed compensation for the flywheel RPM and the hood: the table is read with the distance
     * from where the turret will be in TURRET_VEL_LEAD_S. false = use the current distance. Tunable on the dashboard.
     */
    public static boolean USE_SHOT_VEL_FF = true;
    /** Last robot velocity used for the prediction: field x/y in/s, turn rate rad/s. */
    double vx = 0, vy = 0, omega = 0;

    boolean flowerDown = false;
    boolean lastFlowerBtn = false;
    /** Field y (in) where the goal auto-switches between audience and rear. Tunable on the dashboard. */
    public static double FAR_Y = 72;
    /** When true the goal switches by itself as the robot crosses FAR_Y (B still toggles, until the next crossing). */
    public static boolean AUTO_SIDE = true;
    /**
     * Old rule: when the robot is past the goal's y, always use the shortest table shot.
     * It ignores the real distance (on RED it covered y 56..76), so it is OFF by default.
     */
    public static boolean FAR_SIDE_MIN_SHOT = false;


    RoboModules r;
    /** Turret to goal, inches: the real one now, and the one used for RPM + hood (with the driving compensation). */
    double distance, shotDistance;
    IntakeSystem is;

    Follower follower;

    ElapsedTime timp;

    public Tele(Alliance alliance) {
        this.alliance = alliance;

    }

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        timp = new ElapsedTime();
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.localizer.reset();
        follower.setPose(alliance == Alliance.RED ? ShootingCalc.RED_START : ShootingCalc.BLUE_START);

        if (alliance == Alliance.RED)
            Goal = ShootingCalc.RED_AUD;
        else
            Goal = ShootingCalc.BLUE_REAR   ;
        r = new RoboModules(hardwareMap);
        is = r.is;
    }

    @Override
    public void init_loop() {
        if (gamepad1.y) r.t.resetEncoder();
        telemetry.addData("turrey", r.t.getRawAngleDegrees());
        telemetry.update();
    }


    @Override
    public void start() {
        if (OpModeStorage.autonomousEndPose.x() != 0)
            follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
        robopose = follower.pose();
//        r.p.set(0.24);
        OpModeStorage.autonomousEndPose = new Pose(0, 0);
    }
    @Override
    public void loop() {
        robopose = follower.pose();
        turpose = getTurretPose(robopose);
        autoSwitchGoal();
        follower.update();
        Scheduler.execute();
        teleopdrive();
        update();
        telemetry();
        if (gamepad1.dpadDownWasPressed()) {
            follower.setPose(alliance == Alliance.RED ? ShootingCalc.RED_START : ShootingCalc.BLUE_START);
        }
        if (gamepad1.dpadUpWasPressed()) {
            follower.setPose(alliance == Alliance.RED ? ShootingCalc.RED_START_new : ShootingCalc.BLUE_START_new);
        }
        boolean trigger = gamepad1.right_trigger > 0.2;
        if (trigger && !lastTrigger && !shooting) {
            Scheduler.schedule(launch());
        }
        lastTrigger = trigger;


        boolean flowerBtn = gamepad1.left_trigger_pressed;
        if (flowerBtn && !lastFlowerBtn) {
            r.f.setMode(r.f.getMode() == Flower.Mode.DOWN ? Flower.Mode.UP : Flower.Mode.DOWN);
        }
        lastFlowerBtn = flowerBtn;
        IntakeSystem.State collect = r.f.getMode() == Flower.Mode.DOWN ? IntakeSystem.State.COLLECT_FLOWER : IntakeSystem.State.COLLECT;


        if (lastCollectBtn && !gamepad1.right_bumper) packUntilNs = System.nanoTime() + (long) (PACK_MS * 1e6);
        lastCollectBtn = gamepad1.right_bumper;
        boolean packing = System.nanoTime() < packUntilNs;

        if (shooting) is.set(IntakeSystem.State.SHOOT);
        else if (gamepad1.right_bumper) is.set(collect);
        else if (gamepad1.left_bumper) is.set(IntakeSystem.State.REVERSE);
        else if (packing) is.set(IntakeSystem.State.PACK);
        else is.set(IntakeSystem.State.OFF);
        r.f.update(is.tavalug.isDown());

        // The goal never changes in the middle of a shot.
        if ((gamepad1.bWasPressed() || gamepad2.bWasPressed()) && !shooting) {
            Goal = ShootingCalc.other(alliance, Goal);
        }
    }

    boolean lastTrigger = false;
    boolean lastCollectBtn = false;
    /** How long PACK runs after the intake bumper is released, ms. */
    public static double PACK_MS = 200;
    /** When the current PACK ends (System.nanoTime). */
    long packUntilNs = 0;

    String  goalName() {
        if (Goal == null) return "null";
        boolean aud = Goal.x() == ShootingCalc.RED_AUD.x() && Goal.y() == ShootingCalc.RED_AUD.y()
                || Goal.x() == ShootingCalc.BLUE_AUD.x() && Goal.y() == ShootingCalc.BLUE_AUD.y();
        return aud ? "AUDIENCE" : "REAR";
    }

    /**
     * All per-loop subsystem updates, run directly (no scheduler/commands).
     */
    void update() {
        is.updatePid();
        updateVelocity(); // before shootcalc() and turret(): both use it
        // RPM + hood keep updating during the shot too, so every ball is compensated while driving.
        shootcalc();
        r.l.updateshooting(flywheelspeed);
        turret();
        r.t.tester();
        r.l.tester();
        // The hood only moves for a shot; otherwise the servo holds its last position.
        if (hoodActive) {
            r.p.setPos(anglepivot);
            r.p.tester();
        }
        rpmLight();
    }

    void telemetry() {
        telemetry.addData("idk",r.p.getPos());
        telemetry.addData("distance in", "%.1f", distance);
        telemetry.addData("shot distance in", "%.1f", shotDistance);
        telemetry.addData("shot vel FF", USE_SHOT_VEL_FF ? "ON" : "OFF");
        telemetry.addData("robot x,y", "%.1f, %.1f", robopose == null ? Double.NaN : robopose.x(),
                robopose == null ? Double.NaN : robopose.y());
        telemetry.addData("turret x,y", "%.1f, %.1f", turpose == null ? Double.NaN : turpose.x(),
                turpose == null ? Double.NaN : turpose.y());
        telemetry.addData("goal x,y", "%.1f, %.1f", Goal == null ? Double.NaN : Goal.x(),
                Goal == null ? Double.NaN : Goal.y());
        telemetry.addData("target rpm", "%.0f", flywheelspeed);
        telemetry.addData("real rpm", "%.0f", r.l.getRPM());
        telemetry.addData("turret angle deg", "%.1f", r.t.getRawAngleDegrees());
        telemetry.addData("turn rate deg/s", "%.0f", Math.toDegrees(omega));                    ///optional putin?
        telemetry.addData("turret lead deg", "%.1f", -Math.toDegrees(turretLead()));
        telemetry.addData("turret FF", USE_TURRET_FF ? "ON" : "OFF");
        telemetry.addData("turret vel FF", USE_TURRET_VEL_FF ? "ON" : "OFF");
        telemetry.addData("robot vel x,y in/s", "%.1f, %.1f", vx, vy);
        telemetry.addData("turret vel lead x,y in", "%.1f, %.1f", vx * velocityLeadTime(), vy * velocityLeadTime());
        telemetry.update();
    }

    /** Driver light: AMBER = shooting at the audience goal, BLUE = rear goal. */
    void rpmLight() {
        r.led.set(goalName().equals("AUDIENCE") ? Indicator.Color.AMBER : Indicator.Color.BLUE);
    }

    /** True from gate open to gate close. loop() puts the intake in SHOOT while it is true. */
    boolean shooting = false;
    /** True from the trigger press to gate close: the only time the hood servo is commanded. */
    boolean hoodActive = false;

    /** Open gate + set hood, 100 ms for the hood to arrive, intake SHOOT for 400 ms, close gate. */
    private Command launch() {
        return sequential(
                instant(() -> {
                    hoodActive = true;
                    r.g.setMode(Gate.Mode.OPEN);
                }),
                waitMs(250),
                instant(()->      shooting = true),
                waitMs(400),
                instant(() -> {
                    r.g.setMode(Gate.Mode.CLOSE);
                    shooting = false;
                    hoodActive = false;
                })
        );
    }
    /**
     * Sets flywheel RPM + hood from the distance to the goal when useShotTable is on,
     * compensated for the driving speed (USE_SHOT_VEL_FF).
     */
    public void shootcalc() {
        if (!useShotTable || robopose == null || Goal == null) return;
        Pose aim = Goal;
        distance = Math.hypot(aim.x() - turpose.x(), aim.y() - turpose.y());
        double lead = shotLeadTime();
        shotDistance = Math.hypot(aim.x() - (turpose.x() + vx * lead), aim.y() - (turpose.y() + vy * lead));
        // Robot past the goal's y (y > goal y on audience, y < goal y on rear): use the smallest shot in the table.
        boolean aud = goalName().equals("AUDIENCE");
        boolean farSide = FAR_SIDE_MIN_SHOT && (aud ? robopose.y() > Goal.y() : robopose.y() < Goal.y());
        ShotTable.Shot shot = farSide
                ? ShotTable.get(!aud, ShotTable.minDistance(!aud))
                : ShotTable.get(!aud, shotDistance);
        flywheelspeed = shot.rpm;
        anglepivot = Math.max(org.firstinspires.ftc.teamcode.subsystems.Launch.Pivot.MIN,
                Math.min(org.firstinspires.ftc.teamcode.subsystems.Launch.Pivot.MAX, shot.hood));
    }

    Pose getTurretPose(Pose robot) {
        double h = robot.heading();
        double cos = Math.cos(h), sin = Math.sin(h);
        return new Pose(
                robot.x() + TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin,
                robot.y() + TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos,
                h);
    }

    /** Heading change predicted by the turret feedforward, rad (0 when the switch is off). */
    double turretLead() {
        return USE_TURRET_FF ? omega * TURRET_LEAD_S : 0;
    }
    /** Seconds of driving predicted by the velocity compensation (0 when the switch is off). */
    double velocityLeadTime() {
        return USE_TURRET_VEL_FF ? TURRET_VEL_LEAD_S : 0;
    }

    /** Same, for the flywheel RPM and the hood. */
    double shotLeadTime() {
        return USE_SHOT_VEL_FF ? TURRET_VEL_LEAD_S : 0;
    }

    void updateVelocity() {
        Velocity velocity = follower.localizer.velocity();
        vx = velocity.vx;
        vy = velocity.vy;
        omega = velocity.omega;
    }

    Pose futureTurretPose() {
        double time = velocityLeadTime();
        return new Pose(
                turpose.x() + vx * time,
                turpose.y() + vy * time,
                robopose.heading() + turretLead()
        );
    }

    void turret() {
        Pose aim = Goal;
        Pose future = futureTurretPose();
        double dx = aim.x() - future.x();
        double dy = aim.y() - future.y();
        if (Math.hypot(aim.x() - turpose.x(), aim.y() - turpose.y()) < TURRET_MIN_DIST || Math.hypot(dx, dy) < TURRET_MIN_DIST) return;
        double theta = Math.atan2(dy, dx);

        anglenou = theta;
        anglenorm = theta - future.heading();

        // Wrap to [-180, 180] degrees.
        while (anglenorm > Math.PI) anglenorm -= 2 * Math.PI;
        while (anglenorm < -Math.PI) anglenorm += 2 * Math.PI;

        double cmdDeg = Math.toDegrees(anglenorm);
        r.t.setTargetDegrees(cmdDeg);
    }
    Boolean lastAudSide = null;

    /** Picks the goal for the robot's side on the first loop, then switches it when the robot crosses FAR_Y (audience side y < FAR_Y, rear side y > FAR_Y). B can still override in between. */
    void autoSwitchGoal() {
        if (!AUTO_SIDE || robopose == null || Goal == null) return;
        if (shooting) return; // never in the middle of a shot
        boolean audSide = robopose.y() < FAR_Y;
        if ((lastAudSide == null || audSide != lastAudSide)
                && audSide != goalName().equals("AUDIENCE")) {
            Goal = ShootingCalc.other(alliance, Goal);
        }
        lastAudSide = audSide;
    }

    public void teleopdrive() {
        follower.manual(-gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                Math.abs(gamepad1.right_stick_x) < 0.2 ? 0 : -gamepad1.right_stick_x
        );
    }


}