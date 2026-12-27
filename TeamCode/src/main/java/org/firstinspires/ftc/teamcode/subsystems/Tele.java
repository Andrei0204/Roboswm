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
import org.firstinspires.ftc.teamcode.subsystems.Launch.Turret;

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
    public static double TURRET_LEAD_S = 0.05;
    /** How fast omega changes (rad/s^2), and the average loop time (s). */
    /** Better turret feedforward for spinning fast. false = the old one (omega * TURRET_LEAD_S). */
    public static boolean USE_FAST_SPIN_FF = false;
    double alpha = 0, loopTime = 0.05;
    long lastVelNs = 0;

    /** Driving acceleration for the turret (only the turret, not RPM / hood). false = speed only. */
    public static boolean USE_TURRET_ACCEL_FF = true;

    public static double DEADBAND_TRUE = 2;
    /** Low pass filter of the acceleration, s. Bigger = calmer turret, but reacts later. */
    public static double ACCEL_LPF_S = 0.8;
    /** Filtered driving acceleration, field x/y, in/s^2. */
    double ax = 0, ay = 0;
    /** Switch for the turret feedforward above: false = aim with the current heading only. Tunable on the dashboard. */
    public static boolean USE_TURRET_FF = true;
    /** Last robot turn rate used for the prediction, rad/s (telemetry). */
    public static double TURRET_VEL_LEAD_S = 0.3;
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
    public static double PUTERE = 2;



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
        autoSwitchGoal();
        follower.update();
        if (USE_FAST_SPIN_FF) robopose = follower.pose(); // the pose just measured, not the last loop's
        turpose = getTurretPose(robopose);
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
        if ((gamepad1.bWasPressed() || gamepad2.bWasPressed()) && !hoodActive) {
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
        r.t.setShooting(hoodActive); // no full-turn swing from the trigger press to gate close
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
        telemetry.addData("fast spin FF", USE_FAST_SPIN_FF ? "ON" : "OFF");
        telemetry.addData("turret FF", USE_TURRET_FF ? "ON" : "OFF");
        telemetry.addData("turret vel FF", USE_TURRET_VEL_FF ? "ON" : "OFF");
        telemetry.addData("robot vel x,y in/s", "%.1f, %.1f", vx, vy);
        telemetry.addData("robot accel x,y in/s2", "%.0f, %.0f", ax, ay);
        telemetry.addData("turret drive lead x,y in", "%.1f, %.1f", driveShift(vx, ax), driveShift(vy, ay));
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
        if (!USE_TURRET_FF) return 0;
        if (!USE_FAST_SPIN_FF) return omega * TURRET_LEAD_S;
        double t = TURRET_LEAD_S + loopTime / 2; // a command is held a whole loop: half a loop old on average
        return omega * t + alpha * t * t / 2;
    }
    /** Seconds of driving predicted for the flywheel RPM and the hood (0 when the switch is off). */
    double shotLeadTime() {
        return USE_SHOT_VEL_FF ? TURRET_VEL_LEAD_S : 0;
    }

    void updateVelocity() {
        Velocity velocity = follower.localizer.velocity();
        double lastVx = vx, lastVy = vy;
        vx = velocity.vx;
        vy = velocity.vy;
        double lastOmega = omega;
        omega = velocity.omega;

        long now = System.nanoTime();
        double dt = (now - lastVelNs) / 1e9;
        if (lastVelNs != 0 && dt < 0.25) {
            alpha += dt / (dt + 0.05) * ((omega - lastOmega) / dt - alpha); // smoothed over about 50 ms
            loopTime += 0.1 * (dt - loopTime);

            // a = (v now - v before) / dt, then low pass filter: a += k * (new - a)
            double k = dt / (dt + ACCEL_LPF_S);
            ax += k * ((vx - lastVx) / dt - ax);
            ay += k * ((vy - lastVy) / dt - ay);
        }
        lastVelNs = now;
    }

    /**
     * How far (in) driving moves the aim on one axis, v = speed, a = acceleration:
     *   until the ball leaves (t):  v*t + a*t^2/2
     *   while the ball flies:       (v + a*t) * flight   (it keeps the speed it left with)
     */
    double driveShift(double v, double a) {
        if (!USE_TURRET_VEL_FF) return 0;
        if (!USE_TURRET_ACCEL_FF) a = 0;
        double t = TURRET_LEAD_S, flight = TURRET_VEL_LEAD_S - t;
        return v * t + a * t * t / 2 + (v + a * t) * flight;
    }

    Pose futureTurretPose() {
        double shiftX = driveShift(vx, ax), shiftY = driveShift(vy, ay);
        if (USE_FAST_SPIN_FF) {
            // The pivot is off center: spinning moves it, and the ball keeps that speed while it flies.
            Pose p = getTurretPose(new Pose(robopose.x(), robopose.y(), robopose.heading() + turretLead()));
            double flight = TURRET_VEL_LEAD_S - TURRET_LEAD_S;
            return new Pose(
                    p.x() + shiftX - omega * (p.y() - robopose.y()) * flight,
                    p.y() + shiftY + omega * (p.x() - robopose.x()) * flight,
                    p.heading());
        }
        return new Pose(
                turpose.x() + shiftX,
                turpose.y() + shiftY,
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
        r.t.setTargetDegrees(cmdDeg, USE_FAST_SPIN_FF ? DEADBAND_TRUE : Turret.DEADBAND_DEG); // small = no visible steps
    }
    Boolean lastAudSide = null;

    /** Picks the goal for the robot's side on the first loop, then switches it when the robot crosses FAR_Y (audience side y < FAR_Y, rear side y > FAR_Y). B can still override in between. */
    void autoSwitchGoal() {
        if (!AUTO_SIDE || robopose == null || Goal == null) return;
        if (hoodActive) return; // never in the middle of a shot (from the trigger press)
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
                Math.abs(gamepad1.right_stick_x) < 0.2 ? 0 : -gamepad1.right_stick_x * PUTERE
        );
    }


}