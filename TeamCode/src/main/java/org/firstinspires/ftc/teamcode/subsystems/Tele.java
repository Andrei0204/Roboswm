package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.subsystems.Launch.LaunchCommand;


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
    // Turret pivot offset from the robot center, robot frame (x forward, y left), inches. Tune from your CAD.
    public static double TURRET_OFFSET_X = -2.6, TURRET_OFFSET_Y = 0;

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
    /**
     * Driver trims, added to every ShotTable shot (gamepad 2 dpad). Kept until the robot restarts.
     * When a trim makes the shots go in, save the point (gamepad 2 X) and put it in ShotTable.
     */
    public static double RPM_TRIM = 0, HOOD_TRIM = 0;
    public static double RPM_TRIM_STEP = 20, HOOD_TRIM_STEP = 0.003;

    /**
     * Fixed shot used while gamepad2.a manual mode is on.
     */

    RoboModules r;
    double distance;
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

        // Created in init (not start) so the turret encoder can be reset during init_loop.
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
        r.p.set(0.24);


        OpModeStorage.autonomousEndPose = new Pose(0, 0);
    }

    @Override
    public void loop() {
        // Update the localizer FIRST, so the turret aims with this loop's pose, not the last one.
        follower.update();
        robopose = follower.pose();
        updateRobotSpeed();
        turpose = getTurretPose(robopose);
        autoSwitchGoal();

        Scheduler.execute(); 

        teleopdrive();
        update();
        shotLogTick();
        telemetry();
        if (gamepad1.dpadDownWasPressed()) {

            follower.setPose(alliance == Alliance.RED ? ShootingCalc.RED_START : ShootingCalc.BLUE_START);
        }
        if (gamepad1.dpadUpWasPressed()) {

            follower.setPose(alliance == Alliance.RED ? ShootingCalc.RED_START_new : ShootingCalc.BLUE_START_new);
        }
        // One shot per press: the trigger must be released before the next one.
        boolean trigger = gamepad1.right_trigger > 0.2;
        if (trigger && !lastTrigger) {
            shotLogPress();
            Scheduler.schedule(launch());
        }
        lastTrigger = trigger;

        // D-pad up toggles the flower between DOWN and UP.
        // Edge detection: toggles once per press, not every loop while held.
        boolean flowerBtn = gamepad1.left_trigger_pressed;
        if (flowerBtn && !lastFlowerBtn) {
            r.f.setMode(r.f.getMode() == Flower.Mode.DOWN ? Flower.Mode.UP : Flower.Mode.DOWN);
        }
        lastFlowerBtn = flowerBtn;

        // Intake runs while right bumper is held (left bumper = reverse) OR while a shot is feeding.
        // Flower down -> state 3 (flower collect), flower up -> state 1.
        // Set directly every loop, so shooting can never block or override it.
        double collect = r.f.getMode() == Flower.Mode.DOWN ? 3 : 1;
        is.set(LaunchCommand.intakeState(feed, gamepad1.right_bumper ? collect : gamepad1.left_bumper ? 4 : 0));

        // ---- Gamepad 2: shot trims + saving good table points ----
        if (gamepad2.dpadUpWasPressed()) RPM_TRIM += RPM_TRIM_STEP;
        if (gamepad2.dpadDownWasPressed()) RPM_TRIM -= RPM_TRIM_STEP;
        if (gamepad2.dpadRightWasPressed()) HOOD_TRIM += HOOD_TRIM_STEP;
        if (gamepad2.dpadLeftWasPressed()) HOOD_TRIM -= HOOD_TRIM_STEP;
        if (gamepad2.aWasPressed()) { RPM_TRIM = 0; HOOD_TRIM = 0; }
        if (gamepad2.xWasPressed()) {
            savedPoints.add(0, String.format("add(%.1f, %.0f, %.3f);", distance, flywheelspeed, anglepivot));
            while (savedPoints.size() > 8) savedPoints.remove(savedPoints.size() - 1);
        }

        // Shot result for the log: gamepad2 right bumper = last shot went IN, left bumper = MISSED.
        if (gamepad2.rightBumperWasPressed()) shotLogResult("IN");
        if (gamepad2.leftBumperWasPressed()) shotLogResult("MISS");

        // The goal never changes in the middle of a shot.
        if ((gamepad1.bWasPressed() || gamepad2.bWasPressed()) && feed == LaunchCommand.Feed.OFF) {
            onGoalSwitched();
            Goal = ShootingCalc.other(alliance, Goal);
        }
    }

    boolean lastTrigger = false;
    final java.util.List<String> savedPoints = new java.util.ArrayList<>();
    long lastLoopNs = 0;
    double loopMs = 0;

    // ---- DIAG state ----
    boolean hasPrevCmd = false, switchPending = false;
    double prevCmdDeg = 0, lastWrapFrom = 0, lastWrapTo = 0;
    int wrapCount = 0, switchCount = 0;
    double switchFromCmd = 0, switchFromDist = 0, switchFromTurret = 0;

    static double wrap180(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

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
        r.p.setPos(anglepivot);
        is.updatePid();
        // RPM + hood are frozen from the press until the last ball is out: every ball, same shot.
        if (feed == LaunchCommand.Feed.OFF) shootcalc();
        r.l.updateshooting(flywheelspeed);
        turret();
        r.t.tester();
        r.l.tester();
        r.p.tester();
        //r.bs.update();
        rpmLight();
    }

    void telemetry() {
        long nowNs = System.nanoTime();
        loopMs = lastLoopNs == 0 ? 0 : (nowNs - lastLoopNs) / 1e6;
        lastLoopNs = nowNs;
        double cmdDeg = Math.toDegrees(anglenorm);
        double turDeg = r.t.getRawAngleDegrees();
        double turErr = cmdDeg - turDeg;
        double bearingDeg = Math.toDegrees(anglenou);
        double headingDeg = robopose == null ? Double.NaN : Math.toDegrees(robopose.heading());
        boolean clamped = distance < ShotTable.minDistance() || distance > ShotTable.maxDistance();

        // ===== TRANSFER =====
        telemetry.addLine("=== TRANSFER ===");
        telemetry.addData("plates rpm  transfer / intake", "%.1f / %.1f   target %.1f",
                r.tr.getVelocity(), r.i.getRpm(), r.tr.getTargetRpm());
        telemetry.addData("plates power transfer / intake", "%.2f / %.2f%s", r.tr.getPower(), r.i.getPower(),
                org.firstinspires.ftc.teamcode.subsystems.Intake.Intake.isCalibrated() ? "" : "   (INTAKE NOT CALIBRATED -> fixed power)");

        // ===== GOAL =====
        telemetry.addLine("=== GOAL ===");
        telemetry.addData("goal", "%s %s  (%.1f, %.1f)", alliance, goalName(),
                Goal == null ? Double.NaN : Goal.x(), Goal == null ? Double.NaN : Goal.y());
        telemetry.addData("switches", switchCount);

        // ===== POSE (odometry) =====
        telemetry.addLine("=== POSE ===");
        telemetry.addData("robot x,y", "%.1f, %.1f", robopose == null ? Double.NaN : robopose.x(),
                robopose == null ? Double.NaN : robopose.y());
        telemetry.addData("heading deg", "%.1f", headingDeg);
        telemetry.addData("turret pivot x,y", "%.1f, %.1f", turpose == null ? Double.NaN : turpose.x(),
                turpose == null ? Double.NaN : turpose.y());
        telemetry.addData("auto end pose", OpModeStorage.autonomousEndPose);
        telemetry.addData("DIST robot -> goal (in)", "%.1f  (robot center)",
                (robopose == null || Goal == null) ? Double.NaN : Math.hypot(Goal.x() - robopose.x(), Goal.y() - robopose.y()));

        // ===== TURRET =====
        telemetry.addLine("=== TURRET ===");
        telemetry.addData("field bearing to goal deg", "%.1f", bearingDeg);
        telemetry.addData("cmd = bearing - heading (wrapped)", "%.1f", cmdDeg);
        telemetry.addData(r.t.hasEncoder() ? "turret actual deg (encoder)" : "turret deg (ESTIMATED, no encoder)", "%.1f", turDeg);
        telemetry.addData("turret error deg", "%.1f", turErr);
        telemetry.addData("turret at target", r.t.atTarget());
        telemetry.addData("AIM READY (shot allowed)", "%s  speed %.1f in/s  turn %.0f deg/s",
                aimReady(), robotSpeed, Math.toDegrees(headingRate));
        telemetry.addData("last shot: flywheel ok / aim ok / waited", "%s / %s / %d ms",
                LaunchCommand.lastWasReady, LaunchCommand.lastAimOk, LaunchCommand.lastWaitMs);
        telemetry.addData("side offset deg", "%+.1f  (robot x - goal x = %.1f)",
                sideOffsetDeg(), (robopose == null || Goal == null) ? Double.NaN : robopose.x() - Goal.x());
        telemetry.addData("WRAP>180 jumps", "%d  (last %.0f -> %.0f)", wrapCount, lastWrapFrom, lastWrapTo);
        telemetry.addData("ENCODER OUT OF +-180?", Math.abs(turDeg) > 180 ? "YES -> will unwind " + Math.round(turErr) + " deg" : "no");
        if (Math.abs(turErr) > 180)
            telemetry.addData("!!! TURRET MUST SPIN", "%.0f deg (wrap problem)", turErr);
        if (switchCount > 0) {
            telemetry.addData("last switch: cmd before -> now", "%.1f -> %.1f  (jump %.1f)",
                    switchFromCmd, cmdDeg, wrap180(cmdDeg - switchFromCmd));
            telemetry.addData("last switch: dist before -> now", "%.1f -> %.1f in", switchFromDist, distance);
        }

        // ===== SHOT TABLE =====
        telemetry.addLine("=== SHOT ===");
        telemetry.addData("useShotTable", useShotTable);
        telemetry.addData("DIST turret -> goal (in)", "%.1f", distance);
        telemetry.addData("distance in", "%.1f  (table %.1f..%.1f)", distance, ShotTable.minDistance(), ShotTable.maxDistance());
        telemetry.addData("TABLE CLAMPED?", clamped ? "YES - outside table, rpm/hood frozen" : "no");
        telemetry.addData("target rpm", "%.0f", flywheelspeed);
        telemetry.addData("actual rpm", "%.0f", r.l.getRPM());
        telemetry.addData("rpm error", "%.0f  atSpeed=%s", flywheelspeed - r.l.getRPM(), r.l.atSpeed());
        telemetry.addData("hood target / actual", "%.3f / %.3f", anglepivot, r.p.getPos());
        // Plain numbers so FTC Dashboard can graph them (Graph tab).
        telemetry.addData("g_rpm", r.l.getRPM());
        telemetry.addData("g_rpm_smooth", r.l.getSmoothRPM());
        telemetry.addData("g_target", r.l.getTargetRPM());

        // ===== OTHER =====
        telemetry.addLine("=== OTHER ===");
        telemetry.addData("floare", r.f.getMode());
        telemetry.update();
    }



    // =====================================================================================
    // SHOT LOG (telemetry only, changes nothing on the robot).
    // One row per shot, up to MAX_SHOT_LOG rows. Columns:
    //   n        shot number            goal     AUD/REAR            dist  turret->goal in
    //   tgt      target rpm             hood     hood target         trim  rpm/hood trim
    //   x,y,hd   robot pose (in, deg)
    //   P_*      at the trigger press:  V battery, rpm smooth, ripple, turret error deg, robot speed in/s
    //   F_*      when the first ball starts feeding (gate open): wait ms, ready, aim, rpm smooth/raw,
    //            ripple, turret error, robot speed, hood actual, battery
    //   D_*      during the shot: min raw rpm, drop below target, dips (time ms from feed start : min rpm),
    //            min battery, transfer speed min/avg ticks/s, worst turret error, worst robot speed,
    //            worst robot rotation deg/s
    //   E_*      end: balls counted, end reason, rpm per ball (smooth - target), recover ms, feed ms, rpm at end
    //   res      gamepad2 right bumper = IN, left bumper = MISS (marks the LAST shot)
    // =====================================================================================
    /** false = only the shot log + one live line (fits the screen). true = the old full telemetry too. */
    public static boolean FULL_TELEMETRY = false;
    public static int MAX_SHOT_LOG = 30;
    /** Ball detector (hub rpm has 21 rpm steps and up to ~43 rpm of ripple, so 60 / 40 never trigger on noise). */
    public static double BALL_DIP_RPM = 60, BALL_RISE_RPM = 40;
    public static long TRACE_MS = 20;

    static final class Shot {
        int n;
        String goal, flower;
        double dist, tgt, hood, trimR, trimH, rx, ry, hd;
        double pV, pRpmS, pRip, pTerr, pSpd;
        boolean fSeen, fReady, fAim;
        double fWait, fRpmS, fRpm, fRip, fTerr, fSpd, fHoodAct, fV;
        double minRpm = Double.MAX_VALUE, maxTerr, maxSpd, maxRot, trMin = Double.MAX_VALUE, trSum;
        int trN, dipCount;
        // Ball detector: a ball = a dip of BALL_DIP_RPM from the running peak, re-armed after a rise of BALL_RISE_RPM.
        boolean armed = true;
        double hi = 0, lo = 0, dipT = 0;
        final StringBuilder dips = new StringBuilder();
        // RPM trace during the shot: "ms:rpm/transferSpeed" every TRACE_MS from the first feed.
        final StringBuilder trace = new StringBuilder();
        long lastTraceNs = 0;
        int balls;
        String end = "?", ballErr = "", recover = "", res = "-";
        double feedMs, rpmEnd, minV, drop;
        long pressNs, feedNs;
        boolean seenActive, done;
    }

    final java.util.List<Shot> shotLog = new java.util.ArrayList<>();
    Shot curShot = null;
    int shotCounter = 0;
    double prevHeadingDeg = Double.NaN;

    static final String SHOT_HEADER = "n;goal;dist;tgt;hood;trimR;trimH;x;y;hd;fl"
            + ";P_V;P_rpmS;P_rip;P_terr;P_spd"
            + ";F_wait;F_ready;F_aim;F_rpmS;F_rpm;F_rip;F_terr;F_spd;F_hood;F_V"
            + ";D_minRpm;D_drop;D_balls(ms:minRpm);D_minV;D_trMin;D_trAvg;D_maxTerr;D_maxSpd;D_maxRot"
            + ";E_balls;E_end;E_ballErr;E_recMs;E_feedMs;E_rpmEnd;res";

    double robotSpeed() {
        return follower.velocity().linSpeed();
    }

    double turretErr() {
        return r.t.getTargetDegrees() - r.t.getRawAngleDegrees();
    }

    void shotLogPress() {
        if (curShot != null && !curShot.done) shotLogFinish("restarted");
        Shot s = new Shot();
        s.n = ++shotCounter;
        s.goal = goalName().substring(0, 3);
        s.flower = r.f.getMode().toString();
        s.dist = distance;
        s.tgt = flywheelspeed;
        s.hood = anglepivot;
        s.trimR = RPM_TRIM;
        s.trimH = HOOD_TRIM;
        s.rx = robopose.x();
        s.ry = robopose.y();
        s.hd = Math.toDegrees(robopose.heading());
        s.pV = r.l.getVoltage();
        s.pRpmS = r.l.getSmoothRPM();
        s.pRip = r.l.getRipple();
        s.pTerr = turretErr();
        s.pSpd = robotSpeed();
        s.pressNs = System.nanoTime();
        curShot = s;
        shotLog.add(s);
        while (shotLog.size() > MAX_SHOT_LOG) shotLog.remove(0);
    }

    void shotLogTick() {
        double headDeg = robopose == null ? Double.NaN : Math.toDegrees(robopose.heading());
        double rot = 0;
        if (!Double.isNaN(prevHeadingDeg) && !Double.isNaN(headDeg) && loopMs > 0)
            rot = Math.abs(wrap180(headDeg - prevHeadingDeg)) / (loopMs / 1000.0);
        prevHeadingDeg = headDeg;

        Shot s = curShot;
        if (s == null || s.done) return;
        if (feed != LaunchCommand.Feed.OFF) s.seenActive = true;
        if (s.seenActive && feed == LaunchCommand.Feed.OFF) {
            shotLogFinish(null);
            return;
        }
        if (!s.seenActive) return;

        long now = System.nanoTime();
        double raw = r.l.getRPM();
        s.maxTerr = Math.max(s.maxTerr, Math.abs(turretErr()));
        s.maxSpd = Math.max(s.maxSpd, robotSpeed());
        s.maxRot = Math.max(s.maxRot, rot);

        if (feed == LaunchCommand.Feed.FEED && !s.fSeen) {
            s.fSeen = true;
            s.feedNs = now;
            s.fWait = (now - s.pressNs) / 1e6;
            s.fReady = r.l.isReady();
            s.fAim = true;
            s.fRpmS = r.l.getSmoothRPM();
            s.fRpm = raw;
            s.fRip = r.l.getRipple();
            s.fTerr = turretErr();
            s.fSpd = robotSpeed();
            s.fHoodAct = r.p.getPos();
            s.fV = r.l.getVoltage();
        }
        if (s.fSeen) {
            s.minRpm = Math.min(s.minRpm, raw);
            // Ball detector, relative to the running peak (works while the flywheel never gets back
            // to the target between balls, which the old target-relative check could not see).
            double tms = (now - s.feedNs) / 1e6;
            if (s.armed) {
                s.hi = Math.max(s.hi, raw);
                if (raw < s.hi - BALL_DIP_RPM) {
                    s.armed = false;
                    s.dipCount++;
                    s.dipT = tms;
                    s.lo = raw;
                }
            } else {
                s.lo = Math.min(s.lo, raw);
                if (raw > s.lo + BALL_RISE_RPM) {
                    appendDip(s);
                    s.armed = true;
                    s.hi = raw;
                }
            }
            if (feed == LaunchCommand.Feed.FEED) {
                double v = r.tr.getVelocity();
                s.trMin = Math.min(s.trMin, v);
                s.trSum += v;
                s.trN++;
            }
            if (s.lastTraceNs == 0 || (now - s.lastTraceNs) / 1e6 >= TRACE_MS) {
                s.lastTraceNs = now;
                if (s.trace.length() > 0) s.trace.append(' ');
                s.trace.append(Math.round(tms)).append(':').append(Math.round(raw))
                        .append('/').append(Math.round(r.tr.getVelocity()));
            }
        }
    }

    static void appendDip(Shot s) {
        if (s.dips.length() > 0) s.dips.append(' ');
        s.dips.append(Math.round(s.dipT)).append(':').append(Math.round(s.lo));
    }

    void shotLogFinish(String forcedEnd) {
        Shot s = curShot;
        if (s == null || s.done) return;
        s.done = true;
        long now = System.nanoTime();
        if (!s.armed) appendDip(s);
        s.end = forcedEnd != null ? forcedEnd : LaunchCommand.lastEnd;
        s.balls = s.dipCount; // own detector (LaunchCommand's one only sees the first dip in a volley)
        s.ballErr = LaunchCommand.lastBallErr;
        s.recover = LaunchCommand.lastRecoverMs;
        s.minV = LaunchCommand.lastMinVolts;
        s.drop = s.minRpm == Double.MAX_VALUE ? 0 : s.tgt - s.minRpm;
        s.feedMs = s.fSeen ? (now - s.feedNs) / 1e6 : 0;
        s.rpmEnd = r.l.getSmoothRPM();
        if (s.fSeen && forcedEnd == null) {
            s.fWait = LaunchCommand.lastWaitMs; // exact wait before the gate opened
            s.fReady = LaunchCommand.lastWasReady;
            s.fAim = LaunchCommand.lastAimOk;
        }
        com.qualcomm.robotcore.util.RobotLog.ii("SHOTLOG", shotRow(s));
        com.qualcomm.robotcore.util.RobotLog.ii("SHOTLOG", "trace " + s.n + ": " + s.trace);
    }

    void shotLogResult(String res) {
        if (shotLog.isEmpty()) return;
        shotLog.get(shotLog.size() - 1).res = res;
    }

    static String shotRow(Shot s) {
        java.util.Locale L = java.util.Locale.US;
        double trAvg = s.trN > 0 ? s.trSum / s.trN : 0;
        double trMin = s.trMin == Double.MAX_VALUE ? 0 : s.trMin;
        double minRpm = s.minRpm == Double.MAX_VALUE ? 0 : s.minRpm;
        return String.format(L,
                "%d;%s;%.1f;%.0f;%.3f;%+.0f;%+.3f;%.1f;%.1f;%.0f;%s"
                        + ";%.2f;%.0f;%.0f;%.1f;%.1f"
                        + ";%.0f;%b;%b;%.0f;%.0f;%.0f;%.1f;%.1f;%.3f;%.2f"
                        + ";%.0f;%.0f;[%s];%.2f;%.0f;%.0f;%.1f;%.1f;%.0f"
                        + ";%d;%s;[%s];[%s];%.0f;%.0f;%s",
                s.n, s.goal, s.dist, s.tgt, s.hood, s.trimR, s.trimH, s.rx, s.ry, s.hd, s.flower,
                s.pV, s.pRpmS, s.pRip, s.pTerr, s.pSpd,
                s.fWait, s.fReady, s.fAim, s.fRpmS, s.fRpm, s.fRip, s.fTerr, s.fSpd, s.fHoodAct, s.fV,
                minRpm, s.drop, s.dips, s.minV, trMin, trAvg, s.maxTerr, s.maxSpd, s.maxRot,
                s.balls, s.end, s.ballErr, s.recover, s.feedMs, s.rpmEnd, s.res);
    }

    void shotLogTelemetry() {
        telemetry.addLine("=== SHOT LOG (" + shotLog.size() + " shots; gp2 R-bumper = IN, L-bumper = MISS) ===");
        if (shotLog.isEmpty()) return;
        telemetry.addLine(SHOT_HEADER);
        for (Shot s : shotLog) {
            telemetry.addLine(s.done ? shotRow(s) : shotRow(s) + " (RUNNING)");
        }
        telemetry.addLine("=== TRACES (ms from first feed : hub rpm / transfer ticks/s) ===");
        for (Shot s : shotLog) telemetry.addLine("trace " + s.n + ": " + s.trace);
    }

    /** Driver light: AMBER = shooting at the audience goal, BLUE = rear goal. */
    void rpmLight() {
        r.led.set(goalName().equals("AUDIENCE") ? Indicator.Color.AMBER : Indicator.Color.BLUE);
    }

    Command setManualShot(double rpm, double hood) {
        return instant(() -> {
            useShotTable = false;
            flywheelspeed = rpm;
            anglepivot = hood;
        });
    }

    /**
     * Driver light, highest priority first:
     * BLUE / VIOLET = just switched goal (audience / rear), briefly
     * GREEN         = 3 pollen loaded (yellow steadily in front of the sensor)
     * OFF           = otherwise
     */


    /** Set by LaunchCommand: FEED = push balls, HOLD = stopped between balls, OFF = driver controls the intake. */
    LaunchCommand.Feed feed = LaunchCommand.Feed.OFF;

    /**
     * One press = all balls in one continuous feed (see LaunchCommand). The intake itself is
     * driven from loop() via feed.
     */
    private Command launch() {
        return LaunchCommand.create(r.l, r.g, f -> feed = f, this::aimReady);
    }

    // ---- Aim check before a shot ----
    /** When true, a shot waits (up to LaunchCommand.READY_TIMEOUT_MS) until aimReady(). */
    public static boolean WAIT_FOR_AIM = true;
    /** Robot speed / turn rate allowed while shooting. Above this the shot waits. */
    public static double MAX_SHOOT_SPEED_IN_S = 6, MAX_SHOOT_TURN_DEG_S = 40;

    /** Turret on target (encoder) and the robot almost still. */
    boolean aimReady() {
        if (!WAIT_FOR_AIM) return true;
        return r.t.atTarget()
                && robotSpeed < MAX_SHOOT_SPEED_IN_S
                && Math.abs(Math.toDegrees(headingRate)) < MAX_SHOOT_TURN_DEG_S;
    }

    // ---- Robot speed, measured from the pose (no follower velocity API needed) ----
    /** Filter for speed / turn rate: 0..1, higher = follows faster but noisier. */
    public static double SPEED_FILTER = 0.4;
    double robotSpeed = 0;     // in/s
    double headingRate = 0;    // rad/s, CCW positive
    Pose lastPose = null;
    long lastPoseNs = 0;

    void updateRobotSpeed() {
        long now = System.nanoTime();
        if (lastPose != null && robopose != null) {
            double dt = (now - lastPoseNs) / 1e9;
            if (dt > 0.001 && dt < 0.2) {
                double v = Math.hypot(robopose.x() - lastPose.x(), robopose.y() - lastPose.y()) / dt;
                double w = wrapRad(robopose.heading() - lastPose.heading()) / dt;
                robotSpeed += SPEED_FILTER * (v - robotSpeed);
                headingRate += SPEED_FILTER * (w - headingRate);
            }
        }
        lastPose = robopose;
        lastPoseNs = now;
    }

    static double wrapRad(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    /**
     * Turret lead while turning: aim for the heading the robot WILL have in this many seconds
     * (servo travel + loop delay). 0 = off. Turn in place: if the turret lags behind the goal,
     * raise it; if it gets ahead of the goal, lower it. Typical 0.05..0.15.
     */
    public static double TURRET_LEAD_S = 0.08;
    /**
     * Sets flywheel RPM + hood from the distance to the goal when useShotTable is on.
     */
    public void shootcalc() {
        if (!useShotTable || robopose == null || Goal == null) return;
        Pose aim = Goal;
        distance = Math.hypot(aim.x() - turpose.x(), aim.y() - turpose.y());
        // Robot past the goal's y (y > goal y on audience, y < goal y on rear): use the smallest shot in the table.
        boolean aud = goalName().equals("AUDIENCE");
        boolean farSide = FAR_SIDE_MIN_SHOT && (aud ? robopose.y() > Goal.y() : robopose.y() < Goal.y());
        ShotTable.Shot shot = farSide ? ShotTable.get(ShotTable.minDistance()) : ShotTable.get(Math.abs(distance));
        flywheelspeed = shot.rpm + RPM_TRIM;
        anglepivot = Math.max(org.firstinspires.ftc.teamcode.subsystems.Launch.Pivot.MIN,
                Math.min(org.firstinspires.ftc.teamcode.subsystems.Launch.Pivot.MAX, shot.hood + HOOD_TRIM));
    }

    Pose getTurretPose(Pose robot) {
        double h = robot.heading();
        double cos = Math.cos(h), sin = Math.sin(h);
        return new Pose(
                robot.x() + TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin,
                robot.y() + TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos,
                h);
    }

    // Extra turret angle when the robot is far to one side of the goal (along field x).
    // If it makes shots miss MORE on a side, flip that side's sign.
    public static double SIDE_X_THRESHOLD = 15;
    public static double LEFT_SIDE_OFFSET_DEG = 0;   // robot x < goal x - threshold
    public static double RIGHT_SIDE_OFFSET_DEG =0; // robot x > goal x + threshold

    /** The side correction currently being added to the turret angle, in degrees. */
    double sideOffsetDeg() {
        double dxGoal = robopose.x() - Goal.x();
        if (dxGoal < -SIDE_X_THRESHOLD) return LEFT_SIDE_OFFSET_DEG;
        if (dxGoal > SIDE_X_THRESHOLD) return RIGHT_SIDE_OFFSET_DEG;
        return 0;
    }

    void turret() {

        // Aim from the turret's own position, not from the robot center.
        Pose aim = Goal;
        double dx = aim.x() - turpose.x();
        double dy = aim.y() - turpose.y();
        // Field-frame bearing from the turret to the goal.
        double theta = Math.atan2(dy, dx);

        anglenou = theta;
        // Turret angle relative to the robot: 0 = robot forward, CCW positive.
        // Uses the predicted heading so the turret does not lag behind while the robot turns.
        anglenorm = theta - (robopose.heading() + headingRate * TURRET_LEAD_S);

        // Wrap to [-180, 180] degrees.
        while (anglenorm > Math.PI) anglenorm -= 2 * Math.PI;
        while (anglenorm < -Math.PI) anglenorm += 2 * Math.PI;

        double cmdDeg = Math.toDegrees(anglenorm) + sideOffsetDeg();
        // DIAG: detect the command wrapping across +-180 (turret would then spin ~360 deg the other way).
        if (hasPrevCmd && Math.abs(cmdDeg - prevCmdDeg) > 180) {
            wrapCount++;
            lastWrapFrom = prevCmdDeg;
            lastWrapTo = cmdDeg;
        }
        prevCmdDeg = cmdDeg;
        hasPrevCmd = true;
        r.t.setTargetDegrees(cmdDeg);
    }
    Boolean lastAudSide = null;

    /** Switches the goal when the robot crosses FAR_Y (audience side y < FAR_Y, rear side y > FAR_Y). B can still override in between. */
    void autoSwitchGoal() {
        if (!AUTO_SIDE || robopose == null || Goal == null) return;
        if (feed != LaunchCommand.Feed.OFF) return; // never in the middle of a shot
        boolean audSide = robopose.y() < FAR_Y;
        if (lastAudSide != null && audSide != lastAudSide
                && audSide != goalName().equals("AUDIENCE")) {
            onGoalSwitched();
            Goal = ShootingCalc.other(alliance, Goal);
        }
        lastAudSide = audSide;
    }

    void onGoalSwitched() {
        switchCount++;
        switchFromCmd = prevCmdDeg;
        switchFromDist = distance;
        switchFromTurret = r.t.getRawAngleDegrees();
        switchPending = true; // the "after" values are captured on the next loop in turret()/telemetry
    }


    public void teleopdrive() {
        follower.manual(-gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                Math.abs(gamepad1.right_stick_x) < 0.2 ? 0 : -gamepad1.right_stick_x
        );
    }


}
