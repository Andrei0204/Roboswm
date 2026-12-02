package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystems.Launch.LaunchCommand;
import org.firstinspires.ftc.teamcode.subsystems.Launch.Launcher;

import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * DIAG ONLY - records every volley, changes nothing on the robot.
 *
 * One line per shot (telemetry + Dashboard + logcat tag "SHOT" + /sdcard/FIRST/shotlog.txt):
 *
 *  #N | d dist  tgt rpm  hood cmd/pos  V battery  goal
 *     | wait ms  rdy Y/N  st (smooth rpm at press)  fs (raw rpm when feed starts)
 *     | balls: rpm@ms ... (rpm right before each dip = speed the ball left with, ms after feed start)
 *     | min rpm  drop  over (max above target after the volley)
 *     | spd robot speed in/s  turE turret error deg  pose x,y,h
 *     | loop avg/max ms  tr min/avg transfer ticks/s
 *     | tr: raw rpm - target, every TRACE_MS from feed start to POST_MS after feed end
 */
@Config
public class ShotLogger {
    public static double BALL_DROP_RPM = 45;   // dip this big from a peak = a ball left
    public static double REARM_RPM = 25;       // rise this much from the bottom before the next ball counts
    public static long TRACE_MS = 30;
    public static long POST_MS = 400;
    public static int HISTORY = 12;
    public static boolean WRITE_FILE = true;
    public static String FILE = "/sdcard/FIRST/shotlog.txt";

    private final VoltageSensor battery;
    private final List<String> history = new ArrayList<>();
    private int shotNo = 0;

    private LaunchCommand.Feed lastFeed = LaunchCommand.Feed.OFF;
    private boolean recording = false;
    private long pressT, feedT = -1, feedEndT = -1, lastLoopT = 0, lastTraceT;
    private double prevX = Double.NaN, prevY = Double.NaN, speed = 0;

    private StringBuilder head, trace, balls;
    private double minRpm, maxAfter, target, trMin, trSum, loopSum, loopMax, startRpm;
    private int trN, loopN, ballN;
    private boolean armed;
    private double peak, trough;
    private long peakT;

    public ShotLogger(HardwareMap hw) {
        battery = hw.voltageSensor.iterator().hasNext() ? hw.voltageSensor.iterator().next() : null;
    }

    /** Call once per loop, after the launcher update. */
    public void update(LaunchCommand.Feed feed, Launcher l, double hoodCmd, double hoodPos,
                       double transferVel, double x, double y, double headingRad,
                       double distance, double turretErrDeg, String goal) {
        long now = System.nanoTime();
        double loopMs = lastLoopT == 0 ? 0 : (now - lastLoopT) / 1e6;
        if (lastLoopT != 0 && loopMs > 0 && !Double.isNaN(prevX)) {
            speed = Math.hypot(x - prevX, y - prevY) / (loopMs / 1000.0);
        }
        lastLoopT = now;
        prevX = x;
        prevY = y;
        double rpm = l.getRPM();

        // Press: OFF -> HOLD (or straight to FEED)
        if (lastFeed == LaunchCommand.Feed.OFF && feed != LaunchCommand.Feed.OFF && !recording) {
            recording = true;
            shotNo++;
            pressT = now;
            feedT = -1;
            feedEndT = -1;
            target = l.getTargetRPM();
            startRpm = l.getSmoothRPM();
            head = new StringBuilder();
            head.append(String.format(Locale.US,
                    "#%d | d %.1f tgt %.0f hood %.3f/%.3f V %.2f %s",
                    shotNo, distance, target, hoodCmd, hoodPos,
                    battery == null ? 0 : battery.getVoltage(), goal));
            head.append(String.format(Locale.US,
                    " | spd %.1f turE %.1f pose %.1f,%.1f,%.0f",
                    speed, turretErrDeg, x, y, Math.toDegrees(headingRad)));
            trace = new StringBuilder();
            balls = new StringBuilder();
            minRpm = Double.MAX_VALUE;
            maxAfter = -Double.MAX_VALUE;
            trMin = Double.MAX_VALUE;
            trSum = 0;
            trN = 0;
            loopSum = 0;
            loopMax = 0;
            loopN = 0;
            ballN = 0;
        }

        if (recording) {
            if (feed == LaunchCommand.Feed.FEED && feedT < 0) {
                feedT = now;
                lastTraceT = now - TRACE_MS * 1_000_000L;
                armed = true;
                peak = rpm;
                peakT = now;
                head.append(String.format(Locale.US, " | wait %d rdy %s st %.0f fs %.0f",
                        (now - pressT) / 1_000_000L, LaunchCommand.lastWasReady ? "Y" : "N",
                        startRpm, rpm));
            }
            if (feedT >= 0 && feed == LaunchCommand.Feed.OFF && feedEndT < 0) feedEndT = now;

            if (feedT >= 0) {
                long tMs = (now - feedT) / 1_000_000L;
                if (loopMs > 0) {
                    loopSum += loopMs;
                    loopN++;
                    loopMax = Math.max(loopMax, loopMs);
                }
                minRpm = Math.min(minRpm, rpm);
                if (feedEndT < 0) {
                    trMin = Math.min(trMin, transferVel);
                    trSum += transferVel;
                    trN++;
                } else {
                    maxAfter = Math.max(maxAfter, rpm - target);
                }

                // ball detection: peak -> dip of BALL_DROP_RPM
                if (armed) {
                    if (rpm > peak) {
                        peak = rpm;
                        peakT = now;
                    }
                    if (peak - rpm >= BALL_DROP_RPM) {
                        ballN++;
                        balls.append(String.format(Locale.US, " %.0f@%d", peak,
                                (peakT - feedT) / 1_000_000L));
                        armed = false;
                        trough = rpm;
                    }
                } else {
                    trough = Math.min(trough, rpm);
                    if (rpm - trough >= REARM_RPM) {
                        armed = true;
                        peak = rpm;
                        peakT = now;
                    }
                }

                if (now - lastTraceT >= TRACE_MS * 1_000_000L) {
                    lastTraceT = now;
                    if (trace.length() > 0) trace.append(',');
                    trace.append(Math.round(rpm - target));
                }

                if (feedEndT >= 0 && (now - feedEndT) / 1_000_000L >= POST_MS) finish();
            } else if ((now - pressT) / 1_000_000L > 5000 || feed == LaunchCommand.Feed.OFF) {
                // cancelled before feeding
                head.append(" | CANCELLED before feed");
                push(head.toString());
                recording = false;
            }
        }
        lastFeed = feed;
    }

    private void finish() {
        String line = head + String.format(Locale.US,
                " | balls(%d):%s | min %.0f drop %.0f over %+.0f | loop %.0f/%.0f ms | tr %.0f/%.0f | tr:%s",
                ballN, balls, minRpm, target - minRpm, maxAfter,
                loopN == 0 ? 0 : loopSum / loopN, loopMax,
                trMin, trN == 0 ? 0 : trSum / trN, trace);
        push(line);
        recording = false;
    }

    private void push(String line) {
        history.add(line);
        while (history.size() > HISTORY) history.remove(0);
        RobotLog.ii("SHOT", line);
        if (WRITE_FILE) {
            try (FileWriter w = new FileWriter(FILE, true)) {
                w.write(line + "\n");
            } catch (Exception ignored) {
            }
        }
    }

    public int getShotNo() {
        return shotNo;
    }

    public boolean isRecording() {
        return recording;
    }

    /** Newest last. */
    public List<String> getHistory() {
        return history;
    }

    /** Marks a new session in the file so old runs are easy to tell apart. */
    public void markSession(String name) {
        push("===== " + name + " " + new java.util.Date() + " =====");
    }
}
