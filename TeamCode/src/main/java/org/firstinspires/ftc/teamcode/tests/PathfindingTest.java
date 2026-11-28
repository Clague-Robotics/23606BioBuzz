package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.claguerobotics.pathfind.*;
import com.claguerobotics.pathfind.geometry.*;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Random;

@TeleOp(name = "Pathfinding Benchmark")
public class PathfindingTest extends LinearOpMode {

    private static final double MS_PER_NS = 1_000_000.0;

    // Benchmark config, set on the D-pad during INIT
    private int aStarRuns = 100;   // dpad up: +10, dpad down: -10
    private int initRuns = 10;     // dpad left: +1, dpad right: -1

    // Results
    private double[] initTimesMs = new double[0];
    private int[] initNodeCounts = new int[0];
    private double[] aStarTimesMs = new double[0];
    private double[] aStarPathLengthsMm = new double[0];
    private int aStarFailures = 0;
    private List<String> rawLines = new ArrayList<>();

    public void runOpMode() {
        configure();      // runs during INIT, until A is pressed
        waitForStart();
        runBenchmark();
        showResults();
    }

    // ------------------------------------------------------------------
    // Phase 1: configure (INIT / pre-run)
    // ------------------------------------------------------------------
    private void configure() {
        boolean prevA = false, prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

        while (!isStarted() && !isStopRequested()) {
            boolean a = gamepad1.a, up = gamepad1.dpad_up, down = gamepad1.dpad_down,
                    left = gamepad1.dpad_left, right = gamepad1.dpad_right;

            if (up && !prevUp)   aStarRuns = clamp(aStarRuns + 10, 1, 1000);
            if (down && !prevDown) aStarRuns = clamp(aStarRuns - 10, 1, 1000);
            if (left && !prevLeft)   initRuns = clamp(initRuns + 1, 1, 50);
            if (right && !prevRight) initRuns = clamp(initRuns - 1, 1, 50);

            telemetry.addLine("== D-pad: set benchmark counts ==");
            telemetry.addLine("dpad up/down: aStar runs (+/-10)");
            telemetry.addData(" aStar runs", aStarRuns);
            telemetry.addLine("dpad left/right: graph init runs (+/-1)");
            telemetry.addData(" graph init runs", initRuns);
            telemetry.addLine("Press A to start the benchmark");
            telemetry.update();

            prevA = a; prevUp = up; prevDown = down; prevLeft = left; prevRight = right;
        }
    }

    // ------------------------------------------------------------------
    // Phase 2: run
    // ------------------------------------------------------------------
    private void runBenchmark() {
        Field field = BioBuzzZones.FIELD;

        // --- Graph initialization, timed initRuns times (fresh graph each time) ---
        telemetry.addLine("Initializing graph " + initRuns + "x ...");
        telemetry.update();

        initTimesMs = new double[initRuns];
        initNodeCounts = new int[initRuns];
        Graph graph = null;

        for (int i = 0; i < initRuns && opModeIsActive(); i++) {
            long then = System.nanoTime();
            graph = new Graph(field, 325);
            graph.generate(Graph.GenerateType.GRID, 8, 3657, 3657);
            long now = System.nanoTime();

            initTimesMs[i] = (now - then) / MS_PER_NS;
            initNodeCounts[i] = graph.nodes.size();

            telemetry.addData("Graph init", "%d / %d done", i + 1, initRuns);
            telemetry.update();
        }
        if (graph == null) return; // stop was requested

        // --- Pool of nodes we may start/end from (must be on allowed ground) ---
        int radius = graph.getAgentRadius();
        List<Graph.Node> allowed = new ArrayList<>();
        for (Graph.Node n : graph.nodes) {
            if (field.isAllowed(n.pos(), radius)) allowed.add(n);
        }

        telemetry.addLine("Nodes: " + graph.nodes.size() + " total, " + allowed.size() + " allowed");
        telemetry.addLine("Running aStar " + aStarRuns + "x between random nodes ...");
        telemetry.update();

        // --- aStar, timed aStarRuns times between 2 random nodes ---
        aStarTimesMs = new double[aStarRuns];
        aStarPathLengthsMm = new double[aStarRuns];
        Arrays.fill(aStarPathLengthsMm, -1); // -1 = no path (failed run)
        aStarFailures = 0;
        Random rnd = new Random();

        for (int i = 0; i < aStarRuns && opModeIsActive(); i++) {
            int i1 = rnd.nextInt(allowed.size());
            int i2 = rnd.nextInt(allowed.size() - 1);
            if (i2 >= i1) i2++;
            Graph.Node start = allowed.get(i1);
            Graph.Node goal = allowed.get(i2);

            long then = System.nanoTime();
            List<Graph.Node> path = graph.aStar(start, goal);
            long now = System.nanoTime();

            aStarTimesMs[i] = (now - then) / MS_PER_NS;
            if (path == null || path.isEmpty()) {
                aStarFailures++;
            } else {
                double lenMm = 0;
                for (int k = 1; k < path.size(); k++) {
                    lenMm += Math.sqrt(path.get(k - 1).pos().distanceSquaredTo(path.get(k).pos()));
                }
                aStarPathLengthsMm[i] = lenMm;
            }

            if (i % 10 == 0 || i == aStarRuns - 1) {
                telemetry.addData("aStar", "%d / %d done", i + 1, aStarRuns);
                telemetry.update();
            }
        }

        buildRawLines();
    }

    // ------------------------------------------------------------------
    // Phase 3: results — A: raw data, B: summary stats
    // ------------------------------------------------------------------
    private void showResults() {
        boolean raw = false;
        boolean prevA = false, prevB = false;

        while (opModeIsActive()) {
            boolean a = gamepad1.a, b = gamepad1.b;

            if (a && !prevA) raw = true;
            if (b && !prevB) raw = false;

            if (raw) {
                telemetry.addLine("== RAW DATA (B = summary) ==");
                for (String line : rawLines) telemetry.addLine(line);
            } else {
                showSummary();
            }
            telemetry.update();

            prevA = a; prevB = b;
        }
    }

    private void showSummary() {
        telemetry.addLine("== SUMMARY (A = raw data) ==");
        telemetry.addData("Graph init", "%d runs, %d nodes/graph", initRuns, initNodeCounts.length > 0 ? initNodeCounts[0] : 0);
        telemetry.addData(" aStar runs", aStarRuns);
        telemetry.addLine("");

        telemetry.addLine("-- Graph init --");
        telemetry.addData(" times", statsLine(initTimesMs));
        telemetry.addLine("");

        double[] ok = aStarTimesMs;
        telemetry.addLine("-- aStar --");
        telemetry.addData(" times", statsLine(ok != null ? ok : new double[0]));
        double lenAvg = avgPathLength();
        if (lenAvg >= 0) {
            telemetry.addData(" avg path length", "%.1f mm", lenAvg);
        }
        telemetry.addData(" failed runs", aStarFailures);
    }

    private String statsLine(double[] times) {
        if (times == null || times.length == 0) return "no data";
        double[] sorted = times.clone();
        Arrays.sort(sorted);
        double total = 0;
        for (double t : sorted) total += t;
        double mean = total / sorted.length;
        double varSum = 0;
        for (double t : sorted) varSum += (t - mean) * (t - mean);
        double stdev = Math.sqrt(varSum / sorted.length);
        double p95 = sorted[(int) Math.min(sorted.length - 1, Math.ceil(0.95 * sorted.length) - 1)];

        return String.format(Locale.US, "avg %.2f | med %.2f | min %.2f | max %.2f | sd %.2f | p95 %.2f ms",
                mean, median(sorted), sorted[0], sorted[sorted.length - 1], stdev, p95);
    }

    private double median(double[] sorted) {
        int n = sorted.length;
        return n % 2 == 1 ? sorted[n / 2] : (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0;
    }

    private double avgPathLength() {
        double sum = 0;
        int n = 0;
        for (double len : aStarPathLengthsMm) {
            if (len >= 0) { sum += len; n++; }
        }
        return n > 0 ? sum / n : -1;
    }

    private void buildRawLines() {
        rawLines.clear();
        rawLines.add("Graph init times (ms):");
        for (String line : chunkTimes(initTimesMs)) rawLines.add(" " + line);
        rawLines.add("");
        rawLines.add("aStar times (ms):");
        List<String> chunked = chunkTimes(aStarTimesMs);
        int maxLines = 30;
        for (int i = 0; i < chunked.size() && rawLines.size() < maxLines; i++) {
            rawLines.add(" " + chunked.get(i));
        }
        if (chunked.size() > maxLines) {
            rawLines.add(" ...(showed " + maxLines + " of " + chunked.size() + " lines)");
        }
    }

    private List<String> chunkTimes(double[] times) {
        List<String> out = new ArrayList<>();
        if (times == null) return out;
        int perLine = 8;
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < times.length; i++) {
            if (i % perLine != 0) sb.append(' ');
            sb.append(String.format(Locale.US, "%.2f", times[i]));
            if (i % perLine == perLine - 1 || i == times.length - 1) {
                out.add(sb.toString());
                sb.setLength(0);
            }
        }
        return out;
    }

    private static int clamp(int v, int min, int max) {
        return Math.max(min, Math.min(max, v));
    }
}
