package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.moveatron2k.Moveatron2k;
import com.claguerobotics.pathfind.*;
import com.claguerobotics.pathfind.geometry.*;

import java.util.ArrayList;
import java.util.List;

/**
 * Plans around the inner box on the taped practice field and drives the bot to
 * x = 0, y = 860 mm (top-left, clamped to footprint clearance), passing through
 * the generated waypoints; the final arrival keeps the caller's heading (0 deg).
 * Watch telemetry while it runs; if it never goes not-busy, the printed
 * distance/heading error says which channel isn't converging.
 */
@Autonomous(name = "Autonomous Moving / Goal avoiding Testz")
public class AutonomousMovingTest extends LinearOpMode {

    Moveatron2k moveatron;
    Field field;
    Graph graph;
    /**
     * Plans start -> end on the generated waypoint grid: clamps each endpoint to the
     * footprint clearance the field demands (start/end positions can sit closer to a
     * wall than the moving robot may), snaps them to the nearest grid node so they
     * connect to the rest of the graph, then A*.
     */
    List<Moveatron2k.Position> aStar(Moveatron2k.Position start, Moveatron2k.Position end, boolean move) {
        int r = graph.getAgentRadius();
        Point startP = clamped(start.xMm, start.yMm, r);
        Point endP = clamped(end.xMm, end.yMm, r);
        Graph.Node startNode = nearestNode(graph.nodes, startP);
        Graph.Node endNode = nearestNode(graph.nodes, endP);
        List<Graph.Node> path = graph.aStar(startNode, endNode);
        List<Moveatron2k.Position> moveablePath = new ArrayList<>();
        for (Graph.Node node : path) moveablePath.add(nodeToPos(node));
        if (!moveablePath.isEmpty()) {
            // Arrive facing the heading the caller asked for; waypoints before
            // the last are pass-through, so only the final heading matters.
            Moveatron2k.Position last = moveablePath.get(moveablePath.size() - 1);
            moveablePath.set(moveablePath.size() - 1,
                    new Moveatron2k.Position(last.xMm, last.yMm, end.headingDeg));
        }
        if (move) {
            if (moveablePath.isEmpty()) {
                throw new IllegalStateException("No path from " + startP + " to " + endP);
            }
            moveatron.followPath(moveablePath);
        }
        return moveablePath;
    }

    /** Keeps the footprint circle fully inside the stay-in zone: clamps the
     *  center away from the field edges by the agent radius. */
    static Point clamped(double xMm, double yMm, double radius) {
        return new Point(
                Math.min(Math.max(xMm, radius), TapeTestField.WIDTH_MM - radius),
                Math.min(Math.max(yMm, radius), TapeTestField.HEIGHT_MM - radius));
    }

    /** The generated node closest to the wanted point. */
    static Graph.Node nearestNode(List<Graph.Node> nodes, Point wanted) {
        Graph.Node best = null;
        double bestDist = Double.POSITIVE_INFINITY;
        for (Graph.Node node : nodes) {
            if (node.pos() == null) continue;
            double d = node.pos().distanceSquaredTo(wanted);
            if (d < bestDist) { best = node; bestDist = d; }
        }
        return best;
    }
    Moveatron2k.Position nodeToPos(Graph.Node node, double rotation) {
        return new Moveatron2k.Position(node.pos.getX(), node.pos.getY(), rotation);
    }
    Moveatron2k.Position nodeToPos(Graph.Node node) {
        return nodeToPos(node, 0);
    }
    @Override
    public void runOpMode() {
        moveatron = new Moveatron2k(hardwareMap);

        field = TapeTestField.FIELD;
        graph = new Graph(field, (int) (TapeTestField.ROBOT_SIDE_MM / 2));

        moveatron.setPosition(new Moveatron2k.Position(TapeTestField.ROBOT_START.getX(), TapeTestField.ROBOT_START.getY(), 0));

        telemetry.addLine("Moveatron2k initialized (Pinpoint will recalibrate IMU).");
        telemetry.addLine("Moveatron X (mm): " + moveatron.getPosition().xMm + "Moveatron Y (mm):" + moveatron.getPosition().yMm);
        telemetry.update();

        waitForStart();
        // Units: millimeters, heading in degrees.
        // moveatron.goTo(0.0, 860, 90.0);

        graph.generate(Graph.GenerateType.GRID, 6, (int) TapeTestField.WIDTH_MM, (int) TapeTestField.HEIGHT_MM);
        List<Moveatron2k.Position> path = aStar(moveatron.getPosition(), new Moveatron2k.Position(0.0, 860, 0), true);
        telemetry.addData("Path", path);

        while (opModeIsActive() && moveatron.isBusy()) {
            moveatron.tick();
            telemetry.addData("Position X (mm)", moveatron.getPosition().xMm);
            telemetry.addData("Position Y (mm)", moveatron.getPosition().yMm);
            telemetry.addData("Heading (deg)", moveatron.getPosition().headingDeg);
            telemetry.addData("Distance error (mm)", "%.1f", moveatron.distanceErrorMm());
            telemetry.addData("Heading error (deg)", "%.1f", moveatron.headingErrorDeg());
            telemetry.addData("Busy", moveatron.isBusy());
            telemetry.update();
        }
        moveatron.cancel();
        telemetry.addLine("Done.");
        telemetry.update();
    }
}
