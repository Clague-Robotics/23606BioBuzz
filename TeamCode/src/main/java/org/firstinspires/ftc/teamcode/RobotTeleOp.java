package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.moveatron2k.Moveatron2k;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

// Ascii Field Depiction For refrence
/////////////////////////////////////////////////////////
////                                                 ////
////                                                 ////
////                                                 ////
////              |-----------------|                ////
////              |-----------------|                ////
////              |     Red Hive    |                ////
////              |-----------------|                ////
////   North                              South      ////
////              |-----------------|                ////
////              |     Blue Hive   |                ////
////              |-----------------|                ////
////                                                 ////
////                                                 ////
////                                         (0, 0)  ////
////                                                X////
/////////////////////////////////////////////////////////
enum DriveType {
    FACE_POINT_FIELD_ORIENTED,
    FIELD_ORIENTED,
    BOT_ORIENTED
}
@TeleOp(name = "23606 BioBuzz TeleOp")
public class RobotTeleOp extends OpMode {
    private Servo flowerServo;
    private Moveatron2k moveatron;
    private DriveType driveType;
    private LaunchController launchController;
    private boolean servoDown = false;
    private boolean facePointMode = false;
    private Moveatron2k.Position focusPoint = new Moveatron2k.Position(0, 0, 0);
    private boolean automaticLaunchStrength = false;

    private Moveatron2k.Position[] possibleFocusPoints = {
            new Moveatron2k.Position(1400.0, 1040.0, 0),
            new Moveatron2k.Position(1400.0, 1625.0, 0)
    };

    void updateFocusPoint() {
        if (possibleFocusPoints.length == 0) {
            return; // Or handle this case another way
        }

        int bestIndex = 0;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int i = 0; i < possibleFocusPoints.length; i++) {
            Moveatron2k.Position position = possibleFocusPoints[i];
            double distance = Moveatron2k.Position.getDistance(
                    position, moveatron.getPosition());

            if (distance < bestDistance) {
                bestDistance = distance;
                bestIndex = i;
            }
        }

        this.focusPoint = possibleFocusPoints[bestIndex];
        telemetry.addData("Distance from Hive (mm)", bestDistance);
    }


    @Override
    public void init() {
        launchController = new LaunchController(hardwareMap);
        driveType = DriveType.FIELD_ORIENTED;
        flowerServo = hardwareMap.get(Servo.class, "ServoFlower");
        moveatron = new Moveatron2k(hardwareMap);
        moveatron.setPosition(PublicValues.position);
        PublicValues.position = new Moveatron2k.Position(0, 0, 0);
    }

    @Override
    public void loop() {
        // Servo
        servoDown = gamepad2.yWasReleased() ? !servoDown : servoDown;
        telemetry.addData("Flower Servo Position", flowerServo.getPosition());
        flowerServo.setPosition(servoDown ? 0.6 : 1);

        // A try catch statement so that any error made won't end the OpMode.
        try {
            // Update rotation
            if (gamepad1.start) {
                moveatron.setPosition(moveatron.getPosition().xMm, moveatron.getPosition().yMm, 0);
            }
            // Face Point mode
            updateFocusPoint();
            facePointMode = gamepad1.rightStickButtonWasPressed() ? !facePointMode : facePointMode;
            // Manual Drive
            if (!moveatron.isBusy()) {
                double forward = -gamepad1.left_stick_y;
                double lateral = -gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;
                boolean slow = gamepad1.b;
                if (slow) {
                    forward *= 0.5;
                    lateral *= 0.5;
                    turn *= 0.5;
                }
                if (facePointMode) {
                    moveatron.manual(Moveatron2k.MoveType.FieldCentric, forward, lateral, focusPoint, true);
                    telemetry.addData("Drive Mode", "Field-Centric Drive Focusing on " + focusPoint.xMm + ", " + focusPoint.yMm);
                } else {
                    moveatron.manual(Moveatron2k.MoveType.FieldCentric, forward, lateral, turn);
                    telemetry.addData("Drive Mode", "Field-Centric Drive Without Point Facing");
                }
            } else {
                telemetry.addData("Drive Mode", "Autonomous");
            }

            // Launch + intake
            if (gamepad2.left_stick_y < 0) automaticLaunchStrength = true;
            if (gamepad2.left_stick_y > 0) automaticLaunchStrength = false;
            if (automaticLaunchStrength) {
                telemetry.addData("Auto-Update Launch Speed", false);
                Moveatron2k.Position currentPos = moveatron.getPosition();
                launchController.updateGoalRPM(Moveatron2k.Position.getDistance(currentPos, focusPoint));
            } else {
                telemetry.addData("Auto-Update Launch Speed", true);
            }

            launchController.updateInput(gamepad2.right_trigger > 0.5, gamepad2.left_trigger > 0.5, gamepad2.xWasPressed(), gamepad2.b, gamepad2.b, gamepad2.dpadUpWasReleased(), gamepad2.dpadDownWasReleased(), gamepad2.a);
            launchController.debugPrint(telemetry);
            launchController.tick();

            // Other telemetry
            telemetry.addData("Bot Position X (mm)", moveatron.getPosition().xMm);
            telemetry.addData("Bot Position Y (mm)", moveatron.getPosition().yMm);
        } catch (Exception ex) {
            telemetry.addData("Error", ex.getMessage());
            telemetry.addData("Error Info", "Realistically this doesn't matter if it shows up and your bot keeps running.");
        }
    }
}
