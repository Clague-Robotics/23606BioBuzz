package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.moveatron2k.Moveatron2k;

@Autonomous(name = "Before Hive Auton", preselectTeleOp = "23606 BioBuzz TeleOp")
public class BeforeHiveAuton extends LinearOpMode {


    // ================== AUTON TUNING ==================
    /** How many balls (PIDF drops) to fire before anything else happens. */
    private static final int BALLS_TO_LAUNCH = 4;

    public void runOpMode() {
        LaunchController.LaunchConfig config = new LaunchController.LaunchConfig();
        LaunchController controller = new LaunchController(hardwareMap, config);
        Moveatron2k moveatron = new Moveatron2k(hardwareMap);
        PublicValues.position = new Moveatron2k.Position(0, 0, 0);
        moveatron.setPosition(PublicValues.position);


        waitForStart();

        // Warm up launch motors
        controller.updateValues(false, false, true);
        controller.tick();

        // Smart launch: the kicker automatically fires once the PIDF has settled
        // on target speed; every idle->firing kicker edge counts as one ball.
        controller.updateInput(false, false, false, false, false, false, false, true);

        while (opModeIsActive() && controller.getTimesPidfDrop() <= BALLS_TO_LAUNCH) {
            controller.tick();

            telemetry.addData("Status", "Launching");
            telemetry.addData("Balls launched", "%d / %d",
                    controller.getTimesPidfDrop(), BALLS_TO_LAUNCH);
            telemetry.update();
        }

        telemetry.addLine("Finished");

        // All balls away; stop the launcher, kicker, and intake.
        controller.updateValues(false, false, false);
        controller.tick();

        sleep(500);

        telemetry.addData("Status", "Launched %d balls. Now parking", controller.getTimesPidfDrop());
        telemetry.update();

        telemetry.addLine("going to point 2");
        telemetry.update();
        moveatron.goTo(new Moveatron2k.Position(-200, -500, 0), false);
        moveatron.tick();
        while (opModeIsActive() && moveatron.isBusy()) {moveatron.tick();};

        telemetry.addLine("going to point 3");
        telemetry.update();
        moveatron.goTo(new Moveatron2k.Position(-1800, -700, 0), false);
        moveatron.tick();
        while (opModeIsActive() && moveatron.isBusy()) {moveatron.tick();};

        telemetry.addLine("going to point 4");
        telemetry.update();
        moveatron.goTo(new Moveatron2k.Position(-2750, -1350, 0), true);
        moveatron.tick();
        while (opModeIsActive() && moveatron.isBusy()) {moveatron.tick();};

        telemetry.addData("Status", "Finished!");
        telemetry.update();
        sleep(200);
        PublicValues.position = new Moveatron2k.Position(2750, 0, 270);
    }
}
