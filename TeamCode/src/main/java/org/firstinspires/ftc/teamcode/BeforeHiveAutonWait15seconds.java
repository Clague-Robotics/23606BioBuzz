package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.moveatron2k.Moveatron2k;

@Autonomous(name = "Before Hive Auton (15 second pre-wait)", preselectTeleOp = "23606 BioBuzz TeleOp")
public class BeforeHiveAutonWait15seconds extends LinearOpMode {

    // ================== AUTON TUNING ==================
    /** How many balls (PIDF drops) to fire before anything else happens. */
    private static final int BALLS_TO_LAUNCH = 4;
    /** Dead time at the start of the match. */
    private static final long PRE_WAIT_MS = 10_000;
    /** Extra warm-up time after spinning up the launch motor, before the volley. */
    private static final long WARM_UP_MS = 5_000;

    public void runOpMode() {
        LaunchController.LaunchConfig config = new LaunchController.LaunchConfig();
        config.targetLaunchRPM = 2_300;
        LaunchController controller = new LaunchController(hardwareMap, config);
        Moveatron2k moveatron = new Moveatron2k(hardwareMap);

        waitForStart();

        // Warm up launch motors
        controller.updateValues(false, false, true);
        controller.tick();

        sleep(PRE_WAIT_MS);

        telemetry.addData("Status", "Warming Up Launch Motors");
        telemetry.update();

        controller.updateValues(false, false, true);
        sleep(WARM_UP_MS);

        // Smart launch: the kicker automatically fires once the PIDF has settled
        // on target speed; every idle->firing kicker edge counts as one ball.
        controller.updateInput(false, false, false, false, false, false, false, true);

        while (opModeIsActive() && controller.getTimesPidfDrop() <= BALLS_TO_LAUNCH) {
            controller.tick();

            telemetry.addData("Status", "Launching... ");
            telemetry.addData("Balls launched", "%d / %d",
                    controller.getTimesPidfDrop(), BALLS_TO_LAUNCH);
            telemetry.update();
        }

        // All balls away; stop the launcher, kicker, and intake.
        controller.updateValues(false, false, false);
        controller.tick();

        telemetry.addData("Status", "Launched %d balls", controller.getTimesPidfDrop());
        telemetry.update();

        telemetry.addLine("going to point 4");
        telemetry.update();
        moveatron.goTo(new Moveatron2k.Position(-1000, 1350, 0), true);
        moveatron.tick();
        while (opModeIsActive() && moveatron.isBusy()) {moveatron.tick();};

        telemetry.addData("Status", "Finished!");
        telemetry.update();
        PublicValues.position = new Moveatron2k.Position(2300, 0, 90);
    }
}
