package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Persistant value test")
public class StaticValueTest extends LinearOpMode {
    public static int num = 0;
    public void runOpMode() {
        waitForStart();
        while (opModeIsActive()) {
            telemetry.addData("Number", num);
            if (gamepad1.dpadDownWasReleased()) num -= 1;
            if (gamepad1.dpadUpWasReleased()) num += 1;
            telemetry.update();
        }
    }

}
