package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Map;

public class LaunchController {
    private DcMotorEx intake;
    private DcMotorEx kicker;
    private DcMotorEx launch;

    private boolean isIntaking = false;
    private boolean isKicking = false;
    private boolean intakeReversing = false;
    private boolean kickerReversing = false;
    private boolean isLaunching = false;
    private boolean lastLaunchButtonState = false;
    private boolean smartLaunch = false;

    private double aimTPS = 0;
    // Consecutive ticks within tolerance; the gate for firing the kicker in smart launch
    private int onTargetTicks = 0;
    // Balls sent: one increment per smart-launch PIDF drop (kicker goes from idle to firing)
    private int timesPidfDrop = 0;
    // True while the smart launch is currently firing the kicker; the rising edge is one ball
    private boolean kickerFiring = false;
    final LaunchConfig launchConfig;

    public static class LaunchConfig {
        public int changeRpmValue = 25;
        // Motor and target specs (goBILDA 5203 6000 RPM)
        public double ticksPerRevolution = 28.0;

        // Default value
        public double targetLaunchRPM = 2_225.0;

        // This is the math to figure out launch via distance
        // rise over run
        // MM and RPM
        public double launchDistance1 = 890;
        public double launchRPM1 = 2_225.0;
        public double launchDistance2 = 1136;
        public double launchRPM2 = 2_285;
        public double maxRPM = 2_750;
        // Ticks the launcher must hold the target RPM for before smart launch fires the kicker
        public int smartLaunchConsecutiveTicks = 50;
        public double smartLaunchToleranceTPS = 60.0;
        public double lowPointOfNoLaunch = 1_800; // The distance where it can't launch no more :(
        public double highPointOfNoLaunch = 4_000;
        // PIDF gains for velocity control
        public double kP = 12.99;
        public double kI = 0.85;
        public double kD = 0.5;
        public double kF = 10.9;

        // Motor power settings
        public float kickingSpeedOn = 1.0f;
        public float intakingSpeedOn = 1.0f;

        public float kickingSpeedOff = 0.0f;
        public float intakingSpeedOff = 0.0f;
        public float intakeSpeedReverse = -1.0f;
        public float kickingSpeedReverse = -1.0f;

        // Motor directions
        public DcMotorSimple.Direction launchingDirection =
                DcMotorSimple.Direction.FORWARD;
        public DcMotorSimple.Direction kickingDirection =
                DcMotorSimple.Direction.REVERSE;
        public DcMotorSimple.Direction intakingDirection =
                DcMotorSimple.Direction.FORWARD;

        // Hardware map names
        public String launchMotorName = "MotorLauncher";
        public String kickerMotorName = "MotorKicker";
        public String intakeMotorName = "MotorIntake";
    }

    public LaunchController(HardwareMap hardwareMap, LaunchConfig launchConfig) {
        this.launchConfig = launchConfig;
        this.aimTPS = rpmToTicksPerSecond(launchConfig.targetLaunchRPM);

        launch = hardwareMap.get(DcMotorEx.class, launchConfig.launchMotorName);
        kicker = hardwareMap.get(DcMotorEx.class, launchConfig.kickerMotorName);
        intake = hardwareMap.get(DcMotorEx.class, launchConfig.intakeMotorName);

        launch.setDirection(launchConfig.launchingDirection);
        kicker.setDirection(launchConfig.kickingDirection);
        intake.setDirection(launchConfig.intakingDirection);

        launch.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        kicker.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        launch.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launch.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        applyVelocityPIDF();
    }

    public LaunchController(HardwareMap hardwareMap) {
        this(hardwareMap, new LaunchConfig());
    }

    private double rpmToTicksPerSecond(double rpm) {
        return rpm * launchConfig.ticksPerRevolution / 60.0;
    }

    private double ticksPerSecondToRPM(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / launchConfig.ticksPerRevolution;
    }

    /** Applies the current PIDF values to the launcher motor. */
    public void applyVelocityPIDF() {
        launch.setVelocityPIDFCoefficients(
                launchConfig.kP,
                launchConfig.kI,
                launchConfig.kD,
                launchConfig.kF
        );
    }

    /** Sets the launcher target RPM for a shot at the given distance. */
    public void updateGoalRPM(double distanceMM) {
        // "Rise over run" between the two calibration points (MM and RPM).
        double distanceSpan = launchConfig.launchDistance2 - launchConfig.launchDistance1;
        double rpmSpan = launchConfig.launchRPM2 - launchConfig.launchRPM1;
        double rpmPerMM = distanceSpan == 0 ? 0 : rpmSpan / distanceSpan;

        // Outside [low, high] the shot can't be made; hold the nearest edge speed.
        double goalDistance = Math.max(launchConfig.lowPointOfNoLaunch,
                Math.min(distanceMM, launchConfig.highPointOfNoLaunch));

        double goalRPM = launchConfig.launchRPM1
                + (goalDistance - launchConfig.launchDistance1) * rpmPerMM;

        // Never command above the motor's safe max or below a stop.
        goalRPM = Math.max(0, Math.min(goalRPM, launchConfig.maxRPM));

        aimTPS = rpmToTicksPerSecond(goalRPM);
    }
    public void updateValues(
            boolean isIntaking,
            boolean isKicking,
            boolean isLaunching
    ) {
        this.isIntaking = isIntaking;
        this.isKicking = isKicking;
        this.isLaunching = isLaunching;
    }

    public void updateInput(
            boolean intakeHeld,
            boolean kickingHeld,
            boolean launchToggleButton,
            boolean intakeReverse,
            boolean kickingReverse,
            boolean addToSpeed,
            boolean removeToSpeed,
            boolean smartLaunch
    ) {
        // Toggle launcher only on the button's press edge.
        if (launchToggleButton && !lastLaunchButtonState) {
            isLaunching = !isLaunching;
        }
        lastLaunchButtonState = launchToggleButton;

        isIntaking = intakeHeld;
        isKicking = kickingHeld;
        intakeReversing = intakeReverse;
        kickerReversing = kickingReverse;

        double speedChangeTPS = rpmToTicksPerSecond(launchConfig.changeRpmValue);
        if (addToSpeed) {
            aimTPS += speedChangeTPS;
        }
        if (removeToSpeed) {
            aimTPS -= speedChangeTPS;
        }

        this.smartLaunch = smartLaunch;
    }

    public boolean isAtTargetSpeed(double toleranceTPS) {
        return launch != null
                && isLaunching
                && Math.abs(launch.getVelocity() - aimTPS) <= toleranceTPS;
    }

    /** Balls fired so far: one per smart-launch PIDF drop (kicker idle -> firing edge). */
    public int getTimesPidfDrop() {
        return timesPidfDrop;
    }

    /** True once the launcher has completed at least {@code balls} PIDF drops. */
    public boolean hasLaunchedBalls(int balls) {
        return timesPidfDrop >= balls;
    }

    /** Zeroes the ball counter so a later volley counts from zero. */
    public void resetPidfDropCount() {
        timesPidfDrop = 0;
    }

    public void debugPrint(Telemetry telemetry) {
        double currentTPS = launch.getVelocity();
        double currentRPM = ticksPerSecondToRPM(currentTPS);
        double targetRPM = ticksPerSecondToRPM(aimTPS);

        telemetry.addData("Is Launching", isLaunching);
        telemetry.addData("Is Kicking", isKicking);
        telemetry.addData("Is Intaking", isIntaking);
        telemetry.addData("Launch RPM (current / target)",
                "%.0f / %.0f", currentRPM, targetRPM);
        telemetry.addData("Balls launched (PIDF drops)", timesPidfDrop);

        telemetry.addData("Kicker Motor Power", kicker.getPower());
        telemetry.addData("Intake Motor Power", intake.getPower());

        telemetry.addData("kP", launchConfig.kP);
        telemetry.addData("kI", launchConfig.kI);
        telemetry.addData("kD", launchConfig.kD);
        telemetry.addData("kF", launchConfig.kF);
    }

    public void tick() {
        if (intake == null || kicker == null || launch == null) {
            return;
        }

        float intakePower = isIntaking
                ? launchConfig.intakingSpeedOn
                : launchConfig.intakingSpeedOff;
        if (intakeReversing) {
            intakePower = launchConfig.intakeSpeedReverse;
        }
        intake.setPower(intakePower);

        if (smartLaunch) {
            if (!isLaunching) isLaunching = true;
            if (isAtTargetSpeed(launchConfig.smartLaunchToleranceTPS)) {
                onTargetTicks++;
            } else {
                onTargetTicks = 0;
            }
            if (onTargetTicks >= launchConfig.smartLaunchConsecutiveTicks) {
                // One PIDF drop = the idle->firing kicker edge = one ball out
                if (!kickerFiring) {
                    timesPidfDrop++;
                }
                kickerFiring = true;
                kicker.setPower(launchConfig.kickingSpeedOn);
                intake.setPower(launchConfig.intakingSpeedOn);
            } else {
                kickerFiring = false;
                kicker.setPower(launchConfig.kickingSpeedOff);
                intake.setPower(launchConfig.intakingSpeedOff);
                kicker.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
        } else {
            kickerFiring = false;
            float kickerPower = isKicking
                    ? launchConfig.kickingSpeedOn
                    : launchConfig.kickingSpeedOff;
            if (kickerReversing) {
                kickerPower = launchConfig.kickingSpeedReverse;
            }
            kicker.setPower(kickerPower);
            if (kickerPower == 0) {
                kicker.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
        }

        if (isLaunching) {
            launch.setVelocity(aimTPS);
        } else {
            launch.setVelocity(0);
        }
    }
}
