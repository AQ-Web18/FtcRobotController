package org.firstinspires.ftc.teamcode.ftc_code;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import android.util.Size;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/*
 * Royal Robotics Guild (FTC 34324) - BLUE autonomous for the goBILDA StarterBot (mecanum).
 *
 * The field is 180-degree symmetric, so this is the RED auto turned around the field center:
 * same moves, same numbers. Only the alliance letter and the start spot change.
 *
 * PLAN (30 s)
 *   START at the big black arrow position turned around the field center (top wall):
 *   FRONT (ramp) facing the top wall, BACK (shooter) pointed at the BLUE CELL.
 *   1. Shoot the 4 preloads right from the start spot (NO auto-aim).
 *   2. Drive along the top wall to the BLUE side, up to the FLOWER on the BLUE ALLIANCE wall,
 *      ramp down, intake.
 *   3. Drive up the blue side to the OTHER side of the BLUE HIVE, AUTO-AIM, shoot.
 *   4. Drive to the FLOWER on the bottom wall (blue half), ramp down, intake.
 *   5. IF TIME IS LEFT: back off the flower (back already faces the HIVE), AUTO-AIM, shoot.
 *      IF NOT: drive into the BLUE LOADING ZONE and PARK.
 *
 * HOW IT MOVES
 *   - Distances use the drive-wheel ENCODERS (inches), so they don't change with battery level.
 *   - Turns use the Control Hub IMU (degrees). 0 = the way the robot faced at START.
 *     Positive = turned LEFT (counter-clockwise), negative = turned RIGHT.
 *   - Shooting uses the SAME auto-aim as the TeleOp (same gains, same CELL filter).
 *
 * ASSUMPTIONS (check these on your robot)
 *   - The shooter + camera point out the BACK of the robot and the intake + ramp are on the FRONT.
 *     (Your TeleOp auto-aim drives BACKWARD when it is too far, which means the camera faces back.)
 *   - START: at the big black arrow (turned around the field center: TOP wall), FRONT (ramp)
 *     against the wall, BACK pointed at your BLUE CELL. Aim it by eye: shot 1 has no auto-aim.
 *   - Hardware names match your TeleOp, plus "rampLeft", "rampRight" (ramp servos) and "imu".
 *
 * TUNE IN THIS ORDER
 *   1. IMU orientation (LOGO_DIR / USB_DIR) until "Yaw" goes UP when you turn the robot LEFT by hand.
 *   2. COUNTS_PER_INCH: run, measure how far the first move along the wall (F1_ALONG_IN) really went, scale the number.
 *   3. STRAFE_CORRECTION: same idea for the first strafe.
 *   4. Then each step's inches / degrees from the path picture.
 */
@Autonomous(name = "BLUE Hive + Flowers Auto", group = "StarterBot", preselectTeleOp = "Mechanum Teleop BLUE")
public class BlueHiveFlowersAuto extends LinearOpMode {

    // ======================= ROBOT SETUP =======================
    // IMU: which way the REV logo and the USB ports on the Control Hub point.
    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // Drive encoders. goBILDA 312 RPM Yellow Jacket = 537.7 counts/rev, 104 mm mecanum wheels.
    // CHECK your drive motors and wheels; if they're different, change these two numbers.
    static final double COUNTS_PER_MOTOR_REV = 537.7;
    static final double WHEEL_DIAMETER_IN    = 104.0 / 25.4;
    static final double COUNTS_PER_INCH      = COUNTS_PER_MOTOR_REV / (Math.PI * WHEEL_DIAMETER_IN);
    static final double STRAFE_CORRECTION    = 1.12;   // mecanum wheels slip a bit when strafing

    static final double DRIVE_POWER   = 0.65;
    static final double HEADING_GAIN  = 0.02;  // holds a straight line while driving
    static final double TURN_GAIN     = 0.015; // power per degree when turning in place
    static final double MAX_TURN_POWER = 0.5;
    static final double MIN_TURN_POWER = 0.12;
    static final double TURN_TOLERANCE_DEG = 2.0;

    // ======================= THE PATH (inches / degrees) =======================
    // Angles: 0 = the way the robot faced at START (front toward the top wall).
    //         + = turned LEFT, - = turned RIGHT.

    // 1) Shoot 1 from the START spot - NO auto-aim. Set this above 0 only if the robot has to
    //    back up toward the HIVE before its shots go in.
    static final double S1_BACKUP_IN = 0;

    // 2) Flower 1 (on the BLUE ALLIANCE wall). Turn so the front faces the blue alliance wall,
    //    slide off the wall, drive across, strafe up the field, drive into the flower.
    static final double F1_YAW           = -90;   // front facing the blue ALLIANCE wall
    static final double F1_LIFT_IN       = 12;    // strafe RIGHT off the wall first, so we miss the GARDEN pollen
    static final double F1_ALONG_IN      = 34;    // forward along the top wall (stays clear of the HIVE)
    static final double F1_STRAFE_IN     = 24;    // positive = strafe RIGHT (up toward the flower)
    static final double F1_FORWARD_IN    = 11;

    // 3) Shoot 2 (other side of the BLUE HIVE, toward the bottom wall).
    static final double S2_BACKUP_IN     = 11;    // back away from flower 1
    static final double S2_UP_YAW        = 180;   // front facing the BOTTOM wall
    static final double S2_UP_IN         = 58;    // drive up the blue side of the field
    static final double S2_AIM_YAW       = -119;  // back pointing at the blue HIVE before auto-aim

    // 4) Flower 2 (on the BOTTOM wall, blue half).
    static final double F2_YAW           = 180;   // front facing the bottom wall
    static final double F2_STRAFE_IN     = 22;    // positive = strafe RIGHT
    static final double F2_FORWARD_IN    = 18;

    // 5) Shot 3 - only if there is time left after flower 2. The robot's back already faces the HIVE.
    static final double S3_BACKUP_IN     = 8;     // back away from flower 2 before aiming

    // PARK (instead of shot 3 when time is short): back away from flower 2 down the field,
    // then strafe LEFT into the BLUE LOADING ZONE (next to the BLUE alliance area). Only part of
    // the robot has to be inside the zone.
    static final double PARK_BACK_IN     = 16;    // back away from flower 2
    static final double PARK_STRAFE_IN   = -31;   // negative = strafe LEFT into the LOADING ZONE
    // If there's no time for flower 2, park straight from the shot-2 spot (the LOADING ZONE is right there):
    static final double PARK_FROM_S2_STRAFE_IN = -8;   // face the far wall, strafe LEFT into the zone

    // ======================= FLOWER PICKUP =======================
    /*
     * true  = lower the ramp before driving into the FLOWER (what you asked for).
     * false = keep the ramp up. TRY BOTH: with the ramp down, its front edge is about 8 in ahead
     *         of the intake and may keep the rollers from reaching the pollen in the
     *         FLOWER's bottom opening. With the ramp stowed, the ramp bar sits about 3 in ahead
     *         of the intake, about 1 ft off the tiles, and may touch the FLOWER's tubes.
     */
    static final boolean RAMP_DOWN_AT_FLOWER = true;
    static final double FLOWER_CREEP_POWER = 0.25;  // gentle push into the flower
    static final double FLOWER_CREEP_SEC   = 1.2;
    static final double FLOWER_DWELL_SEC   = 1.0;   // keep intaking while pushed in

    // ======================= RAMP (same numbers as PollenRamp.java) =======================
    static final double RAMP_DOWN_POS = 0.20;
    static final double RAMP_UP_POS   = 0.65;
    static final double RAMP_LEFT_TRIM = 0.00;
    static final double RAMP_MOVE_SEC = 0.5;        // time for the ramp to swing

    // ======================= SHOOTER =======================
    static final double SHOOTER_VELOCITY       = 1250; // ticks/sec, same as the TeleOp start speed
    static final double SHOOTER_READY_FRACTION = 0.96;
    static final double SHOOT1_SEC             = 4.5;  // feed time for the 4 preloads
    static final double SHOOT2_SEC             = 3.0;
    static final double SHOOT3_SEC             = 3.0;  // shortened automatically if the clock is short
    static final double INTAKE_POWER           = 1.0;

    // ======================= AUTO-AIM (copied from the BLUE TeleOp) =======================
    static final String ALLIANCE_PREFIX   = "B";
    static final double DESIRED_DISTANCE  = 55;
    static final double SPEED_GAIN        = 0.05;
    static final double AIM_TURN_GAIN     = 0.03;
    static final double MAX_AUTO_SPEED    = 0.5;
    static final double MAX_AUTO_TURN     = 0.3;
    static final double AIM_TOLERANCE_DEG = 2.0;
    static final double RANGE_TOLERANCE_IN = 2.0;
    static final double AIM_OFFSET_DEG    = 0.2;
    static final double AIM_TIMEOUT_SEC   = 2.5;  // shoot anyway if not locked by then
    static final int    LOCKED_LOOPS_NEEDED = 4;  // must stay locked this many loops in a row

    // ======================= TIME BUDGET =======================
    static final double AUTO_LENGTH_SEC    = 30.0;
    static final double MIN_SEC_FOR_FLOWER = 4.0;  // skip a flower if less time than this is left
    static final double MIN_SEC_FOR_SHOT2  = 8.0;
    static final double MIN_SEC_FOR_SHOT3  = 4.0;  // back up + aim + at least ~1.5 s of feeding
    static final double MIN_SEC_FOR_FLOWER2_AND_PARK = 8.0;  // flower 2 (~5 s) + parking after it (~2.5 s)
    static final double MIN_SEC_FOR_PARK   = 2.5;  // parking from flower 2 takes about this long
    static final double END_MARGIN_SEC     = 0.3;  // stop feeding this long before AUTO ends

    // ======================= HARDWARE =======================
    private DcMotor leftFront, leftBack, rightFront, rightBack, intake;
    private DcMotorEx shooter;
    private CRServo windmillServo, leftIntakeServo, rightIntakeServo;
    private Servo rampLeft, rampRight;
    private IMU imu;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    private double autoStart;

    @Override
    public void runOpMode() {
        initHardware();

        while (opModeInInit()) {
            AprilTagClusterDetection cell = findTargetCell();
            telemetry.addData("Status", "Ready - BLUE auto. Ramp stowed. BACK must point at the BLUE CELL (shot 1 has no aim).");
            telemetry.addData("Yaw", "%.1f deg (turn robot LEFT by hand -> should go UP)", yaw());
            telemetry.addData("Camera", cell != null
                    ? String.format("Sees %s, range %.1f in", cell.metadata.name, cell.ftcPose.range)
                    : "No blue CELL in view");
            telemetry.update();
        }
        if (!opModeIsActive()) return;
        autoStart = getRuntime();
        imu.resetYaw();

        // ---- 1) SHOOT THE PRELOADS ----
        phase("Shoot 1: from the start spot");
        shooter.setVelocity(SHOOTER_VELOCITY);
        if (S1_BACKUP_IN > 0) {
            move(-S1_BACKUP_IN, 0, 0);                      // back toward the HIVE, holding the start heading
            turnTo(0);
        }
        shoot(SHOOT1_SEC);                                  // no auto-aim on the first shot

        // ---- 2) FLOWER NEXT TO THE BLUE ALLIANCE ----
        if (timeLeft() > MIN_SEC_FOR_FLOWER) {
            phase("Flower 1: line up");
            turnTo(F1_YAW);
            move(0, F1_LIFT_IN, F1_YAW);
            move(F1_ALONG_IN, 0, F1_YAW);
            move(0, F1_STRAFE_IN, F1_YAW);
            move(F1_FORWARD_IN, 0, F1_YAW);
            pickupAtFlower(F1_YAW);
        }

        // ---- 3) OTHER SIDE OF THE BLUE HIVE ----
        if (timeLeft() > MIN_SEC_FOR_SHOT2) {
            phase("Shoot 2: drive");
            move(-S2_BACKUP_IN, 0, F1_YAW);
            turnTo(S2_UP_YAW);
            shooter.setVelocity(SHOOTER_VELOCITY);
            move(S2_UP_IN, 0, S2_UP_YAW);
            turnTo(S2_AIM_YAW);
            phase("Shoot 2: auto-aim");
            aimAtCell(AIM_TIMEOUT_SEC);
            shoot(SHOOT2_SEC);
        }

        // ---- 4) FLOWER ON THE BOTTOM WALL (BLUE HALF) ----
        boolean didFlower2 = false;
        if (timeLeft() > MIN_SEC_FOR_FLOWER2_AND_PARK) {
            didFlower2 = true;
            phase("Flower 2: line up");
            turnTo(F2_YAW);
            move(0, F2_STRAFE_IN, F2_YAW);
            move(F2_FORWARD_IN, 0, F2_YAW);
            shooter.setVelocity(SHOOTER_VELOCITY);           // spin up now in case there's time for shot 3
            pickupAtFlower(F2_YAW);
        }

        // ---- 5) SHOT 3 IF THERE'S TIME, OTHERWISE PARK ----
        if (!didFlower2) {
            // No time for flower 2: we're still at the shot-2 spot, right next to the LOADING ZONE.
            phase("No time for flower 2: PARKING");
            shooter.setVelocity(0);
            setIntake(0);
            rampUp();
            turnTo(F2_YAW);
            move(0, PARK_FROM_S2_STRAFE_IN, F2_YAW);
            phase("Parked in the LOADING ZONE");
        } else if (timeLeft() > MIN_SEC_FOR_SHOT3) {
            phase("Shot 3: back up");
            shooter.setVelocity(SHOOTER_VELOCITY);
            move(-S3_BACKUP_IN, 0, F2_YAW);
            phase("Shot 3: auto-aim");
            aimAtCell(Math.max(0.5, Math.min(AIM_TIMEOUT_SEC, timeLeft() - 2.0)));   // leave >= ~2 s to shoot
            double feed = Math.min(SHOOT3_SEC, timeLeft() - END_MARGIN_SEC);
            if (feed > 0.5) shoot(feed);
        } else if (timeLeft() > MIN_SEC_FOR_PARK) {
            phase("Not enough time for shot 3: PARKING");
            shooter.setVelocity(0);
            setIntake(0);
            rampUp();
            move(-PARK_BACK_IN, 0, F2_YAW);
            move(0, PARK_STRAFE_IN, F2_YAW);
            phase("Parked in the LOADING ZONE");
        } else {
            phase("Not enough time to shoot or park");
        }

        // ---- DONE ----
        stopAll();
        rampUp();
        phase("Done (" + String.format("%.1f", timeLeft()) + " s left)");
        while (opModeIsActive()) idle();
        if (visionPortal != null) visionPortal.close();
    }

    // ======================= STEPS =======================

    /** Ramp down (optional), push gently into the FLOWER with the intake running, then ramp up. */
    private void pickupAtFlower(double holdYaw) {
        phase("Flower: pickup");
        if (RAMP_DOWN_AT_FLOWER) {
            rampDown();
            sleepActive(RAMP_MOVE_SEC);
        }
        setIntake(INTAKE_POWER);
        timedDrive(FLOWER_CREEP_POWER, FLOWER_CREEP_SEC, holdYaw);
        timedDrive(0.10, FLOWER_DWELL_SEC, holdYaw);      // light push, keep intaking
        stopDrive();
        rampUp();
        sleepActive(0.3);
        // intake keeps running; it is switched off when we shoot or at the end
    }

    /** Same math as the TeleOp's "hold A" auto-aim. Returns true if it locked on. */
    private boolean aimAtCell(double timeoutSec) {
        double start = getRuntime();
        int lockedLoops = 0;
        while (opModeIsActive() && getRuntime() - start < timeoutSec) {
            AprilTagClusterDetection cell = findTargetCell();
            double forward = 0, rotate = 0;
            if (cell != null) {
                double aimError   = cell.ftcPose.bearing - AIM_OFFSET_DEG;
                double rangeError = cell.ftcPose.range - DESIRED_DISTANCE;
                rotate  = Range.clip(-aimError * AIM_TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);
                forward = Range.clip(-rangeError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
                boolean locked = Math.abs(aimError) < AIM_TOLERANCE_DEG
                        && Math.abs(rangeError) < RANGE_TOLERANCE_IN;
                lockedLoops = locked ? lockedLoops + 1 : 0;
                telemetry.addData("Aim", "%s  err %.1f deg  range %.1f in", cell.metadata.name, aimError, cell.ftcPose.range);
                if (lockedLoops >= LOCKED_LOOPS_NEEDED) {
                    stopDrive();
                    telemetry.addData("Aim", "LOCKED");
                    telemetry.update();
                    return true;
                }
            } else {
                lockedLoops = 0;
                telemetry.addData("Aim", "no blue CELL in view");
            }
            mecanumDrive(forward, 0, rotate);
            telemetry.update();
        }
        stopDrive();
        return false;
    }

    /** Feed with the windmill (only once the shooter is at speed) for `seconds`. */
    private void shoot(double seconds) {
        phase("Shooting");
        shooter.setVelocity(SHOOTER_VELOCITY);
        setIntake(INTAKE_POWER);
        double start = getRuntime();
        while (opModeIsActive() && getRuntime() - start < seconds) {
            boolean ready = shooter.getVelocity() > SHOOTER_VELOCITY * SHOOTER_READY_FRACTION;
            windmillServo.setPower(ready ? 1 : 0);
            telemetry.addData("Shooter", "%.0f / %.0f t/s %s", shooter.getVelocity(), SHOOTER_VELOCITY, ready ? "FIRING" : "spinning up");
            telemetry.update();
        }
        windmillServo.setPower(0);
        setIntake(0);
        shooter.setVelocity(0);
    }

    // ======================= DRIVING =======================

    /**
     * Drive a distance with the encoders while holding a heading.
     * Give ONE of forwardIn / strafeIn (the other 0). + forward = toward the ramp, + strafe = right.
     */
    private void move(double forwardIn, double strafeIn, double holdYaw) {
        resetDriveEncoders();
        double target = (Math.abs(forwardIn) + Math.abs(strafeIn) * STRAFE_CORRECTION) * COUNTS_PER_INCH;
        double dirF = Math.signum(forwardIn), dirS = Math.signum(strafeIn);
        double slowZone = 6 * COUNTS_PER_INCH;
        double timeout = 0.5 + (Math.abs(forwardIn) + Math.abs(strafeIn)) / 15.0;   // safety stop
        double start = getRuntime();
        while (opModeIsActive() && getRuntime() - start < timeout) {
            double done = averageTicks();
            if (done >= target) break;
            double p = DRIVE_POWER;
            if (target - done < slowZone) p = Math.max(0.2, DRIVE_POWER * (target - done) / slowZone);
            mecanumDrive(dirF * p, dirS * p, headingCorrection(holdYaw));
            telemetry.addData("Move", "%.1f / %.1f in", done / COUNTS_PER_INCH, target / COUNTS_PER_INCH);
            telemetry.addData("Yaw", "%.1f (hold %.1f)", yaw(), holdYaw);
            telemetry.update();
        }
        stopDrive();
    }

    /** Turn in place to an IMU heading (0 = start, + = left). */
    private void turnTo(double targetYaw) {
        double start = getRuntime();
        int good = 0;
        while (opModeIsActive() && getRuntime() - start < 2.5) {
            double err = wrap(targetYaw - yaw());
            if (Math.abs(err) < TURN_TOLERANCE_DEG) { if (++good >= 3) break; } else good = 0;
            double p = Range.clip(Math.abs(err) * TURN_GAIN, MIN_TURN_POWER, MAX_TURN_POWER);
            // In our drive math + rotate = clockwise (right). Need to go LEFT when err > 0.
            mecanumDrive(0, 0, err > 0 ? -p : p);
            telemetry.addData("Turn", "yaw %.1f -> %.1f", yaw(), targetYaw);
            telemetry.update();
        }
        stopDrive();
    }

    /** Drive forward at a fixed power for a time (used to push gently into a flower). */
    private void timedDrive(double power, double seconds, double holdYaw) {
        double start = getRuntime();
        while (opModeIsActive() && getRuntime() - start < seconds) {
            mecanumDrive(power, 0, headingCorrection(holdYaw));
        }
        stopDrive();
    }

    private double headingCorrection(double holdYaw) {
        double err = wrap(holdYaw - yaw());
        return Range.clip(-err * HEADING_GAIN, -0.3, 0.3);
    }

    /** Same mecanum math as the TeleOp. forward +, strafe + = right, rotate + = clockwise. */
    private void mecanumDrive(double forward, double strafe, double rotate) {
        double lf = forward + strafe + rotate;
        double rf = forward - strafe - rotate;
        double lb = forward - strafe + rotate;
        double rb = forward + strafe - rotate;
        double max = Math.max(Math.max(Math.abs(lf), Math.abs(rf)), Math.max(Math.abs(lb), Math.abs(rb)));
        if (max > 1.0) { lf /= max; rf /= max; lb /= max; rb /= max; }
        leftFront.setPower(lf);
        rightFront.setPower(rf);
        leftBack.setPower(lb);
        rightBack.setPower(rb);
    }

    private void stopDrive() { mecanumDrive(0, 0, 0); }

    private void resetDriveEncoders() {
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private double averageTicks() {
        return (Math.abs(leftFront.getCurrentPosition()) + Math.abs(leftBack.getCurrentPosition())
                + Math.abs(rightFront.getCurrentPosition()) + Math.abs(rightBack.getCurrentPosition())) / 4.0;
    }

    // ======================= MECHANISMS =======================

    private void rampDown() {
        rampLeft.setPosition(RAMP_DOWN_POS + RAMP_LEFT_TRIM);
        rampRight.setPosition(RAMP_DOWN_POS);
    }

    private void rampUp() {
        rampLeft.setPosition(RAMP_UP_POS + RAMP_LEFT_TRIM);
        rampRight.setPosition(RAMP_UP_POS);
    }

    private void setIntake(double p) {
        intake.setPower(p);
        leftIntakeServo.setPower(p);
        rightIntakeServo.setPower(p);
    }

    private void stopAll() {
        stopDrive();
        setIntake(0);
        windmillServo.setPower(0);
        shooter.setVelocity(0);
    }

    // ======================= HELPERS =======================

    private double yaw() { return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES); }

    private static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    private double timeLeft() { return AUTO_LENGTH_SEC - (getRuntime() - autoStart); }

    private void phase(String name) {
        telemetry.addData("Phase", name);
        telemetry.addData("Time left", "%.1f s", timeLeft());
        telemetry.update();
    }

    private void sleepActive(double sec) {
        double start = getRuntime();
        while (opModeIsActive() && getRuntime() - start < sec) idle();
    }

    /** Same CELL filter as the TeleOp: our alliance, right-side up, closest. */
    private AprilTagClusterDetection findTargetCell() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        AprilTagClusterDetection best = null;
        for (AprilTagDetection d : detections) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection cell = (AprilTagClusterDetection) d;
            if (cell.ftcPose == null) continue;
            if (!cell.metadata.name.startsWith(ALLIANCE_PREFIX)) continue;
            if (Math.abs(cell.ftcPose.roll) >= 90) continue;
            if (best == null || cell.ftcPose.range < best.ftcPose.range) best = cell;
        }
        return best;
    }

    private void initHardware() {
        leftFront  = hardwareMap.get(DcMotor.class, "left_front");
        leftBack   = hardwareMap.get(DcMotor.class, "left_back");
        rightFront = hardwareMap.get(DcMotor.class, "right_front");
        rightBack  = hardwareMap.get(DcMotor.class, "right_back");
        intake     = hardwareMap.get(DcMotor.class, "intake");
        shooter    = hardwareMap.get(DcMotorEx.class, "shooter");
        windmillServo    = hardwareMap.get(CRServo.class, "windmill");
        leftIntakeServo  = hardwareMap.get(CRServo.class, "leftintakeservo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "rightintakeservo");
        rampLeft   = hardwareMap.get(Servo.class, "rampLeft");
        rampRight  = hardwareMap.get(Servo.class, "rampRight");
        imu        = hardwareMap.get(IMU.class, "imu");

        // Same directions as the TeleOp
        leftFront.setDirection(DcMotor.Direction.FORWARD);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{leftFront, leftBack, rightFront, rightBack}) m.setZeroPowerBehavior(BRAKE);
        resetDriveEncoders();
        intake.setZeroPowerBehavior(BRAKE);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
        setIntake(0);
        windmillServo.setPower(0);

        // Ramp servos face each other, so one is reversed (same as PollenRamp.java)
        rampLeft.setDirection(Servo.Direction.REVERSE);
        rampUp();   // start stowed straight up (inside the 18 in cube)

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));
        imu.resetYaw();

        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        aprilTag.setDecimation(2);
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTag)
                .build();
    }
}