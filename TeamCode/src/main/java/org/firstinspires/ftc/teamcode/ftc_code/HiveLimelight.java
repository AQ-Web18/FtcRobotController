package org.firstinspires.ftc.teamcode.ftc_code;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/*
 * Finds your alliance's scoring CELL with a Limelight 3A. Replaces the C270 webcam code.
 *
 * Needs:
 *   - The Limelight named "limelight" in the robot configuration
 *   - Limelight pipeline 0 = AprilTag, family 36h11, size 82.55 mm (3.25 in), Full 3D ON
 *   - The Limelight mounted right-side up
 *
 * Each CELL has 4 tags in a row:
 *   RED SCORING 30-33, RED AUDIENCE 34-37, BLUE AUDIENCE 38-41, BLUE SCORING 42-45
 */
public class HiveLimelight {

    public static final int APRILTAG_PIPELINE = 0;

    // Ignore camera data older than this (milliseconds)
    public static final long MAX_STALENESS_MS = 150;

    // Where each tag sits on the sticker, in inches from the middle (lowest ID first)
    private static final double[] TAG_OFFSET_IN = {-6.5, -2.75, 2.75, 6.5};

    private static final String[] CELL_NAMES =
            {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};

    /* What the camera knows about one CELL. */
    public static class Cell {
        public String name;
        public double bearing;           // degrees, positive = CELL is to the LEFT
        public double range;             // inches, straight line from camera to middle of the tags
        public int percentClusterFound;  // 50, 75 or 100
    }

    private final Limelight3A limelight;
    private final String alliancePrefix;

    /* alliancePrefix: "R" for red, "B" for blue */
    public HiveLimelight(HardwareMap hardwareMap, String alliancePrefix) {
        this.alliancePrefix = alliancePrefix;
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();   // without this, no results ever arrive
    }

    /*
     * Returns the closest right-side-up CELL for our alliance, or null if there isn't one.
     */
    public Cell findCell() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
            return null;
        }

        // Sort the tags into their CELLs: tags[cell][place in row]
        LLResultTypes.FiducialResult[][] tags = new LLResultTypes.FiducialResult[4][4];
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int index = tag.getFiducialId() - 30;
            if (index >= 0 && index < 16) {
                tags[index / 4][index % 4] = tag;
            }
        }

        Cell best = null;
        for (int i = 0; i < 4; i++) {
            if (!CELL_NAMES[i].startsWith(alliancePrefix)) continue;
            Cell cell = solveCell(CELL_NAMES[i], tags[i]);
            if (cell != null && (best == null || cell.range < best.range)) {
                best = cell;
            }
        }
        return best;
    }

    /*
     * Works out the middle of the CELL's tag row by fitting a line through the tags we can see.
     * Needs at least 2 tags: that is also how we tell which way up the CELL is.
     */
    private Cell solveCell(String name, LLResultTypes.FiducialResult[] row) {
        int n = 0;
        double sumU = 0, sumUU = 0;
        double[] sum = new double[4];    // tx, x, y, z
        double[] sumUv = new double[4];

        for (int i = 0; i < 4; i++) {
            if (row[i] == null) continue;
            Pose3D pose = row[i].getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            if (p.x == 0 && p.y == 0 && p.z == 0) continue;   // Full 3D is off

            double u = TAG_OFFSET_IN[i];
            double[] v = {row[i].getTargetXDegrees(), p.x, p.y, p.z};
            n++;
            sumU += u;
            sumUU += u * u;
            for (int k = 0; k < 4; k++) {
                sum[k] += v[k];
                sumUv[k] += u * v[k];
            }
        }
        if (n < 2) return null;

        double[] middle = new double[4];
        double txSlope = 0;
        for (int k = 0; k < 4; k++) {
            double slope = (n * sumUv[k] - sumU * sum[k]) / (n * sumUU - sumU * sumU);
            middle[k] = (sum[k] - slope * sumU) / n;
            if (k == 0) txSlope = slope;
        }

        // Right-side up = tag IDs go up from left to right. Backwards = CELL is upside down.
        if (txSlope <= 0) return null;

        Cell cell = new Cell();
        cell.name = name;
        cell.bearing = -middle[0];   // Limelight says right is positive; our code wants left
        cell.range = Math.sqrt(middle[1] * middle[1] + middle[2] * middle[2] + middle[3] * middle[3]);
        cell.percentClusterFound = n * 25;
        return cell;
    }

    public void stop() {
        limelight.stop();
    }
}