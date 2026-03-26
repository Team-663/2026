// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.RawFiducial;

/**
 * VisionHelper encapsulates all Limelight AprilTag logic for hub lock-on.
 *
 * <h2>2026 – Hub AprilTag IDs (scoring-side pairs)</h2>
 * <pre>
 *   Red  Hub:  8/5,  9/10,  11/2
 *   Blue Hub:  21/24, 25/26, 18/27
 * </pre>
 *
 * <p>Only hub tags are reported; all other tags on the field are ignored.
 * This avoids false lock-ons to source or other field elements.
 *
 * <p>The camera is mounted on the turret.  Because the turret rotates with the
 * camera, the horizontal offset reported by the Limelight (tx) is already the
 * correction angle the turret needs to apply — no coordinate-frame math
 * required.
 */
public class VisionHelper extends SubsystemBase {

    // ─── Limelight name ──────────────────────────────────────────────────────
    /** Matches the Limelight's configured hostname on the network. */
    public static final String LIMELIGHT_NAME = "limelight-ps";

    // ─── 2026 Hub scoring-side AprilTag IDs ──────────────────────────────────
    /**
     * Scoring-side tag pairs on each Hub structure.
     *   Red  Hub: 8/5,  9/10,  11/2
     *   Blue Hub: 21/24, 25/26, 18/27
     */
    private static final int[] HUB_TAG_IDS = { 2, 5, 8, 9, 10, 11, 18, 21, 24, 25, 26, 27 };

    // ─── Filtering thresholds ────────────────────────────────────────────────
    /**
     * Reject any tag whose pose-ambiguity is above this value.
     * Lower = only high-confidence detections.
     * 0.7 is a practical ceiling for FRC distances — lower if you see jitter.
     */
    public static final double MAX_AMBIGUITY = 0.7;

    /**
     * Reject any tag that is farther than this many meters from the camera.
     * Keeps the turret from trying to lock onto a hub tag at the other end
     * of the field.
     */
    public static final double MAX_DIST_METERS = 6.0;

    // ─── Camera / field geometry for distance estimation ─────────────────────
    /**
     * Height of the Limelight lens above the floor (meters).
     * Measure this on your robot with the turret at its home position.
     * TODO: update with your measured value.
     */
    public static final double CAMERA_HEIGHT_METERS = 0.60;

    /**
     * Camera mount angle above horizontal (degrees, positive = tilted up).
     * TODO: update with your measured value.
     */
    public static final double CAMERA_PITCH_DEG = 20.0;

    /**
     * Height of the center of a hub AprilTag above the floor (meters).
     * 2026 Reefscape: hub tags are mounted at ~1.32 m (≈52 in) to tag center.
     * TODO: verify against the official field drawings for your tag pair height.
     */
    public static final double HUB_TAG_HEIGHT_METERS = 1.32;

    // ─── Private state ───────────────────────────────────────────────────────
    private boolean m_hasTarget = false;
    private double  m_txDegrees = 0.0;   // horizontal offset, degrees (positive = right)
    private double  m_tyDegrees = 0.0;   // vertical offset, degrees (positive = up)
    private double  m_targetArea = 0.0;  // target area % of image
    private int     m_bestTagId  = -1;

    /**
     * Straight-line camera-to-tag distance in meters, as reported directly by
     * the Limelight's 3D solve.  This is the most accurate distance source
     * when the tag is well-detected and pose ambiguity is low.
     */
    private double  m_distToCameraMeters = -1.0;

    /**
     * Ground-plane (horizontal) distance from the camera to the hub tag,
     * estimated from ty using fixed-angle geometry:
     * <pre>
     *   d = (tagHeight - cameraHeight) / tan(cameraPitch + ty)
     * </pre>
     * Useful as a cross-check against the 3D solve distance.
     * Will be less accurate if the robot is tilted or the camera pitch constant
     * is not precisely measured.
     */
    private double  m_distTyEstimateMeters = -1.0;

    // ─── Constructor ─────────────────────────────────────────────────────────
    public VisionHelper() {
        // Tell the Limelight to only report hub scoring-side tags.
        // Red: 2,5,8,9,10,11  |  Blue: 18,21,24,25,26,27
        // This eliminates false lock-ons to source or other field elements.
        LimelightHelpers.SetFiducialIDFiltersOverride(LIMELIGHT_NAME, HUB_TAG_IDS);
    }

    // ─── Update (call from periodic) ─────────────────────────────────────────

    @Override
    public void periodic() {
        update();
    }

    /**
     * Refresh vision state from NetworkTables. Call this once per robot cycle,
     * typically from a subsystem's {@code periodic()} or directly in a command's
     * {@code execute()} before reading any getters.
     */
    public void update() {
        RawFiducial[] fiducials = LimelightHelpers.getRawFiducials(LIMELIGHT_NAME);

        // If the Limelight sees nothing at all, clear state immediately.
        if (fiducials.length == 0) {
            m_hasTarget             = false;
            m_txDegrees             = 0.0;
            m_tyDegrees             = 0.0;
            m_targetArea            = 0.0;
            m_bestTagId             = -1;
            m_distToCameraMeters    = -1.0;
            m_distTyEstimateMeters  = -1.0;
            publishToDashboard();
            return;
        }

        // Pick the best hub tag from whatever the Limelight currently sees.
        // If nothing passes the filters this cycle, keep the previous values
        // (avoids the flickering-to-zero problem when ambiguity spikes briefly).
        RawFiducial best = null;
        double bestScore = Double.MAX_VALUE;

        for (RawFiducial f : fiducials) {
            if (!isHubTag(f.id))               continue;  // ignore non-hub tags
            if (f.ambiguity > MAX_AMBIGUITY)   continue;  // reject high-ambiguity reads
            if (f.distToCamera > MAX_DIST_METERS) continue; // too far away

            double score = f.distToCamera;
            if (score < bestScore) {
                bestScore = score;
                best = f;
            }
        }

        if (best != null) {
            m_hasTarget  = true;
            m_txDegrees  = best.txnc;
            m_tyDegrees  = best.tync;
            m_targetArea = best.ta;
            m_bestTagId  = best.id;

            // Distance method 1: straight-line from Limelight 3D solve.
            m_distToCameraMeters = best.distToCamera;

            // Distance method 2: fixed-angle geometry using ty.
            double angleToTargetDeg = CAMERA_PITCH_DEG + best.tync;
            if (angleToTargetDeg > 0.5) {
                m_distTyEstimateMeters =
                    (HUB_TAG_HEIGHT_METERS - CAMERA_HEIGHT_METERS)
                    / Math.tan(Math.toRadians(angleToTargetDeg));
            }
        }
        // If best == null here, the Limelight sees tags but all failed filters —
        // leave all member variables at their previous values so the display
        // doesn't flicker to zero on a single bad frame.

        publishToDashboard();
    }

    // ─── Getters ─────────────────────────────────────────────────────────────

    /** @return True if a valid hub tag is currently visible. */
    public boolean hasTarget() {
        return m_hasTarget;
    }

    /**
     * Horizontal angular error in degrees.  Positive = target is to the RIGHT
     * of the camera crosshair; the turret should rotate RIGHT (positive) to
     * center it.
     *
     * <p>Because the limelight is mounted on the turret, this is the direct
     * turret correction angle — just set the turret's target to:
     * {@code turretAngle + getTX()}.
     *
     * @return Horizontal offset (degrees), or 0.0 if no target.
     */
    public double getTX() {
        return m_txDegrees;
    }

    /** @return Vertical offset from crosshair (degrees), or 0.0 if no target. */
    public double getTY() {
        return m_tyDegrees;
    }

    /** @return Target area as a percentage of the image (0–100). */
    public double getTargetArea() {
        return m_targetArea;
    }

    /** @return AprilTag ID of the best visible hub tag, or -1 if none. */
    public int getBestTagId() {
        return m_bestTagId;
    }

    /**
     * Straight-line camera-to-tag distance from the Limelight's internal 3D
     * pose solve (meters).  Most accurate when ambiguity is low.
     *
     * @return Distance in meters, or -1.0 if no target.
     */
    public double getDistToCamera() {
        return m_distToCameraMeters;
    }

    /**
     * Horizontal floor distance to the hub tag estimated from ty and fixed
     * camera geometry (meters).  Use as a cross-check against
     * {@link #getDistToCamera()}.  Requires accurate values for
     * {@link #CAMERA_HEIGHT_METERS}, {@link #CAMERA_PITCH_DEG}, and
     * {@link #HUB_TAG_HEIGHT_METERS}.
     *
     * @return Estimated horizontal distance in meters, or -1.0 if no target
     *         or the angle is too shallow to compute reliably.
     */
    public double getDistTyEstimate() {
        return m_distTyEstimateMeters;
    }

    // ─── Helpers ─────────────────────────────────────────────────────────────

    /** Returns true if the given AprilTag ID belongs to a Hub structure. */
    public static boolean isHubTag(int id) {
        for (int hubId : HUB_TAG_IDS) {
            if (hubId == id) return true;
        }
        return false;
    }

    private void publishToDashboard() {
        SmartDashboard.putBoolean("Vision/HasHubTarget",          m_hasTarget);
        SmartDashboard.putNumber("Vision/TX",                     m_txDegrees);
        SmartDashboard.putNumber("Vision/TY",                     m_tyDegrees);
        SmartDashboard.putNumber("Vision/Area",                   m_targetArea);
        SmartDashboard.putNumber("Vision/BestTagID",              m_bestTagId);
        SmartDashboard.putNumber("Vision/Dist_3DSolve_m",         m_distToCameraMeters);
        SmartDashboard.putNumber("Vision/Dist_TyEstimate_m",      m_distTyEstimateMeters);
    }
}
