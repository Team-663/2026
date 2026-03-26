// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.VisionHelper;

/**
 * LockOnHub continuously drives the turret to center on the nearest visible
 * Reef (hub) AprilTag using the limelight mounted on the turret.
 *
 * <h2>How it works</h2>
 * <ol>
 *   <li>Each execute cycle, {@link VisionHelper#update()} polls the Limelight
 *       for fresh fiducial data filtered to reef-only tags.</li>
 *   <li>If a reef tag is visible, the command adds {@code tx} (horizontal offset
 *       in degrees) to the current turret angle and sets that as the new PID
 *       target — i.e. it nudges the turret toward the tag.</li>
 *   <li>If no reef tag is visible the turret holds its last position.</li>
 *   <li>On end (button release or interruption), the turret holds whatever
 *       position it ended at.</li>
 * </ol>
 *
 * <h2>Usage</h2>
 * <pre>
 *   operatorXbox.leftStick()
 *       .whileTrue(new LockOnHub(m_shooter, m_vision))
 *       .onFalse(m_shooter.holdTurretPositionCmd());
 * </pre>
 */
public class LockOnHub extends Command {

    private final Shooter      m_shooter;
    private final VisionHelper m_vision;

    /**
     * Minimum tx (degrees) that is considered "aligned". When the horizontal
     * error is smaller than this the turret setpoint is not updated — avoids
     * constant small corrections once centered.
     */
    private static final double DEADBAND_DEG = 0.5;

    public LockOnHub(Shooter shooter, VisionHelper vision) {
        m_shooter = shooter;
        m_vision  = vision;
        // Requires shooter so no other command drives the turret concurrently.
        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        // Hold current position while we wait for the first valid target.
        m_shooter.holdTurretPosition();
        SmartDashboard.putString("LockOnHub/Status", "Searching...");
    }

    @Override
    public void execute() {
        m_vision.update();

        if (!m_vision.hasTarget()) {
            // No reef tag visible — hold the current turret position.
            SmartDashboard.putString("LockOnHub/Status", "No Target");
            return;
        }

        double tx = m_vision.getTX();

        if (Math.abs(tx) < DEADBAND_DEG) {
            // Already centered — nothing to do.
            SmartDashboard.putString("LockOnHub/Status", "Locked ✓ (tag " + m_vision.getBestTagId() + ")");
            return;
        }

        // Compute new turret target: current angle + angular error.
        // Because the camera sits on the turret, tx directly gives the
        // correction needed in output-shaft degrees.
        double currentAngle = m_shooter.getTurretAngle();
        double newTarget    = currentAngle + tx;

        // Clamp to turret soft limits before commanding.
        newTarget = Math.max(ShooterConstants.TURRET_SOFT_LIMIT_REVERSE,
                    Math.min(ShooterConstants.TURRET_SOFT_LIMIT_FORWARD, newTarget));

        m_shooter.setTurretAngle(newTarget);

        SmartDashboard.putString("LockOnHub/Status",
            String.format("Tracking tag %d  tx=%.1f°  target=%.1f°",
                m_vision.getBestTagId(), tx, newTarget));
    }

    @Override
    public void end(boolean interrupted) {
        // Snapshot the final angle and hold it with closed-loop PID.
        m_shooter.holdTurretPosition();
        SmartDashboard.putString("LockOnHub/Status",
            interrupted ? "Interrupted" : "Done");
    }

    /**
     * This command runs until cancelled (button released).
     * It never self-finishes.
     */
    @Override
    public boolean isFinished() {
        return false;
    }
}
