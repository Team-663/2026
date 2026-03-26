// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.Shooter;

/**
 * Demo-mode replacement for {@link ShootBalls}.
 *
 * <p>Feeds balls into the shooter by running the agitator and kicker motors,
 * with an optional automatic timeout to prevent continuous shooting during
 * demonstrations.
 *
 * <ul>
 *   <li>If {@code timeoutSeconds > 0}, the command automatically ends after
 *       that many seconds of feeding (measured from the first moment the
 *       shooter is ready).</li>
 *   <li>If {@code timeoutSeconds == 0}, the command behaves identically to
 *       {@link ShootBalls} — it runs until interrupted (button released).</li>
 * </ul>
 *
 * <p>Like {@code ShootBalls}, motors are only driven when the flywheel is
 * above the minimum feed RPM <em>and</em> within tolerance of its setpoint.
 */
public class DemoShootBalls extends Command {

    private final Shooter m_shooter;
    private final double m_timeoutSeconds;

    private final Timer m_feedTimer = new Timer();
    private boolean m_feedingStarted = false;

    /**
     * @param shooter        the Shooter subsystem
     * @param timeoutSeconds max feed duration in seconds; 0 = no timeout (run until interrupted)
     */
    public DemoShootBalls(Shooter shooter, double timeoutSeconds) {
        m_shooter = shooter;
        m_timeoutSeconds = timeoutSeconds;
        // NOTE: Do NOT add Shooter as a requirement here. DemoSpinShooter (which
        // controls the flywheel) runs concurrently with this command. Adding the
        // same requirement would cancel DemoSpinShooter the moment this is scheduled.
    }

    @Override
    public void initialize() {
        m_feedTimer.reset();
        m_feedTimer.stop();
        m_feedingStarted = false;
        SmartDashboard.putBoolean("Shooter/Feeding", false);
    }

    @Override
    public void execute() {
        boolean readyToFeed = m_shooter.isShooterAtRPM() && m_shooter.isShooterAboveMinRPM();

        SmartDashboard.putBoolean("Shooter/Feeding", readyToFeed);

        if (readyToFeed) {
            // Start the timer on the first cycle we actually begin feeding.
            if (!m_feedingStarted) {
                m_feedTimer.reset();
                m_feedTimer.start();
                m_feedingStarted = true;
            }

            m_shooter.setKickerPctOutput(ShooterConstants.KICKER_FEED_SPEED);
            m_shooter.setAgitatorPctOutput(ShooterConstants.AGITATOR_FEED_SPEED);
        } else {
            m_shooter.setKickerPctOutput(0.0);
            m_shooter.setAgitatorPctOutput(0.0);
        }
    }

    @Override
    public void end(boolean interrupted) {
        m_shooter.setKickerPctOutput(0.0);
        m_shooter.setAgitatorPctOutput(0.0);
        m_feedTimer.stop();
        SmartDashboard.putBoolean("Shooter/Feeding", false);
    }

    @Override
    public boolean isFinished() {
        // If timeout is 0, never auto-finish (run until interrupted).
        if (m_timeoutSeconds <= 0.0) {
            return false;
        }
        // Otherwise, finish once we've been feeding for the specified duration.
        return m_feedingStarted && m_feedTimer.hasElapsed(m_timeoutSeconds);
    }
}
