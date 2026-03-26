// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter;

/**
 * Demo-mode replacement for {@link SpinShooter}.
 *
 * <p>Only spins the flywheel to a target RPM. The hood angle is left untouched
 * so the operator can position it independently with the stick / D-pad.
 *
 * <p>On end (or interrupt), only the flywheel is stopped — the hood stays
 * wherever it was.
 */
public class DemoSpinShooter extends Command {

    private final Shooter m_shooter;
    private final double m_targetRPM;

    /**
     * @param shooter   the Shooter subsystem
     * @param targetRPM desired flywheel speed in RPM
     */
    public DemoSpinShooter(Shooter shooter, double targetRPM) {
        m_shooter = shooter;
        m_targetRPM = targetRPM;
        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        m_shooter.shooterSetRPM(m_targetRPM);
    }

    @Override
    public void execute() {
        // Setpoint is held by the motor controller; nothing extra needed each loop.
    }

    @Override
    public void end(boolean interrupted) {
        m_shooter.shooterStop();
        // Hood is intentionally NOT touched — operator controls it manually.
    }

    @Override
    public boolean isFinished() {
        // Runs until interrupted (e.g. button released).
        return false;
    }
}
