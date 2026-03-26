// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;

/**
 * Autonomously runs the intake rollers at a fixed speed for a fixed duration.
 *
 * <p>Drives the roller motor at {@code speedPct} (range -1.0 to 1.0) for
 * {@code durationSeconds}, then stops it. Intended for use as a PathPlanner
 * NamedCommand to collect balls during an autonomous routine.
 *
 * <p>Usage example:
 * <pre>
 *   AutoRunIntake.create(m_intake, 0.8, 2.0)  // 80% for 2 seconds
 * </pre>
 */
public class AutoRunIntake {

    /**
     * Builds the timed intake roller command.
     *
     * @param intake          the Intake subsystem
     * @param speedPct        roller motor output (-1.0 to 1.0; positive = intake in)
     * @param durationSeconds how long to run the rollers
     * @return a command that runs the intake rollers at the given speed and stops
     *         after the given number of seconds
     */
    public static Command create(Intake intake, double speedPct, double durationSeconds) {
        return intake.setRollerPctOutputCmd(() -> speedPct)
                .withTimeout(durationSeconds)
                .andThen(intake.rollerOffCmd())
                .withName("AutoRunIntake");
    }
}
