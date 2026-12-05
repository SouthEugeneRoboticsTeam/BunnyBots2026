package org.sert2521.bunnybots2026.commands

import edu.wpi.first.math.controller.ElevatorFeedforward
import edu.wpi.first.math.controller.ProfiledPIDController
import edu.wpi.first.wpilibj2.command.Command
import org.sert2521.bunnybots2026.PIDFFConstants
import org.sert2521.bunnybots2026.subsystems.ElevatorSubsystem

class SetElevator : Command() {
    private val profilePID = ProfiledPIDController(
        PIDFFConstants.ELEVATOR_P,
        PIDFFConstants.ELEVATOR_I,
        PIDFFConstants.ELEVATOR_D,
        PIDFFConstants.ELEVATOR_TRAPEZOIDAL_CONSTRAINTS
    )
    private val feedForward = ElevatorFeedforward(
        PIDFFConstants.ELEVATOR_S,
        PIDFFConstants.ELEVATOR_G,
        PIDFFConstants.ELEVATOR_V,
    )

    init {
        addRequirements(ElevatorSubsystem)
        profilePID.setTolerance(0.05)
        profilePID.setTolerance(0.05)
    }

    override fun initialize() {
        profilePID.reset(ElevatorSubsystem.getDistance())
        profilePID.setGoal(setPoint)
    }

    override fun execute() {
        val pidOutput = profilePID.calculate(ElevatorSubsystem.getDistance())
        val ffOutput = feedForward.calculate(profilePID.setpoint.velocity)
        ElevatorSubsystem.setVoltage(pidOutput + ffOutput)
    }

    override fun isFinished(): Boolean {
        return profilePID.atGoal()
    }

    override fun end(interrupted: Boolean) {
        ElevatorSubsystem.stopMotors()
    }
}