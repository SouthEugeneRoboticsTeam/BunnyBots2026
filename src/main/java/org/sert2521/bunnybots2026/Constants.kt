package org.sert2521.bunnybots2026

import edu.wpi.first.math.trajectory.TrapezoidProfile
import edu.wpi.first.units.Units.Degrees
import edu.wpi.first.units.Units.Rotations
import org.opencv.video.TrackerDaSiamRPN_Params
import org.sert2521.bunnybots2026.subsystems.drivetrain.Drivetrain
import yams.gearing.GearBox
import yams.gearing.MechanismGearing
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity
import yams.telemetry.SmartMotorControllerTelemetryConfig

/*
 * The Constants file provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants. This file should not be used for any other purpose.
 * All String, Boolean, and numeric (Int, Long, Float, Double) constants should use
 * `const` definitions. Other constant types should use `val` definitions.
 */
object OperatorConstants {
    const val DRIVER_CONTROLLER_PORT = 0
}

object TelemetryConstants {
    private val regularTelemetry = SmartMotorControllerTelemetryConfig()
        .withNetworkTables(true)
        .withTemperature()
        .withMechanismPosition()
        .withMechanismVelocity()
        .withStatorCurrent()
        .withOutputVoltage()
        .withSetpointPosition()
        .withSetpointVelocity()

    private val noTelemetry = SmartMotorControllerTelemetryConfig()
        .withNetworkTables(false)

    val ElevatorTelemetry = regularTelemetry
    val ArmTelemetry = regularTelemetry
    val IntakeTelemetry = regularTelemetry
    val DrivetrainDriveTelemetry = regularTelemetry
    val DrivetrainAngleTelemetry = regularTelemetry

}

object ElectronicIDs {
    const val ELEVATOR_MOTOR_LEFT = 1
    const val ELEVATOR_MOTOR_RIGHT = 2
    const val ARM_ONE_ID = 17
    const val ARM_TWO_ID = 4
    const val ARM_MOTOR_LEFT_ID = 3
    const val ARM_MOTOR_RIGHT_ID = 7
    const val ARM_MOTOR_WRIST_ID = 8
    const val INTAKE_MOTOR_ID = 5

    const val TOF_SENSOR = 18
    //change Tof_Sensor value?
}

object PIDFFConstants {
    const val ELEVATOR_P = 1.0
    const val ELEVATOR_I = 1.0
    const val ELEVATOR_D = 1.0
    const val ELEVATOR_S = 1.0
    const val ELEVATOR_V = 1.0
    const val ELEVATOR_G = 1.0
    val ELEVATOR_TRAPEZOIDAL_CONSTRAINTS = TrapezoidProfile.Constraints(0.0,0.0)
    const val ARM_P = 1.0
    const val ARM_I = 1.0
    const val ARM_D = 1.0
}

object ElevatorConstants {
    val elevatorGearing = MechanismGearing(
        GearBox.fromReductionStages(
            20.0,
            22.0 / 22.0
        ))

    const val stowPosition = 0.0
    const val levelOneElevator = 0.0
    const val levelTwoElevator = 0.0
    const val levelThreeElevator = 0.0
}

object ArmConstants {
    val armGearing = MechanismGearing(
        GearBox.fromReductionStages(
            20.0,
            12.0 / 60.0 // maybe swap if arm broken
        ))

    val stowPositionWrist = Rotations.of(0.0) - Degrees.of(0.0)
    val uprightPositionWrist = Rotations.of(0.0) - Degrees.of(0.0)
    val tippedPositionWrist = Rotations.of(0.0) - Degrees.of(0.0)
    val releasePositionWrist = Rotations.of(0.0) - Degrees.of(0.0)

    val stowPositionBase = Rotations.of(0.0) - Degrees.of(0.0)
    val deployPositionBase = Rotations.of(0.0) - Degrees.of(0.0)
}

object IntakeConstants {
    val intakeGearing = MechanismGearing(
        GearBox.fromReductionStages(
            1.0,
            24.0 / 75.0
        ))

    val closedPosition = Rotations.of(0.0) - Degrees.of(0.0)
    val openPosition = Rotations.of(0.0) - Degrees.of(0.0)
}
