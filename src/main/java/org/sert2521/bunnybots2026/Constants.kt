package org.sert2521.bunnybots2026

import edu.wpi.first.math.trajectory.TrapezoidProfile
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
}

object ElectronicIDs {
    const val ELEVATOR_MOTOR_LEFT = 1
    const val ELEVATOR_MOTOR_RIGHT = 2
    const val ARM_ONE_ID = 17
    const val ARM_TWO_ID = 4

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
}

object ElevatorConstants {
    const val elevatorGearing = 0.0

    const val stowPosition = 0.0
}
