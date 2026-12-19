package org.sert2521.bunnybots2026

import edu.wpi.first.math.trajectory.TrapezoidProfile
import edu.wpi.first.units.Units.Amps
import edu.wpi.first.units.Units.Degrees
import edu.wpi.first.units.Units.Rotations
import org.opencv.video.TrackerDaSiamRPN_Params
import org.sert2521.bunnybots2026.TelemetryConstants.regularTelemetry
//import org.sert2521.bunnybots2026.subsystems.drivetrain.Drivetrain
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
    private val regularTelemetry = { SmartMotorControllerTelemetryConfig()
        .withNetworkTables(true)
        .withTemperature()
        .withMechanismPosition()
        .withMechanismVelocity()
        .withStatorCurrent()
        .withOutputVoltage()
        .withSetpointPosition()
        .withSetpointVelocity()
    }

    private val noTelemetry = SmartMotorControllerTelemetryConfig()
        .withNetworkTables(false)

    val ElevatorTelemetry = regularTelemetry()
    val ArmTelemetry = regularTelemetry
    val IntakeTelemetry = regularTelemetry()
    val DrivetrainDriveTelemetry = regularTelemetry
    val DrivetrainAngleTelemetry = regularTelemetry

}

object ElectronicIDs {
    //MUST BE CHANGED
    const val ELEVATOR_MOTOR_LEFT = 21
    const val ELEVATOR_MOTOR_RIGHT = 22
    const val ARM_MOTOR_BASE_ID = 23
    const val ARM_MOTOR_WRIST_ID = 31
    const val WRIST_ABSOLUTE_ENCODER_ID = 32
    const val INTAKE_MOTOR_ID = 33

    const val TOF_SENSOR = 18
    //change Tof_Sensor value?
}

object PIDFFConstants {
    const val ELEVATOR_P = 0.0
    const val ELEVATOR_I = 0.0
    const val ELEVATOR_D = 0.0
    const val ELEVATOR_S = 0.0
    const val ELEVATOR_V = 0.0
    const val ELEVATOR_G = 0.0
    val ELEVATOR_TRAPEZOIDAL_CONSTRAINTS = TrapezoidProfile.Constraints(0.0,0.0)
    const val ARM_P = 0.0
    const val ARM_I = 0.0
    const val ARM_D = 0.0
}

object ElevatorConstants {
    val elevatorGearing = MechanismGearing(
        GearBox.fromReductionStages(
            20.0
        ))

    const val stowPosition = 0.0
    const val levelOneElevator = 0.0
    const val levelTwoElevator = 0.0
    const val levelThreeElevator = 0.0
}

object WristConstants {
    val wristGearing = MechanismGearing(
        GearBox.fromReductionStages(
            20.0,
            75.0 / 24.0
        )
    )
}
object ArmConstants {
    val armGearing = MechanismGearing(
        GearBox.fromReductionStages(
            125.0// maybe swap if arm broken
        ))

    val stowPositionWrist = Rotations.of(0.0) - Degrees.of(0.0)
    val uprightPositionWrist = Rotations.of(0.111826) - Degrees.of(0.0)
    val tippedPositionWrist = Rotations.of(-0.249155) - Degrees.of(0.0)
    val releasePositionWrist = Rotations.of(-0.207041) - Degrees.of(0.0)


    val stowPositionBase = Rotations.of(8.30945) - Degrees.of(0.0)//-8.785633 hard-stop
    val deployPositionBase = Rotations.of(8.303498) - Degrees.of(0.0)

    const val WristP = 4.0
    const val WristI = 0.0
    const val WristD = 0.0

    const val WRIST_ABSOLUTE_ENCODER_GEARING = 1.0

    val wristOffset = Rotations.of(0.010)
    const val REZERO_SPEED = -0.4
    val reZeroThreshold = Amps.of(20.0)
}

object IntakeConstants {
    val intakeGearing = MechanismGearing(
        GearBox.fromReductionStages(
            1.0,
            24.0 / 75.0
        ))

    const val INTAKE_IN = 0.2
    const val INTAKE_OUT = -0.2
    const val INTAKE_DEFAULT = 0.0

    const val IntakeP = 0.0
    const val IntakeI = 0.0
    const val IntakeD = 0.0
}
