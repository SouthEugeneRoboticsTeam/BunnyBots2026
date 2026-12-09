package org.sert2521.bunnybots2026.subsystems

import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.units.Units
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.sert2521.bunnybots2026.ElectronicIDs
import org.sert2521.bunnybots2026.IntakeConstants
import org.sert2521.bunnybots2026.TelemetryConstants
import yams.motorcontrollers.SmartMotorControllerConfig
import yams.motorcontrollers.local.SparkWrapper
import yams.telemetry.MechanismTelemetry

object Intake : SubsystemBase() {
    private val motorIntake = SparkMax(ElectronicIDs.INTAKE_MOTOR_ID, SparkLowLevel.MotorType.kBrushless)
    private val motorIntakeConfig = {
        SmartMotorControllerConfig(this)
            .withGearing(IntakeConstants.intakeGearing)
            .withStatorCurrentLimit(Units.Amps.of(40.0))
            .withTelemetry("Intake Motor", TelemetryConstants.IntakeTelemetry)
            .withMotorInverted(false)
    }

    private val intakeSMC = SparkWrapper(
        motorIntake, DCMotor.getNEO(1),
        motorIntakeConfig as SmartMotorControllerConfig?
    )

    var setpointIntake = IntakeConstants.closedPosition
    private val telemetry = MechanismTelemetry()

    init {
        telemetry.setupTelemetry("Intake Motor", intakeSMC)
    }

    fun open() : Command {
        return runOnce {
            setpointIntake = IntakeConstants.openPosition
        }
    }

    fun close() : Command {
        return runOnce {
            setpointIntake = IntakeConstants.closedPosition
        }
    }
}