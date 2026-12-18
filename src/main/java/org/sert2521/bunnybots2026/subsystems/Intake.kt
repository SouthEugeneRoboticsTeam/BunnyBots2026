package org.sert2521.bunnybots2026.subsystems

import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.units.Units
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.Commands.runOnce
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.sert2521.bunnybots2026.ElectronicIDs
import org.sert2521.bunnybots2026.IntakeConstants
import org.sert2521.bunnybots2026.TelemetryConstants
import org.sert2521.bunnybots2026.subsystems.Arm.runOnce
import org.sert2521.bunnybots2026.subsystems.Intake.setIntakeMotor
import yams.motorcontrollers.SmartMotorControllerConfig
import yams.motorcontrollers.local.SparkWrapper
import yams.telemetry.MechanismTelemetry

object Intake : SubsystemBase() {
    private val motorIntake = SparkMax(ElectronicIDs.INTAKE_MOTOR_ID, SparkLowLevel.MotorType.kBrushless)
    private val motorIntakeConfig =
        SmartMotorControllerConfig(this)
            .withClosedLoopController(IntakeConstants.IntakeP, IntakeConstants.IntakeI, IntakeConstants.IntakeD)
            .withGearing(IntakeConstants.intakeGearing)
            .withStatorCurrentLimit(Units.Amps.of(40.0))
            .withTelemetry("Intake Motor", TelemetryConstants.IntakeTelemetry)
            .withMotorInverted(false)
            .withIdleMode(SmartMotorControllerConfig.MotorMode.BRAKE)


    private val intakeSMC = SparkWrapper(
        motorIntake, DCMotor.getNEO(1),
        motorIntakeConfig
    )

    private val telemetry = MechanismTelemetry()


    init {
        telemetry.setupTelemetry("Intake Motor", intakeSMC)
        defaultCommand = default()
    }

    override fun periodic() {
        intakeSMC.updateTelemetry()
    }

    fun setIntakeMotor(dutyCycle: Double) {
        intakeSMC.dutyCycle = dutyCycle
    }

    fun outtake(): Command {
        return runOnce {
            setIntakeMotor(IntakeConstants.INTAKE_OUT)
        }.andThen(
            Commands.idle()
        )
    }

    fun intake(): Command {
        return runOnce {
            setIntakeMotor(IntakeConstants.INTAKE_IN)
        }.andThen(
            Commands.idle()
        )
        }
    }

    fun default(): Command {
        return runOnce {
            setIntakeMotor(IntakeConstants.INTAKE_DEFAULT)
        }.andThen(
            Commands.idle()
        )
    }