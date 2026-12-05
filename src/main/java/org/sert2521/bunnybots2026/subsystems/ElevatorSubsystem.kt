package org.sert2521.bunnybots2026.subsystems

import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import edu.wpi.first.math.controller.SimpleMotorFeedforward
import edu.wpi.first.units.Units
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.sert2521.bunnybots2026.ElectronicIDs
import org.sert2521.bunnybots2026.ElevatorConstants
import org.sert2521.bunnybots2026.PIDFFConstants
import org.sert2521.bunnybots2026.TelemetryConstants
import yams.motorcontrollers.SmartMotorControllerConfig
import yams.telemetry.MechanismTelemetry

object ElevatorSubsystem : SubsystemBase() {

        private val motorLeft = SparkMax(ElectronicIDs.ELEVATOR_MOTOR_LEFT, SparkLowLevel.MotorType.kBrushless)
        private val motorRight = SparkMax(ElectronicIDs.ELEVATOR_MOTOR_RIGHT, SparkLowLevel.MotorType.kBrushless)
        private val motorLeftConfig = {
        SmartMotorControllerConfig(this)
            .withClosedLoopController(PIDFFConstants.ELEVATOR_P, PIDFFConstants.ELEVATOR_I, PIDFFConstants.ELEVATOR_D)
            .withFeedforward(
                SimpleMotorFeedforward(
                    PIDFFConstants.ELEVATOR_S,
                    PIDFFConstants.ELEVATOR_V,
                    PIDFFConstants.ELEVATOR_G
                )
            )
            .withGearing(ElevatorConstants.elevatorGearing)
            .withIdleMode(SmartMotorControllerConfig.MotorMode.COAST)
            .withStatorCurrentLimit(Units.Amps.of(40.0))
            .withTelemetry("Elevator Motor Left", TelemetryConstants.ElevatorTelemetry)
            .withMotorInverted(false)
    }

    private val motorRightConfig = motorLeftConfig()
        .withTelemetry("Elevator Motor Right", TelemetryConstants.ElevatorTelemetry)
        .withMotorInverted(false)

    var safeMode = true

    private var setpoint = ElevatorConstants.stowPosition

    private val telemetry = MechanismTelemetry()

        init {
        }


        fun setVoltage(voltage: Double) {
            motorLeft.setVoltage(voltage)
        }

        fun getTotalAmps(): Double {
            return motorLeft.outputCurrent + motorRight.outputCurrent
        }

        fun stopMotors() {
            motorLeft.stopMotor()
        }

        fun toggleSafeMode() {
            safeMode = !safeMode
        }
    }