package org.sert2521.bunnybots2026.subsystems

import com.ctre.phoenix6.hardware.CANcoder
import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import dev.doglog.DogLog
import edu.wpi.first.math.filter.Debouncer
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.units.Units
import edu.wpi.first.units.Units.Rotations
import com.revrobotics.AbsoluteEncoder
import com.revrobotics.encoder.SplineEncoder
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.sert2521.bunnybots2026.ArmConstants
import org.sert2521.bunnybots2026.ElectronicIDs
import org.sert2521.bunnybots2026.PIDFFConstants
import org.sert2521.bunnybots2026.TelemetryConstants
import org.sert2521.bunnybots2026.WristConstants
import yams.motorcontrollers.SmartMotorControllerConfig
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode
import yams.motorcontrollers.local.SparkWrapper
import yams.telemetry.MechanismTelemetry
import java.awt.PageAttributes.PrintQualityType.HIGH

object Arm : SubsystemBase() {

    private val motorArmBase = SparkMax(ElectronicIDs.ARM_MOTOR_BASE_ID, SparkLowLevel.MotorType.kBrushless)
    private val motorWrist = SparkMax(ElectronicIDs.ARM_MOTOR_WRIST_ID, SparkLowLevel.MotorType.kBrushless)
    private val absoluteEncoder = SplineEncoder(ElectronicIDs.WRIST_ABSOLUTE_ENCODER_ID)
    private val absolutePosition = { Rotations.of(absoluteEncoder.position) }

    private val motorBaseConfig =
        SmartMotorControllerConfig(this)
            .withClosedLoopController(PIDFFConstants.ARM_P, PIDFFConstants.ARM_I, PIDFFConstants.ARM_D)
            .withGearing(ArmConstants.armGearing)
            .withStatorCurrentLimit(Units.Amps.of(40.0))
            .withTelemetry("Arm Motor Base", TelemetryConstants.ArmTelemetry())
            .withMotorInverted(false)
            .withIdleMode(SmartMotorControllerConfig.MotorMode.BRAKE)

    private val motorWristConfig =
        SmartMotorControllerConfig(this)
            .withClosedLoopController(ArmConstants.WristP, ArmConstants.WristI, ArmConstants.WristD)
            .withGearing(WristConstants.wristGearing)
            .withStatorCurrentLimit(Units.Amps.of(40.0))
            .withTelemetry("Arm Motor Wrist", SmartMotorControllerConfig.TelemetryVerbosity.HIGH)
            .withMotorInverted(true)
            .withIdleMode(SmartMotorControllerConfig.MotorMode.BRAKE)
            .withControlMode(ControlMode.CLOSED_LOOP)



    private val armBaseSMC = SparkWrapper(
        motorArmBase, DCMotor.getNEO(1),
        motorBaseConfig
    )

    private val armWristSMC = SparkWrapper(
        motorWrist, DCMotor.getNEO(1),
        motorWristConfig
    )


    var setpointBase = ArmConstants.stowPositionBase
    var setpointWrist = ArmConstants.stowPositionWrist
    private var rezero = false

    private val currentDebouncer = Debouncer(0.5, Debouncer.DebounceType.kRising)

    private val telemetry = MechanismTelemetry()

    init {
        telemetry.setupTelemetry("Arm Base", armBaseSMC)

        telemetry.setupTelemetry("Arm Wrist", armWristSMC)
    }

    override fun periodic() {
        armWristSMC.setPosition(setpointWrist)
        armWristSMC.setEncoderPosition((absolutePosition() + ArmConstants.wristOffset))
        armWristSMC.updateTelemetry()
        armWristSMC.updateTelemetry()
        DogLog.log("Absolute Encoder", absolutePosition())
        DogLog.log(
            "Absolute Encoder with gearing",
            absolutePosition()
        )
        if (!rezero) {
            armBaseSMC.setPosition(setpointBase)
        }
    }

    fun stow() : Command {
        return runOnce {
            setpointWrist = ArmConstants.stowPositionWrist
            //setpointBase = ArmConstants.stowPositionBase
        }
    }

//deploy arm should run to start every match (or every tele-op)
    fun deployArm() : Command {
        return runOnce{
            //setpointBase = ArmConstants.deployPositionBase
        }
    }

    fun stowArm() : Command {
        return runOnce{
            setpointBase = ArmConstants.stowPositionBase
        }
    }

    fun grabUprightCone() : Command {
        return runOnce{
            rezero = false
            setpointWrist = ArmConstants.uprightPositionWrist
        }
    }

    fun grabTippedCone() : Command {
        return runOnce{
            rezero = false
            setpointWrist = ArmConstants.tippedPositionWrist
        }
    }

    fun releaseCone() : Command {
        return runOnce{
            rezero = false
            setpointWrist = ArmConstants.releasePositionWrist
            println("releasing")
        }
    }

    fun reZero(): Command {
        //return Commands.none()

        return runOnce {
            println("rezero")
            rezero = true
            armBaseSMC.dutyCycle = ArmConstants.REZERO_SPEED
            currentDebouncer.calculate(false)
        }.andThen(
            run{(println("reZero"))}
        ).until {
            currentDebouncer.calculate(
                armBaseSMC.statorCurrent > ArmConstants.reZeroThreshold
            )
        }.andThen(
            runOnce {
                armBaseSMC.setEncoderPosition(Rotations.zero())
                rezero = false
            }
        ).andThen(
            grabUprightCone()
        )
    }
}