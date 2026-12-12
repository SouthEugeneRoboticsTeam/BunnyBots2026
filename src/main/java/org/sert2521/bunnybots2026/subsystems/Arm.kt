package org.sert2521.bunnybots2026.subsystems

import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.units.Units
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.sert2521.bunnybots2026.ArmConstants
import org.sert2521.bunnybots2026.ElectronicIDs
import org.sert2521.bunnybots2026.PIDFFConstants
import org.sert2521.bunnybots2026.TelemetryConstants
import yams.motorcontrollers.SmartMotorControllerConfig
import yams.motorcontrollers.local.SparkWrapper
import yams.telemetry.MechanismTelemetry

object Arm : SubsystemBase() {

    private val motorLeftBase = SparkMax(ElectronicIDs.ARM_MOTOR_LEFT_ID, SparkLowLevel.MotorType.kBrushless)
    private val motorRightBase = SparkMax(ElectronicIDs.ARM_MOTOR_RIGHT_ID, SparkLowLevel.MotorType.kBrushless)
    private val motorWrist = SparkMax(ElectronicIDs.ARM_MOTOR_WRIST_ID, SparkLowLevel.MotorType.kBrushless)

    private val motorLeftBaseConfig =
        SmartMotorControllerConfig(this)
            .withClosedLoopController(PIDFFConstants.ARM_P, PIDFFConstants.ARM_I, PIDFFConstants.ARM_D)
            .withGearing(ArmConstants.armGearing)
            .withStatorCurrentLimit(Units.Amps.of(40.0))
            .withTelemetry("Arm Motor Left", TelemetryConstants.ArmTelemetry)
            .withMotorInverted(false)


    private val motorRightBaseConfig = motorLeftBaseConfig
        .withTelemetry("Arm Motor Right", TelemetryConstants.ArmTelemetry)
        .withMotorInverted(true)

    private val motorWristConfig =
        SmartMotorControllerConfig(this)
            .withClosedLoopController(ArmConstants.WristP, ArmConstants.WristI, ArmConstants.WristD)
            .withGearing(ArmConstants.armGearing)
            .withStatorCurrentLimit(Units.Amps.of(40.0))
            .withTelemetry("Arm Motor Wrist", TelemetryConstants.ArmTelemetry)
            .withMotorInverted(false)


    private val armLeftSMC = SparkWrapper(
        motorLeftBase, DCMotor.getNEO(1),
        motorLeftBaseConfig
    )

    private val armRightSMC = SparkWrapper(
        motorRightBase, DCMotor.getNEO(1),
        motorRightBaseConfig
    )

    private val armWristSMC = SparkWrapper(
        motorWrist, DCMotor.getNEO(1),
        motorWristConfig
    )

    var setpointBase = ArmConstants.stowPositionBase
    var setpointWrist = ArmConstants.stowPositionWrist

    private val telemetry = MechanismTelemetry()

    init {
        telemetry.setupTelemetry("Arm Left Base", armLeftSMC)
        telemetry.setupTelemetry("Arm Right Base", armRightSMC)
        telemetry.setupTelemetry("Arm Wrist", armWristSMC)
    }

    override fun periodic() {
        armLeftSMC.setPosition(setpointBase)
        armRightSMC.setPosition(setpointBase)
        armWristSMC.setPosition(setpointWrist)
        armLeftSMC.updateTelemetry()
        armRightSMC.updateTelemetry()
        armWristSMC.updateTelemetry()
    }

    fun stow() : Command {
        return runOnce {
            setpointWrist = ArmConstants.stowPositionWrist
            setpointBase = ArmConstants.stowPositionBase
        }
    }

//deploy arm should run to start every match (or every tele-op)
    fun deployArm() : Command {
        return runOnce{
            setpointBase = ArmConstants.deployPositionBase
        }
    }

    fun stowArm() : Command {
        return runOnce{
            setpointBase = ArmConstants.stowPositionBase
        }
    }

    fun grabUprightCone() : Command {
        return runOnce{
            setpointWrist = ArmConstants.uprightPositionWrist
        }
    }

    fun grabTippedCone() : Command {
        return runOnce{
            setpointWrist = ArmConstants.tippedPositionWrist
        }
    }

    fun releaseCone() : Command {
        return runOnce{
            setpointWrist = ArmConstants.releasePositionWrist
        }
    }
}