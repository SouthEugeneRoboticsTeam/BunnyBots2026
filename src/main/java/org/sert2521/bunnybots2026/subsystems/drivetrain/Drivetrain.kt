package org.sert2521.bunnybots2026.subsystems.drivetrain

import com.ctre.phoenix6.hardware.CANcoder
import com.revrobotics.spark.*
import edu.wpi.first.math.controller.SimpleMotorFeedforward
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.math.geometry.*
import edu.wpi.first.math.kinematics.*
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.units.Units.*
import edu.wpi.first.units.measure.*
import yams.mechanisms.config.SwerveModuleConfig
import yams.mechanisms.swerve.SwerveModule
import yams.motorcontrollers.SmartMotorController
import yams.motorcontrollers.SmartMotorControllerConfig
import yams.motorcontrollers.local.SparkWrapper

object Drivetrain : SubsystemBase() {
    private fun createModule (
        driveMotor: SparkMax, angleMotor: SparkMax, absoluteEncoder: CANcoder,
        moduleName: String, location: Translation2d, rotationZero: Angle
    ): SwerveModule {
        val driveConfig = SmartMotorControllerConfig(this)
            .withIdleMode(SmartMotorControllerConfig.MotorMode.BRAKE)
            .withWheelRadius(SwerveConstants.wheelRadius)
            .withFeedforward(
                SimpleMotorFeedforward(
                    SwerveConstants.DRIVE_S,
                    SwerveConstants.DRIVE_V,
                    SwerveConstants.DRIVE_A
                ), SmartMotorController.ClosedLoopControllerSlot.SLOT_0
            )
            .withFeedforward(
                SimpleMotorFeedforward(
                    SwerveConstants.DRIVE_S,
                    SwerveConstants.DRIVE_V,
                    SwerveConstants.DRIVE_A
                ), SmartMotorController.ClosedLoopControllerSlot.SLOT_1
            )
            .withClosedLoopController(SwerveConstants.DRIVE_P, SwerveConstants.DRIVE_I, SwerveConstants.DRIVE_D, SmartMotorController.ClosedLoopControllerSlot.SLOT_0)
            .withClosedLoopController(0.0, 0.0, 0.0, SmartMotorController.ClosedLoopControllerSlot.SLOT_1)
            .withGearing(SwerveConstants.driveGearing)
            .withOpenLoopRampRate(Seconds.of(0.05))
            .withClosedLoopRampRate(Seconds.of(0.0))
            .withMotorInverted(true)
            .withStatorCurrentLimit(SwerveConstants.driveCurrentLimit)
            .withTelemetry("$moduleName Drive Motor", TelemetryConstants.drivetrainDriveTelemetry)

        val angleConfig = SmartMotorControllerConfig(this)
            .withIdleMode(SmartMotorControllerConfig.MotorMode.BRAKE)
            .withGearing(SwerveConstants.angleGearing)
            .withClosedLoopController(SwerveConstants.ANGLE_P, 0.0, SwerveConstants.ANGLE_D)
            .withMotorInverted(true)
            .withTelemetry("$moduleName Angle Motor", TelemetryConstants.drivetrainAngleTelemetry)

        val driveSMC = SparkWrapper(driveMotor, DCMotor.getNEO(1), driveConfig)
        val angleSMC = SparkWrapper(angleMotor, DCMotor.getNEO(1), angleConfig)

        val moduleConfig = SwerveModuleConfig(driveSMC, angleSMC)
            .withAbsoluteEncoderOffset(rotationZero)
            .withAbsoluteEncoder(
                absoluteEncoder.position.asSupplier()
            )
            .withTelemetry(moduleName, SmartMotorControllerConfig.TelemetryVerbosity.LOW)
            .withLocation(location)
            .withOptimization(true)
            .withCosineCompensation(false)

        return SwerveModule(moduleConfig)

    }
    private val modules = Array(4) { index ->
        createModule(
            SparkMax(SwerveConstants.driveIDs[index], SparkLowLevel.MotorType.kBrushless),
            SparkMax(SwerveConstants.angleIDs[index], SparkLowLevel.MotorType.kBrushless),
            CANcoder(SwerveConstants.encoderIDs[index]),
            SwerveConstants.moduleNames[index],
            SwerveConstants.moduleTranslations[index],
            SwerveConstants.moduleZeroRotations[index]
        )
    }
}