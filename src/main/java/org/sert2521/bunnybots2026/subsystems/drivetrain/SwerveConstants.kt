package org.sert2521.bunnybots2026.subsystems.drivetrain

import edu.wpi.first.math.VecBuilder
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.Units
import edu.wpi.first.units.Units.Rotations
import edu.wpi.first.units.Units.Seconds
import edu.wpi.first.units.measure.Distance
import yams.gearing.GearBox
import yams.gearing.MechanismGearing

object SwerveConstants {

    // Check SDS swerve for ratios
    val driveGearing = MechanismGearing(GearBox.fromReductionStages(6.75))
    val angleGearing = MechanismGearing(GearBox.fromReductionStages(150.0 / 7.0))

    val wheelRadius: Distance = Units.Inches.of(2.0)
    const val WHEEL_COF = 1.54

    val moduleNames = arrayOf("Front Left", "Front Right", "Back Left", "Back Right")
    // Module translations away from the origin of the robot/center of rotation (ask cad for numbers)
    val moduleTranslations = arrayOf(
        Translation2d(Units.Meters.of(0.276225), Units.Meters.of(0.276225)),
        Translation2d(Units.Meters.of(0.276225), -Units.Meters.of(0.276225)),
        Translation2d(-Units.Meters.of(0.276225), Units.Meters.of(0.276225)),
        Translation2d(-Units.Meters.of(0.276225), -Units.Meters.of(0.276225))
    )
    val moduleZeroRotations = arrayOf(
        Rotations.of(-0.635742), // 1.0 - 0.927734
        Rotations.of(-0.727295), //1.0 - 0.652832
        Rotations.of(0.905518),
        Rotations.of(-0.225098) // -0143066
    )
    val encoderIDs = arrayOf(1, 2, 3, 4)
    val driveIDs = arrayOf(5, 6, 7, 8)
    val angleIDs = arrayOf(9, 10, 11 ,12)

    const val DRIVE_P = 0.0
    const val DRIVE_I = 0.0
    const val DRIVE_D = 0.000
    const val DRIVE_S = 0.13
    const val DRIVE_A = 0.0
    const val DRIVE_V = 0.84630
    val driveCurrentLimit = Units.Amps.of(40.0)


    const val ANGLE_P = 8.0
    const val ANGLE_D = 0.0
    val angleCurrentLimit = Units.Amps.of(40.0)

    const val AUTO_TRANSLATION_P = 4.0
    const val AUTO_TRANSlATION_I = 0.0
    const val AUTO_TRANSLATION_D = 0.4

    const val AUTO_HEADING_P = 5.5
    const val AUTO_HEADING_I = 0.0
    const val AUTO_HEADING_D = 0.1

    const val VISION_HEADING_P = 10.0
    const val VISION_HEADING_D = 0.2

    const val DRIVER_ASSIST_P = 4.0
    const val DRIVER_ASSIST_D = 0.3

    val maxSpeed = Units.MetersPerSecond.of(4.571)
    val movingThreshold = Units.MetersPerSecond.of(0.2)

    const val SYS_ID_FF_RAMP_RATE = 1.0

    const val DRIVE_SPEED = 3.5
    const val ROT_SPEED = 5.5

    val timeToFullSpeed = Seconds.of(2.0)
    val timeToFullSpeedSingleDim = Seconds.of(2.0)
    val timeToZeroSpeedSingleDim = Seconds.of(1.0)
    val timeToZeroSpeed = Seconds.of(1.5)
}

object VisionConstants {
    val visionStdv = VecBuilder.fill(0.3, 0.3, Double.POSITIVE_INFINITY)
}