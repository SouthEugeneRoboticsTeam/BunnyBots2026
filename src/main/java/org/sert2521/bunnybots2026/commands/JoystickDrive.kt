package org.sert2521.bunnybots2026.commands

import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.Nat
import edu.wpi.first.math.Vector
import edu.wpi.first.math.filter.SlewRateLimiter
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.math.numbers.N2
import edu.wpi.first.units.Units.Seconds
import edu.wpi.first.wpilibj2.command.Command
import org.sert2521.bunnybots2026.Input
import org.sert2521.bunnybots2026.subsystems.drivetrain.Drivetrain
//import org.sert2521.bunnybots2026.subsystems.drivetrain.Drivetrain
import org.sert2521.bunnybots2026.subsystems.drivetrain.SwerveConstants
import java.util.function.BooleanSupplier
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sin

class JoystickDrive (val fieldOriented: BooleanSupplier) : Command() {
    companion object {
        val rateLimiter = SlewRateLimiter(1.0 / SwerveConstants.timeToFullSpeed.`in`(Seconds),
            -1.0 / SwerveConstants.timeToZeroSpeed.`in`(Seconds), 0.0)
        val rateLimiterX = SlewRateLimiter(1.0 / SwerveConstants.timeToFullSpeedSingleDim.`in`(Seconds),
            -1.0 / SwerveConstants.timeToZeroSpeedSingleDim.`in`(Seconds), 0.0)
        val rateLimiterY = SlewRateLimiter(1.0 / SwerveConstants.timeToFullSpeedSingleDim.`in`(Seconds),
            -1.0 / SwerveConstants.timeToZeroSpeedSingleDim.`in`(Seconds),0.0)
    }
    var prevVector = Vector(Nat.N2())
    var currVector = Vector(Nat.N2())

    private var targetChassisSpeeds = ChassisSpeeds()


    init {
        addRequirements(Drivetrain)
        rateLimiterX.reset(0.0)
        rateLimiterY.reset(0.0)
        prevVector = Vector(Nat.N2())
    }

    override fun initialize() {
    }

    override fun execute() {
        currVector[0, 0] = MathUtil.applyDeadband(Input.getLeftX(), 0.2)
        currVector[1, 0] = MathUtil.applyDeadband(Input.getLeftY(), 0.2)
        val resultVector = RateLimiter2d.rateLimit2d(currVector, prevVector, 1.0 / SwerveConstants.timeToFullSpeed.`in`(Seconds))
        prevVector = resultVector
//        val x = resultVector[0]
//        val y = resultVector[1]
        val x = rateLimiterX.calculate(MathUtil.applyDeadband(Input.getLeftX(), 0.2))
        val y = rateLimiterY.calculate(MathUtil.applyDeadband(Input.getLeftY(), 0.2))

        val theta = atan2(y, x)
        val mag = hypot(x, y)

        targetChassisSpeeds = ChassisSpeeds(
            sin(theta) * SwerveConstants.DRIVE_SPEED * mag,
            cos(theta) * SwerveConstants.DRIVE_SPEED * mag,
            Input.getRightRot().pow(3) * SwerveConstants.ROT_SPEED
        )

        Drivetrain.driveRobotRelative(
            if (fieldOriented.asBoolean) {
                ChassisSpeeds.fromFieldRelativeSpeeds(
                    targetChassisSpeeds,
                    Drivetrain.getPose().rotation.minus(Input.getRotOffset())
                )
            } else {
                targetChassisSpeeds
            }
        )
    }
 }