package org.sert2521.bunnybots2026

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.RPM
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.GenericHID
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.Commands.runOnce
import edu.wpi.first.wpilibj2.command.button.CommandJoystick
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import org.sert2521.bunnybots2026.subsystems.Arm
import org.sert2521.bunnybots2026.subsystems.Arm.reZero
import org.sert2521.bunnybots2026.subsystems.ElevatorSubsystem
import org.sert2521.bunnybots2026.subsystems.Intake
import org.sert2521.bunnybots2026.subsystems.drivetrain.Drivetrain
//import org.sert2521.bunnybots2026.subsystems.drivetrain.Drivetrain
import java.util.function.Supplier
import kotlin.jvm.optionals.getOrElse

object Input {
    private val driverController = CommandXboxController(0)
    private val gunnerController = CommandJoystick(1)

    /* Driver */
    private val setArm = driverController.leftTrigger()

    private val scoringAlign = driverController.x()
    private val utilAlign = driverController.b()
    private val lineAssist = driverController.a()
    private val robotOriented = driverController.rightBumper()

    private val resetRotOffset = driverController.y()
    private val resetRotReal = driverController.povRight()
    private var rotationOffset = Rotation2d.kZero

    /* Gunner */
    private val rezero = gunnerController.button(4)
    private val levelOne = gunnerController.button(3)
    private val levelTwo = gunnerController.button(9)
    private val levelThree = gunnerController.button(10)

    private val intake = gunnerController.button(1)
    private val outtake = gunnerController.button(2)

    private val wristStow = gunnerController.button(8)
    private val wristUpright = gunnerController.button(5)
    private val wristTipped = gunnerController.button(6)
    private val wristRelease = gunnerController.button(7)


    init {
        //intake and release
        intake.whileTrue(Intake.intake())
        outtake.whileTrue(Intake.outtake())

         //Wrist presets
        wristUpright.onTrue(Arm.grabUprightCone())
        wristTipped.onTrue(Arm.grabTippedCone())
        wristRelease.onTrue(Commands.runOnce({println("pressed")}))
        wristStow.onTrue(Arm.stow())

        // Elevator Presets
        levelOne.onTrue(ElevatorSubsystem.levelOne())
        levelTwo.onTrue(ElevatorSubsystem.levelTwo())
        levelThree.onTrue(ElevatorSubsystem.levelThree())

        // Arm
        rezero.whileTrue(Arm.reZero())
        setArm.onTrue(
            if(Arm.setpointBase == ArmConstants.stowPositionBase){
                Arm.deployArm()
            }else{
                Arm.stowArm()
            }
        )

//         //Driver Assists
//        scoringAlign.whileTrue(JoystickDriveRotationAlign(::getFieldOriented, ZoneUtil::getScoringRotationTarget))
//        utilAlign.whileTrue(JoystickDriveRotationAlign(::getFieldOriented, ZoneUtil::getUtilRotationTarget))
//        lineAssist.whileTrue(JoystickDriveLineAssist({ ZoneUtil.getDriverAssistLine().`in`(Meters) }, ZoneUtil::getDriverAssistRotation))

        // Rotation Estimation
//        resetRotReal.onTrue(runOnce({
//            if (DriverStation.getAlliance().getOrElse { DriverStation.Alliance.Blue } == DriverStation.Alliance.Red) {
//                rotationOffset = Rotation2d.k180deg
//                Drivetrain.setRotation(Rotation2d.k180deg)
//            } else {
//                rotationOffset = Rotation2d.kZero
//                Drivetrain.setRotation(Rotation2d.kZero)
//            }
//        }))

        resetRotOffset.onTrue(runOnce({
            rotationOffset = Drivetrain.getPose().rotation
        }))
    }

    fun getLeftX(): Double {
        return -driverController.leftX
    }

    fun getLeftY(): Double {
        return -driverController.leftY
    }

    fun getRightRot(): Double {
        return -driverController.rightX
    }

    fun getRotOffset(): Rotation2d {
        return rotationOffset
    }

    fun setRumble(driver: Double) {
        driverController.setRumble(GenericHID.RumbleType.kBothRumble, driver)
    }

    fun rumbleBlip(strength: Supplier<Double>): Command {
        return runOnce({ setRumble(strength.get()) })
            .andThen(Commands.waitSeconds(strength.get()))
            .andThen(runOnce({ setRumble(strength.get()) }))
    }

    fun getGunnerSlider(): Double {
        return (-gunnerController.getRawAxis(3) + 1.0) / 2.0
    }

    fun getFieldOriented(): Boolean {
        return !robotOriented.asBoolean
    }

    //We will want this set, but will need to come up with the situations in which the drivetrain is slowed
    fun maxSpeed(): Double {
        return 1.0
//        return if (outtake.asBoolean && !passing) {
//            0.1
//        } else {
//            1.0
//        }
    }
}