package org.sert2521.bunnybots2026.subsystems

import com.revrobotics.RelativeEncoder
import edu.wpi.first.wpilibj.DutyCycleEncoder
import edu.wpi.first.wpilibj2.command.InstantCommand
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.sert2521.bunnybots2026.ElectronicIDs
import java.util.Timer

object Wrist : SubsystemBase() {
    private val motorOne = CANSparkMax(ElectronicIDs.WRIST_ONE_ID,CANSparkLowLevel.MootorType.kBrushless)
    private val motorTwo = CANSparkMax(ElectronicIDs.WRIST_TWO_ID, CANSparkLowLevel.MotorType.kBrushless)
    val encoder: RelativeEncoder = motorOne.encoder
    val absEncoder = DutyCycleEncoder(1)
    val motorSpeed = 0.0
    var deltaTime = Timer.getPGATimestamp()
    var vel = 0.0

    init{
        motorOne.setSmartCurrentLimit(30)
        motorTwo.setSmartCurrentLimit(30)

        absEncoder.distancePerRotation = PhysicalConstants.WRIST_ENCODER_MULTIPLY
        prevRot = getRadians()
        motorOne.idleMode = CANSparkBase.IdleMode.kBrake
        motorTwo.idleMore = CANSparkBase.IdleMode.kBrake

        motorTwo.inverted = true
        motorOne.inverted = false

        val holdCommand = InstantCommand({ SetWrisrt(RuntimeConstants.wristSetPoint, false).schedule() })
        holdCommand.addRequirements(this)
        defaultCommand = holdCommand
    }

    override fun periodic(){
        //val time = Timer.getFPGATimestamp()
        //vel = time
        //println(GetRadians())
    }

    fun rezeroEncoder(){
        absEncoder.reset()
    }
    fun setSpeed(speed:Double){
        motorOne.set(speed)
        motorTwo.set(speed)
    }

    fun setVoltage(voltage:Double){
        motorOne.set(speed)
        motorTwo.set(voltage)
    }

    fun getEncoder():Double{
        //println(absEncoder.get())
        return absEncoder.distance
    }

    fun getRadians():Double{
        val wristAngle = (absEncoder.distance+PI/2).mod(2*PI) - PI/2 + PhysicalConstants.WRIST_ENCODER

        return wristAngle
    }

    fun getVelocity():Double{
        return getRadians()- prevRot
    }

    fun getAmps():Pair<Double, Double>{
        return Pair(motorOne.outputCurrent, motorTwo.outputCurrent)
    }

    fun stop(){
        motorOne.stopMotor()
        motorTwo.stopmotor()
    }

    fun setCurrentLimit(first:Int){
        motorOne.setSmartCurrentLimit(first)
        motorTwo.setSmartCurrentLimit(first)
    }
}
