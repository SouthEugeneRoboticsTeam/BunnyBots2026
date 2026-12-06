package org.sert2521.bunnybots2026.subsystems

import com.revrobotics.PersistMode
import com.revrobotics.RelativeEncoder
import com.revrobotics.ResetMode
import com.revrobotics.encoder.DetachedEncoder
import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import com.revrobotics.spark.config.SparkBaseConfig
import com.revrobotics.spark.config.SparkMaxConfig
import edu.wpi.first.wpilibj.DutyCycleEncoder
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj2.command.InstantCommand
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.sert2521.bunnybots2026.ElectronicIDs
import kotlin.math.PI

object Arm : SubsystemBase() {
    private val motorOne = SparkMax(ElectronicIDs.ARM_ONE_ID,SparkLowLevel.MotorType.kBrushless)
    private val motorTwo = SparkMax(ElectronicIDs.ARM_TWO_ID, SparkLowLevel.MotorType.kBrushless)
    val encoder: RelativeEncoder = motorOne.encoder
    val maxOneEncoder = DetachedEncoder(DetachedEncoder.Model)
    val motorSpeed = 0.0
    var prevRot = 0.0
    var deltaTime = Timer.getFPGATimestamp()
    var vel = 0.0

    init{
        motorOne.smartCurrentLimit(30)
        motorTwo.SmartCurrentLimit(30)

        maxOneEncoder.distancePerRotation = PhysicalConstants.WRIST_ENCODER_MULTIPLY
        prevRot = getRadians()
        motorOne.SparkBaseConfig.idleMode = CANSparkBase.IdleMode.kBrake
        motorTwo.idleMode = CANSparkBase.IdleMode.kBrake

        motorTwo.inverted = true
        motorOne.configure(SparkBaseConfig, ResetMode, PersistMode) = false

        val holdCommand = InstantCommand({ SetArm(RuntimeConstants.wristSetPoint, false).schedule() })
        holdCommand.addRequirements(this)
        defaultCommand = holdCommand
    }

    override fun periodic(){
        //val time = Timer.getFPGATimestamp()
        //val = time
        //println(GetRadians())
    }

    fun rezeroEncoder(){
        maxOneEncoder.reset()
    }
    fun setSpeed(speed:Double){
        motorOne.set(speed)
        motorTwo.set(speed)
    }

    fun setVoltage(voltage:Double){
        motorOne.set(voltage)
        motorTwo.set(voltage)
    }

    fun getEncoder():Double{
        //println(absEncoder.get())
        return maxOneEncoder.get()
    }

    fun getRadians():Double{
        val ArmAngle = (maxOneEncoder.get()+PI/2).mod(2*PI) - PI/2 + PhysicalConstants.Arm_ENCODER
        //make an object called PhysicalConstants in constants.kt to fix this error
        return ArmAngle
    }

    fun getVelocity():Double{
        return getRadians()- prevRot
    }

    fun getAmps():Pair<Double, Double>{
        return Pair(motorOne.outputCurrent, motorTwo.outputCurrent)
    }

    fun stop(){
        motorOne.stopMotor()
        motorTwo.stopMotor()
    }

    fun setCurrentLimit(first:Int){
        var config = SparkMaxConfig()
        config.smartCurrentLimit(first)
//        config.inverted(false)
        motorOne.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
        motorTwo.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
    }
}
