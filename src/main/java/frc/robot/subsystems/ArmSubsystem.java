package frc.robot.subsystems;


import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.driverConstants;

public class ArmSubsystem extends SubsystemBase{
    private static final double degPerRotation = 360.0/driverConstants.kgearRatio;

    private final SparkMax armMotor = new SparkMax(ArmConstants.karmMotorCanId,MotorType.kBrushless);
    private final RelativeEncoder armEncoder = armMotor.getEncoder();
    private final SparkClosedLoopController armPid = armMotor.getClosedLoopController();

    private double targetAngleDeg = ArmConstants.kminAngleDeg;   

    
    public ArmSubsystem(){
        SparkMaxConfig armConfig = new SparkMaxConfig();

        armConfig.closedLoop.
        p(0).
        i(0).
        d(0).
        outputRange(-1, 1);
        
        armConfig.closedLoop.feedForward.
        kG(ArmConstants.kG).
        kV(ArmConstants.kV).
        kA(ArmConstants.kA).
        kS(ArmConstants.kS);      
        
        armConfig.smartCurrentLimit(40);

        armConfig.encoder.positionConversionFactor(degPerRotation);
        armConfig.encoder.velocityConversionFactor(degPerRotation/60);
        
        armConfig.inverted(true);
        armConfig.idleMode(IdleMode.kBrake);
        

        armMotor.configure(armConfig,ResetMode.kResetSafeParameters,PersistMode.kPersistParameters);

        armEncoder.setPosition(ArmConstants.kminAngleDeg);
    }

    public double getCurrentPosition(){
        return armEncoder.getPosition();
    }


    public void resetToZero(){
        armEncoder.setPosition(0);
        targetAngleDeg = ArmConstants.kminAngleDeg;
    }

    public double gettargetAngleDeg(){
        return targetAngleDeg;
    }

    public void settargetAngleDeg(double angleDeg){
        targetAngleDeg = MathUtil.clamp(angleDeg, ArmConstants.kminAngleDeg, ArmConstants.kmaxAngleDeg);
        armPid.setSetpoint(targetAngleDeg, ControlType.kPosition);
    }

    public void toggleAngle(){
    if(getCurrentPosition()>=45){
        settargetAngleDeg(ArmConstants.kminAngleDeg);
    }else{
        settargetAngleDeg(ArmConstants.kmaxAngleDeg);
        }
    }

    @Override
    public void periodic(){
        SmartDashboard.putNumber("Arm/AngleDeg:", getCurrentPosition());
        SmartDashboard.putNumber("Arm/TargetAngleDeg:", targetAngleDeg);
    }
}

