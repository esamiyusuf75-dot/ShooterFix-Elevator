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

import frc.robot.Constants.elevatorConstants;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class ElevatorSubsystem extends SubsystemBase{
    private final SparkMax elevatorMotor = new SparkMax(elevatorConstants.kelevatorCanId, MotorType.kBrushless);
    private final RelativeEncoder elevatorEncoder = elevatorMotor.getEncoder();

    private final SparkClosedLoopController elevatorPID = elevatorMotor.getClosedLoopController();

    private static final double spoolDiameterMeters = Units.inchesToMeters(1.75);
    private static final double spoolCircumference = Math.PI * spoolDiameterMeters;
    private static final double stageMultiplier = 2.0;
    private static final double gearRatio = 12.0;
    private static final double metersPerMotorRotation = (spoolCircumference / gearRatio)*stageMultiplier;

    private int state = 0;

    public ElevatorSubsystem(){
        
        SparkMaxConfig elevatorConfig = new SparkMaxConfig();
        
        elevatorConfig.closedLoop.
        p(0).
        i(0).
        d(0).
        outputRange(-1, 1);

        elevatorConfig.closedLoop.feedForward.
        kG(elevatorConstants.kG).
        kV(elevatorConstants.kV).
        kA(elevatorConstants.kA).
        kS(elevatorConstants.kS);

        elevatorConfig.softLimit.
        forwardSoftLimit(elevatorConstants.ktopHeight).
        reverseSoftLimit(elevatorConstants.kbottomHeight).
        forwardSoftLimitEnabled(true).
        reverseSoftLimitEnabled(true);

        elevatorConfig.encoder.
        positionConversionFactor(metersPerMotorRotation).
        velocityConversionFactor(metersPerMotorRotation/60);

        elevatorConfig.inverted(true);
        elevatorConfig.idleMode(IdleMode.kBrake);

        elevatorMotor.configure(elevatorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public double getHeight(){
        return elevatorEncoder.getPosition();
    }

    public double getVelocity(){
        return elevatorEncoder.getVelocity();
    }

    public int getState(){
        double currentPosition = getHeight();
        if(currentPosition<elevatorConstants.kmiddleHeight){
            state = 0;
        }else if(currentPosition>elevatorConstants.kmiddleHeight&&currentPosition<elevatorConstants.ktopHeight){
            state = 1;
        }else{
            state = 2;
        }
        return state;
    }

    public void goToBottom(){
        elevatorPID.setSetpoint(elevatorConstants.kbottomHeight,ControlType.kPosition);
        state = 0;
    }
    

    public void goToTopOrdinary(){
        switch (state) {
            case 0 :
            elevatorPID.setSetpoint(elevatorConstants.kmiddleHeight, ControlType.kPosition);
            state++;
            break;

            case 1 :
            elevatorPID.setSetpoint(elevatorConstants.ktopHeight, ControlType.kPosition);
            state++;
            break;
            
            default:elevatorPID.setSetpoint(elevatorConstants.kbottomHeight, ControlType.kPosition);
            state=0;
            break;
        }
    }
    
    public void goToBottomOrdinary(){
        switch (state) {
            case 2 :
            elevatorPID.setSetpoint(elevatorConstants.kmiddleHeight, ControlType.kPosition);
            state--;
            break;

            case 1 :
            elevatorPID.setSetpoint(elevatorConstants.kbottomHeight,ControlType.kPosition);
            state--;
            break;
            
            default:elevatorPID.setSetpoint(elevatorConstants.kbottomHeight,ControlType.kPosition);
            state=0;
            break;
        }
    } 

    public void stop(){
        elevatorMotor.stopMotor();
    }
    
    public boolean isRunning(){
        return Math.abs(getVelocity())>0.5;
    }

    @Override
    public void periodic(){

        SmartDashboard.putNumber("elevator/height:", getHeight());   
        SmartDashboard.putNumber("elevator/velocity", getVelocity());
        SmartDashboard.putNumber("elevator/state:", getState());

        SmartDashboard.putBoolean("elevator/isRunning", isRunning());
    }
}
