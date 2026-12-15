package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.shooterConstants;

public class ShooterSubsystem extends SubsystemBase {
    private final SparkMax shooterMotor = new SparkMax(shooterConstants.kshooterMotorCanId, MotorType.kBrushless);
    private final RelativeEncoder shooterEncoder = shooterMotor.getEncoder();
    private final InterpolatingDoubleTreeMap speedTable = new InterpolatingDoubleTreeMap();
    private double targetRPM = 0;
    private final ArcadeDriveSubsystem arcadeDriveSubsystem;
    private final Translation2d hubLocation = new Translation2d(4.51,4.11);
    
    private final SparkClosedLoopController shooterPID = shooterMotor.getClosedLoopController();

    public ShooterSubsystem(ArcadeDriveSubsystem arcadeDriveSubsystem){
        this.arcadeDriveSubsystem=arcadeDriveSubsystem;

        SparkMaxConfig shooterConfig = new SparkMaxConfig();

        shooterConfig.closedLoop.
        p(0).
        i(0).
        d(0).
        outputRange(-1, 1);

        shooterConfig.closedLoop.feedForward.
        kG(shooterConstants.kG).
        kV(shooterConstants.kV).
        kA(shooterConstants.kA).
        kS(shooterConstants.kS);

        shooterConfig.inverted(true);
        shooterConfig.idleMode(IdleMode.kCoast);
        shooterMotor.configure(shooterConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        speedTable.put(2.0, 0.45);
        speedTable.put(3.0, 0.55);
        speedTable.put(4.0, 0.65);
        speedTable.put(5.0, 0.75);
    }

    public double getDistanceToHub(){
        Pose2d currentPose = arcadeDriveSubsystem.getPose();
        return currentPose.getTranslation().getDistance(hubLocation);
    }
    
    public void shoot(){
        shooterPID.setSetpoint(targetRPM, ControlType.kVelocity);
        
    }
    public void stopShooter(){
        shooterMotor.stopMotor();
    }
        
    public Double getRPM(){
        return shooterEncoder.getVelocity();
    }

   
    @Override
    public void periodic(){
        SmartDashboard.putNumber("Shooter/currentspeed:",shooterMotor.get());
        SmartDashboard.putNumber("Shooter/RPM:", getRPM());
    }
}
    

