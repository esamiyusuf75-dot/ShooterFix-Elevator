package frc.robot;

import edu.wpi.first.math.util.Units;

public final class Constants {
  
  public static class driverConstants {
    public static final int kleftMotorCanId = 0;
    public static final int krightMotorCanId = 1;
    
    public static final int kcontrollerCanId = 2;

    public static final int kgyroCanId = 3;

    public static final double kgearRatio = 10.71;
    public static final double kWheelDiameterMeters = Units.inchesToMeters(6.0);
  }

  public static class ArmConstants{
    public static final int karmMotorCanId = 4;

    public static final double kminAngleDeg = 0.0;
    public static final double kmaxAngleDeg = 90.0;

    public static final double kS = 0.15;
    public static final double kG = 0.45; 
    public static final double kV = 6.5; 
    public static final double kA = 0.05;
  }
  
  public static class shooterConstants{
    public static final int kshooterMotorCanId = 5;

    public static final double kS = 0.15;
    public static final double kG = 0.45; 
    public static final double kV = 6.5; 
    public static final double kA = 0.05;
  }

  public static class elevatorConstants{
    public static final int kelevatorCanId = 6;

    public static final double kS = 0.15;
    public static final double kG = 0.45; 
    public static final double kV = 6.5; 
    public static final double kA = 0.05;

    public static final double kbottomHeight=Units.inchesToMeters(0.0);
    public static final double kmiddleHeight=Units.inchesToMeters(24.0);
    public static final double ktopHeight=Units.inchesToMeters(48.0);

  }
}
