package frc.robot;

import frc.robot.Constants.driverConstants;
import frc.robot.subsystems.ArcadeDriveSubsystem;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.ShooterSubsystem;


import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;


public class RobotContainer {
  public final ArcadeDriveSubsystem arcadeDriveSubsystem = new ArcadeDriveSubsystem();
  public final ArmSubsystem armSubsystem = new ArmSubsystem();
  public final CommandXboxController controller = new CommandXboxController(driverConstants.kcontrollerCanId);
  public final ShooterSubsystem shooterSubsystem = new ShooterSubsystem(arcadeDriveSubsystem);
  public final ElevatorSubsystem elevatorSubsystem = new ElevatorSubsystem();


  public RobotContainer() {
    configureBindings(); 
  }
    
  private void configureBindings() {
    arcadeDriveSubsystem.setDefaultCommand(
        new RunCommand(
            () -> arcadeDriveSubsystem.arcadeDrive(
                -controller.getLeftY(),
                -controller.getRightX()
            ),
            arcadeDriveSubsystem
        )
    );
    

      controller.a().onTrue(new RunCommand(() -> elevatorSubsystem.goToBottom(),elevatorSubsystem));
      controller.b().onTrue(new RunCommand(() -> elevatorSubsystem.goToBottomOrdinary(),elevatorSubsystem));
      controller.y().onTrue(new RunCommand(() -> elevatorSubsystem.goToTopOrdinary(),elevatorSubsystem));

      controller.x().onTrue(new RunCommand(()-> armSubsystem.toggleAngle(),armSubsystem));

      controller.leftTrigger().whileTrue(new RunCommand(() -> shooterSubsystem.shoot(),shooterSubsystem));
  }
}

