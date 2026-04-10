package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;

public class Robot extends TimedRobot {

    private tankDrive drive = new tankDrive();
    private Indexer index = new Indexer();
    private HybridSystem hybrid = new HybridSystem();
    private Climbing climber = new Climbing(); 
    private Auto auto = new Auto(drive, hybrid,index);
    
    private StringPublisher statePublisher;

     private final SlewRateLimiter m_xspeedLimiter = new SlewRateLimiter(3);
    private final SlewRateLimiter m_yspeedLimiter = new SlewRateLimiter(3);
    private final SlewRateLimiter m_rotLimiter = new SlewRateLimiter(3);

   

    private enum RobotState {
        DEFAULT,
        COLLECTING,
        PREPARAR,
        SHOOTING,
        EXPELIR,
        CLIMBING,
        AIMING,
}

    RobotState robotState = RobotState.DEFAULT;

    private XboxController controller = new XboxController(0);

    boolean previousXButtonValue = false;
    boolean previousAButtonValue = false;
    boolean previousYButtonValue = false;
    boolean previousBButtonValue = false;
    boolean previousStartButtonValue = false;

    @Override
    public void robotInit() {
        var table = NetworkTableInstance.getDefault().getTable("Robot");
        statePublisher = table.getStringTopic("State").publish();



        robotState = RobotState.DEFAULT;
        statePublisher.set(robotState.name());
}

    // =========================
    // AUTÔNOMO
    // =========================

 @Override
public void autonomousPeriodic() {
    
      auto.autoPeriodic();
    
    }

    @Override
public void autonomousInit() {
    auto.autoInit();
}



    // =========================
    // TELEOP
    // =========================
    @Override
    public void teleopPeriodic() {

        boolean buttonX = controller.getXButton();
        boolean buttonY = controller.getYButton();
        boolean buttonB = controller.getBButton();
        boolean buttonA = controller.getAButton();

        boolean buttonStart = controller.getStartButton();
        boolean buttonRB = controller.getRightBumper();

        if (buttonStart && !previousStartButtonValue) {
            robotState = RobotState.CLIMBING;
    }

        if (buttonA && !previousAButtonValue) {
            robotState = RobotState.EXPELIR;
    }

        switch (robotState) {

            case DEFAULT:

                 hybrid.stop();
                 index.stop();

            if (buttonX && !previousXButtonValue) {
                robotState = RobotState.COLLECTING;
        }
            break;

            case COLLECTING:

                   hybrid.CollectBall();
                 index.IndexingBalls();

            if (buttonX && !previousXButtonValue) {
                robotState = RobotState.PREPARAR;
        }

            break;

            case PREPARAR:
                 hybrid.ShootingBall();
                index.stop();

            if (buttonX && !previousXButtonValue) {
                robotState = RobotState.SHOOTING;
        }
            break;

            case SHOOTING:
                 hybrid.ShootingBall();

            if (hybrid.isReady()) {
                index.GivingForShoot();
        } 
    
            else {
                index.stop();
        }
 
            if (buttonX && !previousXButtonValue) {
                robotState = RobotState.DEFAULT;
        }
            break;

            case CLIMBING:
                hybrid.stop(); 
                index.stop();    

            if (controller.getXButton()) {
                climber.climbUp();  
        } 
            else if (controller.getYButton()) {
                climber.climbDown();  
        } 
            else {
                climber.stop();      
        }

            if (buttonB && !previousBButtonValue) {
                climber.stop();  // segurança
                index.stop();    // segurança
                robotState = RobotState.DEFAULT;
        }
                break;

            case EXPELIR:
             index.GivingForShoot();
             hybrid.expel();

                if (buttonX && !previousXButtonValue) {
                    robotState = RobotState.DEFAULT;
        }
                break;
    }

        previousXButtonValue = buttonX;
        previousAButtonValue = buttonA;
        previousYButtonValue = buttonY;
        previousBButtonValue = buttonB;
        previousStartButtonValue = buttonStart;

        statePublisher.set(robotState.name());

        double forward = -controller.getLeftY();
        double turn = -controller.getRightX();
        drive.arcadeDrive(forward, turn);

        hybrid.periodic();

            if (controller.getRightBumperPressed()) {
                 drive.increaseGear();
    }

            if (controller.getLeftBumperPressed()) {
                drive.decreaseGear();
    }

  }

  /* 
  drive(true);
  // simple proportional turning control with Limelight.
  // "proportional control" is a control algorithm in which the output is proportional to the error.
  // in this case, we are going to return an angular velocity that is proportional to the 
  // "tx" value from the Limelight.
  double limelight_aim_proportional()
  {    
    // kP (constant of proportionality)
    // this is a hand-tuned number that determines the aggressiveness of our proportional control loop
    // if it is too high, the robot will oscillate.
    // if it is too low, the robot will never reach its target
    // if the robot never turns in the correct direction, kP should be inverted.
    double kP = .035;

    // tx ranges from (-hfov/2) to (hfov/2) in degrees. If your target is on the rightmost edge of 
    // your limelight 3 feed, tx should return roughly 31 degrees.
    double targetingAngularVelocity = LimelightHelpers.getTX("limelight") * kP;

    // convert to radians per second for our drive method
    targetingAngularVelocity *= tankDrive.kMaxAngularSpeed;

    //invert since tx is positive when the target is to the right of the crosshair
    targetingAngularVelocity *= -1.0;

    return targetingAngularVelocity;
  }

  // simple proportional ranging control with Limelight's "ty" value
  // this works best if your Limelight's mount height and target mount height are different.
  // if your limelight and target are mounted at the same or similar heights, use "ta" (area) for target ranging rather than "ty"
  double limelight_range_proportional()
  {    
    double kP = .1;
    double targetingForwardSpeed = LimelightHelpers.getTY("limelight") * kP;
    targetingForwardSpeed *= tankDrive.kMaxSpeed;
    targetingForwardSpeed *= -1.0;
    return targetingForwardSpeed;
  }

  private void drive(boolean fieldRelative) {
    // Get the x speed. We are inverting this because Xbox controllers return
    // negative values when we push forward.
    var xSpeed =
        -m_xspeedLimiter.calculate(MathUtil.applyDeadband(controller.getLeftY(), 0.02))
            * tankDrive.kMaxSpeed;

    // Get the y speed or sideways/strafe speed. We are inverting this because
    // we want a positive value when we pull to the left. Xbox controllers
    // return positive values when you pull to the right by default.
    var ySpeed =
        -m_yspeedLimiter.calculate(MathUtil.applyDeadband(controller.getLeftX(), 0.02))
            * tankDrive.kMaxSpeed;

    // Get the rate of angular rotation. We are inverting this because we want a
    // positive value when we pull to the left (remember, CCW is positive in
    // mathematics). Xbox controllers return positive values when you pull to
    // the right by default.
    var rot =
        -m_rotLimiter.calculate(MathUtil.applyDeadband(controller.getRightX(), 0.02))
            * tankDrive.kMaxAngularSpeed;

    // while the A-button is pressed, overwrite some of the driving values with the output of our limelight methods
    if(controller.getAButton())
    {
        final var rot_limelight = limelight_aim_proportional();
        rot = rot_limelight;

        final var forward_limelight = limelight_range_proportional();
        xSpeed = forward_limelight;

        //while using Limelight, turn off field-relative driving.
        fieldRelative = false;
    }
  
    drive.arcadeDrive(kDefaultPeriod, kDefaultPeriod);
}*/
}

  /* 
  drive(true);
  // simple proportional turning control with Limelight.
  // "proportional control" is a control algorithm in which the output is proportional to the error.
  // in this case, we are going to return an angular velocity that is proportional to the 
  // "tx" value from the Limelight.
  double limelight_aim_proportional()
  {    
    // kP (constant of proportionality)
    // this is a hand-tuned number that determines the aggressiveness of our proportional control loop
    // if it is too high, the robot will oscillate.
    // if it is too low, the robot will never reach its target
    // if the robot never turns in the correct direction, kP should be inverted.
    double kP = .035;

    // tx ranges from (-hfov/2) to (hfov/2) in degrees. If your target is on the rightmost edge of 
    // your limelight 3 feed, tx should return roughly 31 degrees.
    double targetingAngularVelocity = LimelightHelpers.getTX("limelight") * kP;

    // convert to radians per second for our drive method
    targetingAngularVelocity *= tankDrive.kMaxAngularSpeed;

    //invert since tx is positive when the target is to the right of the crosshair
    targetingAngularVelocity *= -1.0;

    return targetingAngularVelocity;
  }

  // simple proportional ranging control with Limelight's "ty" value
  // this works best if your Limelight's mount height and target mount height are different.
  // if your limelight and target are mounted at the same or similar heights, use "ta" (area) for target ranging rather than "ty"
  double limelight_range_proportional()
  {    
    double kP = .1;
    double targetingForwardSpeed = LimelightHelpers.getTY("limelight") * kP;
    targetingForwardSpeed *= tankDrive.kMaxSpeed;
    targetingForwardSpeed *= -1.0;
    return targetingForwardSpeed;
  }

  private void drive(boolean fieldRelative) {
    // Get the x speed. We are inverting this because Xbox controllers return
    // negative values when we push forward.
    var xSpeed =
        -m_xspeedLimiter.calculate(MathUtil.applyDeadband(controller.getLeftY(), 0.02))
            * tankDrive.kMaxSpeed;

    // Get the y speed or sideways/strafe speed. We are inverting this because
    // we want a positive value when we pull to the left. Xbox controllers
    // return positive values when you pull to the right by default.
    var ySpeed =
        -m_yspeedLimiter.calculate(MathUtil.applyDeadband(controller.getLeftX(), 0.02))
            * tankDrive.kMaxSpeed;

    // Get the rate of angular rotation. We are inverting this because we want a
    // positive value when we pull to the left (remember, CCW is positive in
    // mathematics). Xbox controllers return positive values when you pull to
    // the right by default.
    var rot =
        -m_rotLimiter.calculate(MathUtil.applyDeadband(controller.getRightX(), 0.02))
            * tankDrive.kMaxAngularSpeed;

    // while the A-button is pressed, overwrite some of the driving values with the output of our limelight methods
    if(controller.getAButton())
    {
        final var rot_limelight = limelight_aim_proportional();
        rot = rot_limelight;

        final var forward_limelight = limelight_range_proportional();
        xSpeed = forward_limelight;

        //while using Limelight, turn off field-relative driving.
        fieldRelative = false;
    }
  
    drive.arcadeDrive(kDefaultPeriod, kDefaultPeriod);
}*/
