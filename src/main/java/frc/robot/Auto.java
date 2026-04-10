package frc.robot;

import edu.wpi.first.wpilibj.Timer;

public class Auto {

    private tankDrive drive;
    private HybridSystem hybrid;
    private Indexer indexer;

    private double startTime;
    private int step = 0;

    public Auto(tankDrive drive, HybridSystem hybrid, Indexer indexer) {
        this.drive = drive;
        this.hybrid = hybrid;
        this.indexer = indexer;
    }

    public void autoInit() {
        startTime = Timer.getFPGATimestamp();
        step = 0;
    }

    public void autoPeriodic() {

        double tempo = Timer.getFPGATimestamp() - startTime;

        if (step == 0) {

            if (tempo < 2.1) {
                drive.arcadeDrive(0.5, 0);
            } else {
                step++;
                startTime = Timer.getFPGATimestamp();
            }

        }

        else if (step == 1) {

           if (tempo < 5){
            drive.arcadeDrive(0, 0);

                          hybrid.ShootingBall();

            if (hybrid.isReady()) {
                indexer.GivingForShoot();
        } 
    
            else {
                indexer.stop();
        }
    }
           else {
            step++;
           }

        }
        else {
            drive.arcadeDrive(0, 0);
            hybrid.stop();
            indexer.stop();
        }

    }
}
