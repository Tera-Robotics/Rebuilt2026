package frc.robot;


import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;


public class Indexer {


    private SparkMax IndexerMotor = new SparkMax(1, MotorType.kBrushless);

    private SparkMaxConfig indexerMotorConfig = new SparkMaxConfig();



    @SuppressWarnings("removal")
    public Indexer() {

        IndexerMotor.configure(indexerMotorConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    public void IndexingBalls(){
        IndexerMotor.set(-0.9);
    }

        public void GivingForShoot(){
        IndexerMotor.set(0.9);
    }

    public void stop(){
        IndexerMotor.set(0);
        
    }

    public void expelBall() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'expelBall'");
    }

}