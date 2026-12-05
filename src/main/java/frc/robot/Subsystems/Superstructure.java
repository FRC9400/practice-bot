package frc.robot.Subsystems;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.commons.LaunchCalculator;
import frc.commons.LoggedTunableNumber;
import frc.robot.Subsystems.Elevator.*;
import frc.robot.Subsystems.Intake.*;
import frc.robot.Subsystems.Shooter.*;

public class Superstructure extends SubsystemBase {
    private final Elevator s_elevator;
    private final Intake s_intake;
    private final Shooter s_shooter;
    private final DoubleSupplier distanceSupplier;

    private SuperstructureStates systemState = SuperstructureStates.IDLE;
    private ScoringTarget currentTarget = ScoringTarget.High_Cube;
    private double stateStartTime = 0;
    private boolean isElevatorHomed = false;
    private boolean preSpinEnabled = false;
    private Double lookaheadDistanceOverride = null;

    private static final LoggedTunableNumber stowHeight     = new LoggedTunableNumber("Superstructure/Stow Height (cm)", 0.0);
    private static final LoggedTunableNumber intakeHeight   = new LoggedTunableNumber("Superstructure/Intake Height (cm)", 10.0);
    private static final LoggedTunableNumber intakeVoltage  = new LoggedTunableNumber("Superstructure/Intake Voltage", 7.0);
    private static final LoggedTunableNumber spitoutVoltage = new LoggedTunableNumber("Superstructure/Spitout Voltage", -7.0);
    private static final LoggedTunableNumber feedVoltage    = new LoggedTunableNumber("Superstructure/Feed Voltage", 5.0);
    private static final LoggedTunableNumber unjamVoltage   = new LoggedTunableNumber("Superstructure/Unjam Shooter Voltage", -4.0);
    private static final LoggedTunableNumber minVelocity    = new LoggedTunableNumber("Superstructure/Min Spinup Velocity", 12.7);
    private static final LoggedTunableNumber velocityOffset = new LoggedTunableNumber("Superstructure/Auto Velocity Offset", 0.0);
    private static final LoggedTunableNumber spinUpTimeout  = new LoggedTunableNumber("Superstructure/SpinUp Timeout", 0.5);
    private static final LoggedTunableNumber postShootDelay = new LoggedTunableNumber("Superstructure/Post-Shoot Delay", 0.5);

    public enum ScoringTarget {
        MID_CUBE("Mid Cube", 60.0, 12.0),
        MID_CONE("MID CONE", 86.0, 15.0),
        HIGH_CUBE("HIGH CUBE", 90.0, 18.0),
        HIGH_CONE("HIGH CONE", 117.0, 22.0);

        public final LoggedTunableNumber height;
        public final LoggedTunableNumber velocity;

        ScoringTarget(String name, double defaultHeight, double defaultVelocity) {
            this.height = new LoggedTunableNumber("Superstructure/" + name + "Height(cm)", defaultHeight);
            this.velocity = new LoggedTunableNumber("Superstructure/" + name + "Velocity", defaultVelocity);
        }
    }

    public Superstructure(ElevatorIO elevatorIO, IntakeIO intakeIO, ShooterIO shooterIO, DoubleSupplier distanceSupplier) {
        this.s_elevator = new Elevator(elevatorIO);
        this.s_intake = new Intake(intakeIO);
        this.s_shooter = new Shooter(shooterIO);
        this.distanceSupplier = distanceSupplier;
    }

    @Override
    public void periodic() {
        if (DriverStation.isDisabled()) setState(SuperstructureStates.IDLE);

        s_elevator.Loop();
        s_intake.Loop();
        s_shooter.Loop();

        double timeInState = Timer.getFPGATimestamp() - stateStartTime;
        Logger.recordOutput("Superstructure/State", systemState);
        Logger.recordOutput("Superstructure/Target", currentTarget);
        Logger.recordOutput("Superstructure/IsElevatorHomed", isElevatorHomed);

        switch (systemState) {
            case IDLE:
            setElevatorSafe(stowHeight.getAsDouble());
            s_intake.requestIdle();
            handleIdleShooter();
            break;

            case INTAKE:
            setElevatorSafe(intakeHeight.getAsDouble());
            s_intake.requestIntake(intakeVoltage.getAsDouble());
            handleIdleShooter();
            break;

            case SPITOUT:
            setElevatorSafe(stowHeight.getAsDouble());
            s_intake.requestIntake(spitoutVoltage.getAsDouble());
            handleIdleShooter();
            break;

            case UN_JAM:
            setElevatorSafe(stowHeight.getAsDouble());
            s_intake.requestLowered();
            s_shooter.requestVoltage(unjamVoltage.getAsDouble());
            break;

            case PREPARE_SCORE:
            runShotPhase(currentTarget.height.getAsDouble(), currentTarget.velocity.getAsDouble(), timeInState, false);
            break;

            case SCORE:
            runShotPhase(currentTarget.height.getAsDouble(), currentTarget.velocity.getAsDouble(), timeInState, true);
            break;

            case AUTO_SPIN_UP:
            runShotPhase(ScoringTarget.HIGH_CUBE.height.getAsDouble(), getDynamicVelocity(), timeInState, false);
            break;

            case AUTO_SHOOT:
            runShotPhase(ScoringTarget.HIGH_CUBE.height.getAsDouble(), getDynamicVelocity(), timeInState, true);
            break;
        }
    }

    private void runShotPhase(double height, double velocity, double timeInState, boolean isFeeding) {
        setElevatorSafe(height);
        s_shooter.requestMMVelocity(Velocity);

        if(!isFeeding) {
            s_intake.requestIdle();
            if((s_elevator.atSetpoint() && s_shooter.atSetpoint()) || timeInState > spinUpTimeout.getAsDouble()) {
                setState(systemState == SuperstructureStates.AUTO_SPIN_UP ? SuperstructureStates.AUTO_SHOOT : SuperstructureStates.SCORE);
            }
        } else {
            s_intake.requestIntake(feedVoltage.getAsDouble());
            if (timeInState > postShootDelay.getAsDouble()) {
                setState(SuperstructureStates.IDLE);
            }
        }
    }

    private double getDynamicVelocity() {
        double dist = lookaheadDistanceOverride != null ? lookaheadDistanceOverride : distanceSupplier.getAsDouble();
        Logger.recordOutput("Superstructure/DistanceToTarget", dist);
        if (Double.isNaN(dist) || dist <= 0.0) return minVelocity.getAsDouble();
        return LaunchCalculator.getShooterVelocity(dist) - velocityOffset.getAsDouble();
    }

    private void setElevatorSafe(double heightCm) {
        s_elevator.requestHeight(isElevatorHomed ? heightCm : 0.0);
    }

    private void handleIdleShooter() {
        if (preSpinEnabled) s_shooter.requestMMVelocity(minVelocity.getAsDouble());
        else s_shooter.requestIdle();
    }

    private boolean isAutoShooting() {
        return systemState == SuperstructureStates.AUTO_SPIN_UP || systemState == SuperstructureStates.AUTO_SHOOT;
    }


    public void setState(SuperstructureStates next) {
        if (!isAutoShooting() && target != null) {
            currentTarget = target;
            setState(SuperstructureStates.PREPARE_SCORE);
        }
    }

    public void zeroElevatorPosition(){
        s_elevator.zeroElevator();
        isElevatorHomed = true;
    }

    public Command idleCommand()      {return runOnce(() -> setState(SuperstructureStates.IDLE));}
    public Command spitoutCommand()   {return runOnce(() -> setState(SuperstructureStates.SPITOUT));}
    public Command unjamCommand()     {return runOnce(() -> setState(SuperstructureStates.UN_JAM));}
    public Command intakeCommand()    {return runOnce(() -> { if (!isAutoShooting()) setState(SuperstructureStates.INTAKE); }); }
    public Command autoShootCommand() {return runOnce(() -> { if (!isAutoShooting()) setState(SuperstructureStates.AUTO_SPIN_UP); }); }
    public Command scoreCommand(ScoringTarget target)     {return runOnce(() -> requestScore(Target));}
    public Command zeroElevatorCommand() {return runOnce(this::zeroElevatorPosition);}

    public void setLookaheadDistance(double meters) { lookaheadDistanceOverride = meters; }
    public void clearLookaheadDistance() { lookaheadDistanceOverride = null; }
    public void setPreSpin(boolean enabled) { preSpinEnabled = enabled; }
    public void SuperstructureStates getState() { return systemState; }
}