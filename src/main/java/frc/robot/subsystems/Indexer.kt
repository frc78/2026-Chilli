package frc.robot.subsystems

import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.controls.StaticBrake
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import edu.wpi.first.wpilibj.Timer
import frc.robot.OI
import frc.robot.generated.TunerConstants
import frc.robot.lib.volts
import frc.robot.subsystems.Indexer.Constants.FEEDER_GEAR_RATIO
import frc.robot.subsystems.Indexer.Constants.LIVE_FLOOR_FEED_VOLTAGE
import frc.robot.subsystems.Indexer.Constants.LIVE_FLOOR_GEAR_RATIO
import frc.robot.subsystems.Indexer.Constants.LIVE_FLOOR_OUTTAKE_VOLTAGE
import frc.robot.subsystems.Indexer.IndexerState.*
import frc.robot.subsystems.Shooter.ShooterState
import org.littletonrobotics.junction.Logger

object Indexer {

    private object Constants {
        const val FEEDER_GEAR_RATIO = 24.0 / 12.0

        const val LIVE_FLOOR_GEAR_RATIO = 36.0 / 12.0
        val LIVE_FLOOR_FEED_VOLTAGE = 10.volts
        val LIVE_FLOOR_OUTTAKE_VOLTAGE = (-10).volts
    }

    enum class IndexerState {
        Still,
        Indexing,
        WaitingToShoot,
        Outtaking,
        ShotTuning,
    }

    private val LiveFloorIndexRequest = VoltageOut(LIVE_FLOOR_FEED_VOLTAGE)
    private val LiveFloorOuttakeRequest = VoltageOut(LIVE_FLOOR_OUTTAKE_VOLTAGE)

    private val FeederForwardRequest = VoltageOut(10.volts)
    private val IdleRequest = StaticBrake()

    val indexingTimer = Timer()

    private val liveFloorMotor =
        TalonFX(30, TunerConstants.kCANBus).apply {
            val config =
                TalonFXConfiguration().apply {
                    MotorOutput.apply { Inverted = InvertedValue.Clockwise_Positive }
                    Feedback.apply { SensorToMechanismRatio = LIVE_FLOOR_GEAR_RATIO }
                }
            configurator.apply(config)
        }
    private val feederMotor =
        TalonFX(31, TunerConstants.kCANBus).apply {
            val config =
                TalonFXConfiguration().apply {
                    MotorOutput.apply { this.Inverted = InvertedValue.Clockwise_Positive }
                    Feedback.apply { SensorToMechanismRatio = FEEDER_GEAR_RATIO }
                }

            configurator.apply(config)
        }

    init {
        // Feeder follower
        TalonFX(32, TunerConstants.kCANBus).apply {
            configurator.apply(TalonFXConfiguration())
            setControl(Follower(feederMotor.deviceID, MotorAlignmentValue.Aligned))
        }
    }

    var currentState = Still

    fun stateActions() {
        Logger.recordOutput("indexer/state", currentState)
        when (currentState) {
            Still -> {
                liveFloorMotor.setControl(IdleRequest)
                feederMotor.setControl(IdleRequest)
            }

            Outtaking -> {
                liveFloorMotor.setControl(LiveFloorOuttakeRequest)
                feederMotor.setControl(IdleRequest)
            }

            Indexing -> {
                liveFloorMotor.setControl(LiveFloorIndexRequest)
                feederMotor.setControl(FeederForwardRequest)
            }

            WaitingToShoot -> {
                indexingTimer.reset()
                liveFloorMotor.setControl(IdleRequest)
                feederMotor.setControl(IdleRequest)
            }

            ShotTuning -> {
                if (OI.indexForShotTuning()) {
                    liveFloorMotor.setControl(LiveFloorIndexRequest)
                    feederMotor.setControl(FeederForwardRequest)
                } else {
                    liveFloorMotor.setControl(IdleRequest)
                    feederMotor.setControl(IdleRequest)
                }
            }
        }
    }

    fun stateTransitions() {
        when (currentState) {
            Still -> {
                if (Shooter.currentState == ShooterState.Firing) {
                    currentState = WaitingToShoot
                } else if (OI.outtake()) {
                    currentState = Outtaking
                }
            }

            Outtaking -> {
                if (!OI.outtake()) {
                    currentState = Still
                }
            }

            Indexing -> {
                if (Shooter.currentState != ShooterState.Firing) {
                    currentState = Still
                } else if (!(Shooter.readyToFire && SwerveDrivetrain.readyToFire)) {
                    currentState = WaitingToShoot
                }
            }

            WaitingToShoot -> {
                if (Shooter.currentState != ShooterState.Firing) currentState = Still
                else if (
                    (Shooter.readyToFire && SwerveDrivetrain.readyToFire) || OI.shootingOverride()
                )
                    currentState = Indexing
            }

            ShotTuning -> Unit
        }
    }
}
