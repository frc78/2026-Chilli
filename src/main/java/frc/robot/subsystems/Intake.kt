package frc.robot.subsystems

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.CoastOut
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.controls.PositionVoltage
import com.ctre.phoenix6.controls.StaticBrake
import com.ctre.phoenix6.controls.TorqueCurrentFOC
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.simulation.ElevatorSim
import frc.robot.OI
import frc.robot.generated.TunerConstants
import frc.robot.lib.*
import frc.robot.subsystems.Indexer.IndexerState
import frc.robot.subsystems.Intake.Constants.RACK_GEAR_RATIO
import frc.robot.subsystems.Intake.Constants.RACK_SPROCKET_CIRCUMFERENCE
import frc.robot.subsystems.Intake.IntakeState.*
import kotlin.math.PI
import org.littletonrobotics.junction.Logger

object Intake {

    object Constants {
        const val RACK_GEAR_RATIO = 42.0 / 12.0
        val RACK_SPROCKET_CIRCUMFERENCE = (1.0 * PI).inches
        const val RACK_CURRENT_LIMIT = 50.0

        const val ROLLER_GEAR_RATIO = 24.0 / 12.0
        val INTAKE_DEPLOY_DISTANCE = 12.250.inches

        val PID_TUNING_POSITION = (6.0.inches / RACK_SPROCKET_CIRCUMFERENCE).magnitude().rotations
        val DEPLOYED_POSITION =
            (INTAKE_DEPLOY_DISTANCE / RACK_SPROCKET_CIRCUMFERENCE).magnitude().rotations
        val RETRACTED_POSITION = 0.1.rotations

        val RACK_ANGLE = 8.degrees

        val COMPACT_CURRENT = (-25).amps
    }

    enum class IntakeState {
        /** Intake up and rollers off */
        Retracted,

        /** Intake out and rollers actively intaking */
        Intaking,

        /** Compacts the intake to help fuel into the feeder */
        Compacting,

        /** Intake out and rollers actively outtaking */
        Outtaking,

        /** Test mode state for running the pivot to a specific position. Not used in competition */
        PIDTuning,
        ShotTuning,
    }

    var currentState = Retracted
        set(newState) {
            if (newState == Retracted || newState == Compacting) {
                isDeployed = false
            }
            field = newState
        }

    val rollerMotor =
        TalonFX(20, TunerConstants.kCANBus).apply {
            configurator.apply(
                TalonFXConfiguration().apply {
                    Feedback.SensorToMechanismRatio = Constants.ROLLER_GEAR_RATIO
                    CurrentLimits.apply {
                        StatorCurrentLimit = 20.0
                        SupplyCurrentLimit = 20.0
                    }
                    MotorOutput.apply { Inverted = InvertedValue.Clockwise_Positive }
                }
            )
        }

    init {
        // Intake follower
        TalonFX(21, TunerConstants.kCANBus).apply {
            configurator.apply(TalonFXConfiguration())
            setControl(Follower(rollerMotor.deviceID, MotorAlignmentValue.Opposed))
        }
    }

    private val off = StaticBrake()
    private val intakeRequest = TorqueCurrentFOC(20.amps)
    private val rollerCompactRequest = TorqueCurrentFOC(20.amps)

    private val outtakeRequest = TorqueCurrentFOC(-20.amps)

    val rackMotor =
        TalonFX(22, TunerConstants.kCANBus).apply {
            configurator.apply(
                TalonFXConfiguration().apply {
                    Feedback.SensorToMechanismRatio = RACK_GEAR_RATIO
                    CurrentLimits.StatorCurrentLimit = Constants.RACK_CURRENT_LIMIT
                    Slot0.apply {
                        kP = 11.0
                        kD = 0.2
                        kS = 0.8
                    }
                    SoftwareLimitSwitch.apply {
                        ReverseSoftLimitEnable = true
                        ReverseSoftLimitThreshold = 0.0
                        ForwardSoftLimitEnable = true
                        ForwardSoftLimitThreshold = 3.9
                    }
                }
            )
        }

    private val rackPosition = rackMotor.position
    private val rackError = rackMotor.closedLoopError
    private val rollerVelocity = rollerMotor.velocity
    val statusSignals = arrayOf<BaseStatusSignal>(rackPosition, rackError, rollerVelocity)

    val pidTuningRequest = PositionVoltage(Constants.PID_TUNING_POSITION)
    var isDeployed = false
    val holdDeployedRequest = TorqueCurrentFOC(20.amps)
    val deployRequest = PositionVoltage(Constants.DEPLOYED_POSITION)
    val retractedRequest = PositionVoltage(Constants.RETRACTED_POSITION)
    val compactRequest = TorqueCurrentFOC(Constants.COMPACT_CURRENT)

    fun stateActions() {
        Logger.recordOutput("intake/state", currentState)
        // isDeployed can never be true if we are in these states
        if (currentState != Retracted && currentState != Compacting) {
            if (!isDeployed && rackError.valueAsDouble < 0.3) isDeployed = true
        }
        Logger.recordOutput("intake/isDeployed", isDeployed)
        when (currentState) {
            PIDTuning -> {
                if (OI.intakePIDTuning()) rackMotor.setControl(pidTuningRequest)
                else rackMotor.setControl(CoastOut())
                rollerMotor.setControl(CoastOut())
                Logger.recordOutput("intake/pid_rackTarget", Constants.PID_TUNING_POSITION)
            }

            Retracted -> {
                rackMotor.setControl(retractedRequest)
                rollerMotor.setControl(off)
            }

            Intaking -> {
                if (isDeployed || DriverStation.isAutonomous())
                    rackMotor.setControl(holdDeployedRequest)
                else rackMotor.setControl(deployRequest)
                rollerMotor.setControl(intakeRequest)
            }

            Compacting -> {
                rackMotor.setControl(retractedRequest)
                rollerMotor.setControl(rollerCompactRequest)
            }

            Outtaking -> {
                rackMotor.setControl(holdDeployedRequest)
                rollerMotor.setControl(outtakeRequest)
            }

            ShotTuning -> {
                if (OI.indexForShotTuning()) {
                    rackMotor.setControl(compactRequest)
                    rollerMotor.setControl(rollerCompactRequest)
                } else if (OI.intake()) {
                    rackMotor.setControl(holdDeployedRequest)
                    rollerMotor.setControl(intakeRequest)
                } else {
                    rackMotor.setControl(holdDeployedRequest)
                    rollerMotor.setControl(off)
                }
            }
        }
    }

    fun stateTransitions() {
        when (currentState) {
            PIDTuning,
            ShotTuning -> Unit
            Retracted -> {

                if (OI.intake()) {
                    currentState = Intaking
                } else if (Indexer.currentState == IndexerState.Indexing) {
                    currentState = Compacting
                }
            }

            Intaking -> {
                if (Indexer.indexingTimer.hasElapsed(1.0)) {
                    currentState = Compacting
                } else if (OI.retract()) {
                    currentState = Retracted
                }
            }

            Compacting -> {
                if (!OI.shooting()) {
                    currentState = Intaking
                }
            }

            Outtaking -> {
                if (!OI.outtake()) {
                    currentState = Intaking
                }
            }
        }
    }

    val rackPositionLinear: Distance
        get() = RACK_SPROCKET_CIRCUMFERENCE * rackPosition.value.rotations

    val isFull
        get() = currentState == Intaking && rollerVelocity.value < 10.rpm

    fun periodic() {
        Logger.recordOutput("intake/rack_pos", rackPositionLinear)
    }

    private val rackSim =
        ElevatorSim(
            DCMotor.getKrakenX44Foc(1),
            RACK_GEAR_RATIO,
            11.pounds.kilograms,
            0.5.inches.meters,
            0.0,
            12.25.inches.meters,
            false,
            0.0,
        )

    fun simulationPeriodic() {
        rackSim.setInputVoltage(rackMotor.simState.motorVoltage)
        rackSim.update(0.02)
        rackMotor.simState.setRawRotorPosition(
            (rackSim.positionMeters.meters / RACK_SPROCKET_CIRCUMFERENCE * RACK_GEAR_RATIO)
                .magnitude()
        )
        rackMotor.simState.setRotorVelocity(
            (rackSim.velocityMetersPerSecond.metersPerSecond / RACK_SPROCKET_CIRCUMFERENCE.meters *
                    RACK_GEAR_RATIO)
                .magnitude()
        )
    }
}
