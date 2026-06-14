package frc.robot.auto

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.wpilibj.RobotBase
import edu.wpi.first.wpilibj.Timer
import frc.robot.FieldLocation
import frc.robot.lib.degrees
import frc.robot.lib.feet
import frc.robot.subsystems.Indexer
import frc.robot.subsystems.Intake
import frc.robot.subsystems.Shooter
import frc.robot.subsystems.SwerveDrivetrain

object CenterAuto : Auto {
    enum class Step {
        Start,
        DriveToDepo,
        Intake,
        GoToShoot,
        Shoot;

        operator fun inc(): Step {
            return entries.getOrNull(ordinal + 1) ?: this
        }
    }

    var compactTimer = Timer()

    var step = Step.Start

    override fun init() {
        step = Step.Start
    }

    private val autoStartPoint by FieldLocation(3.4, 4.0, Rotation2d.k180deg)
    private val depoAlignment by FieldLocation(1.6, 5.9, Rotation2d.k180deg)
    private val depo by FieldLocation(0.6, 5.9, Rotation2d.k180deg)
    private val shoot by FieldLocation(1.6, 5.9, Rotation2d(155.degrees))

    override fun run() {
        when (step) {
            Step.Start -> {
                Intake.currentState = Intake.IntakeState.Intaking
                if (RobotBase.isSimulation()) {
                    SwerveDrivetrain.resetPose(autoStartPoint)
                    step++
                }
            }
            Step.DriveToDepo -> {
                if (
                    SwerveDrivetrain.driveToPose(
                        depoAlignment,
                        0.25.feet,
                        maxSpeed = 4.0,
                        minSpeed = 1.0,
                        alwaysMaxSpeed = true,
                    )
                ) {
                    step++
                }
            }
            Step.Intake -> {
                if (SwerveDrivetrain.driveToPose(depo, 0.2.feet, maxSpeed = 1.0)) {
                    step++
                }
            }
            Step.GoToShoot -> {
                if (SwerveDrivetrain.driveToPose(shoot, 0.25.feet)) {
                    Intake.currentState = Intake.IntakeState.Intaking
                    step++
                }
            }
            Step.Shoot -> {
                SwerveDrivetrain.scoreHub()
                Shooter.currentState = Shooter.ShooterState.Firing
                if (Indexer.indexingTimer.hasElapsed(1.0)) {
                    Intake.currentState = Intake.IntakeState.Compacting
                }
            }
        }
    }
}
