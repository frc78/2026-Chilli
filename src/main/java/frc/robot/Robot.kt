package frc.robot

// import frc.robot.auto.RBRBOC
import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.SignalLogger
import edu.wpi.first.hal.FRCNetComm.tInstances
import edu.wpi.first.hal.FRCNetComm.tResourceType
import edu.wpi.first.hal.HAL
import edu.wpi.first.math.geometry.Pose3d
import edu.wpi.first.math.geometry.Rotation3d
import edu.wpi.first.net.WebServer
import edu.wpi.first.wpilibj.DataLogManager
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.Filesystem
import edu.wpi.first.wpilibj.Notifier
import edu.wpi.first.wpilibj.smartdashboard.Field2d
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard
import edu.wpi.first.wpilibj.util.WPILibVersion
import frc.robot.auto.*
import frc.robot.generated.Telemetry
import frc.robot.lib.degrees
import frc.robot.lib.hz
import frc.robot.lib.inches
import frc.robot.lib.radians
import frc.robot.subsystems.Indexer
import frc.robot.subsystems.Intake
import frc.robot.subsystems.LED
import frc.robot.subsystems.Shooter
import frc.robot.subsystems.SwerveDrivetrain
import frc.robot.vision.Limelights
import kotlin.math.cos
import kotlin.math.sin
import org.littletonrobotics.junction.LoggedRobot
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.networktables.NT4Publisher

/**
 * The functions in this object (which basically functions as a singleton class) are called
 * automatically corresponding to each mode, as described in the TimedRobot documentation. This is
 * written as an object rather than a class since there should only ever be a single instance, and
 * it cannot take any constructor arguments. This makes it a natural fit to be an object in Kotlin.
 *
 * If you change the name of this object or its package after creating this project, you must also
 * update the `Main.kt` file in the project. (If you use the IDE's Rename or Move refactorings when
 * renaming the object or package, it will get changed everywhere.)
 */
object Robot : LoggedRobot() {
    init {
        // Kotlin initializer block, which effectually serves as the constructor code.
        // https://kotlinlang.org/docs/classes.html#constructors
        // This work can also be done in the inherited `robotInit()` method. But as of the 2025
        // season the
        // `robotInit` method's Javadoc encourages using the constructor and the official templates
        // moved initialization code out `robotInit` and into the constructor. We follow suit in
        // Kotlin.

        // Report the use of the Kotlin Language for "FRC Usage Report" statistics.
        // Please retain this line so that Kotlin's growing use by teams is seen by FRC/WPI.
        HAL.report(
            tResourceType.kResourceType_Language,
            tInstances.kLanguage_Kotlin,
            0,
            WPILibVersion.Version,
        )
        DriverStation.silenceJoystickConnectionWarning(true)
        Logger.recordMetadata("GitBranch", GIT_BRANCH)
        Logger.recordMetadata("GitSHA", GIT_SHA)
        Logger.addDataReceiver(NT4Publisher())
        Logger.start()
        if (isReal()) {
            // DataLog will automatically log all NT changes. AKit logs to NT, DataLog logs NT to
            // file
            DataLogManager.start()
            SignalLogger.setPath("/U/ctre-logs")
            SignalLogger.start()
        }
        // Record both DS control and joystick data
        DriverStation.startDataLog(DataLogManager.getLog())
        SwerveDrivetrain.registerTelemetry(Telemetry::telemeterize)
        Notifier {
                if (DriverStation.isEnabled()) {
                    DataLogManager.getLog().resume()
                }
            }
            .startPeriodic(1.hz)
        WebServer.start(5800, Filesystem.getDeployDirectory().path)
    }

    private val statusSignals = Intake.statusSignals + Shooter.statusSignals

    override fun robotPeriodic() {
        if (OI.switchIntakeMode()) {
            SwerveDrivetrain.HeadingDrive = !SwerveDrivetrain.HeadingDrive
        }
        BaseStatusSignal.refreshAll(*statusSignals)

        Limelights.update()
        SwerveDrivetrain.periodic()
        LED.stateMachine()
        Intake.periodic()

        // Execute actions for active states in all subsystems except drivetrain
        Shooter.stateActions()
        Intake.stateActions()
        Indexer.stateTransitions()
        Indexer.stateActions()

        // Update pose on Elastic
        field2d.robotPose = SwerveDrivetrain.state.Pose

        val rackPosition =
            Pose3d(
                Intake.rackPositionLinear * cos(Intake.Constants.RACK_ANGLE.radians),
                0.inches,
                Intake.rackPositionLinear * -sin(Intake.Constants.RACK_ANGLE.radians),
                Rotation3d(),
            )
        val hoodPosition =
            Pose3d(-.229, 0.0, 0.483, Rotation3d(0.degrees, -Shooter.hoodAngle, 0.degrees))
        Logger.recordOutput("ComponentPoses", rackPosition, hoodPosition)
    }

    override fun autonomousInit() {
        autoSelector.selected?.init()
    }

    private val autoSelector =
        SendableChooser<Auto>().apply {
            addOption("RT-RB", TrenchBump(false))
            addOption("LT-LB", TrenchBump(true))
            addOption("LT-LT", TrenchTrench(true))
            setDefaultOption("RT-RT", TrenchTrench(false))
            addOption("Center", CenterAuto)
            addOption("LT-LT Dot", BattleCry(left = true))
            addOption("RT-RT Dot", BattleCry(left = false))
            addOption("LT-LT Middle Dot", BattleCry(left = true, middleDot = true))
            addOption("RT-RT Middle Dot", BattleCry(left = false, middleDot = true))
            SmartDashboard.putData("Auto Mode", this)
        }

    override fun autonomousPeriodic() {
        autoSelector.selected?.run()
        SwerveDrivetrain
    }

    override fun autonomousExit() {
        Intake.currentState = Intake.IntakeState.Intaking
    }

    override fun teleopInit() {}

    override fun teleopPeriodic() {

        // Update state machine transitions
        SwerveDrivetrain.stateTransitions()
        Shooter.stateTransitions()
        Intake.stateTransitions()

        // Auto uses driveToPose() separately of state-based actions,
        //  so we only need to do these for the drivetrain in teleop
        SwerveDrivetrain.stateActions()
    }

    private val field2d = Field2d()

    override fun disabledInit() {
        SmartDashboard.putData(field2d)
        // Re-enabled brake mode on motors by sending an Idle request
        SwerveDrivetrain.idle()
    }

    override fun disabledPeriodic() {}

    override fun testInit() {}

    override fun testPeriodic() {}

    override fun simulationInit() {
        Logger.recordOutput("ZeroedPoses", Pose3d(), Pose3d())
        Shooter.simulationInit()
    }

    override fun simulationPeriodic() {
        Shooter.simulationPeriodic()
        Intake.simulationPeriodic()
    }
}
