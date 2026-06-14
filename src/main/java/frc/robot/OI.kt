package frc.robot

import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.XboxController
import frc.robot.lib.signSquare

object OI {

    val singleController = XboxController(3)
    val driveController = XboxController(0)
    val manipController = XboxController(1)

    val sysIdController = XboxController(2)
    private const val POV_UP = 0
    private const val POV_DOWN = 180

    // -------------------------------------------------
    //      Manipulator Controller
    // -------------------------------------------------

    fun outtake() = manipController.pov == POV_DOWN

    fun reverseShooter() = manipController.pov == POV_UP

    fun shootingOverride() = manipController.startButton

    // -------------------------------------------------
    //      Driver Controller
    // -------------------------------------------------

    fun intake() =
        singleController.rightTriggerAxis > 0 ||
            singleController.rightBumperButton ||
            manipController.yButtonPressed

    fun retract() = singleController.yButton || manipController.leftBumperButtonPressed

    fun resetRobotYaw() = singleController.startButton || driveController.startButton

    fun switchIntakeMode() = singleController.backButtonPressed

    fun shooting() = singleController.leftBumperButton || driveController.leftBumperButton

    fun xBrake() = singleController.xButton || driveController.xButton

    fun bumpSnap() = singleController.rightStickButton

    // Swerve drive

    fun xInput() =
        if (DriverStation.isJoystickConnected(0)) {
            -driveController.leftY.signSquare
        } else {
            -singleController.leftY.signSquare
        }

    fun yInput() =
        if (DriverStation.isJoystickConnected(0)) {
            -driveController.leftX.signSquare
        } else {
            -singleController.leftX.signSquare
        }

    fun rotInput() =
        if (DriverStation.isJoystickConnected(0)) {
            -driveController.rightY.signSquare
        } else {
            -singleController.rightX.signSquare
        }

    fun intakeDriveThrottle() =
        singleController.rightTriggerAxis.signSquare - singleController.leftTriggerAxis.signSquare

    fun intakeDriveTurnInPlace() = singleController.bButton

    // -------------------------------------------------
    //      Testing
    // -------------------------------------------------

    fun indexForShotTuning() = singleController.backButton

    fun shooterSysIdPressed() = sysIdController.bButtonPressed

    fun shooterSysIdReleased() = sysIdController.bButtonReleased

    fun hoodPIDTuning() = sysIdController.yButton

    fun intakePIDTuning() = sysIdController.rightBumperButton

    fun flywheelPIDTuning() = sysIdController.leftBumperButton

    fun sysIdFQ() = sysIdController.aButton

    fun sysIdRQ() = sysIdController.bButton

    fun sysIdFD() = sysIdController.xButton

    fun sysIdRD() = sysIdController.yButton
}
