package frc.robot.subsystems

import com.ctre.phoenix6.controls.EmptyAnimation
import com.ctre.phoenix6.controls.RainbowAnimation
import com.ctre.phoenix6.controls.SolidColor
import com.ctre.phoenix6.controls.StrobeAnimation
import com.ctre.phoenix6.hardware.CANdle
import com.ctre.phoenix6.signals.RGBWColor
import edu.wpi.first.wpilibj.RobotState
import frc.robot.OI
import frc.robot.generated.TunerConstants
import frc.robot.lib.hz
import frc.robot.vision.Limelights

object LED {
    private val candle = CANdle(1, TunerConstants.kCANBus)

    val GREEN = RGBWColor(0, 255, 0)
    val BLUE = RGBWColor(0, 0, 255)
    val RED = RGBWColor(255, 0, 0)

    private val solidColor = SolidColor(8, 40)
    private val shootingStrobe = StrobeAnimation(8, 40).withColor(GREEN).withFrameRate(8.hz)
    private val hopperFullStrobe = RainbowAnimation(8, 40)
    private val clearAnimations = EmptyAnimation(0)

    enum class LedState {
        DisabledSeeTag,
        DisabledNoTag,
        Enabled,
    }

    var currentState = LedState.DisabledNoTag

    fun stateMachine() {
        when (currentState) {
            LedState.DisabledNoTag -> {
                candle.setControl(solidColor.withColor(RED))
                if (RobotState.isEnabled()) {
                    currentState = LedState.Enabled
                } else if (Limelights.seeTag) {
                    currentState = LedState.DisabledSeeTag
                }
            }

            LedState.DisabledSeeTag -> {
                candle.setControl(solidColor.withColor(GREEN))
                if (RobotState.isEnabled()) {
                    currentState = LedState.Enabled
                } else if (!Limelights.seeTag) {
                    currentState = LedState.DisabledNoTag
                }
            }

            LedState.Enabled -> {
                if (OI.shooting()) {
                    candle.setControl(shootingStrobe)
                } else if (Intake.isFull) {
                    candle.setControl(hopperFullStrobe)
                } else {
                    candle.setControl(clearAnimations)
                    candle.setControl(solidColor.withColor(BLUE))
                }
            }
        }
    }
}
