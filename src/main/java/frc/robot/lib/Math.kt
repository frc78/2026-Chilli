package frc.robot.lib

import kotlin.math.abs

inline val Double.signSquare
    get() = this * abs(this)
