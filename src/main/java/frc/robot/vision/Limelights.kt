package frc.robot.vision

import edu.wpi.first.math.VecBuilder
import edu.wpi.first.math.geometry.Pose3d
import edu.wpi.first.math.geometry.Rotation3d
import frc.robot.OI
import frc.robot.lib.LimelightHelpers
import frc.robot.lib.degrees
import frc.robot.lib.radians
import frc.robot.subsystems.SwerveDrivetrain
import frc.robot.subsystems.SwerveDrivetrain.addVisionMeasurement
import kotlin.math.pow
import org.littletonrobotics.junction.Logger

data class Limelight(val name: String, val pose: Pose3d)

object Limelights {
    var seeTag = false

    private val limelights =
        listOf(
            Limelight(
                "limelight-right",
                Pose3d(0.109, 0.301, 0.511, Rotation3d(0.degrees, 20.degrees, (-90).degrees)),
            ),
            Limelight(
                "limelight-back",
                Pose3d(-0.322, -0.1907, 0.270, Rotation3d(180.degrees, 20.degrees, 180.degrees)),
            ),
            Limelight(
                "limelight-front",
                Pose3d(0.109, -0.301, 0.511, Rotation3d(0.degrees, 20.degrees, 90.degrees)),
            ), // is on left side
        )

    private val outpostTags = listOf(13, 14, 29, 30)
    private val hubTags = listOf(2, 3, 4, 5, 8, 9, 10, 11, 18, 19, 20, 21, 24, 25, 26, 27)

    init {
        limelights.forEach {
            val llPose = LimelightHelpers.convert(it.pose)
            LimelightHelpers.setCameraPose_RobotSpace(
                it.name,
                llPose.x,
                llPose.y,
                llPose.z,
                llPose.rotation.x.radians.degrees,
                llPose.rotation.y.radians.degrees,
                llPose.rotation.z.radians.degrees,
            )

            // Ignore outpost tags
            LimelightHelpers.SetFiducialIDFiltersOverride(
                it.name,
                (1..32).toSet().minus(outpostTags).toIntArray(),
            )
        }
    }

    private val mt1Stddevs = VecBuilder.fill(.7, .7, 0.7)
    private val mt1MultiTagStddevs = VecBuilder.fill(.1, .1, 0.1)

    /** Updates using MT1 */
    fun update() {
        seeTag = false
        val hasSeenHub = false
        limelights.forEach {
            // Set orientation for megatag2. Does not affect megatag 1 estimates
            LimelightHelpers.SetRobotOrientation(
                it.name,
                SwerveDrivetrain.state.Pose.rotation.degrees,
                SwerveDrivetrain.pigeon2.angularVelocityZDevice.valueAsDouble,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            val mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue(it.name)
            Logger.recordOutput(it.name + "/mt1_pose", mt1.pose)

            // Reset robot pose based on MT1 to re-seed for MT2
            if (OI.resetRobotYaw() && mt1 != null && mt1.tagCount >= 2)
                SwerveDrivetrain.resetRotation(mt1.pose.rotation)

            val mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(it.name)
            Logger.recordOutput(it.name + "/mt2_pose", mt2.pose)

            // Reject null values
            if (mt2 == null || mt2.tagCount == 0) return@forEach
            // High stddevs for big pose jump
            val poseDelta =
                mt2.pose.translation.getDistance(SwerveDrivetrain.state.Pose.translation)
            if (poseDelta > 1.5) {
                addVisionMeasurement(
                    mt2.pose,
                    mt2.timestampSeconds,
                    VecBuilder.fill(2.5, 2.5, 9999999.0),
                )
                return@forEach
            }

            // Scale and update
            seeTag = true
            val distanceScalar = mt2.avgTagDist.pow(2)
            val tagCountScalar = 1.0 / mt2.tagCount
            val hubTagScalar =
                if (mt2.rawFiducials.any { tag -> hubTags.contains(tag.id) }) 0.5 else 1.0
            val xyStdev = 0.6 * distanceScalar * tagCountScalar * hubTagScalar

            addVisionMeasurement(
                mt2.pose,
                mt2.timestampSeconds,
                VecBuilder.fill(xyStdev, xyStdev, 9999999.0),
            )
        }
    }
}
