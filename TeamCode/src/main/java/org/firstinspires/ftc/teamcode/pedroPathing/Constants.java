package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

/**
 * Configuración de Pedro Pathing 3 para el tren motriz y el Pinpoint compartidos con TeleOp.
 * Calibra Foresight con {@link Tuning} antes de usar el seguidor en cancha.
 */
public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(RobotConstants.FRONT_LEFT_MOTOR);
        c.backLeftName.set(RobotConstants.BACK_LEFT_MOTOR);
        c.frontRightName.set(RobotConstants.FRONT_RIGHT_MOTOR);
        c.backRightName.set(RobotConstants.BACK_RIGHT_MOTOR);

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        c.powerThreshold.set(0.01);
        c.manualBrakeMode.set(false);
    });

    public static PinpointConfig localizerConfig() {
        return new PinpointConfig(c -> {
            c.name.set(RobotConstants.PINPOINT_ODOMETRY);
            c.xPodOffset.set(OdometryAimConfig.xPodOffsetMm);
            c.yPodOffset.set(OdometryAimConfig.yPodOffsetMm);
            c.offsetUnits.set(DistanceUnit.MM);
            c.globalDistanceUnit.set(OdometryAimConfig.FIELD_UNIT);
            c.podType.set(OdometryAimConfig.POD_TYPE);
            c.xPodDirection.set(OdometryAimConfig.xPodDirection());
            c.yPodDirection.set(OdometryAimConfig.yPodDirection());
        });
    }

    // Valores de ejemplo hasta completar AutoTune con el robot armado.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // The end constraints (timeoutConstraint etc.) that decide when FollowPathCommand and HoldPointCommand finish
        // also go here, see https://pedropathing.com/docs/pathing/reference/endconstraints

        Controller primaryTranslationalForward = Controller.proportional(0.3);
        Controller secondaryTranslationalForward = Controller.proportional(0.1);
        Controller primaryTranslationalLateral = Controller.proportional(0.3);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
        c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));

        c.headingFeedback.set(Controller.proportional(5.258721785960744));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));

        c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));

        c.maxAchievableForwardVelocity.set(72.72923108818539);
        c.maxAchievableStrafeVelocity.set(52.34323936525474);
        c.naturalForwardDeceleration.set(85.01144677379789);
        c.naturalStrafeDeceleration.set(104.49787535782846);
    });

    public static Follower createFollower(HardwareMap hardwareMap) {
        Pose start = initialPose();
        PinpointConfig config = localizerConfig();
        config.resetMode.set(PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU);
        Follower follower = new Follower(
                new PinpointLocalizer(hardwareMap, config),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
        follower.setPose(start);
        return follower;
    }

    public static Pose initialPose() {
        Pose2D pose = OdometryAimConfig.initialPose();
        return new Pose(pose.getX(OdometryAimConfig.FIELD_UNIT), pose.getY(OdometryAimConfig.FIELD_UNIT),
                pose.getHeading(AngleUnit.RADIANS));
    }
}
