using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using SimuladorBrazoRRR.Exceptions;
using SimuladorBrazoRRR.Models;

namespace SimuladorBrazoRRR.Kinematics
{
    public class RrrKinematicsSolver
    {
        private const double DegToRad = Math.PI / 180.0;
        private const double RadToDeg = 180.0 / Math.PI;

        private const double ReachToleranceMm = 1e-4;
        private const double BaseAxisToleranceMm = 1e-3;
        private const double BoundaryAngleToleranceDeg = 0.5;

        public KinematicsResult ComputeForward(ArmConfiguration config, JointAngles angles)
        {
            ValidateJointLimits(config, angles);

            double t1 = angles.Theta1Deg * DegToRad;
            double t2 = angles.Theta2Deg * DegToRad;
            double t3 = angles.Theta3Deg * DegToRad;

            var baseRZ = new RadialPoint(0.0, 0.0);
            var shoulderRZ = new RadialPoint(0.0, config.L0);

            double r2 = config.L1 * Math.Cos(t2);
            double z2 = config.L0 + config.L1 * Math.Sin(t2);
            var elbowRZ = new RadialPoint(r2, z2);

            double r3 = r2 + config.L2 * Math.Cos(t2 + t3);
            double z3 = z2 + config.L2 * Math.Sin(t2 + t3);
            var endRZ = new RadialPoint(r3, z3);

            double cos1 = Math.Cos(t1);
            double sin1 = Math.Sin(t1);

            var base3D = new Vector3D(0.0, 0.0, 0.0);
            var shoulder3D = new Vector3D(0.0, 0.0, config.L0);
            var elbow3D = new Vector3D(r2 * cos1, r2 * sin1, z2);
            var end3D = new Vector3D(r3 * cos1, r3 * sin1, z3);

            SingularityType singularity = DetectSingularity(r3, angles.Theta3Deg);

            return new KinematicsResult(
                angles,
                base3D, shoulder3D, elbow3D, end3D,
                baseRZ, shoulderRZ, elbowRZ, endRZ,
                singularity);
        }

        public KinematicsResult ComputeInverse(
            ArmConfiguration config,
            Vector3D target,
            ElbowConfiguration elbowMode)
        {
            double r = Math.Sqrt(target.X * target.X + target.Y * target.Y);
            double dz = target.Z - config.L0;
            double d = Math.Sqrt(r * r + dz * dz);

            if (d > config.MaxReach + ReachToleranceMm || d < config.MinReach - ReachToleranceMm)
            {
                throw new TargetOutOfReachException(target, d, config.MinReach, config.MaxReach);
            }

            if (r < BaseAxisToleranceMm)
            {
                throw new MechanicalSingularityException(
                    SingularityType.BaseAxis,
                    "Singularidad en el eje base (X ≈ 0, Y ≈ 0): el ángulo de base θ1 es indeterminado.");
            }

            if (Math.Abs(d - config.MaxReach) < BaseAxisToleranceMm)
            {
                throw new MechanicalSingularityException(
                    SingularityType.BoundaryExtended,
                    "Singularidad de frontera: el objetivo exige estirar el brazo al 100% (θ3 ≈ 0°).");
            }

            if (Math.Abs(d - config.MinReach) < BaseAxisToleranceMm)
            {
                throw new MechanicalSingularityException(
                    SingularityType.BoundaryFolded,
                    "Singularidad de frontera: el objetivo exige plegar el brazo por completo (|θ3| ≈ 180°).");
            }

            double theta1Deg = Math.Atan2(target.Y, target.X) * RadToDeg;

            double cosTheta3 = (d * d - config.L1 * config.L1 - config.L2 * config.L2)
                               / (2.0 * config.L1 * config.L2);
            cosTheta3 = Math.Max(-1.0, Math.Min(1.0, cosTheta3));
            double absTheta3Rad = Math.Acos(cosTheta3);
            double theta3Rad = (elbowMode == ElbowConfiguration.ElbowUp)
                ? -absTheta3Rad
                : +absTheta3Rad;
            double theta3Deg = theta3Rad * RadToDeg;

            double alpha = Math.Atan2(dz, r);
            double beta = Math.Atan2(
                config.L2 * Math.Sin(theta3Rad),
                config.L1 + config.L2 * Math.Cos(theta3Rad));
            double theta2Deg = NormalizeAngleDeg((alpha - beta) * RadToDeg);

            var solvedAngles = new JointAngles(theta1Deg, theta2Deg, theta3Deg);

            return ComputeForward(config, solvedAngles);
        }

        public void ValidateJointLimits(ArmConfiguration config, JointAngles angles)
        {
            if (!config.Theta1Limits.IsWithinLimits(angles.Theta1Deg))
                throw new JointLimitExceededException(
                    config.Theta1Limits.JointName, angles.Theta1Deg,
                    config.Theta1Limits.MinDeg, config.Theta1Limits.MaxDeg);

            if (!config.Theta2Limits.IsWithinLimits(angles.Theta2Deg))
                throw new JointLimitExceededException(
                    config.Theta2Limits.JointName, angles.Theta2Deg,
                    config.Theta2Limits.MinDeg, config.Theta2Limits.MaxDeg);

            if (!config.Theta3Limits.IsWithinLimits(angles.Theta3Deg))
                throw new JointLimitExceededException(
                    config.Theta3Limits.JointName, angles.Theta3Deg,
                    config.Theta3Limits.MinDeg, config.Theta3Limits.MaxDeg);
        }

        private static SingularityType DetectSingularity(double r3, double theta3Deg)
        {
            if (Math.Abs(r3) < BaseAxisToleranceMm)
                return SingularityType.BaseAxis;

            if (Math.Abs(theta3Deg) < BoundaryAngleToleranceDeg)
                return SingularityType.BoundaryExtended;

            if (Math.Abs(180.0 - Math.Abs(theta3Deg)) < BoundaryAngleToleranceDeg)
                return SingularityType.BoundaryFolded;

            return SingularityType.None;
        }

        private static double NormalizeAngleDeg(double angleDeg)
        {
            double normalized = (angleDeg + 180.0) % 360.0;
            if (normalized <= 0.0)
                normalized += 360.0;
            return normalized - 180.0;
        }
    }
}