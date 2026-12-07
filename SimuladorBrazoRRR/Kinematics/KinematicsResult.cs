using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using SimuladorBrazoRRR.Models;

namespace SimuladorBrazoRRR.Kinematics
{
    public readonly struct RadialPoint
    {
        public double R { get; }
        public double Z { get; }

        public RadialPoint(double r, double z)
        {
            R = r;
            Z = z;
        }
    }

    public class KinematicsResult
    {
        public JointAngles Angles { get; }

        // Puntos en 3D (X, Y, Z) -> se usan en Top View (XY) y telemetría 3D
        public Vector3D Base3D { get; }
        public Vector3D Shoulder3D { get; }
        public Vector3D Elbow3D { get; }
        public Vector3D EndEffector3D { get; }

        // Puntos en plano radial (R, Z) -> se usan directamente en Side View (RZ)
        public RadialPoint BaseRZ { get; }
        public RadialPoint ShoulderRZ { get; }
        public RadialPoint ElbowRZ { get; }
        public RadialPoint EndEffectorRZ { get; }

        public SingularityType Singularity { get; }
        public bool IsNearSingularity => Singularity != SingularityType.None;

        public KinematicsResult(
            JointAngles angles,
            Vector3D base3D, Vector3D shoulder3D, Vector3D elbow3D, Vector3D endEffector3D,
            RadialPoint baseRZ, RadialPoint shoulderRZ, RadialPoint elbowRZ, RadialPoint endEffectorRZ,
            SingularityType singularity)
        {
            Angles = angles;
            Base3D = base3D;
            Shoulder3D = shoulder3D;
            Elbow3D = elbow3D;
            EndEffector3D = endEffector3D;
            BaseRZ = baseRZ;
            ShoulderRZ = shoulderRZ;
            ElbowRZ = elbowRZ;
            EndEffectorRZ = endEffectorRZ;
            Singularity = singularity;
        }
    }
}
