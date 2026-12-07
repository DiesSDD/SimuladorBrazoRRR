using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace SimuladorBrazoRRR.Exceptions
{
    public class JointLimitExceededException : KinematicsException
    {
        public string JointName { get; }
        public double RequestedAngleDeg { get; }
        public double MinDeg { get; }
        public double MaxDeg { get; }

        public JointLimitExceededException(
            string jointName,
            double requestedAngleDeg,
            double minDeg,
            double maxDeg)
            : base(
                $"Tope físico excedido en {jointName}: se intentó {requestedAngleDeg:F2}°, " +
                $"pero el rango permitido es [{minDeg:F1}°, {maxDeg:F1}°].")
        {
            JointName = jointName;
            RequestedAngleDeg = requestedAngleDeg;
            MinDeg = minDeg;
            MaxDeg = maxDeg;
        }
    }
}
