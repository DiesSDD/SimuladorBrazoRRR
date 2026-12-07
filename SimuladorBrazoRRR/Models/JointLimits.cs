using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace SimuladorBrazoRRR.Models
{
    // diego aqui esta IsWithinLimits para que cheques los topes en tu solver
    public class JointLimits
    {
        public string JointName { get; }
        public double MinDeg { get; }
        public double MaxDeg { get; }

        public JointLimits(string jointName, double minDeg, double maxDeg)
        {
            if (minDeg >= maxDeg)
                throw new ArgumentException(
                    $"En {jointName}, el ángulo mínimo ({minDeg}°) debe ser menor que el máximo ({maxDeg}°).");

            JointName = jointName;
            MinDeg = minDeg;
            MaxDeg = maxDeg;
        }

        public bool IsWithinLimits(double angleDeg, double tolerance = 1e-6)
        {
            return angleDeg >= MinDeg - tolerance && angleDeg <= MaxDeg + tolerance;
        }
    }
}
