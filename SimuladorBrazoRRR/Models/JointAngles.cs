using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace SimuladorBrazoRRR.Models
{
    public readonly struct JointAngles
    {
        public double Theta1Deg { get; } // Base (giro sobre Z)
        public double Theta2Deg { get; } // Hombro (elevación en RZ)
        public double Theta3Deg { get; } // Codo (flexión relativa en RZ)

        public JointAngles(double theta1Deg, double theta2Deg, double theta3Deg)
        {
            Theta1Deg = theta1Deg;
            Theta2Deg = theta2Deg;
            Theta3Deg = theta3Deg;
        }

        public override string ToString() =>
            $"θ1={Theta1Deg:F1}°, θ2={Theta2Deg:F1}°, θ3={Theta3Deg:F1}°";
    }
}