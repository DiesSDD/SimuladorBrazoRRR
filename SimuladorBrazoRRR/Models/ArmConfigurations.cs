using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace SimuladorBrazoRRR.Models
{
    public class ArmConfiguration
    {
        public double L0 { get; } // Altura de base (mm)
        public double L1 { get; } // Longitud de brazo (mm)
        public double L2 { get; } // Longitud de antebrazo (mm)

        public JointLimits Theta1Limits { get; }
        public JointLimits Theta2Limits { get; }
        public JointLimits Theta3Limits { get; }

        public double MaxReach => L1 + L2;
        public double MinReach => System.Math.Abs(L1 - L2);

        public ArmConfiguration(
            double l0, double l1, double l2,
            JointLimits theta1Limits,
            JointLimits theta2Limits,
            JointLimits theta3Limits)
        {
            if (l0 <= 0 || l1 <= 0 || l2 <= 0)
                throw new ArgumentException("Las longitudes L0, L1 y L2 deben ser mayores que cero.");

            L0 = l0;
            L1 = l1;
            L2 = l2;
            Theta1Limits = theta1Limits ?? throw new ArgumentNullException(nameof(theta1Limits));
            Theta2Limits = theta2Limits ?? throw new ArgumentNullException(nameof(theta2Limits));
            Theta3Limits = theta3Limits ?? throw new ArgumentNullException(nameof(theta3Limits));
        }

        public static ArmConfiguration CreateDefault()
        {
            return new ArmConfiguration(
                l0: 120.0,
                l1: 180.0,
                l2: 150.0,
                theta1Limits: new JointLimits("Base (θ1)", -150.0, 150.0),
                theta2Limits: new JointLimits("Hombro (θ2)", -30.0, 150.0),
                theta3Limits: new JointLimits("Codo (θ3)", -150.0, 150.0)
            );
        }
    }
}