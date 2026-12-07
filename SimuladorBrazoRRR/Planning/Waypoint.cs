using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using SimuladorBrazoRRR.Models;

namespace SimuladorBrazoRRR.Planning
{
    public class Waypoint
    {
        public string Name { get; set; }
        public double Theta1Deg { get; set; }
        public double Theta2Deg { get; set; }
        public double Theta3Deg { get; set; }
        public double X { get; set; }
        public double Y { get; set; }
        public double Z { get; set; }
        public ElbowConfiguration ElbowMode { get; set; }
        public int DwellMs { get; set; } // Pausa en milisegundos al llegar al punto

        // Constructor vacío obligatorio para XmlSerializer
        public Waypoint()
        {
            Name = "Punto";
            ElbowMode = ElbowConfiguration.ElbowUp;
            DwellMs = 300;
        }

        public JointAngles ToJointAngles()
        {
            return new JointAngles(Theta1Deg, Theta2Deg, Theta3Deg);
        }
    }
}