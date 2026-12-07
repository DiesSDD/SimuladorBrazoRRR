using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using System.Xml.Serialization;
using SimuladorBrazoRRR.Models;

namespace SimuladorBrazoRRR.Planning
{
    [XmlRoot("BrazoRoboticoRoutine")]
    public class WaypointRoutine
    {
        public string RoutineName { get; set; }

        // Parámetros del manipulador guardados junto con la rutina
        public double L0 { get; set; }
        public double L1 { get; set; }
        public double L2 { get; set; }
        public double Theta1Min { get; set; }
        public double Theta1Max { get; set; }
        public double Theta2Min { get; set; }
        public double Theta2Max { get; set; }
        public double Theta3Min { get; set; }
        public double Theta3Max { get; set; }

        [XmlArray("Waypoints")]
        [XmlArrayItem("Waypoint")]
        public List<Waypoint> Waypoints { get; set; }

        // Constructor vacío obligatorio para XmlSerializer
        public WaypointRoutine()
        {
            RoutineName = "Rutina Pick-and-Place";
            Waypoints = new List<Waypoint>();
        }

        public static WaypointRoutine FromCurrentState(ArmConfiguration config, List<Waypoint> waypoints)
        {
            return new WaypointRoutine
            {
                RoutineName = "Rutina Brazo RRR",
                L0 = config.L0,
                L1 = config.L1,
                L2 = config.L2,
                Theta1Min = config.Theta1Limits.MinDeg,
                Theta1Max = config.Theta1Limits.MaxDeg,
                Theta2Min = config.Theta2Limits.MinDeg,
                Theta2Max = config.Theta2Limits.MaxDeg,
                Theta3Min = config.Theta3Limits.MinDeg,
                Theta3Max = config.Theta3Limits.MaxDeg,
                Waypoints = new List<Waypoint>(waypoints)
            };
        }

        public ArmConfiguration ToArmConfiguration()
        {
            return new ArmConfiguration(
                L0, L1, L2,
                new JointLimits("Base (θ1)", Theta1Min, Theta1Max),
                new JointLimits("Hombro (θ2)", Theta2Min, Theta2Max),
                new JointLimits("Codo (θ3)", Theta3Min, Theta3Max));
        }
    }
}