using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using SimuladorBrazoRRR.Models;

namespace SimuladorBrazoRRR.Planning
{
    public class PlaybackFrame
    {
        public JointAngles Angles { get; }
        public int WaypointIndex { get; }
        public int DwellMs { get; }

        public PlaybackFrame(JointAngles angles, int waypointIndex, int dwellMs)
        {
            Angles = angles;
            WaypointIndex = waypointIndex;
            DwellMs = dwellMs;
        }
    }

    public static class TrajectoryInterpolator
    {
        /// <summary>
        /// Genera pasos intermedios suaves entre cada par de waypoints consecutivos.
        /// </summary>
        public static List<PlaybackFrame> BuildFrames(IList<Waypoint> waypoints, int stepsPerSegment = 20)
        {
            var frames = new List<PlaybackFrame>();
            if (waypoints == null || waypoints.Count == 0)
                return frames;

            int steps = Math.Max(1, stepsPerSegment);

            // Primer punto inicial
            frames.Add(new PlaybackFrame(waypoints[0].ToJointAngles(), 0, waypoints[0].DwellMs));

            // Interpolación lineal en espacio articular entre el waypoint i y el i+1
            for (int i = 0; i < waypoints.Count - 1; i++)
            {
                JointAngles start = waypoints[i].ToJointAngles();
                JointAngles end = waypoints[i + 1].ToJointAngles();

                for (int s = 1; s <= steps; s++)
                {
                    double t = (double)s / steps;
                    double t1 = start.Theta1Deg + (end.Theta1Deg - start.Theta1Deg) * t;
                    double t2 = start.Theta2Deg + (end.Theta2Deg - start.Theta2Deg) * t;
                    double t3 = start.Theta3Deg + (end.Theta3Deg - start.Theta3Deg) * t;

                    int dwell = (s == steps) ? waypoints[i + 1].DwellMs : 0;
                    frames.Add(new PlaybackFrame(new JointAngles(t1, t2, t3), i + 1, dwell));
                }
            }

            return frames;
        }
    }
}