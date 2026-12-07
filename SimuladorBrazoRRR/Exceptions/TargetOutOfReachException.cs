using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using SimuladorBrazoRRR.Models;

namespace SimuladorBrazoRRR.Exceptions
{
    public class TargetOutOfReachException : KinematicsException
    {
        public Vector3D Target { get; }
        public double DistanceFromShoulder { get; }
        public double MinReach { get; }
        public double MaxReach { get; }

        public TargetOutOfReachException(
            Vector3D target,
            double distanceFromShoulder,
            double minReach,
            double maxReach)
            : base(
                $"Objetivo {target} fuera del espacio de trabajo. " +
                $"Distancia desde el hombro: {distanceFromShoulder:F2} mm " +
                $"(rango válido: {minReach:F2} mm a {maxReach:F2} mm).")
        {
            Target = target;
            DistanceFromShoulder = distanceFromShoulder;
            MinReach = minReach;
            MaxReach = maxReach;
        }
    }
}
