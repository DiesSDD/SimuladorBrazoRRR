using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using SimuladorBrazoRRR.Models;

namespace SimuladorBrazoRRR.Exceptions
{
    public class MechanicalSingularityException : KinematicsException
    {
        public SingularityType Singularity { get; }

        public MechanicalSingularityException(SingularityType singularity, string message)
            : base(message)
        {
            Singularity = singularity;
        }
    }
}