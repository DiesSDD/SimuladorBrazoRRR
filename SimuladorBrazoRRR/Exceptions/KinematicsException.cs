using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace SimuladorBrazoRRR.Exceptions
{
    // diego con que hagas catch de esta en Form1 ya agarras mis otras 3 excepciones
    public class KinematicsException : Exception
    {
        public KinematicsException(string message) : base(message)
        {
        }

        public KinematicsException(string message, Exception innerException)
            : base(message, innerException)
        {
        }
    }
}
