using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace SimuladorBrazoRRR.Models
{
    public enum SingularityType
    {
        None,               // zona segura
        BaseAxis,           // efector justo sobre el eje Z de la base X = 0, Y = 0
        BoundaryExtended,   // brazo completamente estirado θ3 ≈ 0°
        BoundaryFolded      // brazo completamente plegado |θ3| ≈ 180°
    }
}
