using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace SimuladorBrazoRRR.Models
{
    // diego con esto pones el aviso de singularidad en el banner
    public enum SingularityType
    {
        None,
        BaseAxis,
        BoundaryExtended,
        BoundaryFolded
    }
}
