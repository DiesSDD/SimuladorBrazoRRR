using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using System.Drawing;
using System.Windows.Forms;

namespace SimuladorBrazoRRR.Rendering
{
    public class RobotViewportPanel : Panel
    {
        // Delegado que define QUÉ se dibuja dentro de este panel (Top View o Side View)
        public Action<Graphics, Rectangle> DrawCallback { get; set; }

        public RobotViewportPanel()
        {
            // Doble búfer para eliminar parpadeo al mover los TrackBar en tiempo real
            DoubleBuffered = true;
            ResizeRedraw = true;
            BackColor = Color.FromArgb(24, 28, 36);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            if (DrawCallback != null)
            {
                DrawCallback(e.Graphics, ClientRectangle);
            }
        }
    }
}