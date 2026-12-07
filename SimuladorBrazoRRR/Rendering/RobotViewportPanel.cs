using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using System.Drawing;
using System.Windows.Forms;

namespace SimuladorBrazoRRR.Rendering
{
    // roshel mete este panel en el top view y side view, ya no parpadea
    public class RobotViewportPanel : Panel
    {
        public Action<Graphics, Rectangle> DrawCallback { get; set; }

        public RobotViewportPanel()
        {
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