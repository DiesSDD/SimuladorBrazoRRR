using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using System.Drawing;

namespace SimuladorBrazoRRR.Rendering
{
    public class ViewportTransform2D
    {
        public float Scale { get; }
        public float OriginX { get; }
        public float OriginY { get; }

        public ViewportTransform2D(
            Rectangle bounds,
            double worldMinX, double worldMaxX,
            double worldMinY, double worldMaxY,
            float marginPx = 30f)
        {
            float usableW = Math.Max(1f, bounds.Width - 2f * marginPx);
            float usableH = Math.Max(1f, bounds.Height - 2f * marginPx);

            double spanX = Math.Max(1e-6, worldMaxX - worldMinX);
            double spanY = Math.Max(1e-6, worldMaxY - worldMinY);

            Scale = (float)Math.Min(usableW / spanX, usableH / spanY);

            double midX = (worldMinX + worldMaxX) * 0.5;
            double midY = (worldMinY + worldMaxY) * 0.5;

            OriginX = bounds.Left + bounds.Width * 0.5f - (float)(midX * Scale);
            OriginY = bounds.Top + bounds.Height * 0.5f + (float)(midY * Scale);
        }

        public PointF ToScreen(double worldX, double worldY)
        {
            float sx = OriginX + (float)(worldX * Scale);
            float sy = OriginY - (float)(worldY * Scale);
            return new PointF(sx, sy);
        }

        public float ToPixels(double worldLength)
        {
            return (float)(worldLength * Scale);
        }
    }
}