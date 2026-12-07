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

            // Escala isotrópica (misma proporción en X e Y para no deformar círculos)
            Scale = (float)Math.Min(usableW / spanX, usableH / spanY);

            double midX = (worldMinX + worldMaxX) * 0.5;
            double midY = (worldMinY + worldMaxY) * 0.5;

            OriginX = bounds.Left + bounds.Width * 0.5f - (float)(midX * Scale);
            OriginY = bounds.Top + bounds.Height * 0.5f + (float)(midY * Scale);
        }

        /// <summary>
        /// Convierte coordenadas del mundo físico (mm) a píxeles de pantalla (invierte eje vertical).
        /// </summary>
        public PointF ToScreen(double worldX, double worldY)
        {
            float sx = OriginX + (float)(worldX * Scale);
            float sy = OriginY - (float)(worldY * Scale);
            return new PointF(sx, sy);
        }

        /// <summary>
        /// Convierte una distancia física (mm) a longitud en píxeles.
        /// </summary>
        public float ToPixels(double worldLength)
        {
            return (float)(worldLength * Scale);
        }
    }
}