using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using SimuladorBrazoRRR.Kinematics;
using SimuladorBrazoRRR.Models;

namespace SimuladorBrazoRRR.Rendering
{
    public static class RobotViewRenderer
    {
        /// <summary>
        /// Dibuja la Vista Superior (Top View, plano XY): rotación de base θ1 y proyección horizontal.
        /// </summary>
        public static void DrawTopView(
            Graphics g,
            Rectangle bounds,
            ArmConfiguration config,
            KinematicsResult result,
            Vector3D? targetMarker = null)
        {
            if (bounds.Width < 20 || bounds.Height < 20 || config == null || result == null)
                return;

            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.Clear(Color.FromArgb(24, 28, 36));

            double extent = config.MaxReach * 1.15;
            var tx = new ViewportTransform2D(bounds, -extent, extent, -extent, extent, 36f);

            DrawGridAndAxes(g, tx, -extent, extent, -extent, extent, "+X", "+Y");

            // Envolventes del espacio de trabajo (Rmax y Rmin)
            DrawCircle(g, tx, 0, 0, config.MaxReach, Color.FromArgb(90, 120, 150), DashStyle.Dash);
            if (config.MinReach > 1e-3)
                DrawCircle(g, tx, 0, 0, config.MinReach, Color.FromArgb(140, 90, 90), DashStyle.Dot);

            // Proyección del brazo en el plano XY
            PointF pBase = tx.ToScreen(result.Base3D.X, result.Base3D.Y);
            PointF pElbow = tx.ToScreen(result.Elbow3D.X, result.Elbow3D.Y);
            PointF pEnd = tx.ToScreen(result.EndEffector3D.X, result.EndEffector3D.Y);

            // Línea guía del ángulo θ1
            double t1Rad = result.Angles.Theta1Deg * Math.PI / 180.0;
            PointF pGuide = tx.ToScreen(config.MaxReach * Math.Cos(t1Rad), config.MaxReach * Math.Sin(t1Rad));
            using (var penGuide = new Pen(Color.FromArgb(70, 255, 220, 100), 1f) { DashStyle = DashStyle.DashDot })
            {
                g.DrawLine(penGuide, pBase, pGuide);
            }

            // Eslabón 1 (Brazo) y Eslabón 2 (Antebrazo)
            using (var penLink1 = new Pen(Color.DeepSkyBlue, 5f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
            using (var penLink2 = new Pen(Color.MediumSpringGreen, 4f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
            {
                g.DrawLine(penLink1, pBase, pElbow);
                g.DrawLine(penLink2, pElbow, pEnd);
            }

            DrawJoint(g, pBase, 7f, Color.LightGray);
            DrawJoint(g, pElbow, 5.5f, Color.White);
            DrawJoint(g, pEnd, 6.5f, result.IsNearSingularity ? Color.OrangeRed : Color.Gold);

            if (targetMarker.HasValue)
                DrawTargetCross(g, tx.ToScreen(targetMarker.Value.X, targetMarker.Value.Y));

            DrawTitle(g, "TOP VIEW — Plano XY (Base θ1)");
        }

        /// <summary>
        /// Dibuja la Vista Lateral (Side View, plano RZ) encuadrada completa igual que Top View.
        /// </summary>
        public static void DrawSideView(
            Graphics g,
            Rectangle bounds,
            ArmConfiguration config,
            KinematicsResult result,
            Vector3D? targetMarker = null)
        {
            if (bounds.Width < 20 || bounds.Height < 20 || config == null || result == null)
                return;

            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.Clear(Color.FromArgb(24, 28, 36));

            // Encuadre simétrico completo alrededor del hombro (0, L0) para que se vea todo el círculo
            double extent = config.MaxReach * 1.15;
            double zMin = Math.Min(-40.0, config.L0 - extent);
            double zMax = config.L0 + extent;

            var tx = new ViewportTransform2D(bounds, -extent, extent, zMin, zMax, 36f);

            // 1. Cuadrícula y ejes principales
            DrawGridOnly(g, tx, -extent, extent, zMin, zMax);

            // 2. Línea de suelo (Z = 0) dibujada ANTES de las etiquetas para que nunca tape el "+R"
            using (var penFloor = new Pen(Color.FromArgb(145, 195, 130, 80), 2f))
            {
                g.DrawLine(penFloor, tx.ToScreen(-extent, 0), tx.ToScreen(extent, 0));
            }

            // 3. Eje vertical +Z y etiquetas limpias con fondo
            DrawAxesAndLabels(g, tx, -extent, extent, zMin, zMax, "+R", "+Z", drawHorizontalAxis: false);

            // 4. Envolventes completas de alcance centradas en el hombro (0, L0)
            DrawCircle(g, tx, 0, config.L0, config.MaxReach, Color.FromArgb(90, 120, 150), DashStyle.Dash);
            if (config.MinReach > 1e-3)
                DrawCircle(g, tx, 0, config.L0, config.MinReach, Color.FromArgb(140, 90, 90), DashStyle.Dot);

            // 5. Puntos del manipulador en plano RZ
            PointF pBase = tx.ToScreen(result.BaseRZ.R, result.BaseRZ.Z);
            PointF pShoulder = tx.ToScreen(result.ShoulderRZ.R, result.ShoulderRZ.Z);
            PointF pElbow = tx.ToScreen(result.ElbowRZ.R, result.ElbowRZ.Z);
            PointF pEnd = tx.ToScreen(result.EndEffectorRZ.R, result.EndEffectorRZ.Z);

            // Pedestal L0, Brazo L1 y Antebrazo L2
            using (var penBase = new Pen(Color.SlateGray, 7f) { StartCap = LineCap.Square, EndCap = LineCap.Round })
            using (var penLink1 = new Pen(Color.DeepSkyBlue, 5f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
            using (var penLink2 = new Pen(Color.MediumSpringGreen, 4f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
            {
                g.DrawLine(penBase, pBase, pShoulder);
                g.DrawLine(penLink1, pShoulder, pElbow);
                g.DrawLine(penLink2, pElbow, pEnd);
            }

            DrawJoint(g, pBase, 6f, Color.DimGray);
            DrawJoint(g, pShoulder, 6.5f, Color.LightGray);
            DrawJoint(g, pElbow, 5.5f, Color.White);
            DrawJoint(g, pEnd, 6.5f, result.IsNearSingularity ? Color.OrangeRed : Color.Gold);

            if (targetMarker.HasValue)
            {
                double rTarget = Math.Sqrt(
                    targetMarker.Value.X * targetMarker.Value.X +
                    targetMarker.Value.Y * targetMarker.Value.Y);
                DrawTargetCross(g, tx.ToScreen(rTarget, targetMarker.Value.Z));
            }

            DrawTitle(g, "SIDE VIEW — Plano RZ (Hombro θ2, Codo θ3)");
        }

        private static void DrawGridAndAxes(
            Graphics g, ViewportTransform2D tx,
            double minX, double maxX, double minY, double maxY,
            string labelX, string labelY)
        {
            DrawGridOnly(g, tx, minX, maxX, minY, maxY);
            DrawAxesAndLabels(g, tx, minX, maxX, minY, maxY, labelX, labelY, drawHorizontalAxis: true);
        }

        private static void DrawGridOnly(
            Graphics g, ViewportTransform2D tx,
            double minX, double maxX, double minY, double maxY)
        {
            double step = 50.0;
            using (var penGrid = new Pen(Color.FromArgb(40, 48, 60), 1f))
            {
                for (double x = Math.Ceiling(minX / step) * step; x <= maxX; x += step)
                    g.DrawLine(penGrid, tx.ToScreen(x, minY), tx.ToScreen(x, maxY));

                for (double y = Math.Ceiling(minY / step) * step; y <= maxY; y += step)
                    g.DrawLine(penGrid, tx.ToScreen(minX, y), tx.ToScreen(maxX, y));
            }
        }

        private static void DrawAxesAndLabels(
            Graphics g, ViewportTransform2D tx,
            double minX, double maxX, double minY, double maxY,
            string labelX, string labelY,
            bool drawHorizontalAxis)
        {
            using (var penAxis = new Pen(Color.FromArgb(100, 115, 135), 1.5f))
            using (var font = new Font("Segoe UI", 8.5f, FontStyle.Bold))
            using (var bgBrush = new SolidBrush(Color.FromArgb(215, 24, 28, 36)))
            using (var textBrush = new SolidBrush(Color.FromArgb(190, 205, 225)))
            {
                PointF xNeg = tx.ToScreen(minX, 0);
                PointF xPos = tx.ToScreen(maxX, 0);
                PointF yNeg = tx.ToScreen(0, minY);
                PointF yPos = tx.ToScreen(0, maxY);

                if (drawHorizontalAxis)
                    g.DrawLine(penAxis, xNeg, xPos);

                g.DrawLine(penAxis, yNeg, yPos);

                // Etiquetas limpias arriba de la línea y con fondo para que ninguna línea las cruce
                SizeF szX = g.MeasureString(labelX, font);
                var rectX = new RectangleF(xPos.X - szX.Width - 2, xPos.Y - szX.Height - 4, szX.Width + 2, szX.Height);
                g.FillRectangle(bgBrush, rectX);
                g.DrawString(labelX, font, textBrush, rectX.X + 1, rectX.Y);

                SizeF szY = g.MeasureString(labelY, font);
                var rectY = new RectangleF(yPos.X + 6, yPos.Y + 2, szY.Width + 2, szY.Height);
                g.FillRectangle(bgBrush, rectY);
                g.DrawString(labelY, font, textBrush, rectY.X + 1, rectY.Y);
            }
        }

        private static void DrawCircle(
            Graphics g, ViewportTransform2D tx,
            double cx, double cy, double radiusMm, Color color, DashStyle style)
        {
            PointF center = tx.ToScreen(cx, cy);
            float rPx = tx.ToPixels(radiusMm);
            if (rPx < 1f) return;

            using (var pen = new Pen(color, 1.3f) { DashStyle = style })
            {
                g.DrawEllipse(pen, center.X - rPx, center.Y - rPx, rPx * 2f, rPx * 2f);
            }
        }

        private static void DrawJoint(Graphics g, PointF pt, float radius, Color fill)
        {
            using (var brush = new SolidBrush(fill))
            using (var pen = new Pen(Color.Black, 1.5f))
            {
                g.FillEllipse(brush, pt.X - radius, pt.Y - radius, radius * 2f, radius * 2f);
                g.DrawEllipse(pen, pt.X - radius, pt.Y - radius, radius * 2f, radius * 2f);
            }
        }

        private static void DrawTargetCross(Graphics g, PointF pt)
        {
            using (var pen = new Pen(Color.Orange, 2f))
            {
                g.DrawLine(pen, pt.X - 7, pt.Y, pt.X + 7, pt.Y);
                g.DrawLine(pen, pt.X, pt.Y - 7, pt.X, pt.Y + 7);
            }
        }

        private static void DrawTitle(Graphics g, string text)
        {
            using (var font = new Font("Segoe UI", 9.5f, FontStyle.Bold))
            using (var brush = new SolidBrush(Color.WhiteSmoke))
            {
                g.DrawString(text, font, brush, 10, 8);
            }
        }
    }
}