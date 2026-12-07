using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Data;
using System.Drawing;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Windows.Forms;

using System.Globalization;
using SimuladorBrazoRRR.Exceptions;
using SimuladorBrazoRRR.Kinematics;
using SimuladorBrazoRRR.Models;
using SimuladorBrazoRRR.Rendering;

namespace SimuladorBrazoRRR
{
    public partial class Form1 : Form
    {
        private const int TrackBarScale = 10; // Permite resolución de 0.1° en TrackBar (enteros)

        private readonly RrrKinematicsSolver _solver = new RrrKinematicsSolver();
        private ArmConfiguration _config;
        private JointAngles _currentAngles;
        private KinematicsResult _currentResult;
        private Vector3D? _targetMarker;
        private bool _isUpdatingUi;

        // Controles de Cinemática Directa
        private TrackBar _tbTheta1, _tbTheta2, _tbTheta3;
        private Label _lblT1Val, _lblT2Val, _lblT3Val, _lblTelemetry;

        // Controles de Cinemática Inversa
        private TextBox _txtIkX, _txtIkY, _txtIkZ;
        private RadioButton _rbElbowUp, _rbElbowDown;

        // Controles de Configuración Geométrica y Topes
        private TextBox _txtL0, _txtL1, _txtL2;
        private TextBox _txtT1Min, _txtT1Max, _txtT2Min, _txtT2Max, _txtT3Min, _txtT3Max;

        // Paneles visuales GDI+ y barra de estado/alertas
        private Label _lblAlertBanner;
        private RobotViewportPanel _topViewPanel;
        private RobotViewportPanel _sideViewPanel;
        protected Panel _rightContainer; // Aquí agregaremos el panel de Waypoints en el Bloque 5

        public Form1()
        {
            InitializeComponent();
            BuildUi();
            InitializeWaypointPlanner();
            // Estado inicial estándar (L0=120, L1=180, L2=150; Home: 0°, +45°, -45°)
            _config = ArmConfiguration.CreateDefault();
            _currentAngles = new JointAngles(0.0, 45.0, -45.0);

            SyncConfigBoxes();
            SyncTrackBarRanges();
            ApplyForwardKinematics(_currentAngles, clearTargetMarker: true);
            SyncIkInputsWithCurrentPosition();
        }

        private void BuildUi()
        {
            Text = "Simulador Cinemático RRR 3 GDL — C# WinForms";
            Size = new Size(1280, 760);
            MinimumSize = new Size(1050, 640);
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = Color.FromArgb(30, 34, 42);
            ForeColor = Color.WhiteSmoke;
            Font = new Font("Segoe UI", 9f);

            // Panel izquierdo con scroll y ancho holgado para que nada se corte
            var leftPanel = new Panel
            {
                Dock = DockStyle.Left,
                Width = 420,
                AutoScroll = true,
                Padding = new Padding(10),
                BackColor = Color.FromArgb(36, 41, 51)
            };

            // 1. Grupo Cinemática Directa (TrackBars)
            var grpFk = CreateGroupBox("1. Cinemática Directa (Sliders)", 318);
            _tbTheta1 = CreateJointSlider(grpFk, "Base θ1:", 24, out _lblT1Val);
            _tbTheta2 = CreateJointSlider(grpFk, "Hombro θ2:", 86, out _lblT2Val);
            _tbTheta3 = CreateJointSlider(grpFk, "Codo θ3:", 148, out _lblT3Val);

            _lblTelemetry = new Label
            {
                Location = new Point(12, 210),
                Size = new Size(346, 48),
                AutoSize = false,
                ForeColor = Color.LightSkyBlue,
                Font = new Font("Consolas", 8.8f, FontStyle.Bold)
            };
            grpFk.Controls.Add(_lblTelemetry);

            var btnHome = CreateButton("Ir a Home (0°, 45°, -45°)", new Point(12, 268), new Size(346, 30));
            btnHome.Click += (s, e) =>
            {
                var home = ClampAnglesToConfig(new JointAngles(0.0, 45.0, -45.0));
                ApplyForwardKinematics(home, clearTargetMarker: true);
                SyncIkInputsWithCurrentPosition();
            };
            grpFk.Controls.Add(btnHome);

            // 2. Grupo Cinemática Inversa (IK)
            var grpIk = CreateGroupBox("2. Cinemática Inversa (Objetivo XYZ)", 152);
            _txtIkX = CreateLabeledBox(grpIk, "X (mm):", 12, 26, 108);
            _txtIkY = CreateLabeledBox(grpIk, "Y (mm):", 131, 26, 108);
            _txtIkZ = CreateLabeledBox(grpIk, "Z (mm):", 250, 26, 108);

            _rbElbowUp = new RadioButton { Text = "Codo Arriba (Elbow-Up)", Location = new Point(14, 78), AutoSize = true, Checked = true };
            _rbElbowDown = new RadioButton { Text = "Codo Abajo (Elbow-Down)", Location = new Point(188, 78), AutoSize = true };
            grpIk.Controls.Add(_rbElbowUp);
            grpIk.Controls.Add(_rbElbowDown);

            var btnSolveIk = CreateButton("Resolver Cinemática Inversa", new Point(12, 108), new Size(346, 30));
            btnSolveIk.BackColor = Color.FromArgb(0, 120, 215);
            btnSolveIk.Click += (s, e) => SolveInverseFromUi();
            grpIk.Controls.Add(btnSolveIk);

            // 3. Grupo Configuración Geométrica y Topes
            var grpCfg = CreateGroupBox("3. Dimensiones (mm) y Topes (°)", 232);
            _txtL0 = CreateLabeledBox(grpCfg, "L0 (Base):", 12, 24, 108);
            _txtL1 = CreateLabeledBox(grpCfg, "L1 (Brazo):", 131, 24, 108);
            _txtL2 = CreateLabeledBox(grpCfg, "L2 (Anteb.):", 250, 24, 108);

            _txtT1Min = CreateLabeledBox(grpCfg, "θ1 Min:", 12, 74, 80);
            _txtT1Max = CreateLabeledBox(grpCfg, "θ1 Max:", 100, 74, 80);
            _txtT2Min = CreateLabeledBox(grpCfg, "θ2 Min:", 188, 74, 80);
            _txtT2Max = CreateLabeledBox(grpCfg, "θ2 Max:", 276, 74, 80);

            _txtT3Min = CreateLabeledBox(grpCfg, "θ3 Min:", 12, 124, 80);
            _txtT3Max = CreateLabeledBox(grpCfg, "θ3 Max:", 100, 124, 80);

            var btnApplyCfg = CreateButton("Aplicar Parámetros y Topes", new Point(12, 184), new Size(346, 30));
            btnApplyCfg.Click += (s, e) => ApplyConfigurationFromUi();
            grpCfg.Controls.Add(btnApplyCfg);
            // Apilar los 3 grupos de arriba hacia abajo en el panel izquierdo
            grpCfg.Dock = DockStyle.Top;
            grpIk.Dock = DockStyle.Top;
            grpFk.Dock = DockStyle.Top;
            leftPanel.Controls.Add(grpCfg);
            leftPanel.Controls.Add(grpIk);
            leftPanel.Controls.Add(grpFk);

            // Panel derecho: barra de alertas arriba + 2 vistas GDI+ sincronizadas
            _rightContainer = new Panel { Dock = DockStyle.Fill, Padding = new Padding(8) };

            _lblAlertBanner = new Label
            {
                Dock = DockStyle.Top,
                Height = 40,
                TextAlign = ContentAlignment.MiddleLeft,
                Padding = new Padding(10, 0, 10, 0),
                Font = new Font("Segoe UI", 9.5f, FontStyle.Bold),
                BackColor = Color.FromArgb(30, 58, 47),
                ForeColor = Color.LightGreen
            };

            var viewsGrid = new TableLayoutPanel
            {
                Dock = DockStyle.Fill,
                ColumnCount = 2,
                RowCount = 1,
                Padding = new Padding(0, 8, 0, 0)
            };
            viewsGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50f));
            viewsGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50f));

            _topViewPanel = new RobotViewportPanel
            {
                Dock = DockStyle.Fill,
                Margin = new Padding(0, 0, 4, 0),
                DrawCallback = (g, r) => RobotViewRenderer.DrawTopView(g, r, _config, _currentResult, _targetMarker)
            };

            _sideViewPanel = new RobotViewportPanel
            {
                Dock = DockStyle.Fill,
                Margin = new Padding(4, 0, 0, 0),
                DrawCallback = (g, r) => RobotViewRenderer.DrawSideView(g, r, _config, _currentResult, _targetMarker)
            };

            viewsGrid.Controls.Add(_topViewPanel, 0, 0);
            viewsGrid.Controls.Add(_sideViewPanel, 1, 0);

            _rightContainer.Controls.Add(viewsGrid);
            _rightContainer.Controls.Add(_lblAlertBanner);

            Controls.Add(_rightContainer);
            Controls.Add(leftPanel);
        }

        private void ApplyForwardKinematics(JointAngles angles, bool clearTargetMarker)
        {
            try
            {
                _currentResult = _solver.ComputeForward(_config, angles);
                _currentAngles = angles;
                if (clearTargetMarker)
                    _targetMarker = null;

                SyncTrackBarValuesFromAngles();
                UpdateTelemetryAndRedraw();

                if (_currentResult.IsNearSingularity)
                {
                    ShowBanner(
                        $"ADVERTENCIA — Singularidad detectada ({_currentResult.Singularity}): zona mecánica crítica.",
                        isError: false, isWarning: true);
                }
                else
                {
                    ShowBanner("Estado OK — Manipulador dentro del espacio de trabajo seguro.", isError: false, isWarning: false);
                }
            }
            catch (KinematicsException ex)
            {
                ShowBanner("ERROR: " + ex.Message, isError: true, isWarning: false);
            }
        }

        private void SolveInverseFromUi()
        {
            if (!TryParseDouble(_txtIkX.Text, out double x) ||
                !TryParseDouble(_txtIkY.Text, out double y) ||
                !TryParseDouble(_txtIkZ.Text, out double z))
            {
                ShowBanner("ERROR: Ingresa valores numéricos válidos para X, Y y Z.", isError: true, isWarning: false);
                return;
            }

            var target = new Vector3D(x, y, z);
            ElbowConfiguration mode = _rbElbowUp.Checked
                ? ElbowConfiguration.ElbowUp
                : ElbowConfiguration.ElbowDown;

            try
            {
                _currentResult = _solver.ComputeInverse(_config, target, mode);
                _currentAngles = _currentResult.Angles;
                _targetMarker = target;

                SyncTrackBarValuesFromAngles();
                UpdateTelemetryAndRedraw();
                ShowBanner(
                    $"IK Resuelta ({mode}): {_currentAngles} -> {_currentResult.EndEffector3D}",
                    isError: false, isWarning: false);
            }
            catch (KinematicsException ex)
            {
                // Aquí caen TargetOutOfReachException, MechanicalSingularityException y JointLimitExceededException
                ShowBanner("ERROR IK: " + ex.Message, isError: true, isWarning: false);
            }
        }

        private void ApplyConfigurationFromUi()
        {
            try
            {
                if (!TryParseDouble(_txtL0.Text, out double l0) ||
                    !TryParseDouble(_txtL1.Text, out double l1) ||
                    !TryParseDouble(_txtL2.Text, out double l2) ||
                    !TryParseDouble(_txtT1Min.Text, out double t1Min) ||
                    !TryParseDouble(_txtT1Max.Text, out double t1Max) ||
                    !TryParseDouble(_txtT2Min.Text, out double t2Min) ||
                    !TryParseDouble(_txtT2Max.Text, out double t2Max) ||
                    !TryParseDouble(_txtT3Min.Text, out double t3Min) ||
                    !TryParseDouble(_txtT3Max.Text, out double t3Max))
                {
                    ShowBanner("ERROR: Revisa que todas las dimensiones y topes sean números válidos.", isError: true, isWarning: false);
                    return;
                }

                var newConfig = new ArmConfiguration(
                    l0, l1, l2,
                    new JointLimits("Base (θ1)", t1Min, t1Max),
                    new JointLimits("Hombro (θ2)", t2Min, t2Max),
                    new JointLimits("Codo (θ3)", t3Min, t3Max));

                _config = newConfig;
                SyncTrackBarRanges();

                // Asegura que los ángulos actuales entren en los nuevos topes
                JointAngles safeAngles = ClampAnglesToConfig(_currentAngles);
                ApplyForwardKinematics(safeAngles, clearTargetMarker: true);
                ShowBanner("Parámetros geométricos y topes actualizados correctamente.", isError: false, isWarning: false);
            }
            catch (Exception ex)
            {
                ShowBanner("ERROR Configuración: " + ex.Message, isError: true, isWarning: false);
            }
        }

        private void OnSliderChanged(object sender, EventArgs e)
        {
            if (_isUpdatingUi) return;

            var angles = new JointAngles(
                _tbTheta1.Value / (double)TrackBarScale,
                _tbTheta2.Value / (double)TrackBarScale,
                _tbTheta3.Value / (double)TrackBarScale);

            ApplyForwardKinematics(angles, clearTargetMarker: true);
        }

        private void SyncTrackBarRanges()
        {
            _isUpdatingUi = true;
            SetTrackBarRange(_tbTheta1, _config.Theta1Limits);
            SetTrackBarRange(_tbTheta2, _config.Theta2Limits);
            SetTrackBarRange(_tbTheta3, _config.Theta3Limits);
            _isUpdatingUi = false;
        }

        private void SyncTrackBarValuesFromAngles()
        {
            _isUpdatingUi = true;
            SetTrackBarValue(_tbTheta1, _currentAngles.Theta1Deg);
            SetTrackBarValue(_tbTheta2, _currentAngles.Theta2Deg);
            SetTrackBarValue(_tbTheta3, _currentAngles.Theta3Deg);

            _lblT1Val.Text = $"{_currentAngles.Theta1Deg:F1}°";
            _lblT2Val.Text = $"{_currentAngles.Theta2Deg:F1}°";
            _lblT3Val.Text = $"{_currentAngles.Theta3Deg:F1}°";
            _isUpdatingUi = false;
        }

        private void SyncConfigBoxes()
        {
            _txtL0.Text = _config.L0.ToString("F1", CultureInfo.InvariantCulture);
            _txtL1.Text = _config.L1.ToString("F1", CultureInfo.InvariantCulture);
            _txtL2.Text = _config.L2.ToString("F1", CultureInfo.InvariantCulture);
            _txtT1Min.Text = _config.Theta1Limits.MinDeg.ToString("F1", CultureInfo.InvariantCulture);
            _txtT1Max.Text = _config.Theta1Limits.MaxDeg.ToString("F1", CultureInfo.InvariantCulture);
            _txtT2Min.Text = _config.Theta2Limits.MinDeg.ToString("F1", CultureInfo.InvariantCulture);
            _txtT2Max.Text = _config.Theta2Limits.MaxDeg.ToString("F1", CultureInfo.InvariantCulture);
            _txtT3Min.Text = _config.Theta3Limits.MinDeg.ToString("F1", CultureInfo.InvariantCulture);
            _txtT3Max.Text = _config.Theta3Limits.MaxDeg.ToString("F1", CultureInfo.InvariantCulture);
        }

        private void SyncIkInputsWithCurrentPosition()
        {
            if (_currentResult == null) return;
            _txtIkX.Text = _currentResult.EndEffector3D.X.ToString("F2", CultureInfo.InvariantCulture);
            _txtIkY.Text = _currentResult.EndEffector3D.Y.ToString("F2", CultureInfo.InvariantCulture);
            _txtIkZ.Text = _currentResult.EndEffector3D.Z.ToString("F2", CultureInfo.InvariantCulture);
        }

        private void UpdateTelemetryAndRedraw()
        {
            if (_currentResult != null)
            {
                Vector3D p = _currentResult.EndEffector3D;
                _lblTelemetry.Text =
                    $"X={p.X,7:F2}  Y={p.Y,7:F2}  Z={p.Z,7:F2} mm\n" +
                    $"R={_currentResult.EndEffectorRZ.R,7:F2} mm | Alcance: [{_config.MinReach:F0}, {_config.MaxReach:F0}] mm";
            }

            // Redibujar ambas vistas GDI+ al mismo tiempo
            _topViewPanel.Invalidate();
            _sideViewPanel.Invalidate();
        }

        private void ShowBanner(string message, bool isError, bool isWarning)
        {
            _lblAlertBanner.Text = message;
            if (isError)
            {
                _lblAlertBanner.BackColor = Color.FromArgb(95, 28, 28);
                _lblAlertBanner.ForeColor = Color.MistyRose;
            }
            else if (isWarning)
            {
                _lblAlertBanner.BackColor = Color.FromArgb(92, 68, 16);
                _lblAlertBanner.ForeColor = Color.Gold;
            }
            else
            {
                _lblAlertBanner.BackColor = Color.FromArgb(26, 62, 48);
                _lblAlertBanner.ForeColor = Color.LightGreen;
            }
        }

        private JointAngles ClampAnglesToConfig(JointAngles a)
        {
            double t1 = Math.Max(_config.Theta1Limits.MinDeg, Math.Min(_config.Theta1Limits.MaxDeg, a.Theta1Deg));
            double t2 = Math.Max(_config.Theta2Limits.MinDeg, Math.Min(_config.Theta2Limits.MaxDeg, a.Theta2Deg));
            double t3 = Math.Max(_config.Theta3Limits.MinDeg, Math.Min(_config.Theta3Limits.MaxDeg, a.Theta3Deg));
            return new JointAngles(t1, t2, t3);
        }

        private static void SetTrackBarRange(TrackBar tb, JointLimits limits)
        {
            int min = (int)Math.Round(limits.MinDeg * TrackBarScale);
            int max = (int)Math.Round(limits.MaxDeg * TrackBarScale);
            tb.Minimum = min;
            tb.Maximum = Math.Max(min + 1, max);
            tb.TickFrequency = Math.Max(10, (tb.Maximum - tb.Minimum) / 10);
        }

        private static void SetTrackBarValue(TrackBar tb, double angleDeg)
        {
            int val = (int)Math.Round(angleDeg * TrackBarScale);
            tb.Value = Math.Max(tb.Minimum, Math.Min(tb.Maximum, val));
        }

        private static bool TryParseDouble(string text, out double value)
        {
            string clean = (text ?? "").Trim().Replace(',', '.');
            return double.TryParse(clean, NumberStyles.Float, CultureInfo.InvariantCulture, out value)
                && !double.IsNaN(value) && !double.IsInfinity(value);
        }

        // Helpers visuales para mantener BuildUi() limpio
        private static GroupBox CreateGroupBox(string title, int height)
        {
            return new GroupBox
            {
                Text = title,
                Height = height,
                ForeColor = Color.WhiteSmoke,
                Margin = new Padding(0, 0, 0, 8)
            };
        }

        private TrackBar CreateJointSlider(GroupBox parent, string label, int top, out Label valueLabel)
        {
            var titleLabel = new Label
            {
                Text = label,
                Location = new Point(12, top),
                AutoSize = true
            };
            parent.Controls.Add(titleLabel);

            valueLabel = new Label
            {
                Text = "0.0°",
                Location = new Point(282, top),
                Size = new Size(76, 20),
                TextAlign = ContentAlignment.TopRight,
                ForeColor = Color.Gold,
                Font = new Font("Consolas", 9f, FontStyle.Bold)
            };
            parent.Controls.Add(valueLabel);

            var tb = new TrackBar
            {
                AutoSize = false, // Evita que WinForms lo haga de 45px y tape el texto de abajo
                Location = new Point(10, top + 22),
                Size = new Size(348, 28),
                TickStyle = TickStyle.None
            };
            tb.ValueChanged += OnSliderChanged;
            parent.Controls.Add(tb);

            titleLabel.BringToFront();
            valueLabel.BringToFront();
            return tb;
        }

        private static TextBox CreateLabeledBox(GroupBox parent, string caption, int x, int y, int width)
        {
            parent.Controls.Add(new Label { Text = caption, Location = new Point(x, y), AutoSize = true });
            var tb = new TextBox
            {
                Location = new Point(x, y + 18),
                Width = width,
                BackColor = Color.FromArgb(24, 28, 36),
                ForeColor = Color.White,
                BorderStyle = BorderStyle.FixedSingle
            };
            parent.Controls.Add(tb);
            return tb;
        }

        private static Button CreateButton(string text, Point loc, Size size)
        {
            return new Button
            {
                Text = text,
                Location = loc,
                Size = size,
                FlatStyle = FlatStyle.Flat,
                BackColor = Color.FromArgb(55, 65, 81),
                ForeColor = Color.White,
                Cursor = Cursors.Hand
            };
        }
    }
}