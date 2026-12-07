using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using System.Drawing;
using System.Windows.Forms;
using SimuladorBrazoRRR.Exceptions;
using SimuladorBrazoRRR.Models;
using SimuladorBrazoRRR.Planning;

namespace SimuladorBrazoRRR
{
    public partial class Form1
    {
        private readonly List<Waypoint> _waypoints = new List<Waypoint>();
        private List<PlaybackFrame> _playbackFrames = new List<PlaybackFrame>();

        private DataGridView _dgvWaypoints;
        private System.Windows.Forms.Timer _playbackTimer;
        private int _playbackIndex;
        private int _dwellTicksRemaining;

        private void InitializeWaypointPlanner()
        {
            _playbackTimer = new System.Windows.Forms.Timer { Interval = 25 };
            _playbackTimer.Tick += OnPlaybackTick;
            FormClosing += (s, e) => StopPlayback();

            var wpGroup = new GroupBox
            {
                Text = "4. Planificador de Trayectorias (Waypoints) y Persistencia XML",
                Dock = DockStyle.Bottom,
                Height = 230,
                ForeColor = Color.WhiteSmoke,
                Padding = new Padding(8)
            };

            // Barra de botones superior
            var toolbar = new FlowLayoutPanel
            {
                Dock = DockStyle.Top,
                Height = 36,
                FlowDirection = FlowDirection.LeftToRight,
                WrapContents = false
            };

            var btnAdd = CreateToolButton("+ Agregar Pose", Color.FromArgb(46, 125, 50));
            btnAdd.Click += (s, e) => AddCurrentWaypoint();

            var btnUp = CreateToolButton("↑ Subir", Color.FromArgb(55, 65, 81));
            btnUp.Click += (s, e) => MoveSelectedWaypoint(-1);

            var btnDown = CreateToolButton("↓ Bajar", Color.FromArgb(55, 65, 81));
            btnDown.Click += (s, e) => MoveSelectedWaypoint(+1);

            var btnDel = CreateToolButton("Eliminar", Color.FromArgb(140, 45, 45));
            btnDel.Click += (s, e) => DeleteSelectedWaypoint();

            var btnClear = CreateToolButton("Limpiar", Color.FromArgb(90, 45, 45));
            btnClear.Click += (s, e) => ClearWaypoints();

            var btnPlay = CreateToolButton("▶ Reproducir", Color.FromArgb(0, 120, 215));
            btnPlay.Click += (s, e) => StartPlayback();

            var btnStop = CreateToolButton("■ Detener", Color.FromArgb(150, 95, 20));
            btnStop.Click += (s, e) => StopPlayback();

            var btnSaveXml = CreateToolButton("Guardar XML", Color.FromArgb(65, 85, 115));
            btnSaveXml.Click += (s, e) => SaveRoutineToXml();

            var btnLoadXml = CreateToolButton("Cargar XML", Color.FromArgb(65, 85, 115));
            btnLoadXml.Click += (s, e) => LoadRoutineFromXml();

            toolbar.Controls.AddRange(new Control[]
            {
                btnAdd, btnUp, btnDown, btnDel, btnClear, btnPlay, btnStop, btnSaveXml, btnLoadXml
            });

            // Tabla DataGridView de Waypoints
            _dgvWaypoints = new DataGridView
            {
                Dock = DockStyle.Fill,
                ReadOnly = true,
                AllowUserToAddRows = false,
                AllowUserToDeleteRows = false,
                SelectionMode = DataGridViewSelectionMode.FullRowSelect,
                MultiSelect = false,
                RowHeadersVisible = false,
                AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.Fill,
                BackgroundColor = Color.FromArgb(24, 28, 36),
                GridColor = Color.FromArgb(50, 58, 70),
                BorderStyle = BorderStyle.FixedSingle,
                EnableHeadersVisualStyles = false
            };

            _dgvWaypoints.ColumnHeadersDefaultCellStyle.BackColor = Color.FromArgb(40, 48, 60);
            _dgvWaypoints.ColumnHeadersDefaultCellStyle.ForeColor = Color.WhiteSmoke;
            _dgvWaypoints.ColumnHeadersDefaultCellStyle.Font = new Font("Segoe UI", 8.5f, FontStyle.Bold);
            _dgvWaypoints.DefaultCellStyle.BackColor = Color.FromArgb(28, 33, 42);
            _dgvWaypoints.DefaultCellStyle.ForeColor = Color.WhiteSmoke;
            _dgvWaypoints.DefaultCellStyle.SelectionBackColor = Color.FromArgb(0, 100, 180);

            _dgvWaypoints.Columns.Add("colIdx", "#");
            _dgvWaypoints.Columns.Add("colName", "Nombre");
            _dgvWaypoints.Columns.Add("colT1", "θ1 (°)");
            _dgvWaypoints.Columns.Add("colT2", "θ2 (°)");
            _dgvWaypoints.Columns.Add("colT3", "θ3 (°)");
            _dgvWaypoints.Columns.Add("colX", "X (mm)");
            _dgvWaypoints.Columns.Add("colY", "Y (mm)");
            _dgvWaypoints.Columns.Add("colZ", "Z (mm)");
            _dgvWaypoints.Columns.Add("colElbow", "Codo");
            _dgvWaypoints.Columns.Add("colDwell", "Pausa (ms)");
            _dgvWaypoints.Columns["colIdx"].FillWeight = 40;

            _dgvWaypoints.CellDoubleClick += (s, e) =>
            {
                if (e.RowIndex >= 0 && e.RowIndex < _waypoints.Count)
                {
                    StopPlayback();
                    ApplyForwardKinematics(_waypoints[e.RowIndex].ToJointAngles(), clearTargetMarker: true);
                    SyncIkInputsWithCurrentPosition();
                }
            };

            wpGroup.Controls.Add(_dgvWaypoints);
            wpGroup.Controls.Add(toolbar);

            // Al agregarlo con Dock.Bottom a _rightContainer, WinForms acomoda arriba alertas,
            // abajo waypoints y al centro las dos vistas GDI+ sin encimarse
            _rightContainer.Controls.Add(wpGroup);
        }

        private void AddCurrentWaypoint()
        {
            if (_currentResult == null) return;

            var wp = new Waypoint
            {
                Name = "WP-" + (_waypoints.Count + 1),
                Theta1Deg = Math.Round(_currentAngles.Theta1Deg, 2),
                Theta2Deg = Math.Round(_currentAngles.Theta2Deg, 2),
                Theta3Deg = Math.Round(_currentAngles.Theta3Deg, 2),
                X = Math.Round(_currentResult.EndEffector3D.X, 2),
                Y = Math.Round(_currentResult.EndEffector3D.Y, 2),
                Z = Math.Round(_currentResult.EndEffector3D.Z, 2),
                ElbowMode = _currentAngles.Theta3Deg <= 0 ? ElbowConfiguration.ElbowUp : ElbowConfiguration.ElbowDown,
                DwellMs = 300
            };

            _waypoints.Add(wp);
            RefreshWaypointsGrid(_waypoints.Count - 1);
            ShowBanner($"Waypoint '{wp.Name}' agregado ({wp.X:F1}, {wp.Y:F1}, {wp.Z:F1}) mm.", false, false);
        }

        private void MoveSelectedWaypoint(int delta)
        {
            int idx = GetSelectedWaypointIndex();
            int targetIdx = idx + delta;
            if (idx < 0 || targetIdx < 0 || targetIdx >= _waypoints.Count) return;

            StopPlayback();
            Waypoint item = _waypoints[idx];
            _waypoints.RemoveAt(idx);
            _waypoints.Insert(targetIdx, item);
            RefreshWaypointsGrid(targetIdx);
        }

        private void DeleteSelectedWaypoint()
        {
            int idx = GetSelectedWaypointIndex();
            if (idx < 0) return;

            StopPlayback();
            _waypoints.RemoveAt(idx);
            RefreshWaypointsGrid(Math.Min(idx, _waypoints.Count - 1));
        }

        private void ClearWaypoints()
        {
            StopPlayback();
            _waypoints.Clear();
            RefreshWaypointsGrid(-1);
            ShowBanner("Lista de waypoints limpiada.", false, false);
        }

        private void StartPlayback()
        {
            if (_waypoints.Count < 2)
            {
                ShowBanner("Agrega al menos 2 waypoints para reproducir una trayectoria.", true, false);
                return;
            }

            try
            {
                // Validar que todos los puntos respeten los topes actuales antes de mover el brazo
                foreach (Waypoint wp in _waypoints)
                {
                    _solver.ValidateJointLimits(_config, wp.ToJointAngles());
                }

                _playbackFrames = TrajectoryInterpolator.BuildFrames(_waypoints, stepsPerSegment: 20);
                _playbackIndex = 0;
                _dwellTicksRemaining = 0;
                _playbackTimer.Start();
                ShowBanner($"Reproduciendo trayectoria de {_waypoints.Count} waypoints...", false, false);
            }
            catch (KinematicsException ex)
            {
                ShowBanner("No se puede reproducir: " + ex.Message, true, false);
            }
        }

        private void StopPlayback()
        {
            if (_playbackTimer != null && _playbackTimer.Enabled)
            {
                _playbackTimer.Stop();
                ShowBanner("Reproducción detenida.", false, false);
            }
        }

        private void OnPlaybackTick(object sender, EventArgs e)
        {
            if (_playbackFrames == null || _playbackIndex >= _playbackFrames.Count)
            {
                _playbackTimer.Stop();
                ShowBanner("Trayectoria completada con éxito.", false, false);
                return;
            }

            if (_dwellTicksRemaining > 0)
            {
                _dwellTicksRemaining--;
                return;
            }

            PlaybackFrame frame = _playbackFrames[_playbackIndex];
            ApplyForwardKinematics(frame.Angles, clearTargetMarker: true);

            if (frame.WaypointIndex >= 0 && frame.WaypointIndex < _dgvWaypoints.Rows.Count)
            {
                _dgvWaypoints.ClearSelection();
                _dgvWaypoints.Rows[frame.WaypointIndex].Selected = true;
            }

            if (frame.DwellMs > 0)
                _dwellTicksRemaining = frame.DwellMs / _playbackTimer.Interval;

            _playbackIndex++;
        }

        private void SaveRoutineToXml()
        {
            using (var dlg = new SaveFileDialog())
            {
                dlg.Title = "Guardar Rutina del Brazo Robótico";
                dlg.Filter = "Archivos XML (*.xml)|*.xml";
                dlg.FileName = "rutina_brazo.xml";

                if (dlg.ShowDialog() != DialogResult.OK) return;

                try
                {
                    WaypointRoutine routine = WaypointRoutine.FromCurrentState(_config, _waypoints);
                    XmlRoutineSerializer.Save(dlg.FileName, routine);
                    ShowBanner("Rutina guardada en XML: " + dlg.FileName, false, false);
                }
                catch (Exception ex)
                {
                    ShowBanner("ERROR al guardar XML: " + ex.Message, true, false);
                }
            }
        }

        private void LoadRoutineFromXml()
        {
            using (var dlg = new OpenFileDialog())
            {
                dlg.Title = "Cargar Rutina XML del Brazo Robótico";
                dlg.Filter = "Archivos XML (*.xml)|*.xml";

                if (dlg.ShowDialog() != DialogResult.OK) return;

                try
                {
                    StopPlayback();
                    WaypointRoutine routine = XmlRoutineSerializer.Load(dlg.FileName);
                    ArmConfiguration loadedConfig = routine.ToArmConfiguration();

                    // Validar que todos los waypoints del XML sean seguros con la geometría cargada
                    foreach (Waypoint wp in routine.Waypoints)
                    {
                        _solver.ValidateJointLimits(loadedConfig, wp.ToJointAngles());
                    }

                    _config = loadedConfig;
                    _waypoints.Clear();
                    _waypoints.AddRange(routine.Waypoints);

                    SyncConfigBoxes();
                    SyncTrackBarRanges();
                    RefreshWaypointsGrid(_waypoints.Count > 0 ? 0 : -1);

                    if (_waypoints.Count > 0)
                        ApplyForwardKinematics(_waypoints[0].ToJointAngles(), clearTargetMarker: true);
                    else
                        ApplyForwardKinematics(ClampAnglesToConfig(_currentAngles), clearTargetMarker: true);

                    SyncIkInputsWithCurrentPosition();
                    ShowBanner($"Rutina XML cargada ({_waypoints.Count} waypoints): {dlg.FileName}", false, false);
                }
                catch (Exception ex)
                {
                    ShowBanner("ERROR al cargar XML: " + ex.Message, true, false);
                }
            }
        }

        private int GetSelectedWaypointIndex()
        {
            if (_dgvWaypoints.SelectedRows.Count == 0) return -1;
            return _dgvWaypoints.SelectedRows[0].Index;
        }

        private void RefreshWaypointsGrid(int selectIndex)
        {
            _dgvWaypoints.Rows.Clear();
            for (int i = 0; i < _waypoints.Count; i++)
            {
                Waypoint wp = _waypoints[i];
                _dgvWaypoints.Rows.Add(
                    i + 1,
                    wp.Name,
                    wp.Theta1Deg.ToString("F1"),
                    wp.Theta2Deg.ToString("F1"),
                    wp.Theta3Deg.ToString("F1"),
                    wp.X.ToString("F1"),
                    wp.Y.ToString("F1"),
                    wp.Z.ToString("F1"),
                    wp.ElbowMode.ToString(),
                    wp.DwellMs);
            }

            if (selectIndex >= 0 && selectIndex < _dgvWaypoints.Rows.Count)
            {
                _dgvWaypoints.ClearSelection();
                _dgvWaypoints.Rows[selectIndex].Selected = true;
            }
        }

        private static Button CreateToolButton(string text, Color backColor)
        {
            return new Button
            {
                Text = text,
                AutoSize = true,
                Height = 28,
                FlatStyle = FlatStyle.Flat,
                BackColor = backColor,
                ForeColor = Color.White,
                Margin = new Padding(0, 0, 6, 0),
                Cursor = Cursors.Hand
            };
        }
    }
}