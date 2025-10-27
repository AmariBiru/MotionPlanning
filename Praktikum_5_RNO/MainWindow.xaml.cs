using OxyPlot;
using OxyPlot.Axes;
using OxyPlot.Series;
using System;
using System.Collections.Generic;          // <- needed for List<>
using System.Windows;
using System.Windows.Threading;
using static System.Runtime.InteropServices.JavaScript.JSType;

namespace Praktikum_5_RNO
{
    public partial class MainWindow : Window
    {
        private PlotModel model;
        private LineSeries armSeries;
        private LineSeries trailSeries;
        private List<LineSeries> ghostArms = new List<LineSeries>();
        private LineSeries segment1, segment2, segment3;
        private DispatcherTimer timer;
        private double[] qxArray, qyArray, orientasiArray;
        private int space = 0; // 0 = joint space, 1 = workspace
        // Motion data
        private double[] teta1Array, teta2Array, teta3Array;
        private int n = 0;
        private int totalPoints = 0;
        private double totalTime = 0;
        private int jenis = 0;  // 0 = Time/Path, 1 = Time/Track

        public MainWindow()
        {
            InitializeComponent();
            InitializePlot();

            timer = new DispatcherTimer();
            timer.Tick += Timer_Tick;
        }

        private void InitializePlot()
        {
            model = new PlotModel { Title = "Robot Motion Area" };

            // X axis
            model.Axes.Add(new LinearAxis
            {
                Position = AxisPosition.Bottom,
                Minimum = -30,
                Maximum = 30,
                MajorStep = 5,
                MinorStep = 1,
                AxislineStyle = LineStyle.Solid,
                AxislineColor = OxyColors.Black,
                Title = "X (cm)",
                MajorGridlineStyle = LineStyle.Solid,
                MinorGridlineStyle = LineStyle.Dot,
                MajorGridlineColor = OxyColors.LightGray,
                MinorGridlineColor = OxyColors.LightGray
            });

            // Y axis (example: 0..60)
            model.Axes.Add(new LinearAxis
            {
                Position = AxisPosition.Left,
                Minimum = 0,
                Maximum = 60,
                MajorStep = 10,
                MinorStep = 2,
                AxislineStyle = LineStyle.Solid,
                AxislineColor = OxyColors.Black,
                Title = "Y (cm)",
                MajorGridlineStyle = LineStyle.Solid,
                MinorGridlineStyle = LineStyle.Dot,
                MajorGridlineColor = OxyColors.LightGray,
                MinorGridlineColor = OxyColors.LightGray
            });

            // Current arm (dark)
            armSeries = new LineSeries
            {
                Color = OxyColors.DarkGray,
                StrokeThickness = 3,
                Title = "Current Arm"
            };
            model.Series.Add(armSeries);

            // Trail (red points)
            trailSeries = new LineSeries
            {
                Color = OxyColors.Red,
                StrokeThickness = 2,
                Title = "End Effector Trail",
                LineStyle = LineStyle.Solid,
                MarkerType = MarkerType.Circle,
                MarkerSize = 2,
                MarkerFill = OxyColors.Red
            };
            model.Series.Add(trailSeries);

            // Separate colored segments for current arm
            segment1 = new LineSeries { Color = OxyColors.Blue, StrokeThickness = 3 };
            segment2 = new LineSeries { Color = OxyColors.Green, StrokeThickness = 3 };
            segment3 = new LineSeries { Color = OxyColors.Orange, StrokeThickness = 3 };

            model.Series.Add(segment1);
            model.Series.Add(segment2);
            model.Series.Add(segment3);

            plotView.Model = model;
        }

        // ArmDraw expects angles in DEGREES (converts to radians internally)
        private void ArmDraw(double degT1, double degT2, double degT3)
        {
            // read link lengths from UI (safe parse)
            if (!double.TryParse(txtA1.Text, out double a1)) a1 = 100;
            if (!double.TryParse(txtA2.Text, out double a2)) a2 = 80;
            if (!double.TryParse(txtA3.Text, out double a3)) a3 = 60;

            // convert degrees -> radians
            double t1 = degT1 * Math.PI / 180.0;
            double t2 = degT2 * Math.PI / 180.0;
            double t3 = degT3 * Math.PI / 180.0;

            // forward kinematics
            double kx = a1 * Math.Cos(t1);
            double ky = a1 * Math.Sin(t1);

            double px = kx + a2 * Math.Cos(t1 + t2);
            double py = ky + a2 * Math.Sin(t1 + t2);

            double qx = px + a3 * Math.Cos(t1 + t2 + t3);
            double qy = py + a3 * Math.Sin(t1 + t2 + t3);

            // --- create ghost arm (semi-transparent) ---
            var ghost = new LineSeries
            {
                Color = OxyColor.FromAColor(60, OxyColors.SkyBlue), // translucent
                StrokeThickness = 1.2,
                LineStyle = LineStyle.Solid
            };
            ghost.Points.Add(new DataPoint(0, 0));
            ghost.Points.Add(new DataPoint(kx, ky));
            ghost.Points.Add(new DataPoint(px, py));
            ghost.Points.Add(new DataPoint(qx, qy));

            model.Series.Add(ghost);
            ghostArms.Add(ghost);

            // --- update current arm with 3 colored segments ---
            segment1.Points.Clear();
            segment1.Points.Add(new DataPoint(0, 0));
            segment1.Points.Add(new DataPoint(kx, ky));

            segment2.Points.Clear();
            segment2.Points.Add(new DataPoint(kx, ky));
            segment2.Points.Add(new DataPoint(px, py));

            segment3.Points.Clear();
            segment3.Points.Add(new DataPoint(px, py));
            segment3.Points.Add(new DataPoint(qx, qy));

            // --- append to trail (end-effector path) ---
            trailSeries.Points.Add(new DataPoint(qx, qy));

            // limit number of ghost arms to avoid memory blow-up
            const int maxGhost = 120;
            if (ghostArms.Count > maxGhost)
            {
                var oldest = ghostArms[0];
                model.Series.Remove(oldest);
                ghostArms.RemoveAt(0);
            }

            model.InvalidatePlot(true);
        }

        private void btnClearPath_Click(object sender, RoutedEventArgs e)
        {
            // Clear the end-effector trail
            trailSeries.Points.Clear();

            // Remove and clear ghost arms
            foreach (var g in ghostArms)
                model.Series.Remove(g);
            ghostArms.Clear();

            // Clear current arm segments
            segment1.Points.Clear();
            segment2.Points.Clear();
            segment3.Points.Clear();

            model.InvalidatePlot(true);
        }


        private void InverseKinematic1(double iqx, double iqy, double iorientasi)
        {
            double radOrientasi = iorientasi * Math.PI / 180.0;
            if (!double.TryParse(txtA1.Text, out double a1)) a1 = 100;
            if (!double.TryParse(txtA2.Text, out double a2)) a2 = 80;
            if (!double.TryParse(txtA3.Text, out double a3)) a3 = 60;

            double ipx = iqx - a3 * Math.Cos(radOrientasi);
            double ipy = iqy - a3 * Math.Sin(radOrientasi);

            double teta2 = (Math.Pow(ipx, 2) + Math.Pow(ipy, 2) - Math.Pow(a1, 2) - Math.Pow(a2, 2)) /
                           (2 * a1 * a2);
            teta2 = Math.Clamp(teta2, -1.0, 1.0);
            teta2 = Math.Acos(teta2);

            double teta1 = (a2 * Math.Sin(teta2)) / (a1 + a2 * Math.Cos(teta2));
            teta1 = Math.Atan2(ipy, ipx) - Math.Atan(teta1);

            teta1 *= 180.0 / Math.PI;
            teta2 *= 180.0 / Math.PI;

            double teta3 = iorientasi - teta2 - teta1;

            teta1 = Math.Clamp(teta1, 0, 180);
            teta2 = Math.Clamp(teta2, 0, 180);
            teta3 = Math.Clamp(teta3, 0, 180);

            ArmDraw(teta1, teta2, teta3);
        }

        // Calculate button: fill teta arrays and listbox
        private void btnCalculate_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                space = 0;

                totalPoints = Math.Max(1, int.Parse(txtTitik.Text)); // ensure >=1

                double t1_0 = double.Parse(txtInit1.Text);
                double t2_0 = double.Parse(txtInit2.Text);
                double t3_0 = double.Parse(txtInit3.Text);

                double t1_1 = double.Parse(txtFinal1.Text);
                double t2_1 = double.Parse(txtFinal2.Text);
                double t3_1 = double.Parse(txtFinal3.Text);

                lbJointList.Items.Clear();
                teta1Array = new double[totalPoints + 1];
                teta2Array = new double[totalPoints + 1];
                teta3Array = new double[totalPoints + 1];

                for (int i = 0; i <= totalPoints; i++)
                {
                    double alpha = (double)i / totalPoints;
                    teta1Array[i] = t1_0 + (t1_1 - t1_0) * alpha;
                    teta2Array[i] = t2_0 + (t2_1 - t2_0) * alpha;
                    teta3Array[i] = t3_0 + (t3_1 - t3_0) * alpha;

                    lbJointList.Items.Add($"{i,3} | {teta1Array[i],6:0.0} | {teta2Array[i],6:0.0} | {teta3Array[i],6:0.0}");
                }

                MessageBox.Show("Joint interpolation complete!", "Success", MessageBoxButton.OK, MessageBoxImage.Information);
            }
            catch (Exception ex)
            {
                MessageBox.Show("Error in Calculate: " + ex.Message, "Input Error", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }
        private void btnWorkCalculate_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                int n = int.Parse(txtTitik.Text);

                double qx0 = double.Parse(txtWorkInit1.Text);
                double qy0 = double.Parse(txtWorkInit2.Text);
                double ori0 = double.Parse(txtWorkInit3.Text);

                double qx1 = double.Parse(txtWorkFinal1.Text);
                double qy1 = double.Parse(txtWorkFinal2.Text);
                double ori1 = double.Parse(txtWorkFinal3.Text);

                lbWorkList.Items.Clear();

                // use global arrays so Timer_Tick and InverseKinematic1 can access them
                qxArray = new double[n + 1];
                qyArray = new double[n + 1];
                orientasiArray = new double[n + 1];

                for (int i = 0; i <= n; i++)
                {
                    double alpha = (double)i / n;
                    qxArray[i] = qx0 + (qx1 - qx0) * alpha;
                    qyArray[i] = qy0 + (qy1 - qy0) * alpha;
                    orientasiArray[i] = ori0 + (ori1 - ori0) * alpha;

                    lbWorkList.Items.Add($"{i,3} | {qxArray[i],6:0.0} | {qyArray[i],6:0.0} | {orientasiArray[i],6:0.0}");
                }


                MessageBox.Show("Workspace interpolation complete!", "Success", MessageBoxButton.OK, MessageBoxImage.Information);
            }
            catch (Exception ex)
            {
                MessageBox.Show("Error: " + ex.Message, "Input Error", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }

        // Run button: starts the timer (mimics OnBnClickedButton3)
        private void btnRun_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                space = 0;

                if (teta1Array == null || teta1Array.Length == 0)
                {
                    MessageBox.Show("Please press Calculate first to generate trajectory.", "Run", MessageBoxButton.OK, MessageBoxImage.Information);
                    return;
                }

                // totalTime and totalPoints
                totalTime = double.Parse(txtWaktu.Text);    // treat as milliseconds (like SetTimer)
                totalPoints = teta1Array.Length - 1;

                n = 0;

                // jenis from radio buttons (rbTimePath / rbTimeTrack)
                jenis = (rbTimePath.IsChecked == true) ? 0 : 1;

                double interval = (jenis == 0) ? totalTime : (totalTime / (double)totalPoints);

                // sanity: interval must be > 0
                if (interval <= 0) interval = 100; // default 100 ms

                timer.Interval = TimeSpan.FromMilliseconds(interval);
                timer.Start();
            }
            catch (Exception ex)
            {
                MessageBox.Show("Error in Run: " + ex.Message, "Run Error", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }
        private void btnWorkRun_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                if (qxArray == null || qxArray.Length == 0)
                {
                    MessageBox.Show("Please press Work Calculate first.", "Run", MessageBoxButton.OK, MessageBoxImage.Information);
                    return;
                }

                n = 0;
                space = 1; // workspace mode

                int totalPoints = qxArray.Length - 1;
                double totalTime = double.Parse(txtWaktu.Text);

                // interval in milliseconds
                double interval = (rbTimePath.IsChecked == true) ? totalTime : (totalTime / totalPoints);
                if (interval <= 0) interval = 100;

                timer.Interval = TimeSpan.FromMilliseconds(interval);
                timer.Start();
            }
            catch (Exception ex)
            {
                MessageBox.Show("Error in Work Run: " + ex.Message, "Run Error", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }


        // Timer tick: animate
        private void Timer_Tick(object sender, EventArgs e)
        {
            try
            {
                if (space == 0 && teta1Array != null)
                {
                    ArmDraw(teta1Array[n], teta2Array[n], teta3Array[n]);
                }
                else if (space == 1 && qxArray != null)
                {
                    InverseKinematic1(qxArray[n], qyArray[n], orientasiArray[n]);
                }

                n++;

                if ((space == 0 && n > totalPoints) || (space == 1 && n > qxArray.Length - 1))
                    timer.Stop();
            }
            catch
            {
                timer.Stop();
            }
        }
    }
}
