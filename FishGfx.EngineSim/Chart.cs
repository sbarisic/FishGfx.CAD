namespace FishGfx.EngineSim;

internal sealed partial class Simulator
{
    static readonly string[] Plots = ["Lift", "Height", "Compress", "Speed", "Accel", "Spring", "Required", "RPM sweep", "Piston", "Inertia", "Gap"];
    void Chart()
    {
        float x = 81, y = bottom + 53, w = width - 111, h = 141;
        Rect(0, bottom, width, 235, Panel);
        for (int j = 0; j < Plots.Length; j++)
            if (Button(13 + j * 96, bottom + 9, 92, Plots[j], plot == j)) plot = j;
        string unit = plot switch { 3 => "m/s", 4 => "m/s2", 5 or 6 or 7 or 9 => ForceUnit, _ => "mm" };
        bool pairs = plot == 8 && display == 4;
        Label(width - 15, bottom + 13, pairs ? "1+4 solid   2+3 dashed   /   mm" :
            plot == 7 ? "Min / max required  [" + unit + "]   vs RPM" :
            display == 4 ? "CYL 1   IN solid   EX dashed   /   " + unit :
            manual ? "Cycle preview   /   drag to resume" : "CRANK ANGLE   /   " + unit, Ink, 16, 1);
        bool sweep = plot == 7;
        if (click && Hit(x, y - 5, w, h + 29)) dragging = "chart";
        if (dragging == "chart")
        {
            double ratio = Math.Clamp((mouse.X - x) / w, 0, 1);
            playing = manual = false;
            if (sweep)
            {
                double rpm = Math.Round(config.SweepFrom + (config.SweepTo - config.SweepFrom) * ratio, 1);
                if (rpm != config.Rpm) Change(() => config.Rpm = rpm);
            }
            else angle = Math.Min(719.9, Math.Round(ratio * 720, 1));
        }
        double? Value(int j, int k)
        {
            var trace = cycle.Traces[j % 2 == 0 ? First : Second];
            if (sweep)
            {
                if (trace.Sweep.Length == 0) return null;
                return (j < 2 ? trace.Sweep[k].Minimum : trace.Sweep[k].Maximum) * Unit;
            }
            var st = trace.States[k];
            return plot switch
            {
                0 => st.Lift,
                1 => st.Height,
                2 => st.Compression,
                3 => st.Velocity,
                4 => st.Acceleration,
                5 => st.SpringN * Unit,
                6 => st.RequiredN * Unit,
                8 => cycle.Piston[j == 0 ? k : (k + CycleSolver.Count / 4) % CycleSolver.Count].Drop,
                9 => st.InertiaN * Unit,
                _ => st.PistonGap
            };
        }
        int count = sweep ? 81 : CycleSolver.Count;
        int lines = sweep ? 4 : plot == 8 && !pairs ? 1 : 2;
        double min = 0, max = 0;
        bool any = false;
        for (int j = 0; j < lines; j++)
            for (int k = 0; k < count; k++)
                if (Value(j, k) is double value)
                {
                    min = Math.Min(min, value);
                    max = Math.Max(max, value);
                    any = true;
                }
        if (max == min) max++;
        float Y(double val) => y + h - (float)((val - min) / (max - min)) * h;
        for (int k = 0; k <= 4; k++)
        {
            double value = min + (max - min) * k / 4;
            Line(x, Y(value), x + w, Y(value), Surface);
            Label(x - 10, Y(value) - 9, F(value, "0.##"), Ink, 14, 1);
        }
        for (int k = 0; k <= 8; k++)
        {
            float xx = x + w * k / 8;
            Line(xx, y, xx, y + h, k % 2 == 0 ? Rule : Surface);
            Label(xx, y + h + 9, sweep ? F(config.SweepFrom + (config.SweepTo - config.SweepFrom) * k / 8, "0") :
                (k * 90).ToString(), Ink, 15, .5f);
        }
        Line(x, Y(0), x + w, Y(0), Ink);
        for (int j = 0; j < lines; j++)
        {
            C color = j % 2 == 0 ? Amber : Ink;
            int n = sweep ? (count - 1) * 12 : (int)(w * scale);
            float? previous = null;
            for (int k = 0; k <= n; k++)
            {
                int idx = sweep ? k / 12 : (int)((long)k * count / n) % count;
                double? value = Value(j, idx);
                if (sweep && k % 12 != 0) value += (Value(j, idx + 1) - value) * (k % 12) / 12;
                float xx = x + w * k / n;
                if (value is double v)
                {
                    float yy = Y(v);
                    if (previous is float prev && !(j % 2 == 1 && k % 10 < 3))
                        Line(xx - w / n, prev, xx, yy, (plot == 6 || sweep || plot == 10) && v < 0 ? Red : color, j >= 2 ? 1 : 2);
                    previous = yy;
                }
                else previous = null;
            }
            var cam = (j == 0 ? First : Second) < 2 ? config.Intake.Cam : config.Exhaust.Cam;
            if (plot == 0 && cam.Samples != null)
                foreach (var sample in cam.Samples)
                    Circle(x + w * (float)CycleSolver.Wrap(sample.X - cam.Advance) / 720, Y(sample.Y), 2, color);
        }
        double fraction = sweep ? (config.Rpm - config.SweepFrom) / (config.SweepTo - config.SweepFrom) : angle / 720;
        if (fraction is >= 0 and <= 1 && (!manual || sweep))
        {
            float mark = x + w * (float)fraction;
            Line(mark, y - 4, mark, y + h, Highlight, 1.5f);
            Circle(mark, y - 3, 4, Highlight);
        }
        if (!any) Label(x + w / 2, y + 52, plot == 10 ? "Enter TDC gap, inclination and pocket depth under Rod" :
            "Supply the missing load data or load the illustrative demo", Ink, 18, .5f);
    }
}
