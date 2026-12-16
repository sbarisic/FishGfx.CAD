namespace FishGfx.EngineSim;

internal sealed partial class Simulator
{
    void Editor()
    {
        Rect(0, 60, Left, bottom - 60, Panel);
        Label(14, 72, "01   SETUP", Ink, 17);
        if (Button(13, 100, 127, "Intake", bank == 0)) bank = 0;
        if (Button(144, 100, 127, "Exhaust", bank == 1)) bank = 1;
        if (Button(13, 132, 127, "Setup A", variant == 0)) variant = 0;
        if (Button(144, 132, 127, "Setup B", variant == 1)) variant = 1;
        string[] tabs = ["Parts", "Cam", "Load", "Gaps", "Rod", "I4"];
        float tabX = 13;
        for (int i = 0; i < tabs.Length; i++)
        {
            float tabWidth = 12 + tabs[i].Length * 8;
            if (Button(tabX, 174, tabWidth, tabs[i], tab == i)) tab = i;
            tabX += tabWidth + 3;
        }
        float y = 217;
        void Note(string line, C? color = null)
        {
            Label(14, y, line, color ?? Ink, 15);
            y += 22;
        }
        void Row(string name, double? value, Action<double?> setter)
        {
            Label(14, y + 4, name, Ink);
            Field(180, y, 91, name, value, setter);
            y += 32;
        }
        void Option(string caption, Action action, bool on = false)
        {
            if (Button(13, y, 258, caption, on)) action();
            y += 34;
        }
        var v = Active;
        var p = Pair;
        var cam = p.Cam;
        switch (tab)
        {
            case 0:
                Option("Retainer   /   " + (v.Replacement ? "Replacement" : "Original"), () => Change(() =>
                {
                    v.Replacement = !v.Replacement;
                    v.RetainerGrams = v.MeasuredHeight = v.GuideGap = v.SealGap = null;
                    v.Offset = 0;
                }));
                Option("Spring     /   " + (v.Dbilas ? "dbilas" : "Original"), () => Change(() =>
                {
                    v.Dbilas = !v.Dbilas;
                    v.Loads = null;
                    v.SpringGrams = v.BindHeight = v.Rate = null;
                }));
                Option("Lower locator   /   " + (v.Locator ? "1.2 mm" : "Off"), () => Change(() =>
                {
                    v.Locator = !v.Locator;
                    v.MeasuredHeight = null;
                }), v.Locator);
                Row("Seat offset mm", v.Offset, n => { v.Offset = n ?? 0; v.MeasuredHeight = null; });
                Row("Height override mm", v.MeasuredHeight, n => v.MeasuredHeight = n);
                PartsReadout(v, y);
                break;
            case 1:
                Note("BOTH SETUPS  /  CRANK DEGREES", Amber);
                Row("VVT advance", cam.Advance, n => cam.Advance = n ?? 0);
                Row("Threshold mm", config.Threshold, n => config.Threshold = n ?? 0);
                if (cam.Samples == null)
                {
                    Row("Open", cam.Open, n => cam.Open = n ?? 0);
                    Row("Peak", cam.Peak, n => cam.Peak = n ?? 0);
                    Row("Close", cam.Close, n => cam.Close = n ?? 0);
                    Row("Peak lift mm", cam.Lift, n => cam.Lift = n ?? 0);
                    Row("Rise shape", cam.RiseShape, n => cam.RiseShape = n ?? 0);
                    Row("Fall shape", cam.FallShape, n => cam.FallShape = n ?? 0);
                    Note(config.Engine == null ? "Quintic  /  illustrative" : "Quintic / phase estimated", Ink);
                    Note("Shape range -0.95 to +0.95");
                }
                else
                {
                    Note($"{cam.Samples.Length} measured points");
                    Row("Smooth radius", cam.SmoothDegrees, n => cam.SmoothDegrees = n ?? 2);
                    Option("Use generated profile", () => Change(() => cam.Samples = null));
                    Note("Dots show imported lift.");
                }
                Option("Import cam CSV", () => FileAction("Cam"));
                Note("crank_deg,lift_mm");
                Note("0 = overlap TDC   +VVT earlier");
                break;
            case 2:
                if (v.Loads == null) Row("Rate N/mm", v.Rate, n => v.Rate = n);
                else Option($"Use rate  /  {v.Loads.Length} CSV rows", () => Change(() => v.Loads = null));
                Option("Import spring CSV", () => FileAction("Spring"));
                Note("height_mm,force_n");
                Row("Valve g", v.ValveGrams, n => v.ValveGrams = n);
                Row("Collets g", v.ColletGrams, n => v.ColletGrams = n);
                Row("Spring g", v.SpringGrams, n => v.SpringGrams = n);
                Row("Active fraction", v.SpringFraction, n => v.SpringFraction = n ?? 1.0 / 3);
                Row("Follower eq. g", v.FollowerGrams, n => v.FollowerGrams = n ?? 0);
                Row("Density g/cm3", v.Density, n => v.Density = n);
                Row("Retainer g", v.RetainerGrams, n => v.RetainerGrams = n);
                Note("Entered mass overrides density.");
                Row("Sweep from RPM", config.SweepFrom, n => config.SweepFrom = n ?? 0);
                Row("Sweep to RPM", config.SweepTo, n => config.SweepTo = n ?? 0);
                Option("Display force   /   " + ForceUnit, () => kgf = !kgf);
                break;
            case 3:
                Note("CLOSED MEASUREMENTS  /  mm", Amber);
                Row("Coil-bind height", v.BindHeight, n => v.BindHeight = n);
                Row("Seal gap", v.SealGap, n => v.SealGap = n);
                Row("Guide gap", v.GuideGap, n => v.GuideGap = n);
                y += 9;
                Note("MINIMUM CLEARANCES  /  mm", Amber);
                Row("Bind margin", v.MinBind, n => v.MinBind = n);
                Row("Seal / guide", v.MinGap, n => v.MinGap = n);
                Row("Straight radial", v.MinRadial, n => v.MinRadial = n);
                Note("Red indicates interference");
                Note("or below the entered limit.");
                Note("Root gap assumes a square");
                Note("spring edge at the given ID.");
                Note("Ground end shape unverified.", Ink);
                break;
            case 4:
                Note("SLIDER CRANK  /  BOTH SETUPS", Amber);
                Row("Stroke mm", config.Stroke, n => config.Stroke = n ?? 0);
                Row("Rod length mm", config.Rod, n => config.Rod = n ?? 0);
                Note(config.Engine == null ? "Defaults are illustrative." : "A14NET / -- unknown", Ink);
                Row("Inclination deg", p.Inclination, n => p.Inclination = n);
                Row("TDC gap mm", p.ClosedDeckGap, n => p.ClosedDeckGap = n);
                Row("Pocket depth mm", p.PocketDepth, n => p.PocketDepth = n);
                Row("Head diameter mm", p.HeadDiameter, n => p.HeadDiameter = n);
                Row("Pocket width mm", p.PocketWidth, n => p.PocketWidth = n);
                Row("Pocket centre mm", p.PocketCenter, n => p.PocketCenter = n ?? 0);
                Note("TDC gap from lowest valve edge");
                Note("to flat crown, vertically.");
                Note("+X along opening direction.");
                Note(p.PocketWidth == null ? "Floor only / no width given" : "2D rectangular pocket", Ink);
                Option("Show chamber section", () => SetView(3));
                break;
            case 5:
                if (config.Engine is { } e)
                {
                    Note("A14NET BASE  /  I4  16V  DOHC", Amber);
                    Row("Bore mm", e.Bore, n => config.Engine = e with { Bore = n ?? 0 });
                    Row("Stroke mm", config.Stroke, n => config.Stroke = n ?? 0);
                    Row("Rod centres mm", config.Rod, n => config.Rod = n ?? 0);
                    Row("Compression ratio", e.CompressionRatio, n => config.Engine = e with { CompressionRatio = n ?? 0 });
                    Note($"Swept {e.SweptCc(config.Stroke) * 4:0.0} cc   /   1-3-4-2", Amber);
                    Note($"Piston OD {e.PistonDiameter}   H {e.PistonHeight}");
                    Note($"Pin {e.PinDiameter}   comp. height {e.CompressionHeight}");
                    Note($"Dish {e.DishDiameter} x {e.DishDepth:0.00} mm");
                    Note($"Main {e.MainDiameter:0.###}   crankpin {e.CrankPinDiameter}");
                    Note(bank == 0 ? "INTAKE  /  mm" : "EXHAUST  /  mm", Amber);
                    Row("Valve length", p.ValveLength, n => p.ValveLength = n);
                    Row("Stem diameter", p.StemDiameter, n => p.StemDiameter = n);
                    Row("Head diameter", p.HeadDiameter, n => p.HeadDiameter = n);
                    Note($"Guide length {F(p.GuideLength)} mm");
                }
                else Note("No whole-engine preset loaded.");
                if (!config.Demo) Option("Restore A14NET dimensions", RestoreEngine);
                else Note("Exit demo for A14NET setup.");
                break;
        }
    }

    void PartsReadout(ValveAssembly v, float y)
    {
        const float left = 14, right = Left - 14;
        void Heading(string title, string source)
        {
            y += 8;
            Label(left, y, title, Amber, 15);
            Label(right, y, source, Ink, 14, 1);
            Rect(left, y + 20, right - left, 1, Rule);
            y += 25;
        }
        void Reading(string name, string value)
        {
            Label(left, y, name, Ink, 15);
            Label(right, y, value, Amber, 15, 1);
            y += 20;
        }
        void Cell(int column, string name, double value)
        {
            const float gutter = 20, cellWidth = (right - left - 2 * gutter) / 3;
            float x = left + column * (cellWidth + gutter);
            if (column > 0) Rect(x - gutter / 2, y, 1, 17, Rule);
            Label(x, y, name, Ink, 15);
            Label(x + cellWidth, y, F(value, "0.0##"), Amber, 15, 1);
        }

        Reading($"Installed ({v.Seating})", $"{v.Installed:0.0##} mm");
        Reading("Tip to retainer", $"{v.TipToTop:0.0##} mm");
        Label(left, y, "Positive offset lowers seat.", Ink, 14);
        y += 19;

        var r = v.Part;
        Heading("RETAINER / mm", v.Replacement ? "CAD nominal" : "Caliper + CAD");
        Cell(0, "A", r.A); Cell(1, "B", r.B); Cell(2, "C", r.C);
        y += 20;
        Cell(0, "D", r.D); Cell(1, "E", r.E); Cell(2, "F", r.F);
        y += 20;
        Cell(0, "G", r.G); Cell(1, "H", r.H); Cell(2, "R", r.Root);
        y += 22;
        Reading("Taper per side", $"{r.Taper:0.00} deg");
        Reading("Volume", $"{r.Volume:0.0} mm3");
        Heading("SPRING / mm", v.Dbilas ? "dbilas" : "Original");
        Cell(0, "Free", v.Coil.Free); Cell(1, "ID", v.Coil.Id); Cell(2, "Wire", v.Coil.Wire);
        Label(left, y + 21, "Ground footprint unknown.", Ink, 14);
    }

    void RestoreEngine()
    {
        playing = false;
        if (Forms.MessageBox.Show("Reset engine dimensions, chamber inputs and cam profiles? Both A/B assemblies will be kept.",
            "A14NET", Forms.MessageBoxButtons.OKCancel) != Forms.DialogResult.OK) return;
        Change(() =>
        {
            var stock = A14Net.Create();
            stock.Intake.A = config.Intake.A;
            stock.Intake.B = config.Intake.B;
            stock.Exhaust.A = config.Exhaust.A;
            stock.Exhaust.B = config.Exhaust.B;
            config = stock with { Rpm = config.Rpm, SweepFrom = config.SweepFrom, SweepTo = config.SweepTo };
        });
        if (!error) SetView(4);
    }

    void Inspector()
    {
        float x = width - Right;
        Rect(x, 60, Right, bottom - 60, Panel);
        if (display == 4 && config.Engine is { } engine)
        {
            CylinderReadings(engine);
            return;
        }
        float y = 73;
        float[] cols = [x + 246, x + 345];
        int[] indices = [First, Second];
        void Title(string name)
        {
            Label(x + 14, y, name, Ink, 16);
            Line(cols[0] - 93, y + 9, cols[0] - 70, y + 9, Amber, 2);
            for (int k = 0; k < 3; k++)
                Line(cols[1] - 93 + 8 * k, y + 9, cols[1] - 88 + 8 * k, y + 9, Ink, 2);
            for (int j = 0; j < 2; j++)
                Label(cols[j], y, compare ? "Setup " + (j == 0 ? "A" : "B") : j == 0 ? "Intake" : "Exhaust", Amber, 16, 1);
            y += 24;
            Rect(x + 14, y - 2, Right - 28, 1, Rule);
        }
        void Values(string name, Func<int, double?> value, Func<int, bool>? warn = null, string format = "0.00")
        {
            Label(x + 14, y, name, Ink, 15);
            for (int j = 0; j < 2; j++)
            {
                double? n = value(indices[j]);
                Label(cols[j], y, F(n, format), n == null ? Secondary : warn?.Invoke(indices[j]) == true ? Red : Amber, 16, 1);
            }
            y += 19;
        }
        Trace T(int i) => cycle.Traces[i];
        double? Ms(double? a) => a * 1000 / (6 * config.Rpm);
        bool Low(double? value, double? limit) => value <= 0 || value < limit;
        Title(manual ? "STATIC" : "02   LIVE");
        Values("Lift mm", i => State(i).Lift);
        Values("Height mm", i => State(i).Height, i => State(i).Height <= 0);
        Values("Compression mm", i => State(i).Compression);
        Values("Speed m/s", i => manual ? null : State(i).Velocity);
        Values("Accel m/s2", i => manual ? null : State(i).Acceleration, null, "0.0");
        Values("Retainer g", i => Part(i).RetainerMass);
        Values("Moving g", i => Part(i).EffectiveMass);
        Values("Spring " + ForceUnit, i => State(i).SpringN * Unit);
        Values("Inertia " + ForceUnit, i => manual ? null : State(i).InertiaN * Unit);
        Values("Retainer ma " + ForceUnit, i => manual ? null : State(i).RetainerN * Unit);
        Values("Required " + ForceUnit, i => manual ? null : State(i).RequiredN * Unit, i => State(i).ContactRisk);
        if (gaps)
        {
            Values("Radial mm", i => Part(i).Radial, i => Low(Part(i).Radial, Part(i).MinRadial));
            Values("Root mm *", i => Part(i).RootGap, i => Part(i).RootGap < 0);
            Values("Flat width mm", i => Part(i).Part.BearingWidth);
            Values("Bind gap mm", i => State(i).BindGap, i => Low(State(i).BindGap, Part(i).MinBind));
            Values("Seal gap mm", i => State(i).SealGap, i => Low(State(i).SealGap, Part(i).MinGap));
            Values("Guide gap mm", i => State(i).GuideGap, i => Low(State(i).GuideGap, Part(i).MinGap));
        }
        y += 5;
        Title("CYCLE");
        if (tab == 4 || display >= 2)
        {
            Values("Drop mm", i => cycle.Piston[CycleSolver.Index(angle)].Drop);
            Values("Piston m/s", i => cycle.Piston[CycleSolver.Index(angle)].Velocity);
            Values("Axial gap mm", i => State(i).PistonGap, i => State(i).PistonGap <= 0);
            Values("Min gap mm", i => T(i).MinPiston, i => T(i).MinPiston <= 0);
        }
        else if (tab == 2 || plot is 5 or 6 or 7)
        {
            Values("Peak |a| m/s2", i => T(i).PeakAcceleration, null, "0");
            Values("Peak spring " + ForceUnit, i => T(i).PeakSpring * Unit);
            Values("Min req. " + ForceUnit, i => T(i).MinContact * Unit, i => T(i).Risk);
            Values("Peak lift mm", i => T(i).PeakLift);
        }
        else
        {
            Values("Open deg", i => T(i).Timing.Open);
            Values("Close deg", i => T(i).Timing.Close);
            Values("Open ms", i => Ms(T(i).Timing.Open));
            Values("Close ms", i => Ms(T(i).Timing.Close));
        }
        Values("Duration deg", i => T(i).Timing.Duration);
        Values("Duration ms", i => Ms(T(i).Timing.Duration));
        Label(x + 14, y + 3, $"Overlap  {cycle.Overlap:0.0} deg  /  {Ms(cycle.Overlap):0.00} ms", Amber, 16);
        bool risk = indices.Any(i => T(i).Risk);
        bool clash = indices.Any(i => T(i).Interference);
        bool low = indices.Any(i =>
        {
            var v = Part(i);
            double peak = T(i).PeakLift;
            return v.Installed - peak - v.BindHeight < v.MinBind || v.SealGap - peak < v.MinGap ||
                v.GuideGap - peak < v.MinGap || v.Radial < v.MinRadial;
        });
        Label(x + 14, y + 27, clash ? "Cycle interference - check gaps" : risk ? "Possible follower separation" :
            low ? "Below a clearance limit in cycle" : "-- unknown / * square-edge estimate", clash || risk || low ? Red : Ink, 15);
    }
}
