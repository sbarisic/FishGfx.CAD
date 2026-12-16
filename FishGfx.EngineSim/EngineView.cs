namespace FishGfx.EngineSim;

internal sealed partial class Simulator
{
    static string StrokeName(double phase) => phase switch
    {
        < 180 => "INTAKE",
        < 360 => "COMPRESSION",
        < 540 => "POWER",
        _ => "EXHAUST"
    };

    // Separate transverse sections share a crank reference. Horizontal spacing is
    // for the diagram only and does not imply a measured block bore pitch.
    void EngineView(InlineFour engine, float cx, float cy, float h, float w, bool single = false)
    {
        int count = single ? 1 : 4;
        float pitch = w * zoom / count;
        float span = (float)(config.Rod + config.Stroke + engine.CompressionHeight + engine.CrankPinDiameter / 2);
        float s = Math.Min(zoom * (h - 135) / span, pitch / (float)(config.Stroke + engine.CrankPinDiameter + 12));
        float r = (float)config.Stroke * s / 2;
        float bore = (float)engine.Bore * s / 2;
        float pinHeight = (float)engine.CompressionHeight * s;
        float pistonHeight = (float)engine.PistonHeight * s;
        float deck = cy - span * s / 2 + 20;
        float axis = deck + pinHeight + (float)config.Rod * s + r;
        float wallEnd = deck + 2 * r + pistonHeight;
        float journal = (float)engine.CrankPinDiameter * s / 2;
        float main = (float)engine.MainDiameter * s / 2;
        float half = (float)engine.PistonDiameter * s / 2;
        float dish = (float)engine.DishDiameter * s / 2;
        float recess = (float)engine.DishDepth * s;
        void Ring(float x, float y, float radius, C edge)
        {
            Circle(x, y, radius, Panel);
            g.DrawCircleOutline(new(x * scale, y * scale), radius * scale, edge, 1.5f * scale);
        }
        for (int j = 0; j < count; j++)
        {
            float x = cx + pitch * (j - (count - 1) / 2f);
            double phase = InlineFour.LocalCrank(j + 1, angle);
            int k = CycleSolver.Index(phase);
            double drop = cycle.Piston[k].Drop;
            float top = deck + (float)drop * s;
            float pin = top + pinHeight;
            float a = (float)(phase * Math.PI / 180);
            float px = x + r * MathF.Sin(a), py = axis - r * MathF.Cos(a);
            if (centers)
            {
                Line(x, deck - 8, x, axis + r + journal, Rule);
                g.DrawCircleOutline(new(x * scale, axis * scale), r * scale, Rule, 1);
            }
            Line(x - bore, deck, x - bore, wallEnd, Secondary, 3);
            Line(x + bore, deck, x + bore, wallEnd, Secondary, 3);
            Line(x - bore, deck, x + bore, deck, Secondary);
            Ring(x, axis, main, Secondary);
            Line(x, axis, px, py, Secondary, journal * .86f);
            Line(px, py, x, pin, Ink, 8 * s);
            Ring(px, py, journal, Amber);
            Circle(px, py, 2.5f * s, Secondary);
            Rect(x - half, top + recess, 2 * half, pistonHeight - recess, Section);
            Rect(x - half, top, half - dish, recess, Section);
            Rect(x + dish, top, half - dish, recess, Section);
            Line(x - half, top, x - dish, top, Amber, 2);
            Line(x - dish, top, x - dish, top + recess, Amber, 2);
            Line(x - dish, top + recess, x + dish, top + recess, Amber, 2);
            Line(x + dish, top + recess, x + dish, top, Amber, 2);
            Line(x + dish, top, x + half, top, Amber, 2);
            Line(x - half, top + pistonHeight, x + half, top + pistonHeight, Ink);
            Ring(x, pin, (float)engine.PinDiameter * s / 2, Amber);

            Label(x, deck - 68, $"{j+1}   {StrokeName(phase)}", phase is >= 360 and < 540 ? Highlight : Amber, 17, .5f);
            if (dimensions)
            {
                Label(x, deck - 46, $"{drop:0.00} mm   {engine.VolumeCc(config.Stroke,drop):0.0} cc", Ink, 14, .5f);
                Label(x, axis + r + journal + 9, $"{cycle.Piston[k].Velocity:0.00} m/s", Ink, 15, .5f);
            }
            // The four short bars are lift indicators, not chamber geometry.
            for (int v = 0; v < 4; v++)
            {
                float vx = x + (v - 1.5f) * 22;
                float lift = (float)cycle.Traces[v < 2 ? 0 : 2].States[k].Lift;
                Rect(vx - 9, deck - 23, 18, 12, Surface);
                Rect(vx - 9, deck - 23, 18, Math.Min(lift, 12), Amber);
                Line(vx - 9, deck - 23, vx + 9, deck - 23, Ink);
            }
            Label(x - 49, deck - 26, "IN", Ink, 13, 1);
            Label(x + 49, deck - 26, "EX", Ink, 13);
        }
        if (single && dimensions)
        {
            Label(cx + bore + 18, deck + 12, $"Bore  {engine.Bore:0.##} mm", Ink);
            Label(cx + bore + 18, deck + 36, $"Stroke  {config.Stroke:0.##} mm", Ink);
            Label(cx + bore + 18, deck + 60, $"Pin  {engine.PinDiameter:0.##} mm", Ink);
            Label(cx + bore + 18, axis - r, $"Rod  {config.Rod:0.##} mm", Ink);
            Label(cx + bore + 18, axis - r + 24, $"Throw  {config.Stroke/2:0.##} mm", Ink);
        }
    }

    void CylinderReadings(InlineFour engine)
    {
        float x = width - Right + 14;
        Label(x, 73, "02   A14NET   /   1-3-4-2", Amber, 17);
        for (int c = 1; c <= 4; c++)
        {
            float y = 110 + 94 * (c - 1);
            double phase = InlineFour.LocalCrank(c, angle);
            int k = CycleSolver.Index(phase);
            var p = cycle.Piston[k];
            Label(x, y, $"CYL {c}   {StrokeName(phase)}", Amber);
            Label(x + 330, y, $"{k / 10.0:0.0} deg", Ink, 16, 1);
            Rect(x, y + 22, 330, 1, Rule);
            Label(x, y + 30, $"Drop {p.Drop:0.00} mm", Ink);
            Label(x + 330, y + 30, $"{p.Velocity:0.00} m/s", Ink, 16, 1);
            Label(x, y + 56, $"IN {cycle.Traces[0].States[k].Lift:0.00}   EX {cycle.Traces[2].States[k].Lift:0.00} mm", Ink);
            Label(x + 330, y + 56, $"{engine.VolumeCc(config.Stroke,p.Drop):0.0} cc", Amber, 16, 1);
        }
        Label(x, 495, "CYLINDER 1   /   TIMING", Amber, 16);
        Rect(x, 517, 330, 1, Rule);
        Label(x, 526, $"Duration at {config.Threshold:0.###} mm lift", Ink);
        Label(x, 550, $"IN {cycle.Traces[0].Timing.Duration:0.0}   EX {cycle.Traces[2].Timing.Duration:0.0} deg", Amber);
        Label(x, 574, $"Overlap {cycle.Overlap:0.0} deg", Ink);
        Label(x, 603, $"TDC {engine.VolumeCc(config.Stroke,0):0.00}   BDC {engine.VolumeCc(config.Stroke,config.Stroke):0.00} cc", Ink);
        Label(x, 632, "Bars show paired valve lift in mm.", Ink, 15);
    }
}
