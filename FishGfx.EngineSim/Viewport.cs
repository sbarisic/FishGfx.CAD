namespace FishGfx.EngineSim;

internal sealed partial class Simulator
{
    string selection = "";
    void SetView(int value)
    {
        display = value;
        zoom = 1;
        pan = default;
        selection = "";
        if (value == 4) { manual = compare = false; tab = 5; plot = 0; }
        else if (value >= 2) { manual = false; tab = 4; plot = value == 2 ? 8 : 10; }
        else { if (plot is 8 or 10) plot = 0; if (tab == 5) tab = 0; }
    }

    void Viewport()
    {
        float w = width - Left - Right, h = bottom - 153, mid = Left + w / 2;
        float start = Left + 12;
        string[] names = ["Valves", "Retainers", "Crank", "Chamber", "Engine"];
        for (int i = 0; i < names.Length; i++)
            if (Button(start + i * 86, 70, 83, names[i], display == i))
            {
                if (i == 4 && config.Engine == null) tab = 5;
                else SetView(i);
            }
        if (Button(start + 438, 70, 59, "Dims", dimensions)) dimensions = !dimensions;
        if (Button(start + 500, 70, 59, "Axes", centers)) centers = !centers;
        if (Button(start + 562, 70, 70, "Forces", arrows)) arrows = !arrows;
        if (Button(start + 635, 70, 59, "Gaps", gaps)) gaps = !gaps;
        if (Button(Left + w - 83, 70, 70, "Fit")) SetView(display);

        const float top = 108;
        if (Hit(Left, top, w, h))
        {
            float old = zoom;
            zoom = Math.Clamp(zoom * MathF.Pow(1.15f, input.GetMouseWheelMove()), .5f, 14);
            var delta = mouse - new Vector2(mid, top + h / 2);
            pan = delta + (pan - delta) * (zoom / old);
            if (input.IsMouseDown(Mouse.Middle)) pan += mouse - lastMouse;
        }
        g.BeginScissor(new(Left * scale, top * scale), new(w * scale, h * scale));
        float cx = mid + pan.X, cy = top + h / 2 + pan.Y;
        float fullLength = (float)Math.Max(config.Intake.ValveLength ?? 49.8, config.Exhaust.ValveLength ?? 49.8);
        float extent = fullLength + 13;
        float s = zoom * (display == 1 ? Math.Min(w / 64, (h - 100) / 17) : Math.Min(w / 100, (h - 92) / extent));
        float grid = display >= 2 ? 40 : s * (display == 1 ? 2 : 5);
        for (float x = Left + ((cx - Left) % grid); x < Left + w; x += grid)
            Line(x, top, x, top + h, Grid);
        for (float y = top + ((cy - top) % grid); y < top + h; y += grid)
            Line(Left, y, Left + w, y, Grid);
        if (display == 4 && config.Engine is { } engine) EngineView(engine, cx, cy, h, w);
        else if (display == 3) Chamber(cx, cy, h, w);
        else if (display == 2) Crank(cx, cy, h);
        else
        {
            for (int j = 0; j < 2; j++)
            {
                int i = j == 0 ? First : Second;
                var v = Part(i);
                float origin = cx + (j - .5f) * w * zoom / 2;
                float ty = display == 1 ? cy - (float)(v.TipToTop + 4) * s : cy + 10 - extent * s / 2;
                DrawValve(i, origin, ty, s);
            }
            for (int j = 0; j < 2; j++)
            {
                int i = j == 0 ? First : Second;
                var v = Part(i);
                float x = Left + w * (.25f + j * .5f);
                string name = (i < 2 ? "INTAKE" : "EXHAUST") + (i % 2 == 0 ? "   A" : "   B");
                bool showDetails = dimensions && display == 1;
                Rect(x - w / 4, top, w / 2, showDetails ? 70 : 46, Bg);
                Label(x, top + 2, name + "   /   " + F(State(i).Lift) + " mm", Amber, 18, .5f);
                Label(x, top + 25, (v.Replacement ? "Replacement" : "Original") + " + " + (v.Dbilas ? "dbilas" : "original") + "  /  " + v.Seating, Ink, 15, .5f);
                if (showDetails)
                {
                    var r = v.Part;
                    Label(x, top + 46, $"D {r.D}   F {r.F}   H {r.H}   R{r.Root}   flat {r.BearingWidth:0.00} mm", Ink, 15, .5f);
                }
            }
        }
        g.EndScissor();
        Rect(Left, bottom - 45, w, 43, Panel);
        if (display < 2)
        {
            if (Button(start, bottom - 38, 110, "Static lift", manual)) { manual = !manual; playing = false; }
            float x = start + 130;
            if (Hit(x - 6, bottom - 40, 191, 30) && click) dragging = "lift";
            if (dragging == "lift")
            {
                manual = true;
                playing = false;
                manualLift = Math.Round(Math.Clamp((mouse.X - x) / 180, 0, 1) * 18, 2);
            }
            Rect(x, bottom - 25, 180, 3, Rule);
            Circle(x + (float)manualLift * 10, bottom - 24, 6, manual ? Amber : Ink);
            Field(x + 194, bottom - 37, 64, "static", manualLift, n =>
            {
                if (n is null or < 0 or > 18) throw new InvalidDataException("Use a static lift from 0 to 18 mm.");
                manualLift = n.Value;
                manual = true;
                playing = false;
            });
            Label(x + 264, bottom - 33, "mm", Ink);
        }
        Label(Left + w - 12, bottom - 33, selection != "" ? selection : display >= 2 ?
            config.Engine == null ? "2D approximation  /  illustrative defaults" : "A14NET base  /  schematic section  /  crank angle referenced to cylinder 1" :
            "Schematic coils  /  wheel + MMB", Ink, 15, 1);
    }

    void DrawValve(int i, float x, float y, float s)
    {
        var a = Part(i);
        var r = a.Part;
        var state = State(i);
        bool detail = display == 1;
        float lift = detail ? 0 : (float)state.Lift;
        float tip = y + s * lift;
        float top = tip + (float)a.TipToTop * s, contact = top + (float)r.F * s;
        float seat = y + (float)a.LowerSeat * s;
        float head = y + 36.5f * s;
        var pair = i < 2 ? config.Intake : config.Exhaust;
        float end = tip + (float)((pair.ValveLength ?? 49.8) - 1.8) * s;
        float stem = (float)(pair.StemDiameter ?? 4.8) * s / 2;
        float rim = (float)(pair.HeadDiameter ?? 24) * s / 2;
        float wire = (float)a.Coil.Wire * s;
        float radius = (float)(a.Coil.Id + a.Coil.Wire) * s / 2;
        string prefix = (i < 2 ? "IN " : "EX ") + (i % 2 == 0 ? "A  " : "B  ");
        bool Select(string part, bool hit)
        {
            if (hit && click && mouse.Y > 154 && mouse.Y < bottom - 45 && mouse.X > Left && mouse.X < width - Right)
            {
                variant = i % 2;
                bank = i / 2;
                selection = prefix + part;
            }
            return selection == prefix + part;
        }
        bool ret = Select("Retainer", Hit(x - 10.8f * s, top, 21.6f * s, 6.5f * s) && Math.Abs(mouse.X - x) > 2.7 * s);
        bool spring = Select("Spring", Math.Abs(Math.Abs(mouse.X - x) - radius) < wire / 2 && mouse.Y > contact && mouse.Y < seat);
        bool valve = Select("Valve", Hit(x - stem, tip, 2 * stem, end - tip) || Hit(x - rim, end, 2 * rim, 2 * s));
        float span = seat - contact;
        const int turns = 5;
        float pitch = (span - wire) / (turns - 1);
        if (!detail)
        {
            // Rear halves of the schematic winding, behind the stem and guide.
            if (span >= wire)
                for (int j = 0; j < turns - 1; j++)
                {
                    float yy = contact + wire / 2 + j * pitch;
                    Line(x - radius, yy, x + radius, yy + pitch, spring ? Secondary : Rule, wire * .75f);
                }
            foreach (int side in new[] { -1, 1 })
            {
                float start = side == -1 ? x - 16 * s : x + 3 * s;
                float block = pair.ValveLength.HasValue ? Math.Max(0, (float)pair.ValveLength.Value - 42.3f) : 10;
                Rect(start, head, 13 * s, block * s, Surface);
                if (block > 0) g.DrawRectangleOutline(new(start * scale, head * scale), new(13 * s * scale, block * s * scale), Secondary);
                if (a.Locator) Rect(start, seat, 13 * s, head - seat, Ink);
            }
            float guide = y + 24 * s;
            if (a.GuideGap is double gg) guide = y + (float)(a.TipToTop + r.H + gg) * s;
            float seal = a.SealGap is double sg ? y + (float)(a.TipToTop + r.H + sg) * s : guide - 2 * s;
            float guideEnd = pair.GuideLength.HasValue ? guide + (float)pair.GuideLength.Value * s : head + 8 * s;
            Rect(x - 4.1f * s, guide, 8.2f * s, guideEnd - guide, Surface);
            if (guideEnd > guide)
                g.DrawRectangleOutline(new((x - 4.1f * s) * scale, guide * scale), new(8.2f * s * scale, (guideEnd - guide) * scale), Secondary);
            Rect(x - 4.7f * s, seal, 9.4f * s, 2 * s, Secondary);
        }
        DrawValveSilhouette(x, tip, end, s, stem, rim, valve, detail);
        // Collet top is measured from the tip.
        float colletTop = tip + 4.4f * s;
        for (int side = -1; side <= 1; side += 2)
        {
            float x1 = x + side * 2.5f * s;
            for (float t = 0; t < 5.3f * s; t += 1 / scale)
                Line(x1, colletTop + t, x + side * (3.46f * s - .12f * t), colletTop + t, Secondary, 1.2f / scale);
        }
        // The spring is a section symbol. Its endpoints follow the two real contact planes.
        if (span >= wire)
        {
            C coil = state.BindGap <= 0 ? Red : spring ? Highlight : Amber;
            for (int j = 0; j < turns; j++)
            {
                float yy = contact + wire / 2 + j * pitch;
                foreach (int side in new[] { -1, 1 })
                {
                    float xx = x + side * radius;
                    Circle(xx, yy, wire / 2, coil);
                }
            }
        }

        // Scan-convert the exact mirrored half-section. Every row spans bore to outside edge.
        var points = a.Replacement ? replacementSection : originalSection;
        C outline = ret ? Highlight : Amber;
        for (float py = Math.Max(108, top); py < Math.Min(bottom - 45, top + 6.5f * s); py += 1 / scale)
        {
            double depth = (py - top) / s;
            double outer = r.E / 2;
            for (int j = 1; j < points.Length; j++)
            {
                var left = points[j - 1];
                var right = points[j];
                if (depth < left.Y || depth >= right.Y) continue;
                outer = left.X + (right.X - left.X) * (depth - left.Y) / (right.Y - left.Y);
                break;
            }
            float inner = (float)((r.B + (r.C - r.B) * depth / r.H) / 2) * s;
            float edge = (float)outer * s;
            Line(x - edge, py, x - inner, py, Section, 1.2f / scale);
            Line(x + inner, py, x + edge, py, Section, 1.2f / scale);
        }
        foreach (int side in new[] { -1, 1 })
            for (int j = 0; j < points.Length; j++)
            {
                var p = points[j];
                var q = points[(j + 1) % points.Length];
                Line(x + side * (float)p.X * s, top + (float)p.Y * s, x + side * (float)q.X * s, top + (float)q.Y * s, outline, 2);
            }
        if (centers)
            for (float py = tip - 14; py < end + 3 * s; py += 22)
            {
                Line(x, py, x, py + 12, Secondary);
                Line(x, py + 16, x, py + 18, Secondary);
            }
        if (dimensions)
        {
            if (detail)
            {
                float y0 = top - 14;
                Line(x - 10.8f * s, y0, x + 10.8f * s, y0, Ink);
                foreach (int side in new[] { -1, 1 }) Line(x + side * 10.8f * s, y0 - 4, x + side * 10.8f * s, top, Ink);
                Label(x - 7 * s, y0 - 22, $"E {r.E}", Ink, 15, .5f);
            }
            else
            {
                float dx = x + 14.5f * s;
                Line(dx, contact, dx, seat, Ink);
                Line(dx - 6, contact, dx + 6, contact, Ink);
                Line(dx - 6, seat, dx + 6, seat, Ink);
                Label(dx + 6, (contact + seat) / 2 - 9, $"{state.Height:0.00}", Ink, 15);
                Label(x - 3 * s - 6, tip, $"P {a.TipToTop:0.##}", Ink, 15, 1);
                Label(x, end + 2 * s + 5, $"H0 {a.Installed:0.##} mm", Ink, 15, .5f);
            }
        }
        if (!detail && arrows && state.SpringN is double force)
        {
            float ax = x - 15 * s;
            void Arrow(float from, float to, C color)
            {
                Line(ax, from, ax, to, color, 2);
                Line(ax - 5, to + Math.Sign(from - to) * 8, ax, to, color, 2);
                Line(ax + 5, to + Math.Sign(from - to) * 8, ax, to, color, 2);
            }
            Arrow(contact + 6 * s, contact, Amber);
            Label(ax - 6, contact + 2 * s, $"{force * Unit:0}", Ink, 15, 1);
            if (!manual && state.RequiredN is double required)
            {
                Arrow(contact + 8 * s, contact + 14 * s, required < 0 ? Red : Amber);
                Label(ax - 6, contact + 10 * s, $"{required * Unit:0}", required < 0 ? Red : Amber, 15, 1);
            }
        }
    }

    void DrawValveSilhouette(float x, float tip, float end, float s, float stem, float rim, bool selected, bool detail)
    {
        C edge = selected ? Highlight : Amber;
        float shoulder = detail ? end : end - 4 * s;
        Rect(x - stem, tip, 2 * stem, shoulder - tip, Section);
        Line(x - stem, tip, x + stem, tip, edge, 2);
        foreach (int side in new[] { -1, 1 })
            Line(x + side * stem, tip, x + side * stem, shoulder, edge, 2);
        if (detail) return;

        float face = end + 1.8f * s;
        float HalfWidth(float t) => stem + (rim - stem) * t * t;
        for (float py = shoulder; py < end; py += 1 / scale)
        {
            float extent = HalfWidth((py - shoulder) / (4 * s));
            Line(x - extent, py, x + extent, py, Section, 1.3f / scale);
        }
        Rect(x - rim, end, rim * 2, face - end, Section);
        foreach (int side in new[] { -1, 1 })
        {
            for (int n = 0; n < 24; n++)
            {
                float t = n / 24f, u = (n + 1) / 24f;
                Line(x + side * HalfWidth(t), shoulder + 4 * s * t,
                    x + side * HalfWidth(u), shoulder + 4 * s * u, edge, 2);
            }
            Line(x + side * rim, end, x + side * rim, face, edge, 2);
        }
        Line(x - rim, face, x + rim, face, edge, 2);
    }

    static readonly (double X, double Y)[] originalSection = Retainer.Original.Section();
    static readonly (double X, double Y)[] replacementSection = Retainer.Replacement.Section();

    void Chamber(float cx, float cy, float h, float w)
    {
        var p = Pair;
        if (p.ClosedDeckGap == null || p.HeadDiameter == null || p.Inclination == null ||
            p.PocketDepth == null || (p.PocketDepth > 0 && p.PocketWidth == null))
        {
            Label(cx, cy - 48, "VALVE / PISTON CLEARANCE UNKNOWN", Amber, 19, .5f);
            Label(cx, cy - 16, "Rod requires TDC gap, inclination, valve head diameter and pocket depth.", Ink, 16, .5f);
            Label(cx, cy + 8, "Use zero depth for a flat crown. Recesses also need a width for this view.", Ink, 16, .5f);
            if (config.Engine != null) Label(cx, cy + 44, "Piston catalogue depths 2.10 / 1.87 mm  |  valve assignment unverified", Ink, 15, .5f);
            return;
        }
        float drop = (float)cycle.Piston[CycleSolver.Index(angle)].Drop;
        int idx = bank * 2 + variant;
        var state = State(idx);
        float a = (float)(p.Inclination * Math.PI / 180);
        float sin = MathF.Sin(a), cos = MathF.Cos(a);
        float radius = (float)p.HeadDiameter / 2;
        float s = zoom * Math.Min(w / (4 * radius + 24), (h - 100) / (drop + radius + 35));
        float deck = cy + (drop / 2 + 5) * s;
        float floor = deck + (float)p.PocketDepth * s;
        float left = cx + (float)(p.PocketCenter - (p.PocketWidth ?? 0) / 2) * s;
        float right = left + (float)(p.PocketWidth ?? 0) * s;
        float extent = Math.Max(2 * radius * s, Math.Max(right - cx, cx - left) + s * 6);
        Rect(cx - extent, deck, extent + left - cx, floor - deck, Rule);
        Rect(right, deck, extent + cx - right, floor - deck, Rule);
        Rect(cx - extent, floor, extent * 2, 9 * s, Rule);
        Line(cx - extent, deck, left, deck, Amber, 2);
        Line(left, deck, left, floor, Amber, 2);
        Line(left, floor, right, floor, Amber, 2);
        Line(right, floor, right, deck, Amber, 2);
        Line(right, deck, cx + extent, deck, Amber, 2);
        float closed = deck - (drop + (float)p.ClosedDeckGap + radius * sin) * s;
        float vx = cx + (float)state.Lift * sin * s, vy = closed + (float)state.Lift * cos * s;
        float dx = radius * cos * s, dy = radius * sin * s;
        C color = state.PistonGap <= 0 ? Red : Amber;
        if (centers) Line(cx - 20 * sin * s, closed - 20 * cos * s, cx + 20 * sin * s, closed + 20 * cos * s, Ink);
        Line(cx - dx, closed + dy, cx + dx, closed - dy, Ink, 2);
        Line(vx, vy, vx - sin * 18 * s, vy - cos * 18 * s, Rule, 4 * s);
        Line(vx - dx - sin * s, vy + dy - cos * s, vx + dx - sin * s, vy - dy - cos * s, Ink, 2 * s);
        Line(vx - dx, vy + dy, vx + dx, vy - dy, color, 2);
        Label(cx, 116, (bank == 0 ? "INTAKE" : "EXHAUST") + "   /   2D FACE TO CROWN", Ink, 18, .5f);
        if (dimensions) Label(cx, floor + 3 * s, $"Axial clearance  {F(state.PistonGap)} mm", color, 17, .5f);
    }

    void Crank(float cx, float cy, float h)
    {
        if (config.Engine is { } engine)
        {
            EngineView(engine, cx, cy, h, width - Left - Right, true);
            return;
        }
        float s = zoom * (h - 70) / (float)(config.Rod + config.Stroke + 32);
        float crank = cy + (float)config.Rod * s / 2;
        float radius = (float)config.Stroke * s / 2;
        float pin = crank - radius - (float)config.Rod * s + (float)cycle.Piston[CycleSolver.Index(angle)].Drop * s;
        float a = (float)(angle * Math.PI / 180);
        float px = cx + radius * MathF.Sin(a), py = crank - radius * MathF.Cos(a);
        float half = radius * .85f;
        g.DrawCircleOutline(new(cx * scale, crank * scale), radius * scale, Rule, 2);
        foreach (int side in new[] { -1, 1 })
            Line(cx + side * half, crank - radius - (float)config.Rod * s - 14 * s, cx + side * half, crank + radius - (float)config.Rod * s + 16 * s, Ink, 3);
        Line(cx, crank, px, py, Secondary, 12);
        Line(px, py, cx, pin, Amber, 9);
        Rect(cx - half, pin - 10 * s, 2 * half, 19 * s, Section);
        Rect(cx - half, pin - 10 * s, 2 * half, 3, Amber);
        Circle(cx, pin, 7, Amber);
        Circle(px, py, 7, Amber);
        Circle(cx, crank, 5, Amber);
        Label(cx + half + 18, pin - 10, $"{cycle.Piston[CycleSolver.Index(angle)].Drop:0.00} mm from TDC", Amber);
        Label(cx, 115, "SLIDER CRANK   /   ILLUSTRATIVE GEOMETRY", Ink, 16, .5f);
    }
}
