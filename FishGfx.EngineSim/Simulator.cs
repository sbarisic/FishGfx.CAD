using FishGfx.FishUI;

namespace FishGfx.EngineSim;

internal sealed partial class Simulator
{
    readonly FishUIInputAdapter input;
    readonly FishUIGraphicsBackend g;
    readonly global::FishUI.FontRef font;
    // AMBER-CRT-R3. Use flat tints of the construction ink for low-contrast surfaces.
    internal static readonly C Bg = new(0x14, 0x11, 0x0E);
    static readonly C Amber = new(0xE3, 0xA0, 0x4C), Secondary = new(0x8A, 0x5E, 0x2A),
        Ink = new(0xC9, 0x86, 0x3A), Highlight = new(0xF3, 0xCD, 0x78), Red = new(0xB8, 0x40, 0x28);
    static readonly C Panel = C.Lerp(Bg, Secondary, .055f), Surface = C.Lerp(Bg, Secondary, .17f),
        Grid = C.Lerp(Bg, Secondary, .15f), Rule = C.Lerp(Bg, Secondary, .48f),
        Section = C.Lerp(Bg, Secondary, .62f), Hover = C.Lerp(Bg, Secondary, .31f);
    const float Left = 284, Right = 358;
    float width, height, bottom, scale;
    Vector2 mouse, lastMouse, pan;
    float zoom = 1;
    bool click, playing, compare, kgf, manual, dimensions = true, arrows = true, centers = true, gaps = true;
    double angle = 80, manualLift = 5;
    readonly double[] speeds = [.001, .005, .01, .05, .1, 1];
    int speed = 2, bank, variant, tab, plot, display;
    string message = "Click values to edit  /  Enter applies  /  Delete clears optional inputs  /  Space plays  /  Arrows step";
    bool error;
    string? editing, dragging;
    string text = "";
    Action<double?>? apply;
    bool replace;
    EngineConfiguration config;
    Cycle cycle;
    ValvePair Pair => bank == 0 ? config.Intake : config.Exhaust;
    ValveAssembly Active => variant == 0 ? Pair.A : Pair.B;
    int First => compare ? bank * 2 : variant;
    int Second => compare ? bank * 2 + 1 : variant + 2;
    ValveAssembly Part(int index) => index switch { 0 => config.Intake.A, 1 => config.Intake.B, 2 => config.Exhaust.A, _ => config.Exhaust.B };
    ValveState State(int index) => manual ? CycleSolver.Evaluate(Part(index), manualLift) : cycle.Traces[index].At(angle);
    float Unit => kgf ? 1 / 9.80665f : 1;
    string ForceUnit => kgf ? "kgf" : "N";
    static string F(double? n, string format = "0.##") => n?.ToString(format) ?? "--";

    public Simulator(FishUIInputAdapter input, FishUIGraphicsBackend g, string[] args)
    {
        this.input = input;
        this.g = g;
        font = g.LoadFont("data/fonts/Consolas-Regular.ttf", 16, 0, Ink);
        var project = args.FirstOrDefault(a => a.EndsWith(".engsim", StringComparison.OrdinalIgnoreCase));
        config = project != null ? ProjectFiles.Read(project) : args.Contains("--demo") ? EngineConfiguration.Example() : A14Net.Create();
        cycle = CycleSolver.Solve(config);
        if (config.Engine != null && !args.Any(a => a is "--compare" or "--loads" or "--sweep" or "--detail" or "--valves"))
            SetView(4);
        compare = args.Contains("--compare");
        if (args.Contains("--setup-b")) variant = 1;
        if (args.Contains("--loads")) { tab = 2; plot = 5; }
        if (args.Contains("--sweep")) { tab = 2; plot = 7; }
        if (args.Contains("--piston")) SetView(2);
        if (args.Contains("--chamber")) { tab = 4; display = 3; plot = 10; angle = 0; }
        if (args.Contains("--detail")) display = 1;
    }

    void Rect(float x, float y, float w, float h, C c)
    {
        if (w > 0 && h > 0) g.DrawRectangle(new(x * scale, y * scale), new(w * scale, h * scale), c);
    }
    void Line(float x, float y, float x2, float y2, C c, float thickness = 1) =>
        g.DrawLine(new(x * scale, y * scale), new(x2 * scale, y2 * scale), Math.Max(1, thickness * scale), c);
    void Circle(float x, float y, float r, C c) => g.DrawCircle(new(x * scale, y * scale), r * scale, c);
    void Label(float x, float y, string s, C c, float size = 16, float align = 0)
    {
        float offset = align == 0 ? 0 : g.MeasureText(font, s).X * size / 16 * align;
        g.DrawTextColorScale(font, s, new((x - offset) * scale, y * scale), c, scale * size / 16);
    }
    bool Hit(float x, float y, float w, float h) => mouse.X >= x && mouse.X < x + w && mouse.Y >= y && mouse.Y < y + h;
    bool Button(float x, float y, float w, string s, bool active = false, float h = 28)
    {
        bool over = Hit(x, y, w, h);
        Rect(x, y, w, h, over || active ? Hover : Surface);
        if (active) Rect(x, y + h - 2, w, 2, Amber);
        Label(x + w / 2, y + (h - 18) / 2, s, active ? Highlight : Amber, 16, .5f);
        return click && over;
    }

    void Field(float x, float y, float w, string id, double? value, Action<double?> setter)
    {
        bool active = editing == id;
        bool over = Hit(x, y, w, 26);
        Rect(x, y, w, 26, active || over ? Hover : Surface);
        Label(x + w - 7, y + 4, active ? text + "|" : F(value, "0.###"), active ? Highlight : Amber, 16, 1);
        if (over && click)
        {
            editing = id;
            apply = setter;
            replace = true;
            text = value?.ToString("0.######") ?? "";
        }
    }

    void Notify(string msg, bool failed = false)
    {
        error = failed;
        message = msg.ReplaceLineEndings(" ");
        if (message.Length > 125) message = message[..122] + "...";
    }

    void Change(Action change)
    {
        // Keep the entire last valid setup when an edit or curve fails validation.
        var old = config with
        {
            Intake = Copy(config.Intake),
            Exhaust = Copy(config.Exhaust)
        };
        static ValvePair Copy(ValvePair p) => p with { Cam = p.Cam with { }, A = p.A with { }, B = p.B with { } };
        try
        {
            change();
            cycle = CycleSolver.Solve(config);
            Notify("Updated  /  0.1 deg resolution  /  7,200 samples per cycle");
        }
        catch (Exception ex)
        {
            config = old;
            Notify(ex.Message, true);
        }
    }

    void Keyboard()
    {
        bool KeyDown(Key key) => input.IsKeyPressed(key);
        if (editing != null)
        {
            if (KeyDown(Key.Escape)) { editing = null; return; }
            if (KeyDown(Key.Backspace) || KeyDown(Key.Delete))
            {
                text = replace || text.Length == 0 || KeyDown(Key.Delete) ? "" : text[..^1];
                replace = false;
            }
            while (input.GetCharPressed() is int ch && ch != 0)
            {
                if (ch > 127 || !"0123456789.,-".Contains((char)ch)) continue;
                if (replace) text = "";
                replace = false;
                if (text.Length < 10) text += ch == ',' ? '.' : (char)ch;
            }
            if (click || KeyDown(Key.Enter) || KeyDown(Key.KpEnter))
            {
                if (!replace)
                {
                    if (text == "") Change(() => apply!(null));
                    else if (double.TryParse(text, out double n) && double.IsFinite(n)) Change(() => apply!(n));
                    else Notify("Invalid number", true);
                }
                editing = null;
            }
            return;
        }
        if (KeyDown(Key.Space)) { playing = !playing; manual = false; }
        if (KeyDown(Key.Left) || KeyDown(Key.Right))
        {
            playing = manual = false;
            angle = CycleSolver.Wrap(angle + (KeyDown(Key.Right) ? .1 : -.1));
        }
    }

    void FileAction(string action)
    {
        playing = false;
        bool save = action is "Save" or "Export";
        bool project = action is "Save" or "Open";
        using Forms.FileDialog dialog = save ? new Forms.SaveFileDialog() : new Forms.OpenFileDialog();
        dialog.Filter = project ? "EngineSim|*.engsim" : "CSV|*.csv";
        dialog.Title = action;
        dialog.RestoreDirectory = true;
        if (dialog.ShowDialog() != Forms.DialogResult.OK) return;
        string path = dialog.FileName;
        try
        {
            switch (action)
            {
                case "Open":
                    Change(() => config = ProjectFiles.Read(path));
                    if (!error) SetView(config.Engine == null ? 0 : 4);
                    break;
                case "Save": ProjectFiles.Save(path, config); Notify("Saved " + path); break;
                case "Export": ProjectFiles.Export(path, config, cycle); Notify("Exported complete cycle " + path); break;
                case "Cam": Change(() => Pair.Cam.Samples = Curves.Read(path, true)); break;
                case "Spring": Change(() => Active.Loads = Curves.Read(path, false)); break;
            }
        }
        catch (Exception ex) { Notify(ex.Message, true); }
    }

    public void Draw(float dt)
    {
        scale = Math.Min(g.GetWindowWidth() / 1440f, g.GetWindowHeight() / 930f);
        width = g.GetWindowWidth() / scale;
        height = g.GetWindowHeight() / scale;
        bottom = height - 263;
        lastMouse = mouse;
        mouse = input.GetMousePosition() / scale;
        click = input.IsMousePressed(Mouse.Left);
        if (!input.IsMouseDown(Mouse.Left)) dragging = null;
        Keyboard();
        if (playing) angle = CycleSolver.Wrap(angle + dt * config.Rpm * 6 * speeds[speed]);
        Header();
        Editor();
        Chart();
        Viewport();
        Inspector();
        Rect(0, height - 29, width, 29, Panel);
        Label(14, height - 24, message, error ? Red : Ink, 15);
        bool generated = config.Intake.Cam.Samples == null || config.Exhaust.Cam.Samples == null;
        Label(width - 15, height - 24, config.Demo ? "DEMO DATA   /   ILLUSTRATIVE ONLY" :
            generated ? config.Engine != null ? "A14NET BASE   /   ESTIMATED CAM PHASE" : "EXAMPLE CAM MOTION   /   ESTIMATES"
            : "ESTIMATES   /   NO STRENGTH CHECK", Ink, 15, 1);
    }

    void Header()
    {
        Rect(0, 0, width, 58, Panel);
        Rect(16, 16, 4, 26, Amber);
        Label(30, 13, "EngineSim", Ink, 25);
        if (Button(169, 15, 64, "Open")) FileAction("Open");
        if (Button(237, 15, 64, "Save")) FileAction("Save");
        if (Button(305, 15, 78, "Export")) FileAction("Export");
        if (Button(387, 15, 103, config.Demo ? "Exit demo" : "Load demo", config.Demo))
        {
            playing = false;
            if (Forms.MessageBox.Show("Replace the current setup? Save first to keep any edits.", "EngineSim", Forms.MessageBoxButtons.OKCancel) == Forms.DialogResult.OK)
            {
                Change(() => config = config.Demo ? A14Net.Create() : EngineConfiguration.Example());
                SetView(config.Demo ? 0 : 4);
            }
        }
        if (Button(522, 15, 132, "In / Exhaust", !compare)) { compare = false; if (display == 4) SetView(0); }
        if (Button(658, 15, 126, "Compare A/B", compare)) { compare = true; if (display == 4) SetView(0); }
        Label(815, 20, "RPM", Ink);
        Field(850, 16, 78, "rpm", config.Rpm, v => config.Rpm = v ?? 0);
        if (Button(945, 15, 80, playing ? "Pause" : "Play", playing)) { playing = !playing; manual = false; }
        if (Button(1029, 15, 66, "Reset")) { playing = manual = false; angle = 0; }
        if (Button(1099, 15, 82, speeds[speed] + "x")) speed = (speed + 1) % speeds.Length;
        double crank = CycleSolver.Index(angle) / 10.0;
        Label(width - 18, 14, manual ? "STATIC LIFT" : $"{crank:0.0} deg  /  {crank / 2:0.0} cam", Amber, 20, 1);
    }
}
