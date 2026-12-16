global using FishGfx.EngineSim.Core;
global using System.Numerics;
global using C = FishUI.FishColor;
global using Mouse = FishUI.FishMouseButton;
global using Key = FishUI.FishKey;
global using Forms = System.Windows.Forms;
using FishGfx.FishUI;
using FishGfx.Graphics;
using System.Diagnostics;
using System.Globalization;
using System.Drawing;
using System.Drawing.Imaging;
using System.Runtime.InteropServices;

namespace FishGfx.EngineSim;

internal static class Program
{
    [STAThread]
    static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        string? capture = args.FirstOrDefault(x => x.EndsWith(".png", StringComparison.OrdinalIgnoreCase));
        try
        {
            var screen = Forms.Screen.PrimaryScreen!.WorkingArea;
            var options = new RenderWindowOptions
            {
                Title = "FishGfx  /  EngineSim",
                Width = Math.Min(1600, screen.Width - 40),
                Height = Math.Min(990, screen.Height - 70),
                Resizable = true,
                VSync = true
            };
            if (capture != null && args.FirstOrDefault(a => a.StartsWith("--size=")) is string size)
            {
                var parts = size[7..].Split('x');
                if (parts.Length != 2 || !int.TryParse(parts[0], out int w) || !int.TryParse(parts[1], out int h)
                    || w is < 640 or > 7680 || h is < 480 or > 4320)
                    throw new ArgumentException("Expected a capture size such as --size=1600x990.");
                options.Width = w;
                options.Height = h;
            }
            using var window = new RenderWindow(options);
            using var input = new FishUIInputAdapter(window) { Enabled = true };
            using var gfx = new FishUIGraphicsBackend(window);
            var app = new Simulator(input, gfx, args);
            var timer = Stopwatch.StartNew();
            double previous = 0;
            var camera = new Camera();
            var state = RenderState.Default with { CullMode = CullMode.None, DepthTestEnabled = false, DepthWriteEnabled = false };
            for (int i = 0; !window.IsCloseRequested; i++)
            {
                input.BeginFrame();
                window.PollEvents();
                if (window.Width < 2 || window.Height < 2 || window.FramebufferSize.X < 1 || window.FramebufferSize.Y < 1)
                {
                    Thread.Sleep(50);
                    continue;
                }
                double now = timer.Elapsed.TotalSeconds;
                float dt = (float)Math.Min(.1, now - previous);
                previous = now;
                camera.SetOrthogonal(0, 0, window.Width, window.Height);
                var view = new RenderView(camera);
                using var frame = window.Graphics.BeginFrame();
                using (var pass = frame.BeginPass(window.Graphics.Backbuffer, new RenderPassDescriptor
                {
                    View = view,
                    State = state,
                    ColorLoadAction = RenderLoadAction.Clear,
                    ClearColor = new FishGfx.Color(Simulator.Bg.R, Simulator.Bg.G, Simulator.Bg.B)
                }))
                using (gfx.UseRenderPass(pass, view, state))
                {
                    gfx.BeginDrawing(dt);
                    app.Draw(dt);
                    gfx.EndDrawing();
                }
                if (capture != null && i >= 2)
                {
                    Capture(window, capture);
                    frame.Present();
                    return 0;
                }
                frame.Present();
            }
            return 0;
        }
        catch (Exception ex)
        {
            if (capture != null) File.WriteAllText(capture + ".log", ex.ToString());
            else Forms.MessageBox.Show(ex.ToString(), "EngineSim");
            return 1;
        }
    }

    static void Capture(RenderWindow window, string path)
    {
        window.ReadPixels();
        int w = (int)window.FramebufferSize.X, h = (int)window.FramebufferSize.Y;
        using var bitmap = new Bitmap(w, h);
        var data = bitmap.LockBits(new Rectangle(0, 0, w, h), ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
        int[] row = new int[w];
        for (int y = 0; y < h; y++)
        {
            for (int x = 0; x < w; x++)
            {
                var pixel = window.GetPixel(x, y);
                row[x] = -16777216 | pixel.R << 16 | pixel.G << 8 | pixel.B;
            }
            Marshal.Copy(row, 0, data.Scan0 + y * data.Stride, w);
        }
        bitmap.UnlockBits(data);
        bitmap.Save(path, ImageFormat.Png);
    }
}
