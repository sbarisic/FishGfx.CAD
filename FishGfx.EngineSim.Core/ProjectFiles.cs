using System.Globalization;
using System.Text.Json;

namespace FishGfx.EngineSim.Core;

public static class ProjectFiles
{
    private static readonly JsonSerializerOptions Options = new()
    {
        WriteIndented = true,
        IgnoreReadOnlyProperties = true,
        RespectNullableAnnotations = true
    };

    public static EngineConfiguration Read(string path)
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(path));
        if (doc.RootElement.ValueKind != JsonValueKind.Object || !doc.RootElement.TryGetProperty("Version", out _))
            throw new InvalidDataException("Missing project version.");
        CheckNumbers(doc.RootElement);
        var c = doc.Deserialize<EngineConfiguration>(Options) ?? throw new InvalidDataException("Empty project.");
        c.Validate();
        return c;
    }

    static void CheckNumbers(JsonElement element)
    {
        if (element.ValueKind == JsonValueKind.Number && !double.IsFinite(element.GetDouble()))
            throw new InvalidDataException("Project numbers must be finite.");
        if (element.ValueKind == JsonValueKind.Object)
            foreach (var item in element.EnumerateObject()) CheckNumbers(item.Value);
        if (element.ValueKind == JsonValueKind.Array)
            foreach (var item in element.EnumerateArray()) CheckNumbers(item);
    }

    public static void Save(string path, EngineConfiguration c)
    {
        c.Validate();
        File.WriteAllText(path, JsonSerializer.Serialize(c, Options));
    }

    public static void Export(string path, EngineConfiguration c, Cycle cycle)
    {
        using var writer = new StreamWriter(path);
        writer.WriteLine("crank_deg,cam_deg,time_ms,rpm,bank,case,demo,retainer,spring,seating,installed_mm,lift_mm,height_mm,compression_mm,velocity_m_s,accel_m_s2,spring_N,inertia_N,retainer_inertia_N,required_N,bind_gap_mm,seal_gap_mm,guide_gap_mm,piston_drop_mm,piston_velocity_m_s,piston_gap_mm,contact_risk,interference");
        var valves = new[] { c.Intake.A, c.Intake.B, c.Exhaust.A, c.Exhaust.B };
        for (int i = 0; i < CycleSolver.Count; i++)
            for (int j = 0; j < valves.Length; j++)
            {
                var v = valves[j];
                var s = cycle.Traces[j].States[i];
                var p = cycle.Piston[i];
                double crank = i / 10.0;
                double cam = CycleSolver.Wrap(crank + (j < 2 ? c.Intake : c.Exhaust).Cam.Advance) / 2;
                writer.WriteLine(string.Join(',', new object?[] {
                crank,cam,cycle.Milliseconds(crank,c.Rpm),c.Rpm,j < 2 ? "intake" : "exhaust",j%2 == 0 ? "A" : "B",
                c.Demo,v.Replacement ? "replacement" : "original",v.Dbilas ? "dbilas" : "original",v.Seating,v.Installed,
                s.Lift,s.Height,s.Compression,s.Velocity,s.Acceleration,s.SpringN,s.InertiaN,s.RetainerN,s.RequiredN,
                s.BindGap,s.SealGap,s.GuideGap,p.Drop,p.Velocity,s.PistonGap,s.ContactRisk,s.Interference
            }.Select(value => Convert.ToString(value, CultureInfo.InvariantCulture))));
            }
    }
}
