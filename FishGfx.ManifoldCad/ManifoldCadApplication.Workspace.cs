using System.Numerics;
using FishGfx.Graphics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private readonly List<string> recentProjects=new();
	private static string RecentFile => Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
		"FishGfx","ManifoldCad","recent.txt");
	private string projectFile;
	private int? savedModel;

	private void ReadRecent()
	{
		try
		{
			if (File.Exists(RecentFile))
				recentProjects.AddRange(File.ReadLines(RecentFile).Where(File.Exists).Distinct(StringComparer.OrdinalIgnoreCase).Take(4));
		}
		catch (Exception e) when (e is IOException or UnauthorizedAccessException) { Console.WriteLine(e.Message); }
	}

	// Track model edits separately from exact build freshness and camera navigation.
	private int WorkspaceStamp()
	{
		var hash=new HashCode();
		hash.Add(project.CurveSettings);
		hash.Add(project.FlangeFillets);
		hash.Add(project.View.ShowTurbos);
		foreach(var c in project.CollectorSystems)
			if(c.HasG25) hash.Add(project.View.Turbos.GetValueOrDefault(c.Id)??TurboPlacement.Default(c.OutletFrame));
		if (project.View.Reference is {} scan)
			hash.Add(scan with { RelativePath="",Rotation=scan.Rotation.Normalized() });
		foreach (var p in project.Parts) { hash.Add(p.Id); hash.Add(p.Transform); hash.Add(p.Name); }
		foreach (var m in project.Mates) { hash.Add(m.Id); hash.Add(m.LocalFrame); hash.Add(m.Name); }
		foreach (var c in project.CollectorSystems) { hash.Add(c.Id); hash.Add(c.GenerationRevision); hash.Add(c.Name); }
		foreach (var r in project.Runners)
		{
			hash.Add(r.Id); hash.Add(r.EditRevision); hash.Add(r.Name); hash.Add(r.LengthIntent);
			foreach (var n in r.Graph.Nodes) { hash.Add(n.X); hash.Add(n.Y); }
			foreach (var rule in r.CurveRules) hash.Add(rule);
		}
		return hash.ToHashCode();
	}

	private void RememberProject(string file)
	{
		projectFile=file;
		ui.FitStudyName=(Path.GetFileNameWithoutExtension(file)??"manifold")+"_turbo_fit.step";
		savedModel=WorkspaceStamp();
		if (file==null || autoMode) return;
		var full=Path.GetFullPath(file);
		recentProjects.RemoveAll(p=>StringComparer.OrdinalIgnoreCase.Equals(p,full));
		recentProjects.Insert(0,full);
		if (recentProjects.Count>4) recentProjects.RemoveAt(4);
		try
		{
			Directory.CreateDirectory(Path.GetDirectoryName(RecentFile));
			File.WriteAllLines(RecentFile,recentProjects);
		}
		catch (Exception e) when (e is IOException or UnauthorizedAccessException) { Console.WriteLine(e.Message); }
	}

	private string RecentEntry(int index)
	{
		string name=Path.GetFileNameWithoutExtension(recentProjects[index]);
		return $"Recent {index+1}  "+(name.Length>14 ? name[..12]+".." : name);
	}

	private void StartButtons(float w,float h)
	{
		if (project.Parts.Count!=0 || project.Runners.Count!=0 || builder.Active || builder.Tool!=BuildTool.Select ||
			ui.ModelOpen || ui.ReferenceOpen || ui.InspectorOpen || menu!=null || builder.GraphOpen || ui.Modal) return;
		buttons.Add((new(w/2-183,h/2,179,38),"Import flange STEP",true));
		buttons.Add((new(w/2+4,h/2,179,38),"Open project file",false));
		if (recentProjects.Count>0) buttons.Add((new(w/2-105,h/2-45,210,34),RecentEntry(0),false));
	}

	private void DrawWorkspace(RenderPass pass,float w,float h)
	{
		if (w>1360)
		{
			string title=Path.GetFileNameWithoutExtension(projectFile)??"Untitled";
			bool dirty=savedModel.HasValue ? savedModel!=WorkspaceStamp() :
				project.Parts.Count>0 || project.Runners.Count>0 || project.View.Reference!=null;
			int max=(int)((w-1275)/8);
			if (title.Length>max) title=title[..(max-3)]+"...";
			pass.DrawText(font,new(882,h-30),title+(dirty?" *":""),dirty?Accent:Muted,14);
		}
		if (buttons.Any(x=>x.Name=="Import flange STEP"))
		{
			pass.FillRectangle(w/2-195,h/2-55,390,142,Ink);
			pass.DrawText(font,new(w/2-182,h/2+54),"Start a manifold",TextColor,19);
		}
		if (ui.TurboOpen || menu!=null || builder.Routing is not { Page:3, Layout:{} c } || !ui.InspectorOpen ||
			h<810 || ui.Modal) return;
		// Side elevation, deliberately schematic. Both dimensions are axial.
		float x=w-310,y=h-740;
		pass.FillRectangle(x,y,300,155,Ink);
		void Edge(float a,float b,float d,float e,Color color) =>
			pass.DrawLine(new Vertex2(new(x+a,y+b),color),new Vertex2(new(x+d,y+e),color),2);
		void Note(int a,int b,string label,Color color)=>pass.DrawText(font,new(x+a,y+b),label,color,13);
		var angle=CompactCollector.EntryDegrees(c);
		float tilt=26*(float)Math.Tan(angle*Math.PI/180);
		foreach(int sign in new[]{-1,1})
		{
			Edge(80+sign*(48+tilt),137,80+sign*48,111,Accent);
			Edge(80+sign*48,111,80+sign*19,31,TextColor);
		}
		Edge(43,27,117,27,Accent);
		Edge(144,31,144,111,Muted);
		Edge(138,31,150,31,Muted);
		Edge(138,111,150,111,Muted);
		Note(159,119,$"Entry {angle:F1} deg",Accent);
		Note(159,80,"Merge height",Muted);
		Note(159,60,$"{(c.AutoLength?c.OutletProfile.OuterDiameterMillimetres:c.MergeLength):F2} mm",TextColor);
		Note(16,6,$"Outlet    Total reach {CompactCollector.Reach(c):F2} mm",Accent);
	}
}
