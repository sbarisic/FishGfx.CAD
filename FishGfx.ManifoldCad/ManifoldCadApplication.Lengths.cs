using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private RunnerLength CurrentLength(CadRunner runner)
	{
		if (!evaluations.TryGetValue(runner.Id, out var result) || result.EditRevision != runner.EditRevision)
			return default;
		if (result.GenerationStamp.OwnerKind == CadGenerationOwnerKind.CollectorSystem &&
			!project.CollectorSystems.Any(c => c.GenerationStamp == result.GenerationStamp)) return default;
		return RunnerLength.Measure(result, viewport.Dragging, runner.Id == extensionRunner ? builder.Draft : null);
	}

	private void DrawRunnerLengths(RenderPass pass, float w, float h)
	{
		int count = project.Runners.Count;
		float left = ui.ModelOpen ? CadLayout.LeftWidth + 15 : 15;
		float right = w - (ui.InspectorOpen || ui.ReferenceOpen ? CadLayout.RightWidth + 15 : 15);
		float bottom = HudBottom + (HasSelectedSection ? 134 : 96);
		float top = h - 96;
		float width = Math.Min(254, right-left);
		if (count == 0 || width < 170 || top-bottom < 76) return;
		float row = Math.Min(21, (top-bottom-12)/(count+2));
		float height = row*(count+2)+12;
		var box = new CadRect(left,top-height,width,height);
		int covered = viewport.CountCoveredHandles(box);
		if (covered > 0)
		{
			float rightTop = currentScan?.State is { Visible: true, Calibrated: false } ? h-126 : top;
			TryPosition(right-width,rightTop-height);
			TryPosition(left,bottom);
			TryPosition(right-width,bottom);
		}
		void TryPosition(float x, float y)
		{
			if (covered == 0 || y < bottom) return;
			var candidate = new CadRect(x,y,width,height);
			int hits = viewport.CountCoveredHandles(candidate);
			if (hits < covered) { box = candidate; covered = hits; }
		}

		float x = box.X, y = box.Y + height - row;
		float size = Math.Min(13, row-2);
		void Label(float offset, string text, Color color) => pass.DrawText(font,new(x+offset,y),text,color,size);
		pass.FillRectangle(x,box.Y,width,height,Ink);
		Label(11,"RUNNER LENGTHS",Muted);
		Label(width-29,"mm",Muted);
		double min = double.PositiveInfinity, max = 0;
		bool complete = true, estimated = false;
		int limit = (int)((width-104)/7.6f);
		foreach (var runner in project.Runners)
		{
			y -= row;
			var length = CurrentLength(runner);
			bool active = runner == ActiveRunner;
			Color color = length.Invalid ? new Color(255,98,80) : active ? Accent : TextColor;
			if (active) pass.FillRectangle(x,y-2,3,row-2,Accent);
			string name = runner.Name;
			Label(11,name.Length > limit ? name[..(limit-3)] + "..." : name,color);
			if (!length.Available) { complete = false; Label(width-83,"       --",Muted); continue; }
			min = Math.Min(min,length.Millimetres);
			max = Math.Max(max,length.Millimetres);
			estimated |= length.Estimated;
			string value = (length.Estimated ? "~" : "") + length.Millimetres.ToString("F1");
			Label(width-83,value.PadLeft(9),color);
		}
		y -= row;
		pass.FillRectangle(x+10,y+row-3,width-20,1,Slate);
		Label(11,"Max - min",Muted);
		string spread = complete ? (estimated ? "~" : "") + (max-min).ToString("F1") : "--";
		Label(width-83,spread.PadLeft(9),TextColor);
	}
}
