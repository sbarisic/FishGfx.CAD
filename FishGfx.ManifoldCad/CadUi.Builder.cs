using System.Numerics;
using FishUI.Controls;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadUi
{
	private readonly Dictionary<string, Action> commands = new();
	private readonly List<(Control Control, float Offset)> modelOffsets = new();
	private readonly Control[] placementControls;
	internal string Status { get; private set; } = "";
	internal bool Error { get; private set; }
	internal bool Modal => ui.ModalControl != null;
	internal bool Typing => ui.InputActiveControl is Textbox or NumericUpDown;
	internal bool ModelOpen => modelPanel.Visible;
	internal bool InspectorOpen => inspectorPanel.Visible;
	private bool HasPanels => ModelOpen || InspectorOpen || ReferenceOpen || Modal;
	internal RunnerDraft PendingPipe { get; private set; }
	internal void Execute(string command) => commands[command]();
	internal void ToggleModel() { ui.ClearFocus(); modelPanel.Visible = !ModelOpen; }
	internal void Inspect(bool show) { ui.ClearFocus(); if (show) referencePanel.Visible = false; inspectorPanel.Visible = show; }
	internal void ClearFocus() => ui.ClearFocus();
	internal bool Covers(Vector2 mouse) => Modal ||
		(ReferenceOpen && mouse.X >= window.Width - CadLayout.RightWidth &&
			mouse.Y >= window.Height - CadLayout.ToolbarHeight - referencePanel.Size.Y) ||
		(ModelOpen && mouse.X <= CadLayout.LeftWidth) ||
		(InspectorOpen && mouse.X >= window.Width - CadLayout.RightWidth &&
			mouse.Y >= window.Height - CadLayout.ToolbarHeight - inspectorPanel.Size.Y);

	private void Placement(bool visible)
	{
		if (outletSelector.IsOpen) outletSelector.Close();
		outletSelector.Visible = false;
		foreach (var control in placementControls) control.Visible = visible;
		for (int i = 0; i < parameters.Length; i++)
		{
			float y = (visible ? 354 : 54) + i * 55;
			parameterLabels[i].Position = new Vector2(16, y);
			parameters[i].Position = new Vector2(16, y + 25);
		}
		inspectorPanel.Size = new Vector2(CadLayout.RightWidth, visible ? 530 : 235);
	}

	internal void ShowPipe(RunnerDraft draft)
	{
		PendingPipe = draft;
		if (draft == null) { Inspect(false); return; }
		synchronizing = true;
		Placement(false);
		inspectorTitle.Text = "RUNNER  /  SECTION";
		string[] labels = ["Outside diameter (mm)", "Wall thickness (mm)", "Loft length (mm)"];
		double[] values = [draft.Diameter, draft.Wall, draft.Loft];
		for (int i = 0; i < parameters.Length; i++)
		{
			parameters[i].Visible = parameterLabels[i].Visible = i < 3;
			if (i >= 3) continue;
			parameters[i].Disabled = false;
			parameterLabels[i].Text = labels[i];
			parameters[i].Value = (float)values[i];
		}
		synchronizing = false;
		Inspect(true);
	}

	private void UpdatePipe(int index, double value)
	{
		var draft = PendingPipe;
		if (!double.IsFinite(value) || value <= 0 || (index == 0 && value <= 2 * draft.Wall) ||
			(index == 1 && value * 2 >= draft.Diameter) ||
			(index == 2 && draft.Points.Count > 0 &&
				value >= FishGfx.Cad.CadPoint3.Dot(draft.Points[0] - draft.Frame.Origin, draft.Frame.Tangent)))
		{
			SetStatus("Check section dimensions and first-point clearance.", true);
			ShowPipe(draft);
			return;
		}
		if (index == 0) draft.Diameter = value;
		if (index == 1) draft.Wall = value;
		if (index == 2) draft.LoftLength = value;
	}
}
