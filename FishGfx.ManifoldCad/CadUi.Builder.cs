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
	internal bool InspectorOpen => inspectorPanel.Visible || PrecisionOpen || TurboOpen;
	private bool HasPanels => ModelOpen || InspectorOpen || ReferenceOpen || Modal;
	internal RunnerDraft PendingPipe { get; private set; }
	internal void Execute(string command) => commands[command]();
	internal void ToggleModel() { ui.ClearFocus(); modelPanel.Visible = !ModelOpen; }
	internal void Inspect(bool show)
	{
		FinishAngle(false);
		turboPanel.Visible=false;
		FinishCurveField();
		ui.ClearFocus();
		if (show) referencePanel.Visible = false;
		inspectorPanel.Visible = show && !PrecisionMode;
		curvePanel.Visible = show && PrecisionMode;
	}
	internal void ClearFocus() => ui.ClearFocus();
	internal bool Covers(Vector2 mouse) => Modal ||
		(TurboOpen && mouse.X>=window.Width-CadLayout.RightWidth && mouse.Y>=window.Height-CadLayout.ToolbarHeight-turboPanel.Size.Y) ||
		(ReferenceOpen && mouse.X >= window.Width - CadLayout.RightWidth &&
			mouse.Y >= window.Height - CadLayout.ToolbarHeight - referencePanel.Size.Y) ||
		(ModelOpen && mouse.X <= CadLayout.LeftWidth) ||
		(PrecisionOpen && mouse.X >= window.Width - CadLayout.RightWidth && mouse.Y >= window.Height - CadLayout.ToolbarHeight - curvePanel.Size.Y) ||
		(inspectorPanel.Visible && mouse.X >= window.Width - CadLayout.RightWidth &&
			mouse.Y >= window.Height - CadLayout.ToolbarHeight - inspectorPanel.Size.Y);

	private float inspectorScroll;
	private Panel scrolled;
	internal bool ScrollInspector(Vector2 mouse,float wheel)
	{
		Panel panel=TurboOpen?turboPanel:ReferenceOpen?referencePanel:PrecisionOpen?curvePanel:inspectorPanel.Visible?inspectorPanel:null;
		if (panel!=scrolled)
		{
			scrolled=panel;
			inspectorScroll=0;
		}
		if (panel==null) return false;
		float limit=Math.Max(0,panel.Size.Y+CadLayout.ToolbarHeight+40-window.Height);
		bool scroll=limit>0 && wheel!=0 && mouse.X>=window.Width-CadLayout.RightWidth && !Typing;
		inspectorScroll=Math.Clamp(inspectorScroll-(scroll?Math.Sign(wheel)*54:0),0,limit);
		panel.Position=Absolute(window.Width-CadLayout.RightWidth,CadLayout.ToolbarHeight-inspectorScroll);
		return scroll;
	}

	private void PlaceFillets(float y)
	{
		fillets.Visible = filletRadius.Visible = filletLimit.Visible = true;
		fillets.Position = new Vector2(16, y);
		filletRadius.Position = new Vector2(16, y + 42);
		filletLimit.Position = new Vector2(16, y + 70);
		inspectorPanel.Size = new(CadLayout.RightWidth, y + 110);
	}

	private void Placement(bool visible)
	{
		fillets.Visible = filletRadius.Visible = filletLimit.Visible = false;
		if (outletSelector.IsOpen) outletSelector.Close();
		autoRouteButton.Visible = collectorTurbo.Visible = false;
		outletSelector.Visible = false;
		foreach (var control in placementControls) control.Visible = visible;
		for (int i = 0; i < parameters.Length; i++)
		{
			float y = (visible ? 354 : 54) + i * 55;
			parameterLabels[i].Position = new Vector2(16, y);
			parameters[i].Position = new Vector2(16, y + 25);
		}
		inspectorPanel.Size = new Vector2(CadLayout.RightWidth, visible ? 530 : 235);
		if (visible && !collectorEditing) PlaceFillets(350);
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
