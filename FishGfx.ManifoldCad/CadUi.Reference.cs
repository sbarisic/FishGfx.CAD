using System.Numerics;
using FishGfx.Cad;
using FishUI.Controls;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadUi
{
	private readonly Panel referencePanel = new()
	{
		Variant = PanelVariant.Dark, Size = new(CadLayout.RightWidth, 600),
	};
	private readonly Dictionary<string, Button> scanButtons = new();
	private readonly NumericUpDown[] pose = new NumericUpDown[7];
	private Label scanTitle, scanInfo, scanPrompt;
	private NumericUpDown opacity, knownLength, pair;
	private bool updatingScan;
	internal bool ReferenceOpen => referencePanel.Visible;
	internal double KnownLength => knownLength.Value;
	internal int PairNumber => (int)pair.Value;
	internal event Action<string, bool> ReferenceRequested;
	internal event Action<string> ScanCommand;
	internal event Action<int,float> ScanField;

	internal void ShowReference(bool show)
	{
		ClearFocus();
		if (show) Inspect(false);
		referencePanel.Visible = show;
	}

	private void CreateReferenceControls()
	{
		void Open(bool relink) => OpenFile("*.ply", FilePickerMode.Open, path => ReferenceRequested?.Invoke(path, relink));
		commands["Import Reference Mesh"] = () => Open(false);
		commands["Relink"] = () => Open(true);
		Label Text(string text, int x, int y, int width = 300)
		{
			var label = new Label(text) { Position = new Vector2(x,y), Size = new(width,24) };
			referencePanel.AddChild(label);
			return label;
		}
		void Press(string command, int x, int y, int width)
		{
			var button = new Button { Text = command, Position = new Vector2(x,y), Size = new(width,28) };
			button.OnButtonPressed += (_, mouse, _) =>
			{
				if (!button.Disabled && mouse == global::FishUI.FishMouseButton.Left) ScanCommand?.Invoke(command);
			};
			scanButtons.Add(command, button);
			referencePanel.AddChild(button);
		}
		NumericUpDown Number(int x, int y, int width, float min, float max, float step, int digits, int field)
		{
			var number = new NumericUpDown(min > 0 ? min : 0, min, max, step)
			{
				Position = new Vector2(x,y), Size = new(width,27), DecimalPlaces = digits,
			};
			number.OnValueChanged += (_, value) =>
			{
				if (!updatingScan && field >= 0 && float.IsFinite(value)) ScanField?.Invoke(field, value);
			};
			referencePanel.AddChild(number);
			return number;
		}
		scanTitle = Text("REFERENCE", 12, 8);
		scanInfo = Text("", 12, 32);
		Press("Ghost",12,62,96); Press("Solid",112,62,96); Press("X-ray",212,62,96);
		Text("Opacity %",12,98,90);
		opacity = Number(98,96,76,0,100,5,0,7);
		Press("Quality",180,96,128);
		Press("Visible",12,130,96); Press("Lock",112,130,96); Press("Fit Scan",212,130,96);
		Press("Match Points",12,172,108); Press("Set Scale",124,172,90); Press("Measure",218,172,90);
		scanPrompt = Text("",12,208);
		Text("Known mm",12,239,83);
		knownLength = Number(96,236,96,0,100000,1,3,-1);
		Press("Preview",196,236,112);
		Press("Undo",12,270,66); Text("Pair",86,272,40);
		pair = Number(126,270,62,1,9999,1,0,-1);
		Press("Delete pair",192,270,116);
		Press("Move",12,310,96); Press("Rotate",112,310,96); Press("Reset",212,310,96);
		Text("Scale",12,346,66);
		pose[0] = Number(78,344,230,0.000001f,1e9f,0.1f,6,0);
		for (int i = 0; i < 6; i++)
		{
			int x = i < 3 ? 12 : 164, y = 377 + (i % 3) * 32;
			Text((i < 3 ? "" : "R") + "XYZ"[i%3],x,y+2,29);
			pose[i+1] = Number(x+30,y,114,-1000000,1000000,1,3,i+1);
		}
		Press("Flip X",12,478,96); Press("Flip Y",112,478,96); Press("Flip Z",212,478,96);
		Press("Apply",12,512,146); Press("Cancel",162,512,146);
		Press("Import",12,556,96); Press("Relink",112,556,96); Press("Remove",212,556,96);
		ui.AddControl(referencePanel);
	}

	internal void RefreshReference(ReferenceMeshState state, string info, string prompt, ReferenceTool tool, bool loading, bool ready)
	{
		if (!ReferenceOpen) return;
		bool editing = tool != ReferenceTool.None;
		bool matching = tool == ReferenceTool.Match;
		bool moving = tool is ReferenceTool.Move or ReferenceTool.Rotate;
		bool manual = ready && !state.Locked && (!editing || moving);
		string name = Path.GetFileName(state?.SourcePath) ?? "No reference";
		scanTitle.Text = name.Length > 34 ? name[..31] + "..." : name;
		scanInfo.Text = info;
		scanPrompt.Text = !editing && ready && !state.Calibrated ? "Uncalibrated - ignored by routing" : prompt;
		scanButtons["Match Points"].Text="Align points";
		scanButtons["Apply"].Text="Apply scan";
		scanButtons["Remove"].Text="Unlink";
		foreach (var (key, button) in scanButtons)
		{
			button.Disabled = key switch
			{
				"Cancel" => !editing && !loading,
				"Import" => editing || loading,
				"Relink" or "Remove" => state == null || editing || loading,
				"Apply" => !editing || tool == ReferenceTool.Measure,
				"Preview" => !matching && tool != ReferenceTool.Scale,
				"Undo" => !editing || moving,
				"Delete pair" => !matching,
				"Move" or "Rotate" or "Reset" or "Flip X" or "Flip Y" or "Flip Z" => !manual,
				"Lock" or "Match Points" or "Measure" or "Set Scale" => !ready || editing,
				_ => !ready,
			};
			bool active = key switch
			{
				"Ghost" => state?.Display == ReferenceDisplay.Ghost,
				"Solid" => state?.Display == ReferenceDisplay.Solid,
				"X-ray" => state?.Display == ReferenceDisplay.XRay,
				"Flip X" => state?.FlipX == true,
				"Flip Y" => state?.FlipY == true,
				"Flip Z" => state?.FlipZ == true,
				"Match Points" => matching,
				"Set Scale" => tool == ReferenceTool.Scale,
				_ => key == tool.ToString(),
			};
			button.Color = active ? new global::FishUI.FishColor(156,98,21) : new global::FishUI.FishColor(65,78,93);
		}
		scanButtons["Cancel"].Text = loading ? "Cancel load" : tool == ReferenceTool.Measure ? "Done" : "Cancel";
		scanButtons["Visible"].Text = state?.Visible == true ? "Hide (V)" : "Show (V)";
		scanButtons["Lock"].Text = state?.Locked == true ? "Unlock" : "Lock";
		scanButtons["Quality"].Text = state?.Quality.ToString() ?? "Adaptive";
		knownLength.Disabled = tool != ReferenceTool.Scale;
		pair.Disabled = !matching;
		opacity.Disabled = !ready || state.Display == ReferenceDisplay.Solid;
		for (int i = 0; i < pose.Length; i++) pose[i].Disabled = !manual;
		if (state == null) return;
		updatingScan = true;
		opacity.Value = state.Opacity * 100;
		var (x,y,z) = state.Position;
		var (rx,ry,rz) = state.Rotation.ToEulerDegrees();
		ReadOnlySpan<double> fields = [state.Scale,x,y,z,rx,ry,rz];
		for (int i = 0; i < fields.Length; i++)
			if (ui.InputActiveControl != pose[i].InternalTextbox) pose[i].Value = (float)fields[i];
		updatingScan = false;
	}
}
