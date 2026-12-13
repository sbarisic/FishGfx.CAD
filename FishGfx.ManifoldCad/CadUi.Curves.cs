using System.Numerics;
using FishUI.Controls;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadUi
{
	private readonly Panel curvePanel = new() { Variant = PanelVariant.Dark, Size = new(CadLayout.RightWidth, 524) };
	private readonly List<(Label Caption, Textbox Field, Button Lock)> curveFields = new();
	private readonly List<Button> curveActions = new();
	private readonly List<Label> curveNotes = new();
	private Label curveTitle;
	private readonly List<Button> curveTabs = new();
	private Button shortestRoutes, equalRoutes, pipeScope;
	internal void PipeScope(bool visible,bool all)
	{
		pipeScope.Visible=visible;
		pipeScope.Text=all?"Apply to all: on":"Apply to all: off";
		pipeScope.Color=all?selectedTab:normalTab;
	}
	private readonly List<Button> tuneSteps = new();
	private static readonly global::FishUI.FishColor selectedTab = new(156,98,21), normalTab = new(65,78,93);
	internal void RoutePage(int page,bool absolute,bool manual,bool locked)
	{
		pipeScope.Visible=false;
		int[] pages=[0,1,3,2,4];
		for (int i=0;i<pages.Length;i++) curveTabs[i].Color = page==pages[i] ? selectedTab : normalTab;
		foreach (var step in tuneSteps)
		{
			step.Visible=page==4;
			step.Disabled=locked;
		}
		if (page!=4) return;
		curveActions[0].Color = !absolute ? selectedTab : normalTab;
		curveActions[1].Color = absolute ? selectedTab : normalTab;
		curveActions[2].Color = manual ? selectedTab : normalTab;
	}

	internal void ShowRouteModes(RoutingMode? mode)
	{
		shortestRoutes.Visible = equalRoutes.Visible = mode.HasValue;
		var active = new global::FishUI.FishColor(156,98,21);
		var idle = new global::FishUI.FishColor(65,78,93);
		shortestRoutes.Color = mode == RoutingMode.Shortest ? active : idle;
		equalRoutes.Color = mode == RoutingMode.EqualLength ? active : idle;
	}

	internal void RoutingTabs(bool active)
	{
		ShowRouteModes(null);
		pipeScope.Visible=false;
		foreach (var step in tuneSteps) step.Visible=false;
		string[] labels = active ? ["Pose","Pipe","Merge","Mode","Length","Turbo"] : ["Point","Analysis","Lengths"];
		int pitch = active ? 50 : 101;
		for (int i = 0; i < curveTabs.Count; i++)
		{
			var tab = curveTabs[i];
			tab.Visible = i < labels.Length;
			if (!tab.Visible) continue;
			tab.Color=normalTab;
			tab.Text = labels[i];
			tab.Position = new Vector2((active?6:10) + pitch*i+(i==5?6:0),36);
			tab.Size = new(active && i==4 ? 54 : pitch-2,28);
		}
	}
	private Textbox focusedCurve;
	private string originalValue;
	internal event Action<string> CurveCommand;
	internal event Action<int, double> CurveNumber;
	internal bool PrecisionOpen => curvePanel.Visible;
	internal bool PrecisionMode { get; set; }
	internal int CurvePage;

	private void CreateCurvePanel()
	{
		Label Caption(int x, int y, int width)
		{
			var label = new Label("") { Position = new Vector2(x, y), Size = new(width, 24) };
			curvePanel.AddChild(label);
			return label;
		}
		Button ActionButton(int x, int y, int width)
		{
			var button = new Button { Position = new Vector2(x, y), Size = new(width, 28) };
			button.OnButtonPressed += (_, mouse, _) =>
			{
				if (mouse != global::FishUI.FishMouseButton.Left || button.Disabled) return;
				FinishCurveField();
				CurveCommand?.Invoke(button.Text);
			};
			curvePanel.AddChild(button);
			return button;
		}
		curveTitle = Caption(12, 9, 298);
		for (int i = 0; i < 6; i++)
			curveTabs.Add(ActionButton(10 + 101 * i, 36, 98));
		pipeScope=ActionButton(10,188,298);
		shortestRoutes = ActionButton(10,222,148);
		shortestRoutes.Text = "Shortest";
		equalRoutes = ActionButton(161,222,148);
		equalRoutes.Text = "Equal length";
		foreach (var step in new[] { "-10","-5","+5","+10","+25","+50" })
		{
			var button=ActionButton(10+50*tuneSteps.Count,238,47);
			button.Text=step;
			tuneSteps.Add(button);
		}
		RoutingTabs(false);
		for (int i = 0; i < 6; i++)
		{
			int y = 74 + i * 32;
			var field = new Textbox { Position = new Vector2(116, y), Size = new(124, 27) };
			curvePanel.AddChild(field);
			curveFields.Add((Caption(12, y + 4, 104), field, ActionButton(244, y, 65)));
		}
		for (int i = 0; i < 10; i++) curveActions.Add(ActionButton(10 + 151 * (i % 2), 274 + 32 * (i / 2), 148));
		for (int i = 0; i < 16; i++) curveNotes.Add(Caption(12, 438 + i * 20, 300));
		ui.AddControl(curvePanel);
	}

	internal void FinishCurveField(bool cancel = false)
	{
		var field = focusedCurve;
		if (field == null) return;
		focusedCurve = null;
		if (cancel) field.Text = originalValue;
		else if (!field.ReadOnly && field.Text != originalValue)
		{
			try { CurveNumber?.Invoke(curveFields.FindIndex(f => f.Field == field), CurveExpression.Parse(field.Text)); }
			catch (Exception error) { field.Text = originalValue; SetStatus(error.Message, true); }
		}
		if (ui.InputActiveControl == field) ui.ClearFocus();
	}

	internal void UpdateCurveFocus(bool enter)
	{
		if (focusedCurve != null && (ui.InputActiveControl != focusedCurve || enter)) FinishCurveField();
		if (ui.InputActiveControl is Textbox field && focusedCurve != field && curveFields.Any(f => f.Field == field))
		{
			focusedCurve = field;
			originalValue = field.Text;
		}
	}

	internal void CurveInspector(string title, string[] captions, double[] values, int locks,
		string[] actions, string[] notes, int disabled = 0)
	{
		curveTitle.Text = title;
		if (locks>=0 || title=="PREVIEW")
			for(int i=0;i<3;i++) curveTabs[i].Color=CurvePage==i?selectedTab:normalTab;
		for (int i = 0; i < curveFields.Count; i++)
		{
			var (caption, field, toggle) = curveFields[i];
			caption.Visible = field.Visible = i < captions.Length;
			toggle.Visible = CurvePage == 0 && i < 3 && locks >= 0;
			if (toggle.Visible) toggle.Text = (locks & (1 << i)) != 0 ? $"Free {"XYZ"[i]}" : $"Lock {"XYZ"[i]}";
			if (!field.Visible) continue;
			caption.Text = captions[i];
			field.ReadOnly = field.Disabled = (disabled & (1 << i)) != 0;
			if (ui.InputActiveControl != field && focusedCurve != field)
			{
				string text = values[i].ToString(field.Disabled?"0.000":"0.000###", System.Globalization.CultureInfo.InvariantCulture);
				if (field.Text != text) field.Text = text;
			}
		}
		for (int i = 0; i < curveActions.Count; i++)
		{
			curveActions[i].Visible = i < actions.Length;
			if (i < actions.Length)
			{
				curveActions[i].Text = actions[i];
				curveActions[i].Color=actions[i].StartsWith("Apply") ? selectedTab : normalTab;
			}
		}
		bool preview = title == "PREVIEW";
		for (int i = 0; i < curveNotes.Count; i++)
		{
			var line = curveNotes[i];
			line.Visible = i < notes.Length;
			if (!line.Visible) continue;
			line.Position = new Vector2(12, (preview ? 78 : 438) + 20 * i);
			line.Text = notes[i];
		}
		if (actions.Length > 0) curveActions[0].Position = new Vector2(10, preview ? 436 : 274);
		if (actions.Length > 1) curveActions[1].Position = new Vector2(161, preview ? 436 : 274);
	}
}
