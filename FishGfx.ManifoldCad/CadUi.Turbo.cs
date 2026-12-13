using System.Globalization;
using System.Numerics;
using FishGfx.Cad;
using FishUI.Controls;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadUi
{
	private readonly Panel turboPanel = new() { Variant=PanelVariant.Dark,Size=new(CadLayout.RightWidth,646) };
	private readonly Dictionary<string,Button> turboButtons = new();
	private readonly Textbox[] angles = new Textbox[2];
	private readonly Slider[] turboSliders = new Slider[3];
	private readonly Label[] turboInfo = new Label[6];
	private int angleFocus=-1;
	private string originalAngle;
	private bool syncingTurbo;
	internal bool TurboOpen => turboPanel.Visible;
	internal event Action<Guid> TurboSelected;
	internal event Action<string> TurboCommand;
	internal event Action<int,double,bool> TurboNumber;

	internal void ShowTurbo()
	{
		Inspect(false);
		referencePanel.Visible=false;
		turboPanel.Visible=true;
	}

	private void CreateTurboPanel()
	{
		Label Text(string text,int x,int y,int width=300)
		{
			var label=new Label(text){Position=new Vector2(x,y),Size=new(width,23)};
			turboPanel.AddChild(label);
			return label;
		}
		void ButtonAt(string name,int x,int y,int w)
		{
			var button=new Button {Text=name, Position=new Vector2(x,y),Size=new(w,27)};
			button.OnButtonPressed+=(_,mouse,_)=>
			{
				if(mouse!=global::FishUI.FishMouseButton.Left || button.Disabled) return;
				FinishAngle(false);
				TurboCommand?.Invoke(name);
			};
			turboButtons.Add(name,button);
			turboPanel.AddChild(button);
		}
		void Track(int i,int x,int y,int w)
		{
			var track=new Slider{Position=new Vector2(x,y),Size=new(w,15),MinValue=i==2?10:0,
				MaxValue=i==2?100:359.9f,Step=i==2?1:.1f,UseThemeColors=false,FillColor=new(225,151,47)};
			track.OnValueChanged+=(_,value)=>
			{
				if(syncingTurbo) return;
				FinishAngle(false);
				TurboNumber?.Invoke(i,Math.Round(value,1),true);
			};
			turboPanel.AddChild(track);
			turboSliders[i]=track;
		}

		turboInfo[0]=Text("",12,9,210);
		ButtonAt("Close",231,7,78);
		Text("PSR4849G   /   0.49 dual V-band IWG",12,38);
		Text("Approximate geometry and linkage",12,60);
		ButtonAt("Visible",10,87,92);
		ButtonAt("Frame turbo",106,87,105);
		ButtonAt("Next",215,87,94);
		ButtonAt("Along shaft",10,119,147);
		ButtonAt("Along V-band",162,119,147);
		for(int i=0;i<2;i++)
		{
			int y=159+i*76;
			Text(i==0?"V-band deg":"Compressor deg",12,y+4,115);
			var box=new Textbox{Position=new Vector2(126,y),Size=new(84,27)};
			turboPanel.AddChild(box);
			angles[i]=box;
			ButtonAt(i==0?"Reset V":"Reset C",215,y,94);
			ButtonAt(i==0?"V -5":"C -5",10,y+32,55);
			Track(i,73,y+38,173);
			ButtonAt(i==0?"V +5":"C +5",254,y+32,55);
		}
		ButtonAt("Rod details",10,312,115);
		turboInfo[1]=Text("",131,316,180);
		string[] names=["Turbine","Bearing","Compressor","Wastegate"];
		for(int i=0;i<4;i++) ButtonAt(names[i],10+152*(i%2),349+32*(i/2),147);
		turboInfo[2]=Text("",12,422,125);
		Track(2,136,425,168);
		ButtonAt("Highlight hits",10,454,147);
		ButtonAt("Show overlaps",162,454,147);
		for(int i=3;i<6;i++) turboInfo[i]=Text("",12,492+(i-3)*23);
		ButtonAt("Export Fit Study STEP",10,570,299);
		ButtonAt("Back to route",10,607,299);
		ui.AddControl(turboPanel);
	}

	internal void UpdateTurboFocus(bool enter)
	{
		if(angleFocus>=0 && (ui.InputActiveControl!=angles[angleFocus] || enter)) FinishAngle(false);
		if(angleFocus<0 && ui.InputActiveControl is Textbox box && Array.IndexOf(angles,box) is int i && i>=0)
		{
			angleFocus=i;
			originalAngle=box.Text;
		}
	}
	internal void FinishAngle(bool cancel)
	{
		if(angleFocus<0) return;
		int index=angleFocus;
		angleFocus=-1;
		var box=angles[index];
		if(cancel) box.Text=originalAngle;
		else if(box.Text!=originalAngle)
		{
			try { TurboNumber?.Invoke(index,CurveExpression.Parse(box.Text),false); }
			catch(Exception e) { box.Text=originalAngle; SetStatus(e.Message,true); }
		}
		if(ui.InputActiveControl==box) ui.ClearFocus();
	}

	internal void TurboInfo(TurboPlacement p,string title,bool routing,bool details,string[] notes)
	{
		if(!TurboOpen) return;
		turboPanel.Size=new(CadLayout.RightWidth,routing?646:610);
		var s=p.Settings;
		turboInfo[0].Text=title;
		turboInfo[1].Text=details?$"{(TurboPlacement.Lever-TurboPlacement.Link).Length:F0}>{p.RodLength:F1}mm {p.Deviation:F1}deg":$"Est. {p.RodLength:F1} mm";
		turboInfo[2].Text=$"Opacity {s.Opacity}%";
		for(int i=0;i<3;i++) turboInfo[3+i].Text=notes[i];
		turboInfo[3].SetColorOverride("Text",notes[0].StartsWith("UNCALIBRATED")?new global::FishUI.FishColor(255,185,77):new global::FishUI.FishColor(219,228,238));
		turboButtons["Back to route"].Visible=routing;
		turboButtons["Export Fit Study STEP"].Disabled=routing;
		turboButtons["Next"].Disabled=routing;
		void Active(string name,bool active) => turboButtons[name].Color=active?selectedTab:normalTab;
		Active("Visible",s.Visible);
		Active("Highlight hits",s.Highlight);
		Active("Rod details",details);
		Active("Turbine",(s.Parts&1)!=0);
		Active("Bearing",(s.Parts&2)!=0);
		Active("Compressor",(s.Parts&4)!=0);
		Active("Wastegate",(s.Parts&8)!=0);
		syncingTurbo=true;
		for(int i=0;i<2;i++)
		{
			var value=i==0?s.InletDegrees:s.CompressorDegrees;
			if(i!=angleFocus && ui.InputActiveControl!=angles[i])
			{
				var text=value.ToString("0.0##",CultureInfo.InvariantCulture);
				if(angles[i].Text!=text) angles[i].Text=text;
			}
			turboSliders[i].Value=(float)value;
		}
		turboSliders[2].Value=s.Opacity;
		syncingTurbo=false;
	}
}
