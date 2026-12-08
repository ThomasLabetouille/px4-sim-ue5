using UnrealBuildTool;

public class PX4SimUEEditorTarget : TargetRules
{
	public PX4SimUEEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("PX4SimUE");
	}
}
