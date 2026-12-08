using UnrealBuildTool;

public class PX4SimUETarget : TargetRules
{
	public PX4SimUETarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("PX4SimUE");
	}
}
