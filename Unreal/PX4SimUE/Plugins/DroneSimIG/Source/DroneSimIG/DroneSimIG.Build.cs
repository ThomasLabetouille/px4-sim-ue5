using System.IO;
using UnrealBuildTool;

public class DroneSimIG : ModuleRules
{
	public DroneSimIG(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "Sockets", "Networking", "InputCore" });
		// The host/IG protocol header is shared with the C++ host (single source of truth, no copy).
		PublicIncludePaths.Add(Path.GetFullPath(Path.Combine(ModuleDirectory, "../../../../../../PX4Link/include")));
	}
}
