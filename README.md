# README #

This contains our Unreal simulation stuff. Unreal 4.20

HUSKY_KRC:
Simulation items related to ARC project in the KRC test world.

Note: This project contains the ROS integration plugin: https://github.com/code-iai/ROSIntegration

One issue that may appear in compilation is if the project does not find the header files that are included in the plugin content.
If this is the case the way to fix that issue is: 

modify: <project name>/Source/<project name>.Build.cs

From:

		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "InputCore" });
		
		PrivateDependencyModuleNames.AddRange(new string[] { 	});
		
To:
		
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "InputCore", "ROSIntegration" });
		
		PublicIncludePaths.AddRange(new string[] { "ROSIntegration/Public", "ROSIntegration/Classes" });
		
		PrivateDependencyModuleNames.AddRange(new string[] { "ROSIntegration" });