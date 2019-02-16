// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "ReadWriteFile.generated.h"

/**
 * 
 */
UCLASS()
class HUSKY_KRC_API UReadWriteFile : public UBlueprintFunctionLibrary
{
	GENERATED_BODY() public:

	// Create the Blueprint callable buttons/stuff's
	UFUNCTION(BlueprintPure, Category = "FileI/O", meta = (Keywords = "Load Text"))
		static bool LoadText(FString FileName, FString& SaveText);

	UFUNCTION(BlueprintCallable, Category = "FileI/O", meta = (Keywords = "Save Text"))
		static bool SaveText(FString SaveText, FString FileName);
	
};
