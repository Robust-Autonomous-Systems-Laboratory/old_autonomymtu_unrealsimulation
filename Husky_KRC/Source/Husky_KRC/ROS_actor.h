// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "ROS_actor.generated.h"


UCLASS()
class HUSKY_KRC_API AROS_actor : public AActor
{
	GENERATED_BODY()
	
	/** Activate Fancy New Project-Specific System Created in C++! */
UFUNCTION(BlueprintCallable, Category="SunShine")
virtual void Test(FString message);
	
	
public:	
	// Sets default values for this actor's properties
	AROS_actor();

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	
	
};
