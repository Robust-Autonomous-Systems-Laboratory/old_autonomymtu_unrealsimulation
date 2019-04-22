// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "Camera/CameraComponent.h"
#include "Components/ChildActorComponent.h"
#include "Components/InputComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/TimelineComponent.h"
#include "Curves/CurveFloat.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/SpringArmComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "Templates/SubclassOf.h"
#include "Lidar.h"
#include "ROS_actor.h"
#include "Husky.generated.h"

UCLASS()
class HUSKY_KRC_API AHusky : public APawn
{
	GENERATED_BODY()
	
public:
	// Sets default values for this pawn's properties
	AHusky();

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

#if WITH_EDITOR
	// Called when a UPROPERTY is changed in the editor
	virtual void PostEditChangeProperty(struct FPropertyChangedEvent &Event) override;
#endif // WITH_EDITOR

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	// Called to bind functionality to input
	virtual void SetupPlayerInputComponent(class UInputComponent* PlayerInputComponent) override;

	UPROPERTY(BlueprintReadOnly)
	UStaticMeshComponent* vn100;

	UPROPERTY(BlueprintReadOnly)
	UChildActorComponent* vn;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Husky Max Velocity", ClampMin="0.0"))
	float maxVelocity;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Wheel Radius", ClampMin="0.0"))
	float wheelRadius;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Damping", ClampMin="0.0"))
	float damping;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Drive Update Frequency", ClampMin="0.0"))
	float driveUpdateFreq;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Current Gain", ClampMin="0.0"))
	float currentGain;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="RPM Limit", ClampMin="0.0"))
	float rpmLimit;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Acceleration Factor", ClampMin="0.0"))
	float accelFactor;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Deceleration Factor", ClamMin="0.0"))
	float decelFactor;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Position Standard Deviation", ClampMin="0.0"))
	float posStdDev;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky", meta=(DisplayName="Rotation Standard Deviation", ClampMin="0.0"))
	float rotStdDev;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky|Child Actors", meta=(DisplayName="Lidar Blueprint"))
	TSubclassOf<ALidar> lidarClass;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Husky|Child Actors", meta=(DisplayName="ROS Comm Blueprint"))
	TSubclassOf<AROS_actor> rosCommClass;

private:
	// Helper method for setting up the wheels
	void setupWheel(UStaticMeshComponent** wheel, UPhysicsConstraintComponent** phys, FName wheelName, FName physName, FVector pos, UStaticMesh* mesh);

	// Callback functions for user input
	void addLengthToSA();
	void subLengthFromSA();
	void toggleCamera();

	// Callback functions for timeline events
	// They have to be UFUNCTIONs for this to work.
	UFUNCTION()
	void updateTorque();
	UFUNCTION()
	void handleOdomMsg();
	UFUNCTION()
	void clearTwstValues();
	
	// Callback for Twist Message Received
	UFUNCTION()
	void onTwist(const FVector& linear, const FVector& angular);

	// All the components
	// TODO: See how many of these need to be held on to
	// base_link will be RootComponent
	// Currently skipping husky cam
	USpringArmComponent* springArm;
	UCameraComponent* externalCam, *onboardCam;
	UStaticMeshComponent* topChassis, *wheelFL, *wheelFR, *wheelRL, *wheelRR, *frontBumper, *rearBumper, *topPlate, *topFrame, *vlp, *emlid;
	UPhysicsConstraintComponent* wheelphysFL, *wheelphysFR, *wheelphysRL, *wheelphysRR;
	UChildActorComponent* vlp16, *rosComm;

	// Our Timelines
	// TODO: See if these need to be UTimelineComponents. Hopefully not.
	FTimeline cmd_vel, clr_cmd_vel;

	// Other internal variables we use
	FTransform initialInverseTransform;
	float engineTorque;
	UPROPERTY()
	UCurveFloat* engineTorqueCurve;
	float rpm;
	bool isAccelerating;
	FVector linear, angular, linearV, angularV;
	float oldTime;
};
