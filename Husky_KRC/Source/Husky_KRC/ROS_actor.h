// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

// Standard Includes
#include <algorithm>
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "ROSIntegration/Classes/RI/Topic.h"
#include "ROS_actor.generated.h"

UCLASS()
class HUSKY_KRC_API AROS_actor : public AActor
{
	GENERATED_BODY()
	
	// pointCloud2 publisher. Data port expects vector in x,y,z order concatenated.
	UFUNCTION(BlueprintCallable, Category="pointCloud2 Publisher")
	virtual void pointCloud2Msg(const float &data, FString TopicName, FString frame_id, int cloudSize, int cloudSeq);
	
	// Activate our Twist Subscriber Function
	UFUNCTION(BlueprintCallable, Category="Twist Subscriber")
	virtual void twistMsgSub(FString TopicName);

	// GPS position publisher. X Y Z position in FVector
	UFUNCTION(BlueprintCallable, Category="GPS position Publisher")	
	virtual void gpsOdomMsg(const FVector &position, FString TopicName, FString frame_id, int msgSeq);
	
	// Wheel Odometry publisher
	UFUNCTION(BlueprintCallable, Category="Wheel odom Publisher")	
	virtual void wheelOdomMsg(const FVector &position, const FQuat &orientation, const FVector &linearT, const FVector &angularT, FString TopicName, FString frame_id, int msgSeq);
	
	// IMU message publisher function
	UFUNCTION(BlueprintCallable, Category="IMU msg Publisher")		
	virtual void imuMsg(const FVector &accel, const FVector &angular, const FRotator &orient,FString TopicName, FString frame_id, int msgSeq);
		
	// Activate our Imu Subscriber Function
	UFUNCTION(BlueprintCallable, Category="Imu Subscriber")
	virtual void imuMsgSub(FString TopicName);
	
	// Use simulation time?
	UFUNCTION(BlueprintCallable, Category="Sim Time Setter")
	virtual void simTime(bool useSimTime); 
	
	// Get ROS time
	UFUNCTION(BlueprintCallable, Category="ROS time pub")
	virtual void rosTimeOutput();
	
public:	
	// Sets default values for this actor's properties
	AROS_actor();
	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;
	
	UFUNCTION(BlueprintImplementableEvent, Category = Twister)
	void OnTwistMessage(const FVector& linear, const FVector& angular);

private:	

	// Topics for subscribers!
	// These need to be property'd so that they don't get garbage collected
	// https://github.com/code-iai/ROSIntegration/issues/32
	UPROPERTY()
	UTopic* TwistTopic;

	UPROPERTY()
	UTopic* ImuTopic;
};
