// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

// Standard Includes
#include <algorithm>
#include "CoreMinimal.h"
#include "Delegates/Delegate.h"
#include "Engine/GameInstance.h"
#include "GameFramework/Actor.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "ROSIntegration/Classes/RI/Topic.h"
/*
* Copyright (c) Michigan Technological University (MTU)
* All rights reserved.
* Part of the Automotive Research Center (ARC) project by MTU.
* This project is distributed under the MIT License.
* A copy should have been included with the source distribution.
* If not, you can obtain a copy at https://opensource.org/licenses/MIT
*/

#include "ROS_actor.generated.h"

// Creates our Twist Message Dispatcher Struct
DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnTwistMsgDispatched, const FVector&, Linear, const FVector&, Angular);

UCLASS()
class HUSKY_KRC_API AROS_actor : public AActor {
	GENERATED_BODY()
	
public:
	// pointCloud2 publisher. Data port expects vector in x,y,z order concatenated.
	UFUNCTION(BlueprintCallable, Category="pointCloud2 Publisher")
	virtual void pointCloud2Msg(const float &data, FString frame_id, int32 cloudSize, int32 cloudSeq);
	
	// Second pointCloud2 publisher. Data port expects vector in x,y,z order concatenated.
	UFUNCTION(BlueprintCallable, Category="second pointCloud2 Publisher")	
	virtual void pointCloud2MsgSecond(const float &data, FString frame_id, int32 cloudSize, int32 cloudSeq);
	
	// Activate our Twist Subscriber Function
	UFUNCTION(BlueprintCallable, Category="Twist Subscriber")
	virtual void twistMsgSub();
	
	UFUNCTION(BlueprintCallable, Category="TF2 Publisher")
	virtual void tf2Msg(FTransform ptCldTransform, FString frame_id, int32 msgSeq);

	// GPS position publisher. X Y Z position in FVector
	UFUNCTION(BlueprintCallable, Category="GPS position Publisher")	
	virtual void gpsOdomMsg(const FVector &position, FString frame_id, int32 msgSeq);
	
	// Wheel Odometery publisher
	UFUNCTION(BlueprintCallable, Category="Wheel odom Publisher")	
	virtual void wheelOdomMsg(const float direction, const FVector &position, const FRotator &orientation, const FVector &linearT, const FVector &angularT, const float &dt, FVector &angularV, FVector &linearV, FString frame_id, int32 msgSeq);
	
	// Perfect Odometery publisher
	UFUNCTION(BlueprintCallable, Category="Perfect odom Publisher")	
	virtual void perfectOdomMsg(const FVector &position, const FRotator &orientation, const FVector &linearT, const FVector &angularT, FString frame_id, int32 msgSeq);

	// IMU message publisher function
	UFUNCTION(BlueprintCallable, Category="IMU msg Publisher")		
	virtual void imuMsg(const FVector &accel, const FVector &angular, const FRotator &orient, FString frame_id, int32 msgSeq);
		
	// Sets default values for this actor's properties
	AROS_actor();
	
	// Called every frame
	virtual void Tick(float DeltaTime) override;
	
	// Twist Topic name
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="ROSCOM", DisplayName="Twist Subscriber Topic")
	FString twistSubTopicName;
	
	// IMU Topic name
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="ROSCOM", DisplayName="IMU Publish Topic")
	FString imuPubTopicName;
	
	// TF Topic name
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="ROSCOM", DisplayName="TF Publish Topic")
	FString tf2PubTopicName;
	
	// Point Cloud Publisher Name
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="ROSCOM", DisplayName="Point Cloud Publish Topic")
	FString ptcld2PubName;
	
	// GPS Odom Publisher Name
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="ROSCOM", DisplayName="GPS odom Publish Topic")
	FString gpsPubName;
	
	// Wheel Odom Publisher Name
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="ROSCOM", DisplayName="Wheel odom Publish Topic")
	FString wheelPubName;
	
	// Perfect Point Cloud Publisher Name
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="ROSCOM", DisplayName="Perfect Point Cloud Publish Topic")	
	FString ptcld2SecondPubName;

	// Delegate for twist messages
	UPROPERTY(BlueprintAssignable, Category="ROSCOM", meta=(DisplayName="Twist Message Dispatcher"))
	FOnTwistMsgDispatched twistMsgDispatcher;

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;
	
	void OnWorldTickStart(ELevelTick TickType, float DeltaTime);

private:	

	// Topics for subscribers!
	// These need to be property'd so that they don't get garbage collected
	// https://github.com/code-iai/ROSIntegration/issues/32
	UPROPERTY()
	UTopic* TwistTopic;

	UPROPERTY()
	UTopic* ImuTopic;
	
	UPROPERTY()
	UTopic* Tf2Topic;
	
	UPROPERTY()
	UTopic* ClockTopic;
	
	UPROPERTY()
	UTopic *PtCld2Topic;
	
	UPROPERTY()
	UTopic *PtCld2SecondTopic;
	
	UPROPERTY()
	UTopic *GpsTopic;
	
	UPROPERTY()
	UTopic *WheelOdomTopic;
	
	UPROPERTY()
	UTopic *PerfectOdomTopic;
	
	UPROPERTY()
	FVector oldPosition;
	
	UPROPERTY()
	FRotator oldOrientation;
};
