/*    
    This file is a part of stonefish_ros2.

    stonefish_ros2 is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    stonefish_ros2 is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

//
//  ROS2SimulationManager.h
//  stonefish_ros2
//
//  Created by Patryk Cieslak on 02/10/23.
//  Copyright (c) 2023-2026 Patryk Cieslak. All rights reserved.
//

#pragma once

#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "image_transport/image_transport.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/transform.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "stonefish_ros2/srv/sonar_settings.hpp"
#include "stonefish_ros2/srv/sonar_settings2.hpp"
#include "stonefish_ros2/srv/respawn.hpp"
#include "stonefish_ros2/srv/step.hpp"

#include <Stonefish/core/SimulationManager.h>
#include <Stonefish/actuators/Servo.h>

#include "stonefish_ros2/ROS2Interface.h"

namespace sf
{
    class Uniform;
    class Jet;
    class ManualTrajectory;
    class LinkActuator;
    class SimpleThruster;
    class Thruster;
    class Propeller;
    class Push;
    class VariableBuoyancy;
    class SuctionCup;
    class Camera;
    class ColorCamera;
	class DepthCamera;
    class ThermalCamera;
    class OpticalFlowCamera;
    class SegmentationCamera;
    class EventBasedCamera;
    class Lidar;
    class FLS;
    class SSS;
    class MSIS;
    class FixedJoint;
    class Light;
    class Comm;

    struct ROS2Robot
	{
		Robot* robot_;
		bool publishBaseLinkTransform_;
		std::vector<Scalar> thrusterSetpoints_;
		std::vector<Scalar> propellerSetpoints_;
		std::vector<Scalar> rudderSetpoints_;
		std::map<std::string, std::pair<ServoControlMode, Scalar>> servoSetpoints_;
        bool thrusterSetpointsChanged_;
        bool propellerSetpointsChanged_;
        bool rudderSetpointsChanged_;
        bool respawnRequested_;
        Transform respawnOrigin_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr contactsPub_; //The names of what its links touch, whenever that changes
        std::string contacts_;
        Scalar supplyVoltage_; //Supply voltage of the thrusters [V]
        bool supplyVoltageChanged_;

		ROS2Robot(Robot* robot, unsigned int nThrusters, unsigned int nPropellers, unsigned int nRudders=0)
			: robot_(robot), publishBaseLinkTransform_(false), thrusterSetpointsChanged_(false), 
            propellerSetpointsChanged_(false), rudderSetpointsChanged_(false), respawnRequested_(false),
            supplyVoltage_(0), supplyVoltageChanged_(false)
		{
			thrusterSetpoints_ = std::vector<Scalar>(nThrusters, Scalar(0));
			propellerSetpoints_ = std::vector<Scalar>(nPropellers, Scalar(0));
			rudderSetpoints_ = std::vector<Scalar>(nRudders, Scalar(0));
		};
	};

    class ROS2SimulationManager : public SimulationManager
    {
    public:
        ROS2SimulationManager(Scalar stepsPerSecond, std::string scenarioFilePath, const std::shared_ptr<rclcpp::Node>& nh);
        virtual ~ROS2SimulationManager();
		
        virtual void BuildScenario();
        virtual void DestroyScenario();
		virtual void SimulationStepCompleted(Scalar timeStep);
        virtual void ColorCameraImageReady(ColorCamera* cam);
	    virtual void DepthCameraImageReady(DepthCamera* cam);
        virtual void ThermalCameraImageReady(ThermalCamera* cam);
        virtual void OpticalFlowCameraImageReady(OpticalFlowCamera* cam);
        virtual void SegmentationCameraImageReady(SegmentationCamera* cam);
        virtual void EventBasedCameraOutputReady(EventBasedCamera* cam);
		virtual void LidarScanReady(Lidar* lidar);
		virtual void FLSScanReady(FLS* fls);
		virtual void SSSScanReady(SSS* sss);
		virtual void MSISScanReady(MSIS* msis);

        void AddROS2Robot(std::unique_ptr<ROS2Robot> robot);
        bool RespawnROS2Robot(const std::string& robotName, const Transform& origin);
        std::unordered_map<std::string, rclcpp::ServiceBase::SharedPtr>& GetServices();
        std::unordered_map<std::string, rclcpp::PublisherBase::SharedPtr>& GetPublishers();
        std::unordered_map<std::string, image_transport::Publisher>& GetImagePublishers();
        std::unordered_map<std::string, rclcpp::SubscriptionBase::SharedPtr>& GetSubscribers();
        std::shared_ptr<image_transport::ImageTransport> GetImageTransportHandle();
        //! Options for subscriptions to actuator setpoints, which are handled on their own thread.
        rclcpp::SubscriptionOptions GetSetpointSubscriptionOptions() const;
        std::unordered_map<std::string, std::pair<sensor_msgs::msg::Image::SharedPtr, sensor_msgs::msg::CameraInfo::SharedPtr>>& GetCameraMsgPrototypes();
        std::unordered_map<std::string, std::tuple<sensor_msgs::msg::Image::SharedPtr, sensor_msgs::msg::CameraInfo::SharedPtr, sensor_msgs::msg::Image::SharedPtr>>& GetDualImageCameraMsgPrototypes();
		std::unordered_map<std::string, std::pair<sensor_msgs::msg::Image::SharedPtr, sensor_msgs::msg::Image::SharedPtr>>& GetSonarMsgPrototypes();        

        //! How the measurements of the scalar sensors are published, by the names of the sensors.
        std::unordered_map<std::string, SensorMsgOptions>& GetSensorMsgOptions();

        void EnableCurrentsService(const std_srvs::srv::Trigger::Request::SharedPtr req, 
                            std_srvs::srv::Trigger::Response::SharedPtr res);
		void DisableCurrentsService(const std_srvs::srv::Trigger::Request::SharedPtr req, 
                             std_srvs::srv::Trigger::Response::SharedPtr res);
        void RespawnRobotService(const stonefish_ros2::srv::Respawn::Request::SharedPtr req, 
                             stonefish_ros2::srv::Respawn::Response::SharedPtr res);
        void PauseService(const std_srvs::srv::SetBool::Request::SharedPtr req, 
                            std_srvs::srv::SetBool::Response::SharedPtr res);
        void StepService(const stonefish_ros2::srv::Step::Request::SharedPtr req, 
                            stonefish_ros2::srv::Step::Response::SharedPtr res);
        void UniformVFCallback(const geometry_msgs::msg::Vector3::SharedPtr msg, Uniform* vf);
        void JetVFCallback(const std_msgs::msg::Float64::SharedPtr msg, Jet* vf);
        void ActuatorOriginCallback(const geometry_msgs::msg::Transform::SharedPtr msg, LinkActuator* act);
        void TrajectoryCallback(const nav_msgs::msg::Odometry::SharedPtr msg, ManualTrajectory* tr);
        void PushCallback(const std_msgs::msg::Float64::SharedPtr msg, Push* push);
        void SimpleThrusterCallback(const std_msgs::msg::Float64::SharedPtr msg, SimpleThruster* th);
        void ThrusterCallback(const std_msgs::msg::Float64::SharedPtr msg, Thruster* th);
        void PropellerCallback(const std_msgs::msg::Float64::SharedPtr msg, Propeller* prop);
        void VBSCallback(const std_msgs::msg::Float64::SharedPtr msg, VariableBuoyancy* act);
        void SuctionCupService(const std_srvs::srv::SetBool::Request::SharedPtr req,
                            std_srvs::srv::SetBool::Response::SharedPtr res, SuctionCup* suction);
        void SensorService(const std_srvs::srv::SetBool::Request::SharedPtr req,
                            std_srvs::srv::SetBool::Response::SharedPtr res, Sensor* sens);                    
        void SensorOriginCallback(const geometry_msgs::msg::Transform::SharedPtr msg, Sensor* sens);
        void FLSService(const stonefish_ros2::srv::SonarSettings::Request::SharedPtr req,
                        stonefish_ros2::srv::SonarSettings::Response::SharedPtr res, FLS* fls);
        void SSSService(const stonefish_ros2::srv::SonarSettings::Request::SharedPtr req,
                        stonefish_ros2::srv::SonarSettings::Response::SharedPtr res, SSS* sss);
        void MSISService(const stonefish_ros2::srv::SonarSettings2::Request::SharedPtr req,
                        stonefish_ros2::srv::SonarSettings2::Response::SharedPtr res, MSIS* msis);
        
        void ThrustersCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg, ROS2Robot* robot);
        void SetCameraJpegQuality(const std::string& camera, int quality);
        void SetSegmentationMinPixels(const std::string& camera, unsigned int minPixels);
        void SupplyVoltageCallback(const std_msgs::msg::Float64::SharedPtr msg, ROS2Robot* robot);
        void PropellersCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg, ROS2Robot* robot);
        void RuddersCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg, ROS2Robot* robot);
        void ServosCallback(const sensor_msgs::msg::JointState::SharedPtr msg, ROS2Robot* robot);
        
        void JointCallback(const std_msgs::msg::Float64::SharedPtr msg,  ROS2Robot* robot, 
                                                            ServoControlMode mode, const std::string& jointName);
        void JointGroupCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg, ROS2Robot* robot, 
                                                            ServoControlMode mode, const std::vector<std::string>& jointNames);
        void GlueService(const std_srvs::srv::SetBool::Request::SharedPtr req,
                            std_srvs::srv::SetBool::Response::SharedPtr res, FixedJoint* fix);
        void LightService(const std_srvs::srv::SetBool::Request::SharedPtr req,
                            std_srvs::srv::SetBool::Response::SharedPtr res, Light* light);
        void CommCallback(const std_msgs::msg::String::SharedPtr msg, Comm* comm);
        rcl_interfaces::msg::SetParametersResult ParametersCallback(const std::vector<rclcpp::Parameter>& params);

    private:
        static sensor_msgs::msg::Image::SharedPtr CopyImage(const sensor_msgs::msg::Image& prototype, const void* data);
        rclcpp::Time CaptureStamp(Camera* cam);
        void PublishSegmentationLabels(const std::string& camera, const std_msgs::msg::Header& header);
        static void CompressImage(sensor_msgs::msg::Image& img, int quality);
        void PublishImageAsync(const std::string& camera, std::function<void()> prepare, std::function<void()> publish);
        void StartImageThreads();
        void StopImageThreads();
        void StopSetpointThread();
        void PublishClock();
        void PublishContacts(ROS2Robot* robot);
        void WaitForSetpoints(bool clockPublished);
        void UpdateCameraUse();
        void PublishIdleCameraInfo(Sensor* sens, Scalar timeStep);

    protected:
        std::string scenarioPath_;
        std::vector<std::unique_ptr<ROS2Robot>> rosRobots_;
        std::shared_ptr<rclcpp::Node> nh_;
        rclcpp::Clock::SharedPtr clock_; //Clock used to stamp messages (simulation time when publishing /clock)
        rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clockPub_;
        unsigned int stateDivider_; //Robot state and /clock are published every this many steps
        uint64_t stepCounter_;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr paramCallbackHandle_;
        std::shared_ptr<image_transport::ImageTransport> it_;
        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
        rclcpp::CallbackGroup::SharedPtr setpointCallbackGroup_;
        rclcpp::executors::SingleThreadedExecutor::SharedPtr setpointExecutor_;
        std::thread setpointThread_;
        Scalar maxSetpointAge_; //The simulation waits for thruster setpoints when the last ones are older than this [s] (0 for never)
        Scalar setpointTime_; //Simulation time at which thruster setpoints last came
        std::chrono::milliseconds setpointPatience_; //How much longer to wait for them, in real time
        std::mutex setpointMutex_;
        std::condition_variable setpointCondition_;
        //Camera images are published by their own threads, rather than by the renderer while it holds the drawing queue
        struct ImageJob
        {
            enum class State {QUEUED, PREPARING, READY, PUBLISHING};
            std::string camera;
            std::function<void()> prepare; //Frames of a camera in parallel
            std::function<void()> publish; //Frames of a camera one at a time, in the order they were rendered
            State state;
        };
        std::shared_ptr<ImageJob> NextImageJob();
        std::vector<std::thread> imageThreads_;
        std::mutex imageMutex_;
        std::condition_variable imageCondition_;
        std::deque<std::shared_ptr<ImageJob>> pendingImages_; //Unpublished frames, oldest first (the latest of each camera, or all of them in lock step)
        bool stopImageThreads_;
        bool lockStep_; //Every frame of the cameras is published and the simulation waits for it
        std::shared_ptr<ROS2Interface> interface_;
        std::unordered_map<std::string, rclcpp::ServiceBase::SharedPtr> srvs_;
        std::unordered_map<std::string, rclcpp::PublisherBase::SharedPtr> pubs_;
        std::unordered_map<std::string, rclcpp::SubscriptionBase::SharedPtr> subs_;
        std::unordered_map<std::string, image_transport::Publisher> imgPubs_;
        std::unordered_map<std::string, std::pair<sensor_msgs::msg::Image::SharedPtr, 
            sensor_msgs::msg::CameraInfo::SharedPtr>> cameraMsgPrototypes_;
        std::unordered_map<std::string, std::tuple<sensor_msgs::msg::Image::SharedPtr,
            sensor_msgs::msg::CameraInfo::SharedPtr, sensor_msgs::msg::Image::SharedPtr>> dualImageCameraMsgPrototypes_;
        std::unordered_map<std::string, std::pair<sensor_msgs::msg::Image::SharedPtr, 
            sensor_msgs::msg::Image::SharedPtr>> sonarMsgPrototypes_;
        std::unordered_map<std::string, SensorMsgOptions> sensorMsgOptions_;
        std::unordered_map<std::string, unsigned int> segmentationLabelsRevisions_; //Revision of the labels last published for each segmentation camera
        std::unordered_map<std::string, int> cameraJpegQuality_; //Quality of the JPEG compression applied to the images of a camera (as in a camera streaming MJPEG)
        std::unordered_map<std::string, unsigned int> segmentationMinPixels_; //Least visible pixels of an object in the bounding boxes published by a segmentation camera
        //Cameras whose images nobody subscribes to are not rendered (see UpdateCameraUse)
        rclcpp::TimerBase::SharedPtr cameraUseTimer_;
        std::mutex cameraUseMutex_;
        std::set<std::string> disabledSensors_; //Turned off through their set_enabled service
        std::unordered_map<std::string, Scalar> idleCameraInfoTime_; //Since the camera_info of an unrendered camera was published [s]
    };
}
